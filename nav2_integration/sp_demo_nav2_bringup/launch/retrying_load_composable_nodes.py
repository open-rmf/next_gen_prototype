# Copyright 2026 Open Source Robotics Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""LoadComposableNodes action with per-call timeout and idempotent retries."""

import threading
import time
from typing import List, Optional, Text, Union

import composition_interfaces.srv
from launch.action import Action
from launch.launch_context import LaunchContext
import launch.logging
from launch.some_substitutions_type import (
    SomeSubstitutionsType,
    SomeSubstitutionsType_types_tuple,
)
from launch.utilities import (
    ensure_argument_type,
    is_a_subclass,
    normalize_to_list_of_substitutions,
    perform_substitutions,
)
from launch_ros.actions.composable_node_container import ComposableNodeContainer
from launch_ros.actions.lifecycle_transition import LifecycleTransition
from launch_ros.actions.load_composable_nodes import (
    get_composable_node_load_request,
)
from launch_ros.descriptions import ComposableNode
from launch_ros.ros_adapters import get_ros_node
from launch_ros.utilities import add_node_name, get_node_name_count
import lifecycle_msgs.msg


class RetryingLoadComposableNodes(Action):
    """
    Load composable nodes into a container, retrying timed-out service calls.

    Under FastDDS (`rmw_fastrtps_cpp`), an initial `LoadNode` service request
    sent immediately after `wait_for_service()` returns True can occasionally
    be lost before client/server endpoint matching finishes. The upstream
    `launch_ros.actions.LoadComposableNodes` waits indefinitely for a response,
    hanging startup until shutdown. This action bounds each `LoadNode` wait,
    checks `_container/list_nodes` before retrying to avoid duplicate loads,
    and retries up to `max_attempts` times.
    """

    def __init__(
        self,
        *,
        composable_node_descriptions: List[ComposableNode],
        target_container: Union[SomeSubstitutionsType, ComposableNodeContainer],
        call_timeout_sec: float = 10.0,
        max_attempts: int = 6,
        **kwargs,
    ) -> None:
        """Construct a RetryingLoadComposableNodes action."""
        ensure_argument_type(
            target_container,
            list(SomeSubstitutionsType_types_tuple) + [ComposableNodeContainer],
            'target_container',
            'RetryingLoadComposableNodes',
        )
        super().__init__(**kwargs)
        self._composable_node_descriptions = composable_node_descriptions
        self._target_container = target_container
        self._call_timeout_sec = call_timeout_sec
        self._max_attempts = max_attempts
        self._final_target_container_name: Optional[Text] = None
        self._load_client = None
        self._list_client = None
        self._logger = launch.logging.get_logger(__name__)

    @staticmethod
    def _expected_full_node_name(
        request: composition_interfaces.srv.LoadNode.Request,
    ) -> str:
        ns = (request.node_namespace or '').strip('/')
        name = (request.node_name or '').lstrip('/')
        if ns:
            return f'/{ns}/{name}'
        return f'/{name}'

    def _is_node_loaded(
        self, expected_full_name: str, context: LaunchContext
    ) -> bool:
        if self._list_client is None or context.is_shutdown:
            return False
        try:
            if not self._list_client.wait_for_service(timeout_sec=1.0):
                return False
            event = threading.Event()
            future = self._list_client.call_async(
                composition_interfaces.srv.ListNodes.Request()
            )
            future.add_done_callback(lambda _fut: event.set())
            deadline = time.monotonic() + 3.0
            while not event.wait(0.2):
                if context.is_shutdown or time.monotonic() >= deadline:
                    future.cancel()
                    return False
            if future.exception() is not None:
                return False
            response = future.result()
            return expected_full_name in response.full_node_names
        except Exception:
            return False

    def _record_loaded_node(
        self,
        node_name: Optional[str],
        context: LaunchContext,
    ) -> None:
        if node_name is not None:
            add_node_name(context, node_name)
            node_name_count = get_node_name_count(context, node_name)
            if node_name_count > 1:
                container_logger = launch.logging.get_logger(
                    self._final_target_container_name
                )
                container_logger.warning(
                    'there are now at least {} nodes with the name {} '
                    'created within this launch context'.format(
                        node_name_count, node_name
                    )
                )
        self._logger.info(
            "Loaded node '{}' in container '{}'".format(
                node_name, self._final_target_container_name
            )
        )

    def _load_node(
        self,
        request: composition_interfaces.srv.LoadNode.Request,
        context: LaunchContext,
    ) -> None:
        expected_full_name = self._expected_full_node_name(request)
        for attempt in range(1, self._max_attempts + 1):
            while not self._load_client.wait_for_service(timeout_sec=1.0):
                if context.is_shutdown:
                    self._logger.warning(
                        "Abandoning wait for the '{}' service, due to shutdown.".format(
                            self._load_client.srv_name
                        )
                    )
                    return

            if attempt > 1 and self._is_node_loaded(expected_full_name, context):
                self._logger.info(
                    "Node '{}' is already loaded in container '{}' "
                    '(previous load response was lost)'.format(
                        expected_full_name, self._final_target_container_name
                    )
                )
                self._record_loaded_node(expected_full_name, context)
                return

            event = threading.Event()
            response_future = self._load_client.call_async(request)
            response_future.add_done_callback(lambda _fut: event.set())

            timed_out = False
            deadline = time.monotonic() + self._call_timeout_sec
            while not event.wait(0.5):
                if context.is_shutdown:
                    self._logger.warning(
                        "Abandoning wait for the '{}' service response, "
                        'due to shutdown.'.format(self._load_client.srv_name)
                    )
                    response_future.cancel()
                    return
                if time.monotonic() >= deadline:
                    timed_out = True
                    response_future.cancel()
                    self._logger.warning(
                        "Timed out after {:.1f}s waiting for '{}' response for "
                        "'{}' (attempt {}/{}); retrying.".format(
                            self._call_timeout_sec,
                            self._load_client.srv_name,
                            expected_full_name,
                            attempt,
                            self._max_attempts,
                        )
                    )
                    break

            if timed_out or response_future.cancelled():
                continue

            if response_future.exception() is not None:
                raise response_future.exception()
            response = response_future.result()
            if response is None:
                continue

            node_name = (
                response.full_node_name
                if response.full_node_name
                else request.node_name
            )
            if response.success:
                self._record_loaded_node(node_name, context)
            else:
                self._logger.error(
                    "Failed to load node '{}' of type '{}' in container '{}': {}".format(
                        node_name,
                        request.plugin_name,
                        self._final_target_container_name,
                        response.error_message,
                    )
                )
            return

        self._logger.error(
            "Exhausted {} attempts loading '{}' into container '{}'".format(
                self._max_attempts,
                expected_full_name,
                self._final_target_container_name,
            )
        )

    def _load_in_sequence(
        self,
        load_node_requests: List[composition_interfaces.srv.LoadNode.Request],
        context: LaunchContext,
    ) -> None:
        if context.is_shutdown or not load_node_requests:
            return
        next_request = load_node_requests[0]
        remaining_requests = load_node_requests[1:]
        self._load_node(next_request, context)
        if remaining_requests and not context.is_shutdown:
            context.add_completion_future(
                context.asyncio_loop.run_in_executor(
                    None, self._load_in_sequence, remaining_requests, context
                )
            )

    def execute(self, context: LaunchContext) -> Optional[List[Action]]:
        """Execute the action."""
        if is_a_subclass(self._target_container, ComposableNodeContainer):
            self._final_target_container_name = self._target_container.node_name
        elif isinstance(self._target_container, SomeSubstitutionsType_types_tuple):
            subs = normalize_to_list_of_substitutions(self._target_container)
            self._final_target_container_name = perform_substitutions(context, subs)
        else:
            self._logger.error(
                'target container is neither a ComposableNodeContainer '
                'nor a SubstitutionType'
            )
            return None

        ros_node = get_ros_node(context)
        self._load_client = ros_node.create_client(
            composition_interfaces.srv.LoadNode,
            f'{self._final_target_container_name}/_container/load_node',
        )
        self._list_client = ros_node.create_client(
            composition_interfaces.srv.ListNodes,
            f'{self._final_target_container_name}/_container/list_nodes',
        )

        load_node_requests = []
        autostart_actions = []
        for node_description in self._composable_node_descriptions:
            request = get_composable_node_load_request(node_description, context)
            if request is not None:
                load_node_requests.append(request)

            if (
                hasattr(node_description, 'node_autostart')
                and node_description.node_autostart
            ):
                complete_node_name = request.node_namespace + request.node_name
                if not complete_node_name.startswith('/'):
                    complete_node_name = '/' + complete_node_name
                self._logger.info(
                    'Autostart enabled for requested lifecycle node {}'.format(
                        complete_node_name
                    )
                )
                node_description.init_lifecycle_event_manager(context)
                autostart_actions.append(
                    LifecycleTransition(
                        lifecycle_node_names=[complete_node_name],
                        transition_ids=[
                            lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
                            lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE,
                        ],
                    )
                )

        if load_node_requests:
            context.add_completion_future(
                context.asyncio_loop.run_in_executor(
                    None, self._load_in_sequence, load_node_requests, context
                )
            )

        load_actions = super().execute(context)
        if load_actions is not None and autostart_actions:
            return load_actions + autostart_actions
        if load_actions is not None:
            return load_actions
        if autostart_actions:
            return autostart_actions
        return None
