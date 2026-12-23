// Copyright 2026 OSRA
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

use crate::{PlanExecutor, PlanExecutorConfig};
use rclrs::{IntoPrimitiveOptions, Node, ToLogParams};
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::rmf_prototype_msgs::msg::{Plan, PlanError, PlanRelease, Progress, SafeZone};
use std::collections::HashMap;

#[derive(PartialEq)]
struct SafeZoneSignature {
    plan_id: ros_env::rmf_prototype_msgs::msg::PlanId,
    target_waypoint: Vec<u64>,
    size_x: u32,
    size_y: u32,
    data: Vec<u8>,
}

impl SafeZoneSignature {
    fn from_safe_zone(sz: &SafeZone) -> Self {
        Self {
            plan_id: sz.id.plan_id.clone(),
            target_waypoint: sz.target_waypoint.to_vec(),
            size_x: sz.costmap.metadata.size_x,
            size_y: sz.costmap.metadata.size_y,
            data: sz.costmap.data.clone(),
        }
    }
}

pub struct PlanExecutorRosNode {
    pub node: Node,
    pub executor: PlanExecutor,
    pub plan_release_publishers: HashMap<String, rclrs::Publisher<PlanRelease>>,
    pub safezone_publishers: HashMap<String, rclrs::Publisher<SafeZone>>,
    pub plan_error_publishers: HashMap<String, rclrs::Publisher<PlanError>>,
    last_published_plan_release: HashMap<String, PlanRelease>,
    last_published_safe_zone: HashMap<String, SafeZoneSignature>,
}

impl PlanExecutorRosNode {
    pub fn new(node: Node) -> Self {
        Self::with_config(node, PlanExecutorConfig::default())
    }

    pub fn new_with_config(node: Node, config: PlanExecutorConfig) -> Self {
        Self::with_config(node, config)
    }

    pub fn with_config(node: Node, config: PlanExecutorConfig) -> Self {
        Self {
            node,
            executor: PlanExecutor::with_config(config),
            plan_release_publishers: HashMap::new(),
            safezone_publishers: HashMap::new(),
            plan_error_publishers: HashMap::new(),
            last_published_plan_release: HashMap::new(),
            last_published_safe_zone: HashMap::new(),
        }
    }

    pub fn handle_robot_added(&mut self, robot_id: &str, radius: f32) {
        if self.executor.handle_robot_added(robot_id, radius) {
            rclrs::log!(
                self.node.logger(),
                "PlanExecutor adding participant: {} with radius {}",
                robot_id,
                radius
            );
        }
    }

    pub fn handle_robot_removed(&mut self, robot_id: &str) {
        if self.executor.handle_robot_removed(robot_id) {
            rclrs::log!(
                self.node.logger(),
                "PlanExecutor removing participant: {}",
                robot_id
            );
            self.plan_release_publishers.remove(robot_id);
            self.safezone_publishers.remove(robot_id);
            self.plan_error_publishers.remove(robot_id);
            self.last_published_plan_release.remove(robot_id);
            self.last_published_safe_zone.remove(robot_id);
        }
    }

    pub fn handle_plan(&mut self, robot_id: &str, msg: Plan) {
        rclrs::log!(
            self.node.logger(),
            "Received plan version {} with {} waypoints for robot {}",
            msg.plan_id.plan_version,
            msg.waypoints.len(),
            robot_id
        );

        if msg.waypoints.is_empty() {
            // TODO(arjoc): publish an error message
            rclrs::log_error!(self.node.logger(), "Received empty plan. Ignoring.");
            return;
        }

        if self.executor.handle_plan(robot_id, msg) {
            self.last_published_plan_release.remove(robot_id);
            self.last_published_safe_zone.remove(robot_id);
            if let Some(cached_progress) = self.executor.cached_progress(robot_id) {
                self.handle_progress(robot_id, cached_progress);
            }
        }
    }

    pub fn handle_map(&mut self, msg: OccupancyGrid) {
        if msg.info.width == 0 || msg.info.height == 0 || msg.info.resolution <= 0.0 {
            rclrs::log!(
                self.node.logger().warn(),
                "Ignoring invalid OccupancyGrid on /map: width={}, height={}, resolution={}",
                msg.info.width,
                msg.info.height,
                msg.info.resolution
            );
            return;
        }

        rclrs::log!(
            self.node.logger(),
            "PlanExecutor reconfiguring grid from map: width={}, height={}, resolution={}, origin=({}, {})",
            msg.info.width,
            msg.info.height,
            msg.info.resolution,
            msg.info.origin.position.x,
            msg.info.origin.position.y
        );

        let errors = self.executor.handle_map(msg);
        for (robot_id, error) in errors {
            self.publish_plan_error(&robot_id, error);
        }
    }

    pub fn handle_progress(&mut self, robot_id: &str, msg: Progress) {
        let output = match self.executor.handle_progress(robot_id, msg) {
            Ok(output) => output,
            Err(err) => {
                rclrs::log_error!(
                    self.node.logger(),
                    "Failed to handle progress for {robot_id}: {err}"
                );
                return;
            }
        };

        if let Some(error) = output.plan_error {
            self.publish_plan_error(robot_id, error);
        }

        if let Some(pr) = output.plan_release {
            self.publish_plan_release(robot_id, pr);
        }

        if let Some(safe_zone) = output.safe_zone {
            self.publish_safe_zone(robot_id, safe_zone);
        }
    }

    fn publish_plan_release(&mut self, robot_id: &str, pr: PlanRelease) {
        if self.last_published_plan_release.get(robot_id) == Some(&pr) {
            return;
        }

        let publisher = match self.plan_release_publishers.entry(robot_id.to_string()) {
            std::collections::hash_map::Entry::Occupied(entry) => entry.into_mut(),
            std::collections::hash_map::Entry::Vacant(entry) => {
                let topic = format!("{robot_id}/plan/release");
                match self
                    .node
                    .create_publisher(topic.as_str().transient_local().reliable())
                {
                    Ok(publisher) => entry.insert(publisher),
                    Err(err) => {
                        rclrs::log_error!(
                            self.node.logger(),
                            "Failed to create plan release publisher for {robot_id}: {err:?}"
                        );
                        return;
                    }
                }
            }
        };

        let waypoint_id = pr.waypoint_id;
        match publisher.publish(pr.clone()) {
            Ok(_) => {
                self.last_published_plan_release
                    .insert(robot_id.to_string(), pr);
                rclrs::log_info!(
                    self.node.logger(),
                    "Published plan release for {robot_id} (waypoint {waypoint_id})"
                );
            }
            Err(err) => rclrs::log_warn!(
                self.node.logger(),
                "Failed to publish plan release for {robot_id}: {err:?}"
            ),
        }
    }

    fn publish_safe_zone(&mut self, robot_id: &str, safe_zone: SafeZone) {
        let signature = SafeZoneSignature::from_safe_zone(&safe_zone);
        if self.last_published_safe_zone.get(robot_id) == Some(&signature) {
            return;
        }

        let publisher = match self.safezone_publishers.entry(robot_id.to_string()) {
            std::collections::hash_map::Entry::Occupied(entry) => entry.into_mut(),
            std::collections::hash_map::Entry::Vacant(entry) => {
                let topic = format!("{robot_id}/plan/safe_zone");
                match self
                    .node
                    .create_publisher(topic.as_str().transient_local().reliable())
                {
                    Ok(publisher) => entry.insert(publisher),
                    Err(err) => {
                        rclrs::log_error!(
                            self.node.logger(),
                            "Failed to create plan safe_zone publisher for {robot_id}: {err:?}"
                        );
                        return;
                    }
                }
            }
        };

        match publisher.publish(safe_zone) {
            Ok(_) => {
                self.last_published_safe_zone
                    .insert(robot_id.to_string(), signature);
            }
            Err(err) => rclrs::log_warn!(
                self.node.logger(),
                "Failed to publish safe_zone for {robot_id}: {err:?}"
            ),
        }
    }

    fn publish_plan_error(&mut self, robot_id: &str, error: PlanError) {
        let publisher = match self.plan_error_publishers.entry(robot_id.to_string()) {
            std::collections::hash_map::Entry::Occupied(entry) => entry.into_mut(),
            std::collections::hash_map::Entry::Vacant(entry) => {
                let topic = format!("{robot_id}/plan/error");
                match self
                    .node
                    .create_publisher(topic.as_str().transient_local().reliable().keep_last(1))
                {
                    Ok(publisher) => entry.insert(publisher),
                    Err(err) => {
                        rclrs::log_error!(
                            self.node.logger(),
                            "Failed to create plan error publisher for {}: {:?}",
                            robot_id,
                            err
                        );
                        return;
                    }
                }
            }
        };

        if let Err(err) = publisher.publish(error) {
            rclrs::log_error!(
                self.node.logger(),
                "Failed to publish path blockage for {}: {:?}",
                robot_id,
                err
            );
        } else {
            rclrs::log_warn!(
                self.node.logger(),
                "Updated map blocks the remaining route for {}. Requesting a replan.",
                robot_id
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::PlanExecutorRosNode;
    use rclrs::{Context, CreateBasicExecutor, InitOptions};
    use ros_env::rmf_prototype_msgs::msg::{Plan, Progress, Waypoint};
    use std::net::TcpListener;
    use std::ops::Deref;
    use std::sync::atomic::{AtomicUsize, Ordering};

    struct IsolatedContext {
        context: Context,
        _port_lock: TcpListener,
    }

    impl Deref for IsolatedContext {
        type Target = Context;

        fn deref(&self) -> &Self::Target {
            &self.context
        }
    }

    fn isolated_context() -> IsolatedContext {
        static NEXT_OFFSET: AtomicUsize = AtomicUsize::new(0);
        let pid_seed = std::process::id() as usize;
        let offset = NEXT_OFFSET.fetch_add(1, Ordering::Relaxed);
        for i in 0..100 {
            let domain_id = ((pid_seed + offset + i) % 100) + 1;
            if let Ok(listener) = TcpListener::bind(("0.0.0.0", 32768 + domain_id as u16)) {
                let context = Context::from_env(InitOptions::new().with_domain_id(Some(domain_id)))
                    .expect("ROS environment required for this test");
                return IsolatedContext {
                    context,
                    _port_lock: listener,
                };
            }
        }
        panic!("Failed to reserve a unique ROS_DOMAIN_ID in 1..=100");
    }

    #[test]
    fn ros_node_manages_publishers_on_add_and_remove() {
        let context = isolated_context();
        let executor = context.create_basic_executor();
        let node = executor
            .create_node("test_plan_executor_ros_node")
            .expect("Failed to create test node");
        let mut ros_node = PlanExecutorRosNode::new(node);

        ros_node.handle_robot_added("robot_1", 0.5);
        ros_node.handle_robot_added("robot_2", 0.5);

        let mut progress1 = Progress::default();
        progress1.pose.pose.position.x = 0.0;
        progress1.pose.pose.position.y = 0.0;
        ros_node.handle_progress("robot_1", progress1.clone());

        let mut progress2 = Progress::default();
        progress2.pose.pose.position.x = 5.0;
        progress2.pose.pose.position.y = 5.0;
        ros_node.handle_progress("robot_2", progress2);

        let mut plan1 = Plan::default();
        let mut wp0 = Waypoint::default();
        wp0.position = [0.0, 0.0];
        let mut wp1 = Waypoint::default();
        wp1.position = [2.0, 0.0];
        plan1.waypoints = vec![wp0, wp1];

        ros_node.handle_plan("robot_1", plan1);
        ros_node.handle_progress("robot_1", progress1);

        assert!(ros_node.plan_release_publishers.contains_key("robot_1"));
        assert!(ros_node.safezone_publishers.contains_key("robot_1"));
        assert!(!ros_node.plan_release_publishers.contains_key("robot_2"));

        ros_node.handle_robot_removed("robot_1");
        assert!(!ros_node.plan_release_publishers.contains_key("robot_1"));
        assert!(!ros_node.safezone_publishers.contains_key("robot_1"));

        // Propagated executor error logs and skips publishing without panicking
        let mut nan_progress = Progress::default();
        nan_progress.pose.pose.position.x = f64::NAN;
        ros_node.handle_progress("robot_2", nan_progress);
        assert!(!ros_node.plan_release_publishers.contains_key("robot_2"));
        assert!(!ros_node.safezone_publishers.contains_key("robot_2"));
    }

    #[test]
    fn ros_node_deduplicates_unchanged_plan_releases_and_safe_zones() {
        use rclrs::{IntoPrimitiveOptions, SpinOptions};
        use ros_env::rmf_prototype_msgs::msg::{PlanRelease, SafeZone};
        use std::sync::{Arc, Mutex};
        use std::time::{Duration, Instant};

        let context = isolated_context();
        let mut executor = context.create_basic_executor();
        let node = executor
            .create_node("test_plan_executor_dedup_pub")
            .expect("Failed to create executor node");
        let listener = executor
            .create_node("test_plan_executor_dedup_sub")
            .expect("Failed to create listener node");

        let received: Arc<Mutex<Vec<PlanRelease>>> = Arc::new(Mutex::new(Vec::new()));
        let received_cb = Arc::clone(&received);
        let _sub = listener
            .create_subscription::<PlanRelease, _>(
                "robot_1/plan/release".transient_local().reliable(),
                move |msg: PlanRelease| {
                    received_cb.lock().unwrap().push(msg);
                },
            )
            .unwrap();

        let received_sz: Arc<Mutex<Vec<SafeZone>>> = Arc::new(Mutex::new(Vec::new()));
        let received_sz_cb = Arc::clone(&received_sz);
        let _sz_sub = listener
            .create_subscription::<SafeZone, _>(
                "robot_1/plan/safe_zone".transient_local().reliable(),
                move |msg: SafeZone| {
                    received_sz_cb.lock().unwrap().push(msg);
                },
            )
            .unwrap();

        let mut ros_node = PlanExecutorRosNode::new(node);
        ros_node.handle_robot_added("robot_1", 0.4);

        let mut plan = Plan::default();
        plan.plan_id.destination_session.uuid = [7; 16];
        plan.plan_id.plan_version = 1;
        let mut wp0 = Waypoint::default();
        wp0.position = [0.0, 0.0];
        let mut wp1 = Waypoint::default();
        wp1.position = [1.0, 0.0];
        plan.waypoints = vec![wp0, wp1];

        let mut progress = Progress::default();
        progress.plan_id = plan.plan_id.clone();
        progress.pose.pose.position.x = 0.0;
        progress.pose.pose.position.y = 0.0;

        ros_node.handle_plan("robot_1", plan.clone());
        // Send 5 identical progress ticks; only 1 PlanRelease and 1 SafeZone should be published
        for _ in 0..5 {
            ros_node.handle_progress("robot_1", progress.clone());
        }

        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline
            && (received.lock().unwrap().is_empty() || received_sz.lock().unwrap().is_empty())
        {
            executor.spin(SpinOptions::spin_once().timeout(Duration::from_millis(20)));
        }
        // Spin briefly to ensure no duplicate messages are in flight
        for _ in 0..5 {
            executor.spin(SpinOptions::spin_once().timeout(Duration::from_millis(20)));
        }
        assert_eq!(received.lock().unwrap().len(), 1);
        assert_eq!(received.lock().unwrap()[0].waypoint_id, 1);
        assert_eq!(received_sz.lock().unwrap().len(), 1);
        assert_eq!(received_sz.lock().unwrap()[0].id.plan_id.plan_version, 1);

        // Sending a new plan version should publish a new PlanRelease and SafeZone once (not twice)
        plan.plan_id.plan_version = 2;
        progress.plan_id = plan.plan_id.clone();
        ros_node.handle_plan("robot_1", plan.clone());
        ros_node.handle_progress("robot_1", progress.clone());

        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline
            && (received.lock().unwrap().len() < 2 || received_sz.lock().unwrap().len() < 2)
        {
            executor.spin(SpinOptions::spin_once().timeout(Duration::from_millis(20)));
        }
        // Spin briefly to verify the follow-up handle_progress did not emit a duplicate
        for _ in 0..5 {
            executor.spin(SpinOptions::spin_once().timeout(Duration::from_millis(20)));
        }
        assert_eq!(received.lock().unwrap().len(), 2);
        assert_eq!(received.lock().unwrap()[1].plan_id.plan_version, 2);
        assert_eq!(received_sz.lock().unwrap().len(), 2);
        assert_eq!(received_sz.lock().unwrap()[1].id.plan_id.plan_version, 2);

        // Re-sending the identical v2 plan must clear caches and republish
        ros_node.handle_plan("robot_1", plan);
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline
            && (received.lock().unwrap().len() < 3 || received_sz.lock().unwrap().len() < 3)
        {
            executor.spin(SpinOptions::spin_once().timeout(Duration::from_millis(20)));
        }
        assert_eq!(received.lock().unwrap().len(), 3);
        assert_eq!(received.lock().unwrap()[2].plan_id.plan_version, 2);
        assert_eq!(received_sz.lock().unwrap().len(), 3);
        assert_eq!(received_sz.lock().unwrap()[2].id.plan_id.plan_version, 2);
    }
}
