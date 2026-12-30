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

import pytest

from rmf_path_server_demo.fleet_swap_demo import generate_swap_layout, grid_half_size


@pytest.mark.parametrize('num_robots', [2, 100, 140, 142, 500, 1000])
def test_every_robot_fits_in_the_arena(num_robots):
    half = grid_half_size(num_robots)
    layout = generate_swap_layout(num_robots)
    starts = {start[:2] for _, start, _ in layout}
    assert len(starts) == num_robots
    assert all(-half < x < half and -half < y < half for x, y in starts)
    assert {goal for _, _, goal in layout} == starts
