# Importing an Open-RMF Nav-Graph with the NavGraph CCBS Planner

This tutorial walks through loading an Open-RMF `.site.json` guided navigation graph into `rmf_navgraph_path_server`, testing it with the bundled Open-RMF Office demo, and configuring your own site file and occupancy grid.

## Overview

`rmf_navgraph_path_server` is a multi-agent path server backend that plans over guided navigation graphs (`Site::navigation.guided`) instead of a uniform grid:

1. `rmf_site_nav_adapter` reads anchors, lanes, speed limits, and named locations from a `.site.json` file into a `mapf::graph::SimpleGraph`.
2. When `/map` (`nav_msgs/msg/OccupancyGrid`) or committed robot paths (`MODE_ACTION` / docking robots) are present, `rmf_site_nav_adapter` masks blocked lanes while keeping each planning robot's start vertex open.
3. `NavGraphCcbsPlanner` solves multi-robot routing with Continuous-Time Conflict-Based Search (`mapf::negotiation::negotiate_graph`), resamples trajectories at a fixed timestep (`resample_dt`), and publishes coordinated `Plan` messages to `rmf_plan_executor`.

> [!WARNING]
> **Single nav-graph limitation:** `NavGraphCcbsPlanner` does not support separate per-robot or per-fleet nav-graphs yet. All agents plan on one shared graph: leaving `graph_name` empty merges all guided lanes in the `.site.json` into a single combined graph (allowing every robot to use every lane), while setting `graph_name` restricts all robots to that single graph.


## Why Use `NavGraphCcbsPlanner`?

- You want your robots to follow fixed path layouts
- You have less than 10 robots
- You care about optimality of the paths

---

## Prerequisites

- A built workspace following the root [README.md](../../README.md) (ROS 2 Lyrical, Rust toolchain, `colcon-cargo`, and `colcon-ros-cargo`).
- An Open-RMF `.site.json` file containing a guided navigation graph (or use the bundled `office.site.json` in `rmf_path_server_demo`).

---

## Step 1: Prepare Your `.site.json` Nav-Graph

You can author or export a `.site.json` file from [`rmf_site_editor`](https://github.com/open-rmf/rmf_site). `rmf_site_nav_adapter` reads the following sections:

- `levels.<id>.anchors`: 2D coordinates (`Translate2D: [x, y]`) referenced by lanes and locations.
- `navigation.guided.graphs`: Named nav-graph definitions (selectable via `graph_name`).
- `navigation.guided.lanes`: Directed edges between two anchor IDs, supporting:
  - `forward`: optional `speed_limit` (m/s) and `orientation_constraint`.
  - `reverse`: `Same`, `Different` (with its own `speed_limit` / `orientation_constraint`), or `Disable` (one-way lane).
- `navigation.guided.locations`: Named waypoints attached to an anchor (usable directly in `Destination` `TargetNode` constraints, and recognized as docks if tagged with `Dock`).

**Note:** Lane-level `orientation_constraint` values are parsed onto `GuidedLaneEdge`, but are not yet enforced during CCBS planning or propagated to intermediate `Plan` waypoints. Goal-level `TargetOrientation` constraints on `Destination` messages (including docking) remain preserved and enforced on the final waypoint.

![Open-RMF Site Editor](images/rmf_site_editor_office.png)

### Minimal `.site.json` Example

```json
{
  "format_version": "0.1",
  "properties": { "name": "mini_office" },
  "levels": {
    "1": {
      "properties": { "name": "L1", "elevation": 0.0 },
      "anchors": {
        "1": { "Translate2D": [0.0, 0.0] },
        "2": { "Translate2D": [5.0, 0.0] },
        "3": { "Translate2D": [5.0, 4.0] }
      }
    }
  },
  "navigation": {
    "guided": {
      "graphs": {
        "10": { "name": "main", "color": [0.2, 0.7, 0.9] }
      },
      "ranking": [10],
      "lanes": {
        "20": { "anchors": [1, 2], "graphs": "All" },
        "21": { "anchors": [2, 3], "graphs": "All" }
      },
      "locations": {
        "30": { "anchor": 1, "tags": [], "name": "start_zone", "graphs": "All" },
        "31": { "anchor": 3, "tags": ["Dock"], "name": "dock_a", "graphs": "All" }
      }
    }
  }
}
```

### Optional: Pairing a `/map` Occupancy Grid

If you also run `nav2_map_server`, make sure doorways and corridors in the rasterized map leave enough clearance for your robot's footprint (`default_radius`, default `0.49` m). Any lane segment whose inflated swept footprint overlaps an occupied cell (`> 50`) in `/map` is masked out during planning.

---

## Step 2: Build the Packages

From the workspace root (inside your ROS 2 Lyrical environment, without sourcing a previous workspace overlay):

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-select \
  rmf_path_server \
  rmf_navgraph_path_server \
  rmf_plan_executor \
  rmf_path_server_demo
```

---

## Step 3: Run the Bundled Office NavGraph Demo

The `rmf_path_server_demo` package includes a self-contained demo using Open-RMF's `office.site.json` (29 vertices, 30 guided lanes, 14 named locations) and `office_grid.yaml`:

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch rmf_path_server_demo demo_office_navgraph.launch.py host:=0.0.0.0
```

The Office NavGraph demo uses a 0.35 m robot radius for planning, execution and visualization. The default 0.49 m radius is too large for the `coe_door` and `hardware_door` openings on the 5 cm grid.

1. Open `http://localhost:8080/` in your browser.
2. Click **Load 4-Robot Office Swap** to stage 4 robots on named office locations (`coe <-> lounge`, `supplies <-> hardware_2`).

![Staged 4-Robot Office Swap](images/office_navgraph_staged.png)

3. Click **Send Scenario** to trigger CCBS planning and watch the robots navigate along the guided lanes with live traffic dependencies.

![Live Multi-Robot CCBS Execution](images/office_navgraph_live.png)

4. While running (or after arrival), select any robot and click near a named location on the canvas (clicks within `0.6` m snap to the nearest nav-graph node) to send a new goal and trigger a live replan.

![Scenario Complete](images/office_navgraph_complete.png)

---

## Step 4: Launch with Your Own `.site.json`

To run `rmf_navgraph_path_server` directly with your own site file:

```bash
ros2 run rmf_navgraph_path_server rmf_navgraph_path_server \
  --ros-args \
  -p site_file:=/abs/path/to/your_world.site.json \
  -p level_name:=L1 \
  -p graph_name:=main \
  -p default_radius:=0.45
```

Or drop it into a ROS 2 launch file alongside `rmf_plan_executor` (and optionally `nav2_map_server`):

```python
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rmf_navgraph_path_server',
            executable='rmf_navgraph_path_server',
            name='path_server',
            output='both',
            parameters=[{
                'site_file': '/abs/path/to/your_world.site.json',
                'level_name': 'L1',
                'graph_name': '',
                'default_speed': 1.0,
                'default_spin': 1.0,
                'default_radius': 0.49,
                'resample_dt': 1.0,
                'focal_weight': 1.0,
                'max_iterations': 1000,
            }],
        ),
        Node(
            package='rmf_plan_executor',
            executable='rmf_plan_executor',
            name='rmf_plan_executor',
            output='both',
        ),
    ])
```

### Node Parameters

| Parameter | Type | Default | Description |
| :--- | :---: | :---: | :--- |
| `site_file` | `string` | `""` *(required)* | Absolute path to the `.site.json` file containing a guided nav-graph. |
| `level_name` | `string` | `""` | Optional level name filter (for example, `L1`). Empty loads all levels. |
| `graph_name` | `string` | `""` | Optional guided nav-graph name filter. Empty loads all graphs. |
| `default_speed` | `double` | `1.0` | Default robot linear speed in m/s when a lane has no `speed_limit`. |
| `default_spin` | `double` | `1.0` | Default robot angular speed in rad/s. |
| `default_radius` | `double` | `0.49` | Default circular footprint radius in meters (used for collision checks and `/map` masking). |
| `resample_dt` | `double` | `1.0` | Fixed timestep in seconds used to resample CCBS trajectories into `Plan` waypoints. |
| `focal_weight` | `double` | `1.0` | Focal CBS suboptimality weight (`>= 1.0`). Increase slightly (e.g. `1.2`) for faster solves on dense graphs. |
| `max_iterations` | `int` | `1000` | Maximum high-level CBS conflict-tree expansions before aborting. |

### How Destinations Resolve to Nav-Graph Vertices

When a `Destination` message arrives on `/<robot_id>/destination`:

1. **Named location (`TargetNode`)**: Looked up in `navigation.guided.locations` by exact name, case-insensitive name, numeric location ID, or numeric anchor ID.
2. **Coordinate goal (`HINT_POINT` or `HINT_AXIS_ALIGNED_RECTANGLE`)**: Snapped to the nearest vertex in the extracted nav-graph (using the rectangle center for axis-aligned rectangles).

---

## Step 5: Verify & Troubleshoot

Run the crate and adapter test suites to verify your environment:

```bash
cargo test --manifest-path path_server/rmf_site_nav_adapter/Cargo.toml
colcon test --packages-select rmf_navgraph_path_server
```

### Common Issues

- **`Parameter 'site_file' must be set to a valid .site.json path`**: Pass `-p site_file:=/abs/path/to/file.site.json` on the CLI or in your launch file's `parameters` list.
- **No path found when `/map` is active**: Check whether occupied wall cells in `/map` clip a lane when inflated by `default_radius`. Either widen narrow doorways in the occupancy grid or lower `default_radius` to match your robot's actual footprint.
- **Wrong level or graph loaded**: Set `level_name` and/or `graph_name` when your `.site.json` contains multiple floors or fleet graphs.
- **Slow solves with many simultaneous robots**: Raise `focal_weight` slightly above `1.0` (e.g. `1.2` to `1.5`) or increase `max_iterations`.
