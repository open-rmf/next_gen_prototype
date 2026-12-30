// Copyright 2026 Open Source Robotics Foundation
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

use rmf_navgraph_path_server::{NavGraphCcbsConfig, NavGraphCcbsPlanner};
use rmf_path_server::{Map, MapfPlanner};
use rmf_site_nav_adapter::{
    extract_guided_graph,
    rmf_site_format::{
        Anchor, AssociatedGraphs, Edge, Lane, Location, Motion, NameInSite, Point, ReverseLane,
        Site,
    },
    GuidedGraphFilter,
};
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::rmf_prototype_msgs::msg::{Destination, Progress, Region, TargetNode, TargetRegion};
use std::collections::HashMap;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;

/// Builds a 3x2 guided nav-graph with 4m spacing:
///   (0,4) [13] --- (4,4) [14] --- (8,4) [15]
///     |              |              |
///   (0,0) [10] --- (4,0) [11] --- (8,0) [12]
///   "west"                        "east"
fn make_3x2_guided_site() -> Site {
    let mut site = Site::blank_L1("guided_test".to_string());
    let level = site.levels.get_mut(&1).unwrap();
    level.anchors.insert(10, Anchor::Translate2D([0.0, 0.0]));
    level.anchors.insert(11, Anchor::Translate2D([4.0, 0.0]));
    level.anchors.insert(12, Anchor::Translate2D([8.0, 0.0]));
    level.anchors.insert(13, Anchor::Translate2D([0.0, 4.0]));
    level.anchors.insert(14, Anchor::Translate2D([4.0, 4.0]));
    level.anchors.insert(15, Anchor::Translate2D([8.0, 4.0]));

    for (lane_id, (a, b)) in [
        (1, (10, 11)),
        (2, (11, 12)),
        (3, (13, 14)),
        (4, (14, 15)),
        (5, (10, 13)),
        (6, (11, 14)),
        (7, (12, 15)),
    ] {
        site.navigation.guided.lanes.insert(
            lane_id,
            Lane {
                anchors: Edge::new(a, b),
                forward: Motion::default(),
                reverse: ReverseLane::Same,
                mutex: Default::default(),
                graphs: AssociatedGraphs::All,
                marker: Default::default(),
            },
        );
    }

    site.navigation.guided.locations.insert(
        100,
        Location {
            anchor: Point(10),
            tags: Default::default(),
            name: NameInSite("west".to_string()),
            mutex: Default::default(),
            graphs: AssociatedGraphs::All,
        },
    );
    site.navigation.guided.locations.insert(
        101,
        Location {
            anchor: Point(12),
            tags: Default::default(),
            name: NameInSite("east".to_string()),
            mutex: Default::default(),
            graphs: AssociatedGraphs::All,
        },
    );

    site
}

fn make_planner() -> NavGraphCcbsPlanner {
    let site = make_3x2_guided_site();
    let extracted = extract_guided_graph(&site, &GuidedGraphFilter::default()).unwrap();
    NavGraphCcbsPlanner::from_extracted(extracted, NavGraphCcbsConfig::default())
}

fn make_progress(x: f64, y: f64) -> Progress {
    let mut p = Progress::default();
    p.pose.pose.position.x = x;
    p.pose.pose.position.y = y;
    p.pose.pose.orientation.w = 1.0;
    p
}

fn make_point_dest(x: f32, y: f32) -> Destination {
    let mut dest = Destination::default();
    dest.constraints.regions.push(TargetRegion {
        region: Region {
            points: vec![x, y],
            hint: Region::HINT_POINT,
        },
        ..Default::default()
    });
    dest
}

fn make_named_dest(name: &str) -> Destination {
    let mut dest = Destination::default();
    let mut node = TargetNode::default();
    node.key.name = vec![name.into()].try_into().unwrap();
    dest.constraints.nodes.push(node);
    dest
}

#[test]
fn two_robots_swap_on_guided_graph_with_target_node_and_hint_point() {
    let planner = make_planner();

    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(0.0, 0.0));
    starts.insert("r2".to_string(), make_progress(8.0, 0.0));

    let mut goals = HashMap::new();
    goals.insert("r1".to_string(), make_named_dest("east"));
    goals.insert("r2".to_string(), make_point_dest(0.1, 0.1));

    let robot_ids = vec!["r1".to_string(), "r2".to_string()];
    let trajectories = planner
        .plan(
            &starts,
            &goals,
            &HashMap::new(),
            &robot_ids,
            &Map::default(),
            Arc::new(AtomicBool::new(false)),
        )
        .expect("two robots should negotiate conflict-free swap on guided graph");

    assert_eq!(trajectories.len(), 2);
    assert!(trajectories[0].len() >= 2);
    assert!(trajectories[1].len() >= 2);

    // Check separation at every resampled tick (holding finished robots at their final pose)
    let max_ticks = trajectories[0].len().max(trajectories[1].len());
    for tick in 0..max_ticks {
        let p0 = trajectories[0][tick.min(trajectories[0].len() - 1)].translation;
        let p1 = trajectories[1][tick.min(trajectories[1].len() - 1)].translation;
        let dist = (p0.x - p1.x).hypot(p0.y - p1.y);
        assert!(
            dist > 0.9,
            "robots came too close at tick {tick}: dist={dist:.3}, p0=({}, {}), p1=({}, {})",
            p0.x,
            p0.y,
            p1.x,
            p1.y
        );
    }

    // r1 reaches "east" at (8, 0)
    let end0 = trajectories[0].last().unwrap().translation;
    assert!((end0.x - 8.0).abs() < 0.05 && end0.y.abs() < 0.05);

    // r2 final waypoint clamped to exact HINT_POINT (0.1, 0.1)
    let end1 = trajectories[1].last().unwrap().translation;
    assert!((end1.x - 0.1).abs() < 1e-5 && (end1.y - 0.1).abs() < 1e-5);
}

#[test]
fn navgraph_ccbs_detours_around_dynamic_map_obstacle() {
    let planner = make_planner();

    // 10x6 occupancy grid at 1.0m resolution covering [-1, 9] x [-1, 5]
    // Mark cell containing (4.0, 0.0) -> cx=5, cy=1
    let mut grid = OccupancyGrid::default();
    grid.info.resolution = 1.0;
    grid.info.width = 10;
    grid.info.height = 6;
    grid.info.origin.position.x = -1.0;
    grid.info.origin.position.y = -1.0;
    grid.data = vec![0; 60];
    grid.data[1 * 10 + 5] = 100;

    let map = Map {
        grid,
        committed_paths: Vec::new(),
    };

    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(0.0, 0.0));
    let mut goals = HashMap::new();
    goals.insert("r1".to_string(), make_named_dest("east"));

    let trajectories = planner
        .plan(
            &starts,
            &goals,
            &HashMap::new(),
            &["r1".to_string()],
            &map,
            Arc::new(AtomicBool::new(false)),
        )
        .expect("planner should detour around grid obstacle at (4, 0)");

    let path = &trajectories[0];
    assert!(
        path.iter()
            .all(|p| (p.translation.x - 4.0).hypot(p.translation.y - 0.0) > 0.5),
        "path passed through blocked vertex (4, 0): {:?}",
        path
    );
    assert!(
        path.iter().any(|p| p.translation.y > 3.0),
        "expected detour through upper corridor (y > 3.0): {:?}",
        path
    );
}

#[test]
fn navgraph_ccbs_detours_around_committed_robot() {
    let planner = make_planner();

    // No /map grid; committed robot sitting at (4.0, 0.0)
    let mut map = Map::default();
    map.committed_paths
        .push(("docking_bot".to_string(), vec![[4.0, 0.0]]));

    let mut footprints: HashMap<String, Arc<dyn mapf_post::shape::Shape>> = HashMap::new();
    footprints.insert(
        "docking_bot".to_string(),
        Arc::new(mapf_post::shape::Ball::new(0.49)),
    );

    let mut starts = HashMap::new();
    starts.insert("mover".to_string(), make_progress(0.0, 0.0));
    let mut goals = HashMap::new();
    goals.insert("mover".to_string(), make_named_dest("east"));

    let trajectories = planner
        .plan(
            &starts,
            &goals,
            &footprints,
            &["mover".to_string()],
            &map,
            Arc::new(AtomicBool::new(false)),
        )
        .expect("planner should detour around committed robot at (4, 0)");

    let path = &trajectories[0];
    assert!(
        path.iter()
            .all(|p| (p.translation.x - 4.0).hypot(p.translation.y - 0.0) > 0.5),
        "mover passed through committed robot at (4, 0): {:?}",
        path
    );
    assert!(
        path.iter().any(|p| p.translation.y > 3.0),
        "expected detour through upper corridor: {:?}",
        path
    );
}

#[test]
fn navgraph_ccbs_aborts_on_cancellation() {
    let planner = make_planner();

    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(0.0, 0.0));
    let mut goals = HashMap::new();
    goals.insert("r1".to_string(), make_named_dest("east"));

    let res = planner.plan(
        &starts,
        &goals,
        &HashMap::new(),
        &["r1".to_string()],
        &Map::default(),
        Arc::new(AtomicBool::new(true)),
    );
    assert!(res.is_err(), "pre-cancelled plan should return Err");
}

#[test]
fn office_navgraph_demo_4_robot_swap() {
    let office_site = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../rmf_path_server_demo/maps/office.site.json");
    let planner =
        NavGraphCcbsPlanner::from_site_file(&office_site, &Default::default(), Default::default())
            .expect("office.site.json should load into NavGraphCcbsPlanner");

    // Matches the 4-robot preset in office_navgraph.html / demo_office_navgraph.launch.py
    let specs: [(&str, [f32; 2], [f32; 2]); 4] = [
        ("robot_1", [5.35, -4.98], [20.64, -3.99]),
        ("robot_2", [20.64, -3.99], [5.35, -4.98]),
        ("robot_3", [6.53, -3.25], [20.95, -7.50]),
        ("robot_4", [20.95, -7.50], [6.53, -3.25]),
    ];

    let mut starts = HashMap::new();
    let mut goals = HashMap::new();
    let mut footprints: HashMap<String, Arc<dyn mapf_post::shape::Shape>> = HashMap::new();
    let mut ids = Vec::new();
    for (name, start, goal) in specs {
        ids.push(name.to_string());
        starts.insert(
            name.to_string(),
            make_progress(start[0] as f64, start[1] as f64),
        );
        goals.insert(name.to_string(), make_point_dest(goal[0], goal[1]));
        footprints.insert(
            name.to_string(),
            Arc::new(mapf_post::shape::Ball::new(0.35)),
        );
    }

    let trajectories = planner
        .plan(
            &starts,
            &goals,
            &footprints,
            &ids,
            &Map::default(),
            Arc::new(AtomicBool::new(false)),
        )
        .expect("Office 4-robot NavGraph CCBS swap should succeed");

    assert_eq!(trajectories.len(), 4);
    for (idx, (_, _, goal)) in specs.iter().enumerate() {
        let last = trajectories[idx].last().expect("non-empty trajectory");
        let dist = (last.translation.x - goal[0]).hypot(last.translation.y - goal[1]);
        assert!(
            dist < 0.2,
            "robot_{} ended at ({:.2}, {:.2}), expected ({:.2}, {:.2})",
            idx + 1,
            last.translation.x,
            last.translation.y,
            goal[0],
            goal[1]
        );
    }
}

#[test]
fn short_robot_is_not_padded_to_longer_robot_makespan() {
    let planner = make_planner();

    // r1 moves 1 edge: (0,0) -> (4,0); r2 moves 3 edges: (0,4) -> (8,4) -> (8,0)
    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(0.0, 0.0));
    starts.insert("r2".to_string(), make_progress(0.0, 4.0));

    let mut goals = HashMap::new();
    goals.insert("r1".to_string(), make_point_dest(4.0, 0.0));
    goals.insert("r2".to_string(), make_named_dest("east"));

    let trajectories = planner
        .plan(
            &starts,
            &goals,
            &HashMap::new(),
            &["r1".to_string(), "r2".to_string()],
            &Map::default(),
            Arc::new(AtomicBool::new(false)),
        )
        .expect("planning should succeed");

    assert!(
        trajectories[0].len() < trajectories[1].len(),
        "short trajectory ({}) should not be pre-padded to longer robot makespan ({})",
        trajectories[0].len(),
        trajectories[1].len()
    );
}

#[test]
fn hint_point_clamp_skips_when_exceeding_max_snap_distance_or_blocked() {
    let site = make_3x2_guided_site();
    let extracted = extract_guided_graph(&site, &GuidedGraphFilter::default()).unwrap();
    let config = NavGraphCcbsConfig {
        max_snap_distance: 0.5,
        ..Default::default()
    };
    let planner = NavGraphCcbsPlanner::from_extracted(extracted, config);

    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(0.0, 0.0));

    // 1. Beyond max_snap_distance (1.0m away from (8, 0)) -> stops at vertex (8, 0)
    let mut goals_far = HashMap::new();
    goals_far.insert("r1".to_string(), make_point_dest(9.0, 0.0));
    let far_traj = planner
        .plan(
            &starts,
            &goals_far,
            &HashMap::new(),
            &["r1".to_string()],
            &Map::default(),
            Arc::new(AtomicBool::new(false)),
        )
        .expect("far HINT_POINT should still plan to nearest vertex");
    let far_end = far_traj[0].last().unwrap().translation;
    assert!(
        (far_end.x - 8.0).abs() < 0.05 && far_end.y.abs() < 0.05,
        "expected un-clamped vertex (8, 0), got ({}, {})",
        far_end.x,
        far_end.y
    );

    // 2. Within max_snap_distance (0.4m from (8, 0)) but blocked by /map obstacle -> stops at (8, 0)
    let mut grid = OccupancyGrid::default();
    grid.info.resolution = 0.5;
    grid.info.width = 24;
    grid.info.height = 14;
    grid.info.origin.position.x = -1.0;
    grid.info.origin.position.y = -1.0;
    grid.data = vec![0; 24 * 14];
    // Cell covering x in [8.5, 9.0), y in [0.0, 0.5) -> cx=19, cy=2 (blocks (8.4, 0.0) with 0.49m radius)
    grid.data[2 * 24 + 19] = 100;
    let map = Map {
        grid,
        committed_paths: Vec::new(),
    };
    let mut goals_blocked = HashMap::new();
    goals_blocked.insert("r1".to_string(), make_point_dest(8.4, 0.0));
    let blocked_traj = planner
        .plan(
            &starts,
            &goals_blocked,
            &HashMap::new(),
            &["r1".to_string()],
            &map,
            Arc::new(AtomicBool::new(false)),
        )
        .expect("blocked HINT_POINT should fall back to nearest vertex");
    let blocked_end = blocked_traj[0].last().unwrap().translation;
    assert!(
        (blocked_end.x - 8.0).abs() < 0.05 && blocked_end.y.abs() < 0.05,
        "expected un-clamped vertex (8, 0) when obstacle blocks clamp, got ({}, {})",
        blocked_end.x,
        blocked_end.y
    );

    // 3. Within max_snap_distance (0.4m from (8, 0)) but blocked by committed robot -> stops at (8, 0)
    // Placed at (9.1, 0.0): clear of vertex (8, 0) (1.1m > 0.98m) but blocks clamp to (8.4, 0.0) (0.7m <= 0.98m)
    let mut committed_map = Map::default();
    committed_map
        .committed_paths
        .push(("other_bot".to_string(), vec![[9.1, 0.0]]));
    let committed_traj = planner
        .plan(
            &starts,
            &goals_blocked,
            &HashMap::new(),
            &["r1".to_string()],
            &committed_map,
            Arc::new(AtomicBool::new(false)),
        )
        .expect("committed-blocked HINT_POINT should fall back to nearest vertex");
    let committed_end = committed_traj[0].last().unwrap().translation;
    assert!(
        (committed_end.x - 8.0).abs() < 0.05 && committed_end.y.abs() < 0.05,
        "expected un-clamped vertex (8, 0) when committed robot blocks clamp, got ({}, {})",
        committed_end.x,
        committed_end.y
    );
}

#[test]
fn planner_reports_configured_timestep_and_default_footprint_radius() {
    let site = make_3x2_guided_site();
    let extracted = extract_guided_graph(&site, &GuidedGraphFilter::default()).unwrap();
    let config = NavGraphCcbsConfig {
        default_radius: 0.30,
        resample_dt: 0.5,
        ..Default::default()
    };
    let planner = NavGraphCcbsPlanner::from_extracted(extracted.clone(), config);
    assert!((planner.timestep() - 0.5).abs() < 1e-6);
    assert!((planner.default_footprint_radius() - 0.30).abs() < 1e-6);

    for bad_dt in [0.0, -1.0, f64::NAN] {
        let p = NavGraphCcbsPlanner::from_extracted(
            extracted.clone(),
            NavGraphCcbsConfig {
                resample_dt: bad_dt,
                ..Default::default()
            },
        );
        assert!((p.timestep() - 1.0).abs() < 1e-6);
    }

    for small_r in [0.0, -1.0] {
        let p = NavGraphCcbsPlanner::from_extracted(
            extracted.clone(),
            NavGraphCcbsConfig {
                default_radius: small_r,
                ..Default::default()
            },
        );
        assert!((p.default_footprint_radius() - 1e-3).abs() < 1e-6);
    }

    let nan_r = NavGraphCcbsPlanner::from_extracted(
        extracted,
        NavGraphCcbsConfig {
            default_radius: f64::NAN,
            ..Default::default()
        },
    );
    assert!((nan_r.default_footprint_radius() - 0.49).abs() < 1e-6);
}
