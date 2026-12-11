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

use rmf_navmesh_path_server::{NavMeshLacamConfig, NavMeshLacamPlanner};
use rmf_path_server::{Map, MapfPlanner};
use rmf_site_nav_adapter::hetpibt::{GuidePreference, NavGraph};
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::rmf_prototype_msgs::msg::{Destination, Progress, Region, TargetRegion};
use std::collections::HashMap;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;

/// Builds a 3x2 grid of 2m x 2m polygons covering [0, 6] x [0, 4]:
///   Row 1 (y in [2, 4]):  3 (1,3) -- 4 (3,3) -- 5 (5,3)
///                           |          |          |
///   Row 0 (y in [0, 2]):  0 (1,1) -- 1 (3,1) -- 2 (5,1)
fn make_3x2_nav_graph() -> NavGraph {
    let mut g = NavGraph::default();
    let n0 = g.add_rectangle(0.0, 0.0, 2.0, 2.0);
    let n1 = g.add_rectangle(2.0, 0.0, 2.0, 2.0);
    let n2 = g.add_rectangle(4.0, 0.0, 2.0, 2.0);
    let n3 = g.add_rectangle(0.0, 2.0, 2.0, 2.0);
    let n4 = g.add_rectangle(2.0, 2.0, 2.0, 2.0);
    let n5 = g.add_rectangle(4.0, 2.0, 2.0, 2.0);

    for (u, v) in [
        (n0, n1),
        (n1, n2),
        (n3, n4),
        (n4, n5),
        (n0, n3),
        (n1, n4),
        (n2, n5),
    ] {
        g.add_edge(u, v, GuidePreference::NONE);
    }
    g
}

fn make_progress(x: f64, y: f64) -> Progress {
    let mut p = Progress::default();
    p.pose.pose.position.x = x;
    p.pose.pose.position.y = y;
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

#[test]
fn two_robots_swap_on_navmesh_with_exact_goal_clamping() {
    let planner =
        NavMeshLacamPlanner::from_nav_graph(make_3x2_nav_graph(), NavMeshLacamConfig::default());

    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(0.8, 0.9));
    starts.insert("r2".to_string(), make_progress(5.2, 1.1));

    let mut goals = HashMap::new();
    goals.insert("r1".to_string(), make_point_dest(5.3, 1.2));
    goals.insert("r2".to_string(), make_point_dest(0.7, 0.8));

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
        .expect("two robots should swap cleanly on 3x2 nav-mesh");

    assert_eq!(trajectories.len(), 2);
    assert!(trajectories[0].len() >= 3);
    assert_eq!(trajectories[0].len(), trajectories[1].len());

    // No vertex collisions at any tick
    for tick in 0..trajectories[0].len() {
        let p0 = trajectories[0][tick].translation;
        let p1 = trajectories[1][tick].translation;
        let dist = (p0.x - p1.x).hypot(p0.y - p1.y);
        assert!(
            dist > 1.0,
            "robots collided at tick {tick}: ({}, {}) vs ({}, {})",
            p0.x,
            p0.y,
            p1.x,
            p1.y
        );
    }

    // Final waypoints clamped to exact HINT_POINT coordinates
    let end0 = trajectories[0].last().unwrap().translation;
    let end1 = trajectories[1].last().unwrap().translation;
    assert!((end0.x - 5.3).abs() < 1e-5 && (end0.y - 1.2).abs() < 1e-5);
    assert!((end1.x - 0.7).abs() < 1e-5 && (end1.y - 0.8).abs() < 1e-5);
}

#[test]
fn navmesh_planner_detours_around_dynamic_map_obstacle() {
    let planner =
        NavMeshLacamPlanner::from_nav_graph(make_3x2_nav_graph(), NavMeshLacamConfig::default());

    // 6x4 occupancy grid at 1.0m resolution; block cell (3, 1) inside polygon 1 ([2,4]x[0,2]).
    let mut grid = OccupancyGrid::default();
    grid.info.resolution = 1.0;
    grid.info.width = 6;
    grid.info.height = 4;
    grid.data = vec![0; 24];
    grid.data[1 * 6 + 3] = 100;

    let map = Map {
        grid,
        committed_paths: Vec::new(),
    };

    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(1.0, 1.0));
    let mut goals = HashMap::new();
    goals.insert("r1".to_string(), make_point_dest(5.0, 1.0));

    let trajectories = planner
        .plan(
            &starts,
            &goals,
            &HashMap::new(),
            &["r1".to_string()],
            &map,
            Arc::new(AtomicBool::new(false)),
        )
        .expect("planner should detour around blocked polygon 1");

    let path = &trajectories[0];
    assert!(
        path.iter()
            .all(|p| (p.translation.x - 3.0).hypot(p.translation.y - 1.0) > 0.5),
        "path entered blocked polygon 1 at (3, 1): {:?}",
        path
    );
    assert!(
        path.iter().any(|p| p.translation.y > 2.5),
        "expected detour through upper row (y > 2.5): {:?}",
        path
    );
}

#[test]
fn navmesh_planner_detours_around_committed_robot_footprint() {
    let planner =
        NavMeshLacamPlanner::from_nav_graph(make_3x2_nav_graph(), NavMeshLacamConfig::default());

    // No /map grid; only a committed robot sitting in polygon 1 at (3.0, 1.0)
    let mut map = Map::default();
    map.committed_paths
        .push(("docking_bot".to_string(), vec![[3.0, 1.0]]));

    let mut footprints: HashMap<String, Arc<dyn mapf_post::shape::Shape>> = HashMap::new();
    footprints.insert(
        "docking_bot".to_string(),
        Arc::new(mapf_post::shape::Ball::new(0.49)),
    );

    let mut starts = HashMap::new();
    starts.insert("mover".to_string(), make_progress(1.0, 1.0));
    let mut goals = HashMap::new();
    goals.insert("mover".to_string(), make_point_dest(5.0, 1.0));

    let trajectories = planner
        .plan(
            &starts,
            &goals,
            &footprints,
            &["mover".to_string()],
            &map,
            Arc::new(AtomicBool::new(false)),
        )
        .expect("planner should detour around committed robot in polygon 1");

    let path = &trajectories[0];
    assert!(
        path.iter()
            .all(|p| (p.translation.x - 3.0).hypot(p.translation.y - 1.0) > 0.5),
        "mover entered polygon occupied by docking_bot: {:?}",
        path
    );
    assert!(
        path.iter().any(|p| p.translation.y > 2.5),
        "expected detour through upper row: {:?}",
        path
    );
}

#[test]
fn navmesh_planner_aborts_on_cancellation() {
    let planner =
        NavMeshLacamPlanner::from_nav_graph(make_3x2_nav_graph(), NavMeshLacamConfig::default());

    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(1.0, 1.0));
    let mut goals = HashMap::new();
    goals.insert("r1".to_string(), make_point_dest(5.0, 1.0));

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
