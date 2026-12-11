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

use rmf_freespace_path_server::{FreeSpaceCcbsConfig, FreeSpaceCcbsPlanner};
use rmf_path_server::{Map, MapfPlanner};
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::rmf_prototype_msgs::msg::{Destination, Progress, Region, TargetRegion};
use std::collections::HashMap;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;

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

#[test]
fn two_robots_swap_in_freespace_with_exact_goal_clamping() {
    let planner = FreeSpaceCcbsPlanner::new(FreeSpaceCcbsConfig {
        default_radius: 0.4,
        ..Default::default()
    });

    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(0.5, 2.5));
    starts.insert("r2".to_string(), make_progress(6.5, 2.5));

    let mut goals = HashMap::new();
    goals.insert("r1".to_string(), make_point_dest(6.3, 2.4));
    goals.insert("r2".to_string(), make_point_dest(0.4, 2.6));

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
        .expect("two robots should swap cleanly in free space");

    assert_eq!(trajectories.len(), 2);
    assert_eq!(trajectories[0].len(), trajectories[1].len());
    assert!(trajectories[0].len() >= 2);

    for tick in 0..trajectories[0].len() {
        let p0 = trajectories[0][tick].translation;
        let p1 = trajectories[1][tick].translation;
        let dist = (p0.x - p1.x).hypot(p0.y - p1.y);
        assert!(
            dist > 0.75,
            "robots came too close at tick {tick}: dist={dist:.3}, p0=({}, {}), p1=({}, {})",
            p0.x,
            p0.y,
            p1.x,
            p1.y
        );
    }

    let end0 = trajectories[0].last().unwrap().translation;
    let end1 = trajectories[1].last().unwrap().translation;
    assert!((end0.x - 6.3).abs() < 1e-5 && (end0.y - 2.4).abs() < 1e-5);
    assert!((end1.x - 0.4).abs() < 1e-5 && (end1.y - 2.6).abs() < 1e-5);
}

#[test]
fn freespace_ccbs_detours_around_dynamic_map_obstacle() {
    let planner = FreeSpaceCcbsPlanner::new(FreeSpaceCcbsConfig {
        default_radius: 0.4,
        ..Default::default()
    });

    // 10x6 occupancy grid at 1.0m resolution covering [0, 10] x [0, 6]
    let mut grid = OccupancyGrid::default();
    grid.info.resolution = 1.0;
    grid.info.width = 10;
    grid.info.height = 6;
    grid.data = vec![0; 60];
    // Block cells (4, 2) and (5, 2)
    grid.data[2 * 10 + 4] = 100;
    grid.data[2 * 10 + 5] = 100;

    let map = Map {
        grid,
        committed_paths: Vec::new(),
    };

    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(1.5, 2.5));
    let mut goals = HashMap::new();
    goals.insert("r1".to_string(), make_point_dest(8.5, 2.5));

    let trajectories = planner
        .plan(
            &starts,
            &goals,
            &HashMap::new(),
            &["r1".to_string()],
            &map,
            Arc::new(AtomicBool::new(false)),
        )
        .expect("planner should route around obstacle cells (4,2) and (5,2)");

    let path = &trajectories[0];
    for pose in path {
        let in_obstacle = pose.translation.x > 4.0
            && pose.translation.x < 6.0
            && pose.translation.y > 2.0
            && pose.translation.y < 3.0;
        assert!(
            !in_obstacle,
            "path entered obstacle region [4,6]x[2,3]: {:?}",
            path
        );
    }
}

#[test]
fn freespace_ccbs_detours_around_committed_robot_without_map() {
    let planner = FreeSpaceCcbsPlanner::new(FreeSpaceCcbsConfig {
        default_radius: 0.4,
        ..Default::default()
    });

    let mut map = Map::default();
    map.committed_paths
        .push(("docking_bot".to_string(), vec![[3.5, 2.5]]));

    let mut footprints: HashMap<String, Arc<dyn mapf_post::shape::Shape>> = HashMap::new();
    footprints.insert(
        "docking_bot".to_string(),
        Arc::new(mapf_post::shape::Ball::new(0.45)),
    );

    let mut starts = HashMap::new();
    starts.insert("mover".to_string(), make_progress(0.5, 2.5));
    let mut goals = HashMap::new();
    goals.insert("mover".to_string(), make_point_dest(6.5, 2.5));

    let trajectories = planner
        .plan(
            &starts,
            &goals,
            &footprints,
            &["mover".to_string()],
            &map,
            Arc::new(AtomicBool::new(false)),
        )
        .expect("planner should detour around committed robot without /map");

    let path = &trajectories[0];
    for pose in path {
        let dist = (pose.translation.x - 3.5).hypot(pose.translation.y - 2.5);
        assert!(
            dist > 0.7,
            "mover entered committed robot footprint at (3.5, 2.5): dist={dist:.3}, path={:?}",
            path
        );
    }
}

#[test]
fn freespace_ccbs_aborts_on_cancellation() {
    let planner = FreeSpaceCcbsPlanner::default();

    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(0.5, 2.5));
    let mut goals = HashMap::new();
    goals.insert("r1".to_string(), make_point_dest(6.5, 2.5));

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
