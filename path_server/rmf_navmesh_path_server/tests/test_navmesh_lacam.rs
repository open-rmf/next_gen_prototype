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

#[test]
fn corridor_planners_site_with_corridor_grid_plans_swap_and_dock() {
    let manifest_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let site_path = manifest_dir.join("../rmf_path_server_demo/maps/corridor_planners.site.json");
    let planner = NavMeshLacamPlanner::from_site_file(
        &site_path,
        &rmf_site_nav_adapter::PolygonNavFilter::default(),
        NavMeshLacamConfig::default(),
    )
    .expect("corridor_planners.site.json should load");

    // Exact 14x9 corridor_grid.png occupancy layout
    let mut grid = OccupancyGrid::default();
    grid.info.resolution = 1.0;
    grid.info.width = 14;
    grid.info.height = 9;
    grid.info.origin.position.x = -5.5;
    grid.info.origin.position.y = -4.5;
    grid.data = vec![100; 14 * 9];
    for cy in 3..6 {
        for cx in 3..11 {
            grid.data[cy * 14 + cx] = 0;
        }
    }
    for cy in [2, 6] {
        for cx in [4, 6, 8] {
            grid.data[cy * 14 + cx] = 0;
        }
    }
    let map = Map {
        grid,
        committed_paths: Vec::new(),
    };

    let mut starts = HashMap::new();
    starts.insert("r1".to_string(), make_progress(-2.0, 0.0));
    starts.insert("r2".to_string(), make_progress(5.0, 0.0));

    let mut goals = HashMap::new();
    goals.insert("r1".to_string(), make_point_dest(5.0, 0.0));
    goals.insert("r2".to_string(), make_point_dest(-1.0, 2.0));

    let trajectories = planner
        .plan(
            &starts,
            &goals,
            &HashMap::new(),
            &["r1".to_string(), "r2".to_string()],
            &map,
            Arc::new(AtomicBool::new(false)),
        )
        .expect(
            "two robots should swap and dock on corridor_planners.site.json with corridor_grid",
        );

    assert_eq!(trajectories.len(), 2);
    assert!(trajectories[0].len() >= 8);
    let end0 = trajectories[0].last().unwrap().translation;
    let end1 = trajectories[1].last().unwrap().translation;
    assert!((end0.x - 5.0).abs() < 1e-4 && end0.y.abs() < 1e-4);
    assert!((end1.x - -1.0).abs() < 1e-4 && (end1.y - 2.0).abs() < 1e-4);
}

#[test]
fn t_junction_5_robots_exercising_lacam() {
    let manifest_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let site_path = manifest_dir.join("../rmf_path_server_demo/maps/t_junction.site.json");
    let planner = NavMeshLacamPlanner::from_site_file(
        &site_path,
        &rmf_site_nav_adapter::PolygonNavFilter::default(),
        NavMeshLacamConfig {
            max_iterations: 200_000,
            ..Default::default()
        },
    )
    .expect("t_junction.site.json should load");

    // Exact 11x7 t_junction_grid.png occupancy layout (origin=[-5.5, -1.5], res=1.0)
    let mut grid = OccupancyGrid::default();
    grid.info.resolution = 1.0;
    grid.info.width = 11;
    grid.info.height = 7;
    grid.info.origin.position.x = -5.5;
    grid.info.origin.position.y = -1.5;
    grid.data = vec![100; 11 * 7];
    // Horizontal corridor: x in -4..=4 (cx in 1..=9), y = 0 (cy = 1)
    for cx in 1..=9 {
        grid.data[1 * 11 + cx] = 0;
    }
    // North stem: x = 0 (cx = 5), y in 1..=4 (cy in 2..=5)
    for cy in 2..=5 {
        grid.data[cy * 11 + 5] = 0;
    }

    let map = Map {
        grid,
        committed_paths: Vec::new(),
    };

    // 3 Eastbound robots on West arm vs 2 Westbound robots on East arm
    let pairs = [
        ("robot_1", (-4.0, 0.0), (4.0, 0.0)),
        ("robot_2", (-3.0, 0.0), (3.0, 0.0)),
        ("robot_3", (-2.0, 0.0), (2.0, 0.0)),
        ("robot_4", (3.0, 0.0), (-3.0, 0.0)),
        ("robot_5", (4.0, 0.0), (-4.0, 0.0)),
    ];

    let mut starts = HashMap::new();
    let mut goals = HashMap::new();
    let mut robot_ids = Vec::new();
    for (name, (sx, sy), (gx, gy)) in pairs {
        starts.insert(name.to_string(), make_progress(sx, sy));
        goals.insert(name.to_string(), make_point_dest(gx, gy));
        robot_ids.push(name.to_string());
    }

    let trajectories = planner
        .plan(
            &starts,
            &goals,
            &HashMap::new(),
            &robot_ids,
            &map,
            Arc::new(AtomicBool::new(false)),
        )
        .expect("LaCAM should solve 5-robot passing-siding swap on 1-cell-wide T-junction");

    assert_eq!(trajectories.len(), 5);
    let ticks = trajectories[0].len();
    assert!(
        (10..=200).contains(&ticks),
        "expected concise passing maneuver (10..=200 ticks), got {ticks} ticks"
    );

    // Also verify mapf_post / PlanRegistry completes quickly on the 5-robot LaCAM solution
    let footprints: HashMap<String, Arc<dyn mapf_post::shape::Shape>> = robot_ids
        .iter()
        .map(|id| {
            (
                id.clone(),
                Arc::new(mapf_post::shape::Ball::new(0.45)) as Arc<dyn mapf_post::shape::Shape>,
            )
        })
        .collect();
    let registry = rmf_path_server::PlanRegistry::default();
    let (plans, _, _) =
        registry.build_session_plans(&trajectories, &goals, &robot_ids, &footprints, 1.0);
    assert_eq!(plans.len(), 5);

    // Verify zero vertex collisions and zero head-on edge swaps at every tick
    for t in 0..ticks {
        for i in 0..5 {
            for j in (i + 1)..5 {
                let pi = trajectories[i][t].translation;
                let pj = trajectories[j][t].translation;
                assert!(
                    (pi.x - pj.x).hypot(pi.y - pj.y) > 0.5,
                    "vertex collision at tick {t} between {i} and {j}"
                );
                if t + 1 < ticks {
                    let pi_next = trajectories[i][t + 1].translation;
                    let pj_next = trajectories[j][t + 1].translation;
                    let swapped = (pi_next.x - pj.x).hypot(pi_next.y - pj.y) < 0.1
                        && (pj_next.x - pi.x).hypot(pj_next.y - pi.y) < 0.1;
                    assert!(
                        !swapped,
                        "edge swap collision between ticks {t} and {} for agents {i} and {j}",
                        t + 1
                    );
                }
            }
        }
    }

    // Verify the North stem (y >= 1.0) was actually used as a passing pocket
    let used_stem = trajectories
        .iter()
        .any(|traj| traj.iter().any(|p| p.translation.y >= 0.9));
    assert!(
        used_stem,
        "robots must use the North stem to pass on a 1-cell-wide T-junction"
    );

    // Verify every robot reaches its exact goal
    for (idx, (_, _, (gx, gy))) in pairs.iter().enumerate() {
        let end = trajectories[idx].last().unwrap().translation;
        assert!(
            (end.x - gx).abs() < 1e-4 && (end.y - gy).abs() < 1e-4,
            "robot {} ended at ({}, {}), expected ({}, {})",
            idx + 1,
            end.x,
            end.y,
            gx,
            gy
        );
    }
}
