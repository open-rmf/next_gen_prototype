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

use rmf_site_nav_adapter::{
    extract_guided_graph, extract_polygon_nav,
    hetpibt::GuidePreference,
    mapf::motion::SpeedLimiter,
    rmf_site_format::{
        Anchor, AssociatedGraphs, Edge, Lane, Location, Motion, NameInSite, NavCell, NavCellEdge,
        NavGraph, NavGuidePreference, OrientationConstraint, Parented, Path, Point,
        PreferredDirection, ReverseLane, Site,
    },
    CommittedPath, GuidedGraphFilter, OccupancyGridView, PolygonNavFilter,
};
use std::collections::BTreeSet;

fn make_test_site_with_guided_graph() -> Site {
    let mut site = Site::blank_L1("test_site".to_string());
    let level = site.levels.get_mut(&1).unwrap();
    level.anchors.insert(10, Anchor::Translate2D([0.0, 0.0]));
    level.anchors.insert(11, Anchor::Translate2D([4.0, 0.0]));
    level.anchors.insert(12, Anchor::Translate2D([4.0, 4.0]));
    level.anchors.insert(13, Anchor::Translate2D([0.0, 4.0]));

    site.navigation.guided.graphs.insert(
        100,
        NavGraph {
            name: NameInSite("main_graph".to_string()),
            ..Default::default()
        },
    );

    // Bidirectional lane 10 <-> 11 with speed limit 1.2
    site.navigation.guided.lanes.insert(
        1,
        Lane {
            anchors: Edge::new(10, 11),
            forward: Motion {
                speed_limit: Some(1.2),
                orientation_constraint: OrientationConstraint::Forwards,
                ..Default::default()
            },
            reverse: ReverseLane::Same,
            mutex: Default::default(),
            graphs: AssociatedGraphs::Only(BTreeSet::from([100])),
            marker: Default::default(),
        },
    );

    // One-way lane 11 -> 12
    site.navigation.guided.lanes.insert(
        2,
        Lane {
            anchors: Edge::new(11, 12),
            forward: Motion {
                speed_limit: Some(0.8),
                ..Default::default()
            },
            reverse: ReverseLane::Disable,
            mutex: Default::default(),
            graphs: AssociatedGraphs::All,
            marker: Default::default(),
        },
    );

    // Detour lane 10 <-> 13 <-> 12
    site.navigation.guided.lanes.insert(
        3,
        Lane {
            anchors: Edge::new(10, 13),
            forward: Motion::default(),
            reverse: ReverseLane::Different(Motion {
                speed_limit: Some(0.5),
                ..Default::default()
            }),
            mutex: Default::default(),
            graphs: AssociatedGraphs::All,
            marker: Default::default(),
        },
    );
    site.navigation.guided.lanes.insert(
        4,
        Lane {
            anchors: Edge::new(13, 12),
            forward: Motion::default(),
            reverse: ReverseLane::Same,
            mutex: Default::default(),
            graphs: AssociatedGraphs::All,
            marker: Default::default(),
        },
    );

    site.navigation.guided.locations.insert(
        200,
        Location {
            anchor: Point(10),
            tags: Default::default(),
            name: NameInSite("dock_a".to_string()),
            mutex: Default::default(),
            graphs: AssociatedGraphs::All,
        },
    );
    site.navigation.guided.locations.insert(
        201,
        Location {
            anchor: Point(12),
            tags: Default::default(),
            name: NameInSite("dock_b".to_string()),
            mutex: Default::default(),
            graphs: AssociatedGraphs::All,
        },
    );

    site
}

#[test]
fn guided_graph_extraction_honors_reverse_speed_and_locations() {
    let site = make_test_site_with_guided_graph();
    let extracted = extract_guided_graph(
        &site,
        &GuidedGraphFilter {
            level_name: Some("L1".to_string()),
            graph_name: Some("main_graph".to_string()),
            ..Default::default()
        },
    )
    .expect("guided extraction should succeed");

    assert_eq!(extracted.graph.vertices.len(), 4);

    let v10 = extracted.anchor_to_vertex[&10];
    let v11 = extracted.anchor_to_vertex[&11];
    let v12 = extracted.anchor_to_vertex[&12];
    let v13 = extracted.anchor_to_vertex[&13];

    // Lane 10 -> 11 and 11 -> 10 both exist with speed limit 1.2
    let e_10_11 = extracted.graph.edges[v10]
        .iter()
        .find(|(to, _)| *to == v11)
        .expect("10 -> 11 edge missing");
    assert!((e_10_11.1.speed_limit().unwrap() - 1.2).abs() < 1e-5);
    assert_eq!(
        e_10_11.1.orientation_constraint,
        OrientationConstraint::Forwards
    );
    assert!(extracted.graph.edges[v11].iter().any(|(to, _)| *to == v10));

    // Lane 11 -> 12 is one-way (ReverseLane::Disable)
    assert!(extracted.graph.edges[v11].iter().any(|(to, _)| *to == v12));
    assert!(!extracted.graph.edges[v12].iter().any(|(to, _)| *to == v11));

    // Lane 13 -> 10 has ReverseLane::Different with speed_limit 0.5
    let e_13_10 = extracted.graph.edges[v13]
        .iter()
        .find(|(to, _)| *to == v10)
        .expect("13 -> 10 reverse edge missing");
    assert!((e_13_10.1.speed_limit().unwrap() - 0.5).abs() < 1e-5);
    assert!(e_13_10.1.is_reverse);

    // Location lookups
    let dock_a = extracted
        .find_location("DOCK_A")
        .expect("case-insensitive lookup");
    assert_eq!(dock_a.vertex_index, v10);
    let dock_b = extracted
        .find_location("201")
        .expect("numeric location_id lookup");
    assert_eq!(dock_b.vertex_index, v12);
    let (nearest_idx, dist) = extracted.nearest_vertex([3.9, 0.1]).unwrap();
    assert_eq!(nearest_idx, v11);
    assert!(dist < 0.2);
}

#[test]
fn guided_graph_masking_blocks_obstructed_edges_and_protects_start_cell() {
    let site = make_test_site_with_guided_graph();
    let extracted = extract_guided_graph(&site, &GuidedGraphFilter::default()).unwrap();

    let v10 = extracted.anchor_to_vertex[&10];
    let v11 = extracted.anchor_to_vertex[&11];
    let v12 = extracted.anchor_to_vertex[&12];
    let v13 = extracted.anchor_to_vertex[&13];

    // 6x6 grid at 1.0m resolution covering [-1, 5] x [-1, 5]
    let mut data = vec![0i8; 36];
    // Mark cell containing (2.0, 0.0) -> cx=3, cy=1 -> blocks edge 10-11
    data[1 * 6 + 3] = 100;
    // Also mark cell containing start vertex v10 at (0.0, 0.0) -> cx=1, cy=1
    data[1 * 6 + 1] = 100;

    let grid = OccupancyGridView {
        width: 6,
        height: 6,
        resolution: 1.0,
        origin: [-1.0, -1.0],
        data: &data,
    };

    // Committed robot sitting at (4.0, 2.0) with radius 0.4 -> blocks edge 11-12
    let committed_pts = [[4.0f32, 2.0]];
    let committed = [CommittedPath {
        points: &committed_pts,
        radius: 0.4,
    }];

    // Protect v10 so its own occupied cell doesn't wipe out the clear detour edge 10 -> 13.
    let masked = extracted.masked_graph(Some(&grid), &committed, 0.3, &[v10]);

    assert!(
        !masked.edges[v10].iter().any(|(to, _)| *to == v11),
        "edge 10 -> 11 should be blocked by grid obstacle at (2, 0)"
    );
    assert!(
        !masked.edges[v11].iter().any(|(to, _)| *to == v12),
        "edge 11 -> 12 should be blocked by committed robot at (4, 2)"
    );
    assert!(
        masked.edges[v10].iter().any(|(to, _)| *to == v13),
        "clear detour edge 10 -> 13 should remain open when v10 is protected"
    );
    assert!(
        masked.edges[v13].iter().any(|(to, _)| *to == v12),
        "clear detour edge 13 -> 12 should remain open"
    );
}

fn make_test_site_with_polygon_nav() -> Site {
    let mut site = Site::blank_L1("poly_site".to_string());
    let level = site.levels.get_mut(&1).unwrap();
    // Two adjacent 2x2 squares:
    // Cell 0: [0, 2] x [0, 2] (centroid (1, 1))
    // Cell 1: [2, 4] x [0, 2] (centroid (3, 1))
    // Cell 2: [4, 6] x [0, 2] (centroid (5, 1))
    level.anchors.insert(1, Anchor::Translate2D([0.0, 0.0]));
    level.anchors.insert(2, Anchor::Translate2D([2.0, 0.0]));
    level.anchors.insert(3, Anchor::Translate2D([2.0, 2.0]));
    level.anchors.insert(4, Anchor::Translate2D([0.0, 2.0]));
    level.anchors.insert(5, Anchor::Translate2D([4.0, 0.0]));
    level.anchors.insert(6, Anchor::Translate2D([4.0, 2.0]));
    level.anchors.insert(7, Anchor::Translate2D([6.0, 0.0]));
    level.anchors.insert(8, Anchor::Translate2D([6.0, 2.0]));

    let mut cell0 = NavCell::new(Path(vec![1, 2, 3, 4]));
    cell0.preferred_direction = PreferredDirection::east();
    let mut cell1 = NavCell::new(Path(vec![2, 5, 6, 3]));
    cell1.preferred_direction = PreferredDirection::east();
    let cell2 = NavCell::new(Path(vec![5, 7, 8, 6]));

    site.navigation.polygon.cells = vec![
        Parented {
            parent: 1,
            bundle: cell0,
        },
        Parented {
            parent: 1,
            bundle: cell1,
        },
        Parented {
            parent: 1,
            bundle: cell2,
        },
    ];
    site.navigation.polygon.edges = vec![
        Parented {
            parent: 1,
            bundle: NavCellEdge {
                cells: Edge::new(0, 1),
                guide: NavGuidePreference::Auto,
                marker: Default::default(),
            },
        },
        Parented {
            parent: 1,
            bundle: NavCellEdge {
                cells: Edge::new(1, 2),
                guide: NavGuidePreference::None,
                marker: Default::default(),
            },
        },
    ];
    site
}

#[test]
fn polygon_nav_extraction_and_dynamic_masking() {
    let site = make_test_site_with_polygon_nav();
    let extracted = extract_polygon_nav(
        &site,
        &PolygonNavFilter {
            level_name: Some("L1".to_string()),
            ..Default::default()
        },
    )
    .expect("polygon extraction should succeed");

    assert_eq!(extracted.nav_graph.polygons.len(), 3);
    assert_eq!(extracted.cell_indices, vec![0, 1, 2]);
    // Edge 0 -> 1 is Auto with east-facing cells -> FORWARD; 1 -> 0 is BACKWARD.
    assert!(extracted.nav_graph.connections[0].contains(&(1, GuidePreference::FORWARD)));
    assert!(extracted.nav_graph.connections[1].contains(&(0, GuidePreference::BACKWARD)));
    // Edge 1 -> 2 is explicit None -> NONE in both directions.
    assert!(extracted.nav_graph.connections[1].contains(&(2, GuidePreference::NONE)));
    assert!(extracted.nav_graph.connections[2].contains(&(1, GuidePreference::NONE)));

    // Grid obstacle inside cell 0 ([0.5, 1.5] x [0.5, 1.5]) and inside cell 1 ([2.5, 3.5] x [0.5, 1.5])
    let mut data = vec![0i8; 18]; // 6x3 at 1.0m resolution from (0, 0)
    data[1 * 6 + 1] = 100; // cell (1,1) overlaps polygon 0
    data[1 * 6 + 3] = 100; // cell (3,1) overlaps polygon 1
    let grid = OccupancyGridView {
        width: 6,
        height: 3,
        resolution: 1.0,
        origin: [0.0, 0.0],
        data: &data,
    };

    // Committed robot near polygon 2 boundary (at x=6.3, radius=0.5 -> touches [4,6]x[0,2])
    let committed_pts = [[6.3f32, 1.0]];
    let committed = [CommittedPath {
        points: &committed_pts,
        radius: 0.5,
    }];

    // Protect planning robot's start at (1.0, 1.0) inside polygon 0.
    let blocked = extracted.compute_blocked_mask(Some(&grid), &committed, &[(1.0, 1.0)]);
    assert_eq!(
        blocked,
        vec![false, true, true],
        "polygon 0 should be protected, polygon 1 blocked by grid, polygon 2 blocked by committed robot"
    );
}

#[test]
fn load_site_json_with_extra_process_fields_succeeds() {
    let json = r#"{
        "format_version": "0.1",
        "properties": { "name": "mini_factory" },
        "levels": {
            "1": {
                "properties": { "name": "L1", "elevation": 0.0 },
                "anchors": {
                    "1": { "Translate2D": [0.0, 0.0] },
                    "2": { "Translate2D": [5.0, 0.0] }
                }
            }
        },
        "navigation": {
            "guided": {
                "graphs": { "10": { "name": "g0", "color": [1.0, 0.5, 0.3] } },
                "ranking": [10],
                "lanes": {
                    "20": {
                        "anchors": [1, 2],
                        "graphs": "All"
                    }
                },
                "locations": {
                    "30": {
                        "anchor": 2,
                        "tags": [],
                        "name": "station_1",
                        "graphs": "All",
                        "arrival_process": { "type": "dock", "body": "{}" }
                    }
                }
            }
        }
    }"#;
    let site = rmf_site_nav_adapter::load_site_from_bytes(json.as_bytes())
        .expect("site JSON with unknown extension fields should parse");
    let extracted = extract_guided_graph(&site, &GuidedGraphFilter::default()).unwrap();
    assert_eq!(extracted.graph.vertices.len(), 2);
    assert!(extracted.find_location("station_1").is_some());
}

#[test]
fn corridor_planners_demo_site_extracts_both_guided_and_polygon_nav() {
    let manifest_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let site_path = manifest_dir.join("../rmf_path_server_demo/maps/corridor_planners.site.json");
    let site = rmf_site_nav_adapter::load_site(&site_path)
        .expect("corridor_planners.site.json should load cleanly");

    let guided = extract_guided_graph(&site, &GuidedGraphFilter::default())
        .expect("guided graph extraction should succeed");
    assert!(guided.graph.vertices.len() >= 24);
    assert!(guided.find_location("parking_west").is_some());
    assert!(guided.find_location("parking_east").is_some());
    assert!(guided.find_location("dock_north_1").is_some());

    let poly = extract_polygon_nav(&site, &PolygonNavFilter::default())
        .expect("polygon nav extraction should succeed");
    assert_eq!(poly.nav_graph.polygons.len(), 30);
    assert!(poly.nav_graph.connections.iter().all(|c| !c.is_empty()));

    // Exact 14x9 corridor_grid.png occupancy layout (origin=[-5.5, -4.5], res=1.0):
    // Adjacent wall cells touching polygon boundaries must NOT mark walkable polygons blocked.
    let mut data = vec![100i8; 14 * 9];
    // Open 3x8 corridor: cx in 3..11, cy in 3..6
    for cy in 3..6 {
        for cx in 3..11 {
            data[cy * 14 + cx] = 0;
        }
    }
    // Open 6 dock alcoves: cx in {4, 6, 8}, cy in {2, 6}
    for cy in [2, 6] {
        for cx in [4, 6, 8] {
            data[cy * 14 + cx] = 0;
        }
    }
    let grid = OccupancyGridView {
        width: 14,
        height: 9,
        resolution: 1.0,
        origin: [-5.5, -4.5],
        data: &data,
    };
    let blocked = poly.compute_blocked_mask(Some(&grid), &[], &[]);
    assert!(
        blocked.iter().all(|&b| !b),
        "adjacent wall cells must not block walkable polygons: {:?}",
        blocked
    );
}
