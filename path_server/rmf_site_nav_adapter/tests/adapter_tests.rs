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
    extract_guided_graph,
    mapf::motion::SpeedLimiter,
    rmf_site_format::{
        Anchor, AssociatedGraphs, Edge, Lane, Location, Motion, NameInSite, NavGraph,
        OrientationConstraint, Point, ReverseLane, Site,
    },
    CommittedPath, GuidedGraphFilter, OccupancyGridView,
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
fn guided_lane_edge_filters_invalid_speed_limits() {
    use rmf_site_nav_adapter::mapf::motion::SpeedLimiter;
    use rmf_site_nav_adapter::rmf_site_format::OrientationConstraint;
    use rmf_site_nav_adapter::GuidedLaneEdge;

    let make_edge = |speed_limit| GuidedLaneEdge {
        lane_id: 1,
        speed_limit,
        orientation_constraint: OrientationConstraint::None,
        is_reverse: false,
    };

    assert_eq!(make_edge(None).speed_limit(), None);
    assert_eq!(make_edge(Some(0.0)).speed_limit(), None);
    assert_eq!(make_edge(Some(-1.5)).speed_limit(), None);
    assert_eq!(make_edge(Some(f32::NAN)).speed_limit(), None);
    assert_eq!(make_edge(Some(f32::INFINITY)).speed_limit(), None);
    assert_eq!(make_edge(Some(1.25)).speed_limit(), Some(1.25));
}

#[test]
fn filtered_graph_skips_disconnected_locations_and_nearest_vertex_prefers_connected() {
    let mut site = Site::blank_L1("multi_fleet_site".to_string());
    let level = site.levels.get_mut(&1).unwrap();
    // Fleet A lane: 10 -> 11 (one-way)
    level.anchors.insert(10, Anchor::Translate2D([0.0, 0.0]));
    level.anchors.insert(11, Anchor::Translate2D([4.0, 0.0]));
    // Fleet B lane: 20 <-> 21
    level.anchors.insert(20, Anchor::Translate2D([10.0, 0.0]));
    level.anchors.insert(21, Anchor::Translate2D([14.0, 0.0]));
    // Isolated location anchor with no lanes
    level.anchors.insert(30, Anchor::Translate2D([3.9, 0.0]));

    site.navigation.guided.graphs.insert(
        100,
        NavGraph {
            name: NameInSite("fleet_a".to_string()),
            ..Default::default()
        },
    );
    site.navigation.guided.graphs.insert(
        200,
        NavGraph {
            name: NameInSite("fleet_b".to_string()),
            ..Default::default()
        },
    );

    site.navigation.guided.lanes.insert(
        1,
        Lane {
            anchors: Edge::new(10, 11),
            forward: Motion::default(),
            reverse: ReverseLane::Disable,
            mutex: Default::default(),
            graphs: AssociatedGraphs::Only(BTreeSet::from([100])),
            marker: Default::default(),
        },
    );
    site.navigation.guided.lanes.insert(
        2,
        Lane {
            anchors: Edge::new(20, 21),
            forward: Motion::default(),
            reverse: ReverseLane::Same,
            mutex: Default::default(),
            graphs: AssociatedGraphs::Only(BTreeSet::from([200])),
            marker: Default::default(),
        },
    );

    // Both locations carry AssociatedGraphs::All, as exported by rmf_site_editor by default.
    site.navigation.guided.locations.insert(
        300,
        Location {
            anchor: Point(11),
            tags: Default::default(),
            name: NameInSite("fleet_a_sink".to_string()),
            mutex: Default::default(),
            graphs: AssociatedGraphs::All,
        },
    );
    site.navigation.guided.locations.insert(
        301,
        Location {
            anchor: Point(20),
            tags: Default::default(),
            name: NameInSite("fleet_b_station".to_string()),
            mutex: Default::default(),
            graphs: AssociatedGraphs::All,
        },
    );
    site.navigation.guided.locations.insert(
        302,
        Location {
            anchor: Point(30),
            tags: Default::default(),
            name: NameInSite("orphan_loc".to_string()),
            mutex: Default::default(),
            graphs: AssociatedGraphs::All,
        },
    );

    // Filtered extraction for fleet_a skips fleet_b_station and orphan_loc (no incident edges in fleet_a).
    let filtered = extract_guided_graph(
        &site,
        &GuidedGraphFilter {
            graph_name: Some("fleet_a".to_string()),
            ..Default::default()
        },
    )
    .expect("filtered extraction should succeed");
    assert_eq!(filtered.graph.vertices.len(), 2);
    assert!(filtered.find_location("fleet_a_sink").is_some());
    assert!(filtered.find_location("fleet_b_station").is_none());
    assert!(filtered.find_location("orphan_loc").is_none());

    // Nearest vertex near (0.1, 0) snaps to fleet_a's source (anchor 10); near (9.5, 0) snaps to sink (anchor 11).
    let (nearest_src, _) = filtered
        .nearest_vertex([0.1, 0.0])
        .expect("should find nearest connected source vertex");
    assert_eq!(nearest_src, filtered.anchor_to_vertex[&10]);
    let (nearest_idx, _) = filtered
        .nearest_vertex([9.5, 0.0])
        .expect("should find nearest connected vertex");
    assert_eq!(nearest_idx, filtered.anchor_to_vertex[&11]);

    // Unfiltered extraction keeps orphan_loc, but nearest_vertex still skips the 0-degree vertex
    // and picks the one-way lane sink (anchor 11 at (4.0, 0.0)) instead of orphan anchor 30 at (3.9, 0.0).
    let unfiltered = extract_guided_graph(&site, &GuidedGraphFilter::default())
        .expect("unfiltered extraction should succeed");
    assert!(unfiltered.find_location("orphan_loc").is_some());
    let (nearest_unfiltered, _) = unfiltered
        .nearest_vertex([3.9, 0.0])
        .expect("should find nearest connected vertex");
    assert_eq!(nearest_unfiltered, unfiltered.anchor_to_vertex[&11]);

    // On a 0-lane location-only graph, nearest_vertex falls back to considering all vertices.
    let mut edgeless_site = Site::blank_L1("edgeless".to_string());
    edgeless_site
        .levels
        .get_mut(&1)
        .unwrap()
        .anchors
        .insert(40, Anchor::Translate2D([2.0, 3.0]));
    edgeless_site.navigation.guided.locations.insert(
        400,
        Location {
            anchor: Point(40),
            tags: Default::default(),
            name: NameInSite("solo".to_string()),
            mutex: Default::default(),
            graphs: AssociatedGraphs::All,
        },
    );
    let edgeless = extract_guided_graph(&edgeless_site, &GuidedGraphFilter::default())
        .expect("edgeless extraction should succeed");
    let (solo_idx, _) = edgeless
        .nearest_vertex([2.1, 3.0])
        .expect("0-lane graph should still return nearest vertex");
    assert_eq!(solo_idx, edgeless.anchor_to_vertex[&40]);
}
