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

use crate::masking::{segment_to_polyline_distance_sq, CommittedPath, OccupancyGridView};
use crate::{resolve_graph_id, resolve_level_id, AdapterError};
use mapf::graph::SimpleGraph;
use mapf::motion::r2::Point;
use mapf::motion::SpeedLimiter;
use rmf_site_format::{Category, OrientationConstraint, ReverseLane, Site};
use std::collections::HashMap;

/// Optional filters when extracting a guided nav-graph from an `rmf_site_format::Site`.
#[derive(Clone, Debug, Default)]
pub struct GuidedGraphFilter {
    pub level_name: Option<String>,
    pub graph_id: Option<u32>,
    pub graph_name: Option<String>,
}

/// Directed lane attributes attached to edges in `SimpleGraph<Point, GuidedLaneEdge>`.
#[derive(Clone, Debug, PartialEq)]
pub struct GuidedLaneEdge {
    pub lane_id: u32,
    pub speed_limit: Option<f32>,
    pub orientation_constraint: OrientationConstraint,
    pub is_reverse: bool,
}

impl SpeedLimiter for GuidedLaneEdge {
    fn speed_limit(&self) -> Option<f64> {
        self.speed_limit
            .map(|s| s as f64)
            .filter(|s| s.is_finite() && *s > 0.0)
    }
}

/// A named location on the extracted guided nav-graph.
#[derive(Clone, Debug, PartialEq)]
pub struct GuidedLocation {
    pub location_id: u32,
    pub name: String,
    pub anchor_id: u32,
    pub vertex_index: usize,
    pub position: [f64; 2],
}

/// Extracted guided navigation graph ready for `mapf::negotiation::negotiate_graph`.
#[derive(Clone, Debug)]
pub struct ExtractedGuidedGraph {
    pub graph: SimpleGraph<Point, GuidedLaneEdge>,
    pub anchor_to_vertex: HashMap<u32, usize>,
    pub vertex_to_anchor: Vec<u32>,
    pub locations: Vec<GuidedLocation>,
}

impl ExtractedGuidedGraph {
    /// Looks up a named location by exact name, case-insensitive name, numeric location ID,
    /// or numeric anchor ID.
    pub fn find_location(&self, query: &str) -> Option<&GuidedLocation> {
        let trimmed = query.trim();
        if trimmed.is_empty() {
            return None;
        }
        if let Some(loc) = self.locations.iter().find(|l| l.name == trimmed) {
            return Some(loc);
        }
        if let Some(loc) = self
            .locations
            .iter()
            .find(|l| l.name.eq_ignore_ascii_case(trimmed))
        {
            return Some(loc);
        }
        if let Ok(id) = trimmed.parse::<u32>() {
            if let Some(loc) = self.locations.iter().find(|l| l.location_id == id) {
                return Some(loc);
            }
            if let Some(loc) = self.locations.iter().find(|l| l.anchor_id == id) {
                return Some(loc);
            }
        }
        None
    }

    /// Finds the nearest vertex in the graph to `point`, returning `(vertex_index, distance)`.
    ///
    /// When the graph has at least one edge, only vertices with at least one incident
    /// (incoming or outgoing) edge are considered so isolated location anchors are not chosen.
    pub fn nearest_vertex(&self, point: [f64; 2]) -> Option<(usize, f64)> {
        let connected = self.connected_vertex_mask();
        let any_connected = connected.iter().any(|&c| c);

        let mut best: Option<(usize, f64)> = None;
        for (idx, v) in self.graph.vertices.iter().enumerate() {
            if any_connected && !connected[idx] {
                continue;
            }
            let d = (v.x - point[0]).hypot(v.y - point[1]);
            if best.is_none_or(|(_, best_d)| d < best_d) {
                best = Some((idx, d));
            }
        }
        best
    }

    fn connected_vertex_mask(&self) -> Vec<bool> {
        let n = self.graph.vertices.len();
        let mut connected = vec![false; n];
        for (u, outgoing) in self.graph.edges.iter().take(n).enumerate() {
            if outgoing.is_empty() {
                continue;
            }
            connected[u] = true;
            for &(v, _) in outgoing {
                if let Some(slot) = connected.get_mut(v) {
                    *slot = true;
                }
            }
        }
        connected
    }

    /// Returns a copy of the graph with edges removed whenever they intersect occupied cells (`> 50`)
    /// in `grid` (inflated by `robot_radius`) or any `committed` polyline (inflated by
    /// `committed.radius + robot_radius`).
    ///
    /// Grid cells directly containing any vertex in `protected_vertices` are ignored when checking
    /// occupancy grid hits so a planning robot's own start cell is not erroneously masked.
    pub fn masked_graph(
        &self,
        grid: Option<&OccupancyGridView<'_>>,
        committed: &[CommittedPath<'_>],
        robot_radius: f32,
        protected_vertices: &[usize],
    ) -> SimpleGraph<Point, GuidedLaneEdge> {
        let robot_radius = if robot_radius.is_finite() {
            robot_radius.max(0.0)
        } else {
            0.0
        };

        let ignored_cells: Vec<(usize, usize)> = match grid {
            Some(g) if g.is_usable() => protected_vertices
                .iter()
                .filter_map(|&v_idx| self.graph.vertices.get(v_idx))
                .filter_map(|pt| g.cell_for_point([pt.x as f32, pt.y as f32]))
                .collect(),
            _ => Vec::new(),
        };

        let mut filtered_edges = Vec::with_capacity(self.graph.edges.len());
        for (u, outgoing) in self.graph.edges.iter().enumerate() {
            let Some(pu) = self.graph.vertices.get(u) else {
                filtered_edges.push(Vec::new());
                continue;
            };
            let a = [pu.x as f32, pu.y as f32];
            let mut kept = Vec::with_capacity(outgoing.len());

            for (v, attr) in outgoing {
                let Some(pv) = self.graph.vertices.get(*v) else {
                    continue;
                };
                let b = [pv.x as f32, pv.y as f32];

                let hit_grid = grid.is_some_and(|g| {
                    g.segment_hits_occupied_cell(a, b, robot_radius, &ignored_cells)
                });
                if hit_grid {
                    continue;
                }

                let hit_committed = committed.iter().any(|c| {
                    let combined_r = (if c.radius.is_finite() {
                        c.radius.max(0.0)
                    } else {
                        0.0
                    }) + robot_radius;
                    segment_to_polyline_distance_sq(a, b, c.points) <= combined_r * combined_r
                });
                if hit_committed {
                    continue;
                }

                kept.push((*v, attr.clone()));
            }
            filtered_edges.push(kept);
        }

        SimpleGraph::new(self.graph.vertices.clone(), filtered_edges)
    }
}

fn anchor_on_level(site: &Site, anchor_id: u32, level_id: Option<u32>) -> Option<[f32; 2]> {
    if let Some(lid) = level_id {
        if let Some(a) = site.anchors.get(&anchor_id) {
            return Some(a.translation_for_category(Category::General));
        }
        return site
            .levels
            .get(&lid)
            .and_then(|l| l.anchors.get(&anchor_id))
            .map(|a| a.translation_for_category(Category::General));
    }
    site.get_anchor(anchor_id)
        .map(|a| a.translation_for_category(Category::General))
}

fn get_or_insert_vertex(
    vertices: &mut Vec<Point>,
    edges: &mut Vec<Vec<(usize, GuidedLaneEdge)>>,
    anchor_to_vertex: &mut HashMap<u32, usize>,
    vertex_to_anchor: &mut Vec<u32>,
    anchor_id: u32,
    pos: [f32; 2],
) -> usize {
    if let Some(&idx) = anchor_to_vertex.get(&anchor_id) {
        return idx;
    }
    let idx = vertices.len();
    vertices.push(Point::new(pos[0] as f64, pos[1] as f64));
    edges.push(Vec::new());
    anchor_to_vertex.insert(anchor_id, idx);
    vertex_to_anchor.push(anchor_id);
    idx
}

/// Extracts a guided nav-graph (`Site::navigation.guided`) into a `mapf::graph::SimpleGraph`
/// plus named-location lookup table.
pub fn extract_guided_graph(
    site: &Site,
    filter: &GuidedGraphFilter,
) -> Result<ExtractedGuidedGraph, AdapterError> {
    let level_id = resolve_level_id(site, filter.level_name.as_deref())?;
    let graph_id = resolve_graph_id(site, filter.graph_id, filter.graph_name.as_deref())?;

    let mut vertices: Vec<Point> = Vec::new();
    let mut edges: Vec<Vec<(usize, GuidedLaneEdge)>> = Vec::new();
    let mut anchor_to_vertex: HashMap<u32, usize> = HashMap::new();
    let mut vertex_to_anchor: Vec<u32> = Vec::new();

    for (&lane_id, lane) in &site.navigation.guided.lanes {
        if let Some(gid) = graph_id {
            if !lane.graphs.includes(gid) {
                continue;
            }
        }
        let [start_anchor, end_anchor] = lane.anchors.array();
        let (Some(start_pos), Some(end_pos)) = (
            anchor_on_level(site, start_anchor, level_id),
            anchor_on_level(site, end_anchor, level_id),
        ) else {
            if level_id.is_none() {
                if site.get_anchor(start_anchor).is_none() {
                    return Err(AdapterError::MissingAnchor(start_anchor));
                }
                return Err(AdapterError::MissingAnchor(end_anchor));
            }
            continue;
        };

        let u = get_or_insert_vertex(
            &mut vertices,
            &mut edges,
            &mut anchor_to_vertex,
            &mut vertex_to_anchor,
            start_anchor,
            start_pos,
        );
        let v = get_or_insert_vertex(
            &mut vertices,
            &mut edges,
            &mut anchor_to_vertex,
            &mut vertex_to_anchor,
            end_anchor,
            end_pos,
        );

        edges[u].push((
            v,
            GuidedLaneEdge {
                lane_id,
                speed_limit: lane.forward.speed_limit,
                orientation_constraint: lane.forward.orientation_constraint,
                is_reverse: false,
            },
        ));

        match &lane.reverse {
            ReverseLane::Same => {
                edges[v].push((
                    u,
                    GuidedLaneEdge {
                        lane_id,
                        speed_limit: lane.forward.speed_limit,
                        orientation_constraint: lane.forward.orientation_constraint,
                        is_reverse: true,
                    },
                ));
            }
            ReverseLane::Different(motion) => {
                edges[v].push((
                    u,
                    GuidedLaneEdge {
                        lane_id,
                        speed_limit: motion.speed_limit,
                        orientation_constraint: motion.orientation_constraint,
                        is_reverse: true,
                    },
                ));
            }
            ReverseLane::Disable => {}
        }
    }

    let mut locations = Vec::new();
    for (&location_id, loc) in &site.navigation.guided.locations {
        if let Some(gid) = graph_id {
            if !loc.graphs.includes(gid) {
                continue;
            }
        }
        let anchor_id = loc.anchor.0;
        let Some(pos) = anchor_on_level(site, anchor_id, level_id) else {
            continue;
        };
        // Locations default to AssociatedGraphs::All in rmf_site_editor, so when filtering
        // by graph_id, skip locations whose anchor has no lanes in the selected graph.
        let vertex_index = if graph_id.is_some() {
            let Some(&idx) = anchor_to_vertex.get(&anchor_id) else {
                continue;
            };
            idx
        } else {
            get_or_insert_vertex(
                &mut vertices,
                &mut edges,
                &mut anchor_to_vertex,
                &mut vertex_to_anchor,
                anchor_id,
                pos,
            )
        };
        locations.push(GuidedLocation {
            location_id,
            name: loc.name.0.clone(),
            anchor_id,
            vertex_index,
            position: [pos[0] as f64, pos[1] as f64],
        });
    }

    Ok(ExtractedGuidedGraph {
        graph: SimpleGraph::new(vertices, edges),
        anchor_to_vertex,
        vertex_to_anchor,
        locations,
    })
}
