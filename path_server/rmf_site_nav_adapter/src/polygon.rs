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

use crate::masking::{committed_path_intersects_polygon, CommittedPath, OccupancyGridView};
use crate::{resolve_graph_id, resolve_level_id, AdapterError};
use hetpibt::{cell_intersects_polygon, GuidePreference, NavGraph, Polygon};
use rmf_site_format::{resolve_guide_preference, Category, PibtGuidePreference, Site};
use std::collections::HashMap;

/// Optional filters when extracting a polygon nav-mesh from an `rmf_site_format::Site`.
#[derive(Clone, Debug, Default)]
pub struct PolygonNavFilter {
    pub level_name: Option<String>,
    pub graph_id: Option<u32>,
    pub graph_name: Option<String>,
}

/// Extracted polygon navigation mesh ready for `hetpibt::LaCAMOverNavGraph`.
#[derive(Clone, Debug)]
pub struct ExtractedPolygonNav {
    pub nav_graph: NavGraph,
    /// Maps each `nav_graph` polygon index back to its original index in `site.navigation.polygon.cells`.
    pub cell_indices: Vec<usize>,
}

impl ExtractedPolygonNav {
    /// Computes a per-polygon blocked mask from an optional `OccupancyGridView` (cells `> 50`)
    /// and a slice of `CommittedPath`s (inflated by each path's footprint radius).
    ///
    /// Any polygon containing a point in `protected_points` (for example, a planning robot's own
    /// start position) is forced unblocked so the robot is never trapped on its own start polygon.
    pub fn compute_blocked_mask(
        &self,
        grid: Option<&OccupancyGridView<'_>>,
        committed: &[CommittedPath<'_>],
        protected_points: &[(f32, f32)],
    ) -> Vec<bool> {
        let mut blocked = vec![false; self.nav_graph.polygons.len()];

        for (idx, poly) in self.nav_graph.polygons.iter().enumerate() {
            if let Some(g) = grid {
                if g.is_usable() && polygon_hits_occupied_grid(poly, g) {
                    blocked[idx] = true;
                    continue;
                }
            }

            if committed
                .iter()
                .any(|c| committed_path_intersects_polygon(c, poly))
            {
                blocked[idx] = true;
            }
        }

        for &pt in protected_points {
            for (idx, poly) in self.nav_graph.polygons.iter().enumerate() {
                if poly.contains_point(pt) {
                    blocked[idx] = false;
                }
            }
        }

        blocked
    }
}

fn polygon_hits_occupied_grid(poly: &Polygon, grid: &OccupancyGridView<'_>) -> bool {
    let ((min_x, min_y), (max_x, max_y)) = poly.aabb();
    // Inset slightly so occupied wall cells that merely touch the outer boundary
    // of a walkable polygon (zero interior overlap) do not mark the polygon blocked.
    let eps = (grid.resolution * 1e-3).min(1e-3);
    let min_cx = (((min_x + eps - grid.origin[0]) / grid.resolution).floor() as isize).max(0);
    let max_cx = (((max_x - eps - grid.origin[0]) / grid.resolution).floor() as isize)
        .min(grid.width as isize - 1);
    let min_cy = (((min_y + eps - grid.origin[1]) / grid.resolution).floor() as isize).max(0);
    let max_cy = (((max_y - eps - grid.origin[1]) / grid.resolution).floor() as isize)
        .min(grid.height as isize - 1);

    if min_cx > max_cx || min_cy > max_cy {
        return false;
    }

    for cy in min_cy as usize..=max_cy as usize {
        for cx in min_cx as usize..=max_cx as usize {
            if !grid.is_occupied_cell(cx, cy) {
                continue;
            }
            let (cmin_x, cmin_y, cmax_x, cmax_y) = grid.cell_bounds(cx, cy);
            if cell_intersects_polygon(cmin_x + eps, cmin_y + eps, cmax_x - eps, cmax_y - eps, poly)
            {
                return true;
            }
        }
    }
    false
}

fn convert_guide_preference(pref: PibtGuidePreference) -> GuidePreference {
    match pref {
        PibtGuidePreference::FORWARD => GuidePreference::FORWARD,
        PibtGuidePreference::BACKWARD => GuidePreference::BACKWARD,
        PibtGuidePreference::NONE => GuidePreference::NONE,
    }
}

/// Extracts `Site::navigation.polygon` into a `hetpibt::NavGraph`, honoring optional level and
/// graph filters and resolving `NavGuidePreference` (including `Auto` from cell directions).
pub fn extract_polygon_nav(
    site: &Site,
    filter: &PolygonNavFilter,
) -> Result<ExtractedPolygonNav, AdapterError> {
    let level_id = resolve_level_id(site, filter.level_name.as_deref())?;
    let graph_id = resolve_graph_id(site, filter.graph_id, filter.graph_name.as_deref())?;

    let mut nav_graph = NavGraph::default();
    let mut cell_indices = Vec::new();
    let mut old_to_new: HashMap<usize, usize> = HashMap::new();

    for (orig_idx, cell) in site.navigation.polygon.cells.iter().enumerate() {
        if let Some(lid) = level_id {
            if cell.parent != lid {
                continue;
            }
        }
        if let Some(gid) = graph_id {
            if !cell.bundle.graphs.includes(gid) {
                continue;
            }
        }

        let mut vertices = Vec::with_capacity(cell.bundle.anchors.0.len());
        for &anchor_id in &cell.bundle.anchors.0 {
            let anchor = site
                .get_anchor(anchor_id)
                .ok_or(AdapterError::MissingAnchor(anchor_id))?;
            let pos = anchor.translation_for_category(Category::General);
            vertices.push((pos[0], pos[1]));
        }

        if vertices.len() < 3 {
            continue;
        }

        let new_idx = nav_graph.add_node(Polygon::from_vertices(vertices));
        old_to_new.insert(orig_idx, new_idx);
        cell_indices.push(orig_idx);
    }

    for edge in &site.navigation.polygon.edges {
        if let Some(lid) = level_id {
            if edge.parent != lid {
                continue;
            }
        }
        let [start_orig, end_orig] = edge.bundle.cells.array();
        let (Some(&u), Some(&v)) = (
            old_to_new.get(&(start_orig as usize)),
            old_to_new.get(&(end_orig as usize)),
        ) else {
            continue;
        };
        if u == v || nav_graph.has_edge(u, v) {
            continue;
        }

        let u_dir = site.navigation.polygon.cells[start_orig as usize]
            .bundle
            .preferred_direction;
        let v_dir = site.navigation.polygon.cells[end_orig as usize]
            .bundle
            .preferred_direction;
        let pibt_guide = resolve_guide_preference(
            nav_graph.polygons[u].centroid,
            nav_graph.polygons[v].centroid,
            u_dir,
            v_dir,
            edge.bundle.guide,
        );
        nav_graph.add_edge(u, v, convert_guide_preference(pibt_guide));
    }

    Ok(ExtractedPolygonNav {
        nav_graph,
        cell_indices,
    })
}
