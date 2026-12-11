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

use hetpibt::{point_to_segment_distance_sq, segment_intersects_aabb, Polygon};

/// ROS-free borrowed view of a 2D occupancy grid (matching `nav_msgs::msg::OccupancyGrid`).
#[derive(Clone, Copy, Debug)]
pub struct OccupancyGridView<'a> {
    pub width: usize,
    pub height: usize,
    pub resolution: f32,
    pub origin: [f32; 2],
    pub data: &'a [i8],
}

impl<'a> OccupancyGridView<'a> {
    pub fn is_usable(&self) -> bool {
        self.width > 0
            && self.height > 0
            && self.resolution.is_finite()
            && self.resolution > 0.0
            && self.data.len() >= self.width * self.height
    }

    #[inline]
    pub fn is_occupied_cell(&self, cx: usize, cy: usize) -> bool {
        self.data.get(cy * self.width + cx).is_some_and(|&v| v > 50)
    }

    #[inline]
    pub fn cell_bounds(&self, cx: usize, cy: usize) -> (f32, f32, f32, f32) {
        let min_x = self.origin[0] + cx as f32 * self.resolution;
        let min_y = self.origin[1] + cy as f32 * self.resolution;
        (
            min_x,
            min_y,
            min_x + self.resolution,
            min_y + self.resolution,
        )
    }

    pub fn cell_for_point(&self, point: [f32; 2]) -> Option<(usize, usize)> {
        if !self.is_usable() {
            return None;
        }
        let cx = ((point[0] - self.origin[0]) / self.resolution).floor() as isize;
        let cy = ((point[1] - self.origin[1]) / self.resolution).floor() as isize;
        if cx < 0 || cy < 0 || cx >= self.width as isize || cy >= self.height as isize {
            return None;
        }
        Some((cx as usize, cy as usize))
    }

    /// Returns `true` if segment `a -> b` (inflated by `radius`) intersects any occupied cell (`> 50`),
    /// optionally ignoring specific grid cells (e.g., cells containing a planning robot's start).
    pub fn segment_hits_occupied_cell(
        &self,
        a: [f32; 2],
        b: [f32; 2],
        radius: f32,
        ignored_cells: &[(usize, usize)],
    ) -> bool {
        if !self.is_usable() {
            return false;
        }
        let radius = if radius.is_finite() {
            radius.max(0.0)
        } else {
            0.0
        };

        let min_x = a[0].min(b[0]) - radius;
        let max_x = a[0].max(b[0]) + radius;
        let min_y = a[1].min(b[1]) - radius;
        let max_y = a[1].max(b[1]) + radius;

        let min_cx = (((min_x - self.origin[0]) / self.resolution).floor() as isize).max(0);
        let max_cx = (((max_x - self.origin[0]) / self.resolution).floor() as isize)
            .min(self.width as isize - 1);
        let min_cy = (((min_y - self.origin[1]) / self.resolution).floor() as isize).max(0);
        let max_cy = (((max_y - self.origin[1]) / self.resolution).floor() as isize)
            .min(self.height as isize - 1);

        if min_cx > max_cx || min_cy > max_cy {
            return false;
        }

        let radius_sq = radius * radius;
        for cy in min_cy as usize..=max_cy as usize {
            for cx in min_cx as usize..=max_cx as usize {
                if !self.is_occupied_cell(cx, cy) {
                    continue;
                }
                if ignored_cells.contains(&(cx, cy)) {
                    continue;
                }
                let (cmin_x, cmin_y, cmax_x, cmax_y) = self.cell_bounds(cx, cy);
                if segment_distance_sq_to_aabb(a, b, cmin_x, cmin_y, cmax_x, cmax_y) <= radius_sq {
                    return true;
                }
            }
        }
        false
    }
}

/// A committed robot's occupied polyline together with its circular footprint radius.
#[derive(Clone, Copy, Debug)]
pub struct CommittedPath<'a> {
    pub points: &'a [[f32; 2]],
    pub radius: f32,
}

fn orient2d(a: (f32, f32), b: (f32, f32), c: (f32, f32)) -> f32 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

fn on_segment(a: (f32, f32), b: (f32, f32), p: (f32, f32)) -> bool {
    p.0 >= a.0.min(b.0) - 1e-6
        && p.0 <= a.0.max(b.0) + 1e-6
        && p.1 >= a.1.min(b.1) - 1e-6
        && p.1 <= a.1.max(b.1) + 1e-6
}

fn segments_intersect(a0: (f32, f32), a1: (f32, f32), b0: (f32, f32), b1: (f32, f32)) -> bool {
    let o1 = orient2d(a0, a1, b0);
    let o2 = orient2d(a0, a1, b1);
    let o3 = orient2d(b0, b1, a0);
    let o4 = orient2d(b0, b1, a1);

    if ((o1 > 0.0 && o2 < 0.0) || (o1 < 0.0 && o2 > 0.0))
        && ((o3 > 0.0 && o4 < 0.0) || (o3 < 0.0 && o4 > 0.0))
    {
        return true;
    }
    const EPS: f32 = 1e-6;
    (o1.abs() <= EPS && on_segment(a0, a1, b0))
        || (o2.abs() <= EPS && on_segment(a0, a1, b1))
        || (o3.abs() <= EPS && on_segment(b0, b1, a0))
        || (o4.abs() <= EPS && on_segment(b0, b1, a1))
}

/// Exact squared Euclidean distance between two 2D line segments `a0-a1` and `b0-b1`.
pub fn segment_to_segment_distance_sq(
    a0: (f32, f32),
    a1: (f32, f32),
    b0: (f32, f32),
    b1: (f32, f32),
) -> f32 {
    if segments_intersect(a0, a1, b0, b1) {
        return 0.0;
    }
    let d1 = point_to_segment_distance_sq(a0, b0, b1);
    let d2 = point_to_segment_distance_sq(a1, b0, b1);
    let d3 = point_to_segment_distance_sq(b0, a0, a1);
    let d4 = point_to_segment_distance_sq(b1, a0, a1);
    d1.min(d2).min(d3).min(d4)
}

/// Exact squared Euclidean distance from segment `a-b` to axis-aligned box `[min_x, max_x] x [min_y, max_y]`.
pub fn segment_distance_sq_to_aabb(
    a: [f32; 2],
    b: [f32; 2],
    min_x: f32,
    min_y: f32,
    max_x: f32,
    max_y: f32,
) -> f32 {
    let a = (a[0], a[1]);
    let b = (b[0], b[1]);
    if segment_intersects_aabb(a, b, min_x, min_y, max_x, max_y) {
        return 0.0;
    }
    let corners = [
        (min_x, min_y),
        (max_x, min_y),
        (max_x, max_y),
        (min_x, max_y),
    ];
    let mut min_d_sq = f32::MAX;
    for i in 0..4 {
        let c0 = corners[i];
        let c1 = corners[(i + 1) % 4];
        min_d_sq = min_d_sq.min(segment_to_segment_distance_sq(a, b, c0, c1));
    }
    min_d_sq
}

/// Squared distance from segment `a-b` to a polyline (handles 1-point polylines as well).
pub fn segment_to_polyline_distance_sq(a: [f32; 2], b: [f32; 2], polyline: &[[f32; 2]]) -> f32 {
    let a = (a[0], a[1]);
    let b = (b[0], b[1]);
    match polyline {
        [] => f32::MAX,
        [p] => point_to_segment_distance_sq((p[0], p[1]), a, b),
        pts => {
            let mut min_d_sq = f32::MAX;
            for pair in pts.windows(2) {
                let d_sq = segment_to_segment_distance_sq(
                    a,
                    b,
                    (pair[0][0], pair[0][1]),
                    (pair[1][0], pair[1][1]),
                );
                if d_sq < min_d_sq {
                    min_d_sq = d_sq;
                    if min_d_sq == 0.0 {
                        return 0.0;
                    }
                }
            }
            min_d_sq
        }
    }
}

/// Returns `true` if a point `p` (inflated by `radius`) intersects `polygon`.
pub fn point_intersects_polygon_with_radius(p: [f32; 2], polygon: &Polygon, radius: f32) -> bool {
    let pt = (p[0], p[1]);
    if polygon.contains_point(pt) {
        return true;
    }
    let radius = if radius.is_finite() {
        radius.max(0.0)
    } else {
        0.0
    };
    radius > 0.0 && polygon.distance_to_boundary(pt) <= radius
}

/// Returns `true` if segment `a-b` (inflated by `radius`) intersects `polygon`.
pub fn segment_intersects_polygon_with_radius(
    a: [f32; 2],
    b: [f32; 2],
    polygon: &Polygon,
    radius: f32,
) -> bool {
    let a_pt = (a[0], a[1]);
    let b_pt = (b[0], b[1]);
    if polygon.contains_point(a_pt) || polygon.contains_point(b_pt) {
        return true;
    }
    let radius = if radius.is_finite() {
        radius.max(0.0)
    } else {
        0.0
    };
    let radius_sq = radius * radius;
    let boundary = polygon.boundary_vertices();
    let n = boundary.len();
    for i in 0..n {
        let p0 = boundary[i];
        let p1 = boundary[(i + 1) % n];
        if segment_to_segment_distance_sq(a_pt, b_pt, p0, p1) <= radius_sq {
            return true;
        }
    }
    false
}

/// Returns `true` if a committed polyline (inflated by its `radius`) intersects `polygon`.
pub fn committed_path_intersects_polygon(committed: &CommittedPath<'_>, polygon: &Polygon) -> bool {
    match committed.points {
        [] => false,
        [p] => point_intersects_polygon_with_radius(*p, polygon, committed.radius),
        pts => pts.windows(2).any(|pair| {
            segment_intersects_polygon_with_radius(pair[0], pair[1], polygon, committed.radius)
        }),
    }
}
