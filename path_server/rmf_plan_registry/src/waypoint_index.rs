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

/// Returns the waypoint index corresponding to the required progress.
///
/// Empty plans return zero. If the final waypoint's progress is not
/// positive, required progress is rounded and clamped to an index.
pub(crate) fn required_waypoint_index<T>(
    waypoints: &[T],
    required_progress: f32,
    progress_of: impl Fn(&T) -> f32,
) -> usize {
    if waypoints.is_empty() {
        return 0;
    }

    if waypoints.last().is_some_and(|w| progress_of(w) > 0.0) {
        waypoints
            .iter()
            .position(|w| progress_of(w) + 1e-4 >= required_progress)
            .unwrap_or(waypoints.len() - 1)
    } else {
        (required_progress.round().max(0.0) as usize)
            .min(waypoints.len() - 1)
    }
}

#[cfg(test)]
mod tests {
    use super::required_waypoint_index;

    fn index(values: &[f32], required: f32) -> usize {
        required_waypoint_index(values, required, |p| *p)
    }

    #[test]
    fn empty_plan() {
        assert_eq!(index(&[], 1.0), 0);
    }

    #[test]
    fn exact_progress() {
        assert_eq!(index(&[0.0, 1.0, 2.0], 1.0), 1);
    }

    #[test]
    fn progress_tolerance() {
        let values = [0.0, 1.0, 2.0];

        assert_eq!(index(&values, 1.00005), 1);
        assert_eq!(index(&values, 1.0_f32 + 1e-4), 1);
        assert_eq!(index(&values, 1.0002), 2);
    }

    #[test]
    fn rounding_fallback() {
        let values = [0.0, 0.0, 0.0];

        assert_eq!(index(&values, 1.49), 1);
        assert_eq!(index(&values, 1.5), 2);
    }

    #[test]
    fn clamps_index() {
        let values = [0.0, 0.0, 0.0];

        assert_eq!(index(&values, -5.0), 0);
        assert_eq!(index(&values, 100.0), 2);
    }

    #[test]
    fn progress_beyond_last_waypoint() {
        assert_eq!(index(&[0.0, 1.0, 2.0], 100.0), 2);
    }

    #[test]
    fn borrowed_waypoint_structs() {
        struct Waypoint {
            progress: f32,
        }

        let waypoints = [
            Waypoint { progress: 0.0 },
            Waypoint { progress: 1.0 },
            Waypoint { progress: 2.0 },
        ];

        assert_eq!(
            required_waypoint_index(
                &waypoints,
                1.00005,
                |w| w.progress,
            ),
            1
        );
    }
}
