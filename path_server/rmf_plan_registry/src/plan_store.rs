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

use ros_env::rmf_prototype_msgs::msg::Plan;
use std::collections::BTreeMap;

/// Active plans shared by the two registries, keyed by robot ID.
#[derive(Clone, Debug, Default)]
pub(crate) struct PlanStore {
    plans: BTreeMap<String, Plan>,
}

impl PlanStore {
    pub(crate) fn get(&self, robot: &str) -> Option<&Plan> {
        self.plans.get(robot)
    }

    pub(crate) fn insert(&mut self, robot: String, plan: Plan) {
        self.plans.insert(robot, plan);
    }

    pub(crate) fn remove(&mut self, robot: &str) -> Option<Plan> {
        self.plans.remove(robot)
    }

    /// Read-only access for deterministic iteration and timeline reconstruction.
    pub(crate) fn as_map(&self) -> &BTreeMap<String, Plan> {
        &self.plans
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stores_replaces_and_removes_plans_in_robot_order() {
        let mut store = PlanStore::default();
        assert!(store.get("a").is_none());
        let mut plan = Plan::default();
        plan.plan_id.plan_version = 1;
        store.insert("b".into(), plan.clone());
        store.insert("a".into(), plan.clone());
        plan.plan_id.plan_version = 2;
        store.insert("a".into(), plan);

        assert_eq!(store.get("a").unwrap().plan_id.plan_version, 2);
        assert_eq!(store.get("b").unwrap().plan_id.plan_version, 1);
        let robots: Vec<_> = store.as_map().keys().map(String::as_str).collect();
        assert_eq!(robots, vec!["a", "b"]);
        assert_eq!(store.remove("a").unwrap().plan_id.plan_version, 2);
        assert!(store.remove("a").is_none());
        assert!(store.get("b").is_some());
    }
}
