/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */

use roslibrust_codegen::find_and_generate_ros_messages_without_ros_package_path;
use std::fs;
use std::path::PathBuf;
use std::process::{Command, Stdio};

fn main() {
    let manifest_dir = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap());
    let viz_workspace_dir = manifest_dir.join("../..");
    let repo_root = viz_workspace_dir.join("..");

    // Custom Open-RMF messages live directly in the next_gen_prototype repository
    let prototype_msgs_dir = repo_root.join("rmf_prototype_msgs");
    let layered_map_msgs_dir = repo_root.join("rmf_layered_map_msgs");
    let reservation_msgs_dir = repo_root.join("rmf_next_gen_reservation_msgs");

    for dir in [
        &prototype_msgs_dir,
        &layered_map_msgs_dir,
        &reservation_msgs_dir,
    ] {
        if !dir.exists() {
            panic!("Missing message package directory at '{}'.", dir.display());
        }
    }

    // Fetch standard ROS 2 messages via vcstool
    let ros2_interfaces_dir = viz_workspace_dir.join("external/ros2_interfaces");
    let repos_file_path = viz_workspace_dir.join("ros2_interfaces.repos");

    if !ros2_interfaces_dir.join("common_interfaces").exists() {
        println!(
            "cargo:warning=Standard ROS 2 messages not found. Automatically running 'vcs import'..."
        );

        fs::create_dir_all(&ros2_interfaces_dir).unwrap();

        let repos_file =
            fs::File::open(&repos_file_path).expect("Failed to open ros2_interfaces.repos file");

        let status = Command::new("vcs")
            .arg("import")
            .arg(&ros2_interfaces_dir)
            .stdin(Stdio::from(repos_file))
            .status()
            .expect("Failed to execute 'vcs' command. Please ensure vcstool is installed.");

        if !status.success() {
            panic!("'vcs import' failed to download the standard ROS 2 messages.");
        }
    }

    // Define search paths to .msg files
    let search_paths = vec![
        // Custom Open-RMF Messages
        prototype_msgs_dir,
        layered_map_msgs_dir,
        reservation_msgs_dir,
        // Standard ROS 2 Messages
        ros2_interfaces_dir.join("common_interfaces/nav_msgs"),
        ros2_interfaces_dir.join("common_interfaces/geometry_msgs"),
        ros2_interfaces_dir.join("common_interfaces/std_msgs"),
        ros2_interfaces_dir.join("common_interfaces/actionlib_msgs"),
        ros2_interfaces_dir.join("rcl_interfaces/builtin_interfaces"),
        ros2_interfaces_dir.join("unique_identifier_msgs"),
        ros2_interfaces_dir.join("navigation2/nav2_msgs"),
        ros2_interfaces_dir.join("geographic_info/geographic_msgs"),
    ];

    let (source, dependent_paths) =
        find_and_generate_ros_messages_without_ros_package_path(search_paths)
            .expect("Failed to generate ROS messages from .msg files");

    let out_dir = std::env::var("OUT_DIR").unwrap();
    let dest_path = PathBuf::from(out_dir).join("messages.rs");
    std::fs::write(&dest_path, source.to_string()).unwrap();

    println!("cargo:rerun-if-changed={}", repos_file_path.display());

    for path in &dependent_paths {
        println!("cargo:rerun-if-changed={}", path.display());
    }
}
