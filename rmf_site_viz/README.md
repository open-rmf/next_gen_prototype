# RMF Site Live Visualizer (`rmf_site_viz`)

Standalone Bevy/WASM live visualizer for `next_gen_prototype`, built on top of
the ROS-free upstream `rmf_site` crates (`rmf_site_editor`, `rmf_site_egui`,
`rmf_site_format`, `rmf_site_picking`).

## Structure

- `crates/rmf_site_msgs`: Generates Rust message types via `roslibrust_codegen`
  directly from this repository's `rmf_prototype_msgs`, `rmf_layered_map_msgs`,
  and `rmf_next_gen_reservation_msgs`, plus standard ROS 2 interfaces fetched
  into `external/ros2_interfaces` via `vcstool`.
- `crates/rmf_site_viz`: Desktop visualizer binary and Bevy plugin subscribing
  over `rosbridge` to participant discovery, `/{robot}/plan`,
  `/{robot}/plan/progress` (pose, mode, and plan progress),
  `/{robot}/plan/safe_zone`, `/{robot}/inner/plan`, and `/{robot}/destination`.
- `crates/rmf_site_viz_web`: WASM entry point paired with `web/viz.html`.

## Running with Pixi

From anywhere inside `next_gen_prototype`, run:

```bash
pixi run zenohd       # Start the rmw_zenoh_cpp router daemon
pixi run viz          # Launch browser visualizer and rosbridge_websocket
pixi run swap_demo    # Launch the Nav2 corridor swap demo
pixi run viz-desktop  # Run native desktop visualizer
pixi run build-web    # Rebuild rmf_site_viz_web WASM bundle into web/
pixi run test-viz     # Run rmf_site_viz unit tests
```

Then choose **Visualize from Stream** in the main menu and connect to
`ws://127.0.0.1:9090` and `http://127.0.0.1:8080/site_file`.
