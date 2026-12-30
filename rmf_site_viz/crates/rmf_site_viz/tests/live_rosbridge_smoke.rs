use rmf_site_msgs::rmf_prototype_msgs::msg::{
    Destination, ParticipantList, Plan, Progress, SafeZone,
};
use roslibrust::rosbridge::{ClientHandle, ClientHandleOptions};
use std::time::Duration;

#[tokio::test]
#[ignore = "Requires live rosbridge_websocket on ws://127.0.0.1:9090"]
async fn live_rosbridge_streams_discovery_progress_plan_and_safe_zone() {
    let url =
        std::env::var("RMF_ROSBRIDGE_URL").unwrap_or_else(|_| "ws://127.0.0.1:9090".to_string());
    let opts = ClientHandleOptions::new(&url).timeout(Duration::from_secs(5));
    let client = ClientHandle::new_with_options(opts)
        .await
        .expect("Failed to connect to rosbridge_websocket");

    let disc_sub = client
        .subscribe_transient_local::<ParticipantList>("/destination/discovery")
        .await
        .expect("Failed to subscribe to /destination/discovery");
    let disc = tokio::time::timeout(Duration::from_secs(15), disc_sub.next())
        .await
        .expect("Timed out waiting for ParticipantList");
    assert!(
        !disc.participants.is_empty(),
        "Expected at least one discovered participant"
    );

    let robot = disc.participants[0].name.clone();
    println!(
        "Discovered {} participant(s); testing '{}'",
        disc.participants.len(),
        robot
    );

    let progress_sub = client
        .subscribe_transient_local::<Progress>(&format!("/{robot}/plan/progress"))
        .await
        .expect("Failed to subscribe to progress");
    let dest_sub = client
        .subscribe_transient_local::<Destination>(&format!("/{robot}/destination"))
        .await
        .expect("Failed to subscribe to destination");
    let plan_sub = client
        .subscribe_transient_local::<Plan>(&format!("/{robot}/plan"))
        .await
        .expect("Failed to subscribe to plan");
    let sz_sub = client
        .subscribe_transient_local::<SafeZone>(&format!("/{robot}/plan/safe_zone"))
        .await
        .expect("Failed to subscribe to safe_zone");

    if let Ok(dest) = tokio::time::timeout(Duration::from_secs(5), dest_sub.next()).await {
        let region = dest
            .constraints
            .regions
            .first()
            .map(|r| (&r.region.hint, &r.region.points));
        println!(
            "Destination: detour={} region={:?}",
            dest.detour_for_goal.uuid != [0u8; 16],
            region,
        );
    }

    let progress = tokio::time::timeout(Duration::from_secs(20), progress_sub.next())
        .await
        .expect("Timed out waiting for Progress");
    println!(
        "Progress: mode={} progress={:.2} pos=({:.2}, {:.2}) frame='{}'",
        progress.mode,
        progress.progress,
        progress.pose.pose.position.x,
        progress.pose.pose.position.y,
        progress.pose.header.frame_id,
    );

    let plan = tokio::time::timeout(Duration::from_secs(20), plan_sub.next())
        .await
        .expect("Timed out waiting for Plan");
    println!(
        "Plan: version={} waypoints={} first={:?} last={:?}",
        plan.plan_id.plan_version,
        plan.waypoints.len(),
        plan.waypoints.first().map(|w| w.position),
        plan.waypoints.last().map(|w| w.position),
    );
    assert!(!plan.waypoints.is_empty(), "Expected non-empty Plan");

    let sz = tokio::time::timeout(Duration::from_secs(20), sz_sub.next())
        .await
        .expect("Timed out waiting for SafeZone");
    println!(
        "SafeZone: version={} costmap={}x{} res={:.3}",
        sz.id.safe_zone_version,
        sz.costmap.metadata.size_x,
        sz.costmap.metadata.size_y,
        sz.costmap.metadata.resolution,
    );
    assert!(sz.costmap.metadata.size_x > 0 && sz.costmap.metadata.size_y > 0);
}
