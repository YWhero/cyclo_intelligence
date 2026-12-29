# Teaching a docking target

This feature adds two optional leaf actions to Mission Design and Action Canvas.
It does not migrate existing XML or start a robot. The editor acquires and
validates observations without publishing velocity. Physical execution is
disabled by default.

## Operator workflow

1. Add **VisionDock** or **LidarDock** under Actions. Open the block,
   choose **+ New**, and name the station. Stop the base at the desired final
   pose. Set the head, arms and lift to a repeatable configuration before capture.
   The block does not command those joints.
2. Select **Capture**. Work on the frozen image or scan, not the moving preview.
   * Vision uses the rectified ZED pair to triangulate fixed texture. Select
     areas, corners, line strips or rings across the fixture. Use Ignore to
     mask people, manipulators and movable objects. These tools limit where
     descriptors are sampled. They do not fit a geometric circle or plane.
     Registration uses SIFT correspondences, PnP outlier rejection and a
     planar refinement in the base frame. Repeated or reflective patterns can
     give false matches. Test the fixture from multiple starting poses.
   * LiDAR uses the merged scan. Select exactly two long, fixed, non-parallel
     faces. A second plausible correspondence is rejected. A single wall does
     not constrain travel along the wall. This action uses laser data for
     alignment and does not check the appearance of a basket.
3. Choose **Set current as goal**. For an optional second vision view, move
   independently to a stopped approach pose 4–45 cm away with the original
   landmarks still visible. Recapture, select features, and choose **Add
   approach view**. Registration ties the new landmarks to the original goal.
   Final confirmation always requires the original view.
4. Adjust offsets in the taught base frame (+X forward, +Y left, yaw positive
   counterclockwise). Select **Validate**. The preview compares observations
   from four different sensor timestamps. Stability measures repeatability,
   not absolute physical accuracy or clearance along an entire route.
5. **Save & use target** writes a new immutable ID. Save the task too.
   **Edit / Copy** starts from an existing record. Changing parameters
   requires fresh validation. Saving or closing releases the draft. Abandoned
   drafts expire after 15 minutes and may be evicted after 16 entries.
6. To review one block separately, create a task in Action Canvas with just
   that action and select the saved target. Review it before using Run/Stop.

## Integration and limits

- The supervisor exposes `/api/docking/targets/{kind}` and
  `/api/docking/{kind}/{operation}` through the existing proxy. The BT references
  `VisionDock` or `LidarDock` with a generated `target` ID and a `timeout` of
  5–180 seconds (default 60). Do not put file paths in the ID.
- Both processes must see the same private `CYCLO_DOCKING_DIR` (default
  `/workspace/docking`). Vision records include a reference preview and
  descriptors. Treat the directory as operator data. Back it up with the
  referencing tasks. Avoid committing recordings and target files.
- SG2 topic assumptions are `/odom`, `/scan`, `/cmd_vel` (Twist), and
  `/zed/zed_node/{left,right}/{image_rect_color/compressed,camera_info}`.
  The camera preview uses the existing web video server. The optical frame
  must transform to `CYCLO_DOCK_BASE` (default `base_link`) at exposure time.
  Stereo teaching requires rectified, aligned projection matrices with a
  calibrated horizontal baseline and timestamps within 6 ms.
- Motion requires explicit deployment settings on the BT process. Leave
  `CYCLO_DOCK_MOTION` unset during review. Its opt-in value is `enabled`.
  `CYCLO_DOCK_RADIUS_M` must cover the measured swept footprint, including
  protrusions and the configured posture. No radius is assumed. The circular
  clearance check adds 65 mm. Verify scan coverage and self-returns on the
  intended platform. The block expects exclusive base control and an
  independent base watchdog. Nav2 action status checks are not a command mux.
- The Cyclo Compose service passes the two motion settings through to BT.
  Motion defaults to disabled and the radius to zero (invalid for motion).
  Rebuild the Cyclo image for the editor and package changes.
- SG2 on AI Worker `255571b` drops each command component below 0.10 in
  magnitude. Both actions request exactly 0.10 m/s or 0.10 rad/s on one axis
  at a time, correcting translation before yaw. For older targets, use
  **Edit / Copy**, explicitly accept the SG2 rates, validate, save a new
  version and save the task. Existing IDs keep their original limits.
- Each command is scheduled for at most 160 ms, shortened near the goal
  and by sensor expiry. A short step without progress can be followed by
  a full window for steering reversal. A zero command, stationary feedback
  and a fresh scan and observation are required between steps. Five steps
  without progress stop the action. The software deadline does not guarantee
  physical stopping distance or replace the base watchdog.
- The controller rejects corrections beyond 0.50 m or 0.45 rad.
  Final confirmation requires fresh observations,
  stationary odometry, at least five qualifying samples and at least 0.7 s.
  Default tolerances are 10 mm and 1 degree. Real approach reliability, braking
  distance, base deadband and timing under load require controlled hardware
  validation before deployment.

## Verification

In a sourced ROS Jazzy workspace with Python dependencies installed, run from
the repository root, with the local source paths taking precedence.

```sh
export PYTHONPATH="$PWD/orchestrator:$PWD/shared:$PWD/docker:$PYTHONPATH"
export ROBOT_CLIENT_CONFIG_DIR="$PWD/shared/shared/robot_configs"
export CYCLO_SUPERVISOR_API_REPO_MOUNT="$PWD"
export CYCLO_SUPERVISOR_API_COMPOSE_FILE="$PWD/docker/docker-compose.yml"
python3 -m pytest shared/tests orchestrator/tests/bt
python3 -m pytest docker/supervisor_api/test_docking.py docker/supervisor_api/test_app.py docker/supervisor_api/test_worker_build.py
cd orchestrator/ui
npm ci --legacy-peer-deps
CI=true npm test -- --runInBand --watchAll=false
npm run build
```

The docking tests use synthetic inputs and mocks. No production map, model,
station, credentials or ROS hardware are required.
