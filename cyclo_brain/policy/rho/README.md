# RHO SH5 Docker inference

The `ces` container (`cyclointelligence_sw_container`) uses this checkout.
Select **RHO SH5 Tactile** in Inference. The default checkpoint is
`/workspace/model/rho/RHO-SH5-Task905-943-Tactile-25477/checkpoint.pt`.
Task instructions accept free-form prompts and are passed unchanged to the model.
Legacy `Task905` / `Task943` aliases use the saved right/left-hand prompts.
Explicit left/right wording selects the controlled side at load; other prompts
default to the right side. Changing the controlled side requires reloading.
Unload before changing the task side. Only the selected side is commanded.
The trained input is 54 ordered joint positions, 45 raw pressures per hand,
and RGB `cam_left_head` at 1280x720. Sensor names/channels and timestamps are
validated. No pressure baseline subtraction or image overlay is applied.
Inference returns 50 absolute-radian targets at 30 Hz; the runtime executes a
25-step prefix before replanning. PyTorch/SDPA is the supported engine.

Host source: `/mnt/ssd/rho`, branch `sh5-vla-tactile`, training commit
`80969c4264b71af72eb84dac766d29b480db2220`. The local `sh5/runtime.py` uses
`torch.load(..., mmap=True)` to avoid eagerly loading optimizer tensors on Jetson.
Host checkpoint: `/mnt/ssd/models/RHO-SH5-Task905-943-Tactile-25477`.
The SW workspace model directory uses hard links to the same artifact files.
HF revision: `a71756a416dbfb9f59f8308352a6e829d3089d8b`.

From the repository root:

```sh
docker compose -f docker/docker-compose.yml build rho
docker compose -f docker/docker-compose.yml up -d rho
docker compose -f docker/docker-compose.yml logs rho
```

The image uses the existing Jetson ViTacFormer CUDA/PyTorch foundation with
RHO-specific Python dependencies. It mounts the RHO checkout and this engine;
`POLICY_BACKEND=rho` exposes `/rho/inference_command` through the common runtime.
Docker start/install/stop controls are registered in the supervisor API.

Offline verification (does not subscribe to sensors or publish commands):

```sh
docker compose -f docker/docker-compose.yml run --rm --no-deps \
  --entrypoint python -v "$PWD/cyclo_brain/policy/rho/scripts:/checks:ro" \
  rho /checks/smoke_test.py \
  /mnt/ssd/models/RHO-SH5-Task905-943-Tactile-25477/checkpoint.pt
```

Synthetic inference verifies loading, shapes and finite values, not robot task
success. Real sensor operation and powered robot rollouts require a separate run.

## Verification on this Jetson

All published SHA256SUMS entries, including the 15,944,317,841-byte checkpoint,
were verified. The UI tests passed (12 tests across three suites), the
adapter contract tests passed (6 tests), and the supervisor reported the image
as current with both services up. The read-only InferenceCommand capability
query returned `confirmed_pose_hold_v2`.

The actual checkpoint loaded strictly on Orin / CUDA 12.8 / PyTorch 2.7.0 in
44.32 seconds. Synthetic mean-state/mean-pressure inputs with a blank RGB frame
produced finite `(50, 54)` outputs for both tasks: 1.70 seconds for the first
call and 0.74 seconds for the next call. These two samples are a smoke test,
not a sustained performance benchmark or powered robot rollout.

Logs are under `/mnt/ssd/image-builds/rho-*.log`. The rebuilt UI was copied into
`cyclointelligence_sw_container`; its previous UI is backed up under
`/mnt/ssd/backups/rho-integration-20261120/sw-ui-before`.
The SW container was left stopped because another running Cyclo container
uses its UI ports. Start the intended SW stack before opening its Inference tab.

The shared **Cycle Home** control is available in Real Robot Deploy for SH5,
regardless of the selected policy engine. It first confirms inference has
stopped, then returns arms, both hands, head and lift to the recorded **Task905
start pose** from `docker/supervisor_api/vitacformer_start_profiles.json`.
Inference stays stopped until Start is clicked. Cancel Home cancels the active
controller goals. This operation does not start recording, move the mobile
base, or reconfigure the camera. Task905 and Task943 recorded start poses are also available in the Inference
Pose tab, alongside SH5 arm, hand, head and lift controls. ViTacFormer no longer
requires task preparation through the Settings panel.
