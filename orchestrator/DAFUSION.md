DA-Fusion Record preview
========================

Official code: https://github.com/teamROBI/DA-Fusion
Imported revision: c5bf9e0395c11ed1c2fbb2b88e7d0589a90df570
Persistent container checkout: `/workspace/DA-Fusion`.

Inside the SW container, run `bash /root/ros2_ws/src/cyclo_intelligence/orchestrator/scripts/setup_dafusion_jetson.sh`
to build the isolated `/workspace/dafusion-runtime` environment against the existing
Jetson PyTorch and CUDA toolkit. Upstream's installer pins desktop PyTorch and Python
3.10; this integration uses Python 3.12 for ROS Jazzy compatibility. The setup
script updates the CUDA op's deprecated Tensor.type() dispatch calls for PyTorch 2.7.

The setup script also calls `scripts/setup_dafusion_checkpoints.sh`. This downloads
the official Mask2Former Swin-L COCO instance checkpoint, verifies its published
MD5 prefix, and runs upstream `tools/remap_coco_init.py` to create:

- `/workspace/DA-Fusion/data/checkpoints/mask2former/model_final_e5f453.pkl`
- `/workspace/DA-Fusion/data/checkpoints/mask2former/dafusion_swinL_dualinit.pkl`

The remapped checkpoint initializes both Swin branches and the compatible decoder
weights. Fusion layers and the class-agnostic query/class heads still need training
on UOAIS-Sim; upstream's remapping script deliberately drops COCO query/class heads.
The stage-1 config already points at this remapped initialization file. Training
data belongs at `/workspace/DA-Fusion/data/UOIS/UOAIS-Sim`; it is currently absent.

The Record tab for SH5 shows the head RGB-D segmentation stream next to depth.
The node synchronizes rectified RGB and registered depth (80 ms maximum skew),
converts ZED meters to the predictor's millimeters, scales the live camera
intrinsics, and draws masks with confidence >= 0.5. Inference is requested only
while the overlay has a subscriber. It is display-only and sends no robot commands.

A trained checkpoint is required at `/workspace/model/dafusion/model_final.pth`.
At integration time the official repository had no release assets or trained-weight
link, and no local DA-Fusion checkpoint was found. The preview explicitly displays
this requirement instead of producing masks from random or unrelated weights.
It retries model initialization every 15 seconds after a checkpoint is placed.

Optional environment variables: `DAFUSION_WEIGHTS`, `DAFUSION_CONFIG`,
`DAFUSION_REPO`, `DAFUSION_PYTHON`. The checkpoint must match its config; the default
is `dafusion/configs/dafusion_rgbd_uoais_stage2.yaml`.

The orchestrator launch starts `python -m orchestrator.dafusion_preview` using the
isolated runtime. The output JPEG topic is `/preview/dafusion/image/compressed`,
served by web_video_server at `/stream?type=ros_compressed&topic=/preview/dafusion/image`.
Model inference and segmentation quality require validation with trained weights.

Verified on the SW container: Detectron2 and DA-Fusion predictor imports, CUDA
attention output against the PyTorch reference, synchronized live 672x376 RGB-D
plus calibration, two Python helper tests, four UI preview tests, production UI
build, and JPEG delivery through web_video_server. The UI build was deployed to
nginx; the running preview currently reports the missing checkpoint. Dependency
versions are saved at `/workspace/dafusion-runtime-requirements.txt`.

COCO initialization is now downloaded and verified (MD5
`e5f453443dd63710788949acb375ed91`). Upstream remapping produced 1,003 checkpoint
tensors. Loading into the 460,904,017-parameter stage-1 model verified both Swin
stems against the checkpoint. The COCO loss buffer `criterion.empty_weight` is
correctly skipped because the target is class-agnostic; 299 model state entries
are absent from initialization and require initialization/training. The detailed
check is saved at `/workspace/dafusion-init-verification.json`. Upstream's expected
`dafusion/.venv` points at the Jetson runtime. Record now displays
“COCO init ready; DA-Fusion training required”.
