# Cyclo Intelligence

Cyclo Intelligence is a Physical AI platform for data recording, dataset
conversion, policy training, inference, and robot execution with AI Worker.
For detailed usage instructions, please refer to the documentation below.
  - [Documentation for AI Worker Imitation Learning](https://docs.robotis.com/docs/systems/aiworker/imitation_learning/)
  - [GR00T time-to-goal in ArmStateGate](#gr00t-time-to-goal-in-armstategate)

To install Cyclo Intelligence:

```bash
curl -fsSL https://raw.githubusercontent.com/ROBOTIS-GIT/cyclo_intelligence/main/install.sh | bash
```

On ROBOTIS robot PCs whose host name starts with `ffw`, the installer places
the checkout under `/mnt/ssd/cyclo_intelligence` and bind-mounts it at
`~/cyclo_intelligence`. On other PCs, it installs directly under
`~/cyclo_intelligence`.

To learn more about the ROS 2 packages for the AI Worker, visit:
  - [AI Worker ROS 2 Packages](https://github.com/ROBOTIS-GIT/ai_worker)

To explore our open-source platforms in a simulation environment, visit:
  - [Simulation Models](https://github.com/ROBOTIS-GIT/robotis_mujoco_menagerie)

For usage instructions and demonstrations of the AI Worker, check out:
  - [Tutorial Videos](https://www.youtube.com/@ROBOTISOpenSourceTeam)

To access datasets and pre-trained models for our open-source platforms, see:
  - [AI Models & Datasets](https://huggingface.co/ROBOTIS)

To use Docker images for running Cyclo Intelligence, visit:
  - [Docker Images](https://hub.docker.com/u/robotis)
  - [Source-mounted development and applying code changes](docker/README.md)

## GR00T time-to-goal in ArmStateGate

A GR00T N1.7 policy can learn to predict how many frames remain until a task
finishes. Cyclo converts this prediction to seconds. A behavior tree can then
advance once the estimate stays at or below a threshold. Existing gates keep
their joint and gripper checks by default.

**Already trained a checkpoint?** [Run the policy and gate](#run-the-policy-and-gate)
with a clean Cyclo checkout. The PyTorch worker loads this recipe's query and
decoder from the checkpoint. No changes to the deployed Isaac-GR00T submodule
or robot-specific extensions are required. A stock checkpoint without TTG
continues to support ordinary inference and joint gates.

<details>
<summary><strong>Train a TTG head on standard GR00T N1.7</strong></summary>

### Prepare demonstrations

Use successful, single-task episodes at one fixed frame rate. Trim each episode
to the first frame where the task is complete and update its metadata length.
Reserve whole episodes for validation. For observation `i` (zero-based) in
an episode of `N` frames, the target is `N - 1 - i`. At 30 Hz, a 121-frame
episode starts at 4 seconds and ends at zero. Only the training loss sees
this label.

Use a separate training checkout. Start at the Cyclo repository root. These steps
target the pinned Isaac-GR00T revision `e81d02b5`. Follow its README for GPU
prerequisites and set up Hugging Face access to the base model and backbone.
The example uses a discrete GPU, `uv` and a LeRobot v2.x dataset copy.

```bash
export CYCLO="$PWD"
git submodule update --init -- cyclo_brain/policy/groot/Isaac-GR00T
git clone --no-hardlinks cyclo_brain/policy/groot/Isaac-GR00T ../groot-ttg-training
cd ../groot-ttg-training
git checkout --detach e81d02b5
uv sync --python 3.10
export DATA=/absolute/path/to/training-dataset
export ROBOT=examples/CYCLO/ffw_sg2_rev1
```

The example uses the provided SG2 mapping for RGB images, language, robot
state and actions. Check the camera names and 22-element state/action order
in `$ROBOT/README.md`, then run
`cp "$ROBOT/modality.json" "$DATA/meta/modality.json"` on your dataset copy.
Use the same mapping for validation. For another setup, use a
matching modality file and Python config registered as `NEW_EMBODIMENT`.
The following edits are relative to `Isaac-GR00T/`.

### Label the current observation

For consecutive action offsets starting at zero, enable
`config.data.allow_padding = True` before `run(config)` in
`gr00t/experiment/launch_finetune.py`. In
`gr00t/data/dataset/sharded_single_step_dataset.py`, add
`if self.allow_padding: return original_length` after computing `original_length`
in `get_effective_episode_length`. With the example's 16 action steps, the
default sampler skips the final 15 observations, including the goal.

In `get_datapoint`, replace `return self.processor(messages)` with the following.
The existing collator stacks labels to `[B, 1]`. The mask excludes padded actions.

```python
sample = self.processor(messages)
remaining = len(episode_data) - 1 - step_index
sample["time_to_goal"] = np.array([remaining], dtype=np.int64)
sample["action_mask"][remaining + 1:] = 0
return sample
```

### Add a query and regression head

Add `use_ttg: bool = False` to `Gr00tN1d7Config` in
`gr00t/configs/model/gr00t_n1d7.py`. In `gr00t/model/gr00t_n1d7/gr00t_n1d7.py`,
add this method to `Gr00tN1d7ActionHead` and call `self.enable_ttg()` at the
end of its constructor when `config.use_ttg` is true. This recreates the
layers when loading a trained checkpoint.

```python
def enable_ttg(self):
    self.config.use_ttg = True
    self.ttg_token = nn.Parameter(torch.empty(1, 1, self.input_embedding_dim))
    nn.init.normal_(self.ttg_token, std=0.02)
    self.ttg_decoder = nn.Sequential(nn.LayerNorm(self.hidden_size), nn.Linear(self.hidden_size, 1))
```

For the first fine-tune, load the base weights before creating the new layers.
In `gr00t/model/gr00t_n1d7/setup.py`, insert this in
`Gr00tN1d7Pipeline._create_model` immediately before the model config is logged,
after the existing checkpoint checks and before the optimizer is built.

```python
if not model.config.use_ttg:
    model.action_head.enable_ttg()
```

Back in `Gr00tN1d7ActionHead`, insert the following immediately after **both**
`sa_embs = torch.cat(...)` lines, in `forward` and inside the denoising loop in
`get_action_with_features`. Keep the action decoder's existing last-step slices.

```python
if self.config.use_ttg:
    query = self.ttg_token.to(sa_embs).expand(sa_embs.size(0), -1, -1)
    sa_embs = torch.cat((query, sa_embs), dim=1)
```

In `forward`, add the auxiliary loss after computing the masked flow loss
`loss` and before returning it. The worker expects the exact query position,
LayerNorm + Linear head and 1,000-frame scale shown here.

```python
if self.config.use_ttg:
    pred_ttg = self.ttg_decoder(model_output[:, 0]).float()
    target = action_input["time_to_goal"].float() / 1000.0
    loss = loss + 0.1 * F.smooth_l1_loss(pred_ttg, target, beta=0.1)
```

### Return predictions in the training checkout

These two edits let the **training copy** report TTG for evaluation. Cyclo
implements this readout in the worker. In `get_action_with_features`, change the final `return BatchFeature(...)`
to `result = BatchFeature(...)`, keeping all existing fields. Append this
after constructing `result`, outside the loop, to read the final step's query.

```python
if self.config.use_ttg:
    pred_ttg = self.ttg_decoder(model_output[:, 0]).float()
    result["ttg_pred"] = (pred_ttg * 1000.0).clamp_min(0)
return result
```

In `gr00t/policy/gr00t_policy.py`, replace `return casted_action, {}` in
`Gr00tPolicy._get_action`. The action dictionary stays unchanged.

```python
info = {}
if "ttg_pred" in model_pred:
    info["time_to_goal"] = model_pred["ttg_pred"].float().cpu().numpy()
    info["time_to_goal_unit"] = "frames"
return casted_action, info
```

### Fine-tune and validate

The setup change enables TTG on every fine-tune in this copy of Isaac-GR00T.
Run from its root. For a first check, use a separate
output directory with `--max-steps 1 --save-steps 1 --global-batch-size 1`.
Confirm a finite loss and gradients on the token and decoder. Then tune the
batch size, step count and learning rate for your dataset and GPU.

```bash
CUDA_VISIBLE_DEVICES=0 uv run python gr00t/experiment/launch_finetune.py \
  --base-model-path nvidia/GR00T-N1.7-3B --embodiment-tag NEW_EMBODIMENT \
  --dataset-path "$DATA" --modality-config-path "$ROBOT/ffw_sg2_rev1_config.py" \
  --num-gpus 1 --global-batch-size 4 --dataloader-num-workers 2 \
  --max-steps 2000 --save-steps 500 --learning-rate 0.0001 \
  --output-dir "$CYCLO/docker/workspace/model/groot/ttg"
```

### Check inference before connecting a robot

Load a complete checkpoint with its processor. Verify that `config.json`
contains `"use_ttg": true` and the TTG weights load without missing keys.
This example prints predicted and target frames for a held-out episode.

```bash
export VAL=/absolute/path/to/validation-dataset
export CKPT="$CYCLO/docker/workspace/model/groot/ttg/checkpoint-2000"
uv run python - <<'PY'
import os
import numpy as np
from gr00t.data.dataset.lerobot_episode_loader import LeRobotEpisodeLoader
from gr00t.data.dataset.sharded_single_step_dataset import extract_step_data
from gr00t.policy.gr00t_policy import Gr00tPolicy

policy = Gr00tPolicy("NEW_EMBODIMENT", os.environ["CKPT"], device="cuda")
cfg = policy.get_modality_config()
episode = LeRobotEpisodeLoader(os.environ["VAL"], cfg)[0]
inputs = {k: cfg[k] for k in ("video", "state", "language")}
for i in (0, len(episode) // 2, len(episode) - 1):
    step = extract_step_data(episode, i, inputs, policy.embodiment_tag)
    _, info = policy.get_action({
        "video": {k: np.stack(v)[None] for k, v in step.images.items()},
        "state": {k: v[None] for k, v in step.states.items()},
        "language": {policy.language_key: [[step.text]]},
    })
    frames = info["time_to_goal"]
    assert info["time_to_goal_unit"] == "frames" and frames.shape == (1, 1)
    assert np.isfinite(frames.item()) and frames.item() >= 0
    print(i, frames.item(), len(episode) - 1 - i)
PY
```

For evaluation, iterate over all frames and episodes. Divide absolute frame
errors by the dataset FPS to measure error in seconds. Check for premature
transitions before choosing a threshold.

</details>

### Run the policy and gate

Use a clean checkout of this branch on the deployment host. Copy the complete
checkpoint directory (including its processor and normalization statistics)
to `docker/workspace/model/groot/ttg/checkpoint-2000/`. Adjust the XML path
if your directory name differs. The supported format is standard N1.7 with
`"use_ttg": true` in `config.json`, and these extra weights in
`model.safetensors` or standard Hugging Face safetensors shards:

- `action_head.ttg_token` shaped `[1, 1, input_embedding_dim]`
- `action_head.ttg_decoder.0.{weight,bias}` for LayerNorm
- `action_head.ttg_decoder.1.{weight,bias}` for a scalar linear projection

The stock loader may report these keys as unused. Cyclo separately loads
and checks all five tensors before connecting to the robot. It prepends the
query at each denoising step and decodes the final query into frames.
Use **PyTorch** for this layout. Existing TensorRT engines have a different
sequence length. A missing or incompatible head fails LOAD.

With inference stopped, run from the Cyclo root on the deployment host:

```bash
git submodule update --init -- cyclo_brain/policy/groot/Isaac-GR00T
./docker/container.sh start --build
./docker/container.sh start-groot --build
```

Select **ArmStateGate → condition_mode → ttg** in the editor or load this
tree. Start in simulation with matching camera and state observations, a
trained instruction and the correct checkpoint. Set `inference_hz` to the FPS
used for labels. At 30 Hz, 30 frames means 1 second regardless of `control_hz`
or how often the model runs.

```xml
<root BTCPP_format="4" main_tree_to_execute="Main">
  <BehaviorTree ID="Main">
    <Sequence>
      <SendCommand target="INFERENCE" command="LOAD" model="groot:n17"
                   policy_path="/workspace/model/groot/ttg/checkpoint-2000"
                   task_instruction="Place the object in the tray"
                   inference_mode="simulation" acceleration_mode="pytorch"
                   inference_hz="30" control_hz="100"/>
      <SendCommand target="INFERENCE" command="RESUME"
                   task_instruction="Place the object in the tray"/>
      <ArmStateGate condition_mode="ttg" ttg_threshold_sec="1"
                    start_delay_sec="0" hold_sec="0.5"
                    feedback_timeout_sec="3" timeout_sec="60"/>
      <SendCommand target="INFERENCE" command="STOP"/>
    </Sequence>
  </BehaviorTree>
</root>
```

Run `ros2 topic echo /groot/ttg` in the same ROS 2 domain. The runtime publishes
JSON in `std_msgs/msg/String` for accepted GR00T action chunks.
Check `available`, `frames`, `dataset_fps` and `seconds`. Keep clocks synchronized
and use a single publisher. The example advances to `STOP` after fresh estimates
stay at or below 1 second for at least 0.5 seconds. A low estimate alone
cannot confirm physical task success.

| Setting | Default | Behavior in TTG mode |
| --- | ---: | --- |
| `ttg_threshold_sec` | 1 | Maximum qualifying prediction in seconds. |
| `start_delay_sec` | 0 | Ignore predictions during this initial delay. |
| `hold_sec` | 0.5 | Minimum span of consecutive qualifying samples. Zero accepts one sample. |
| `feedback_timeout_sec` | 3 | Positive limit for the first valid sample after the delay, sample age and gaps. |
| `timeout_sec` | 0 | Overall deadline including the delay. Zero disables this deadline. A positive value must exceed delay plus hold. |

A higher prediction, invalid data, a gap or a task change resets the hold.
After a valid prediction, lost feedback can leave the gate waiting indefinitely
when `timeout_sec` is zero. Use a positive deadline for unattended sequences.
Stock GR00T returns empty policy info. Cyclo reports `supported: false` and
the TTG gate fails on its next tick, even during the delay.
Missing initial feedback also fails the gate after the delay and feedback
timeout. On failure, Cyclo requests `STOP_INFERENCE` once because the sequence
skips its final `STOP`. Check the runtime for confirmation of the pause.
