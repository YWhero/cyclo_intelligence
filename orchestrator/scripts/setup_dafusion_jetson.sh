#!/usr/bin/env bash
# Run inside cyclointelligence_sw_container. Preserve its Jetson PyTorch build.
set -euo pipefail
repo=/workspace/DA-Fusion
runtime=/workspace/dafusion-runtime
[ -d "$repo/.git" ] || git clone https://github.com/teamROBI/DA-Fusion.git "$repo"
[ -d "$runtime" ] || python3 -m venv --system-site-packages "$runtime"
[ -e "$repo/dafusion/.venv" ] || ln -s "$runtime" "$repo/dafusion/.venv"
site_dir=$($runtime/bin/python -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
echo /opt/venv/lib/python3.12/site-packages > "$site_dir/jetson.pth"
echo "$repo/dafusion" > "$site_dir/dafusion.pth"
export MAX_JOBS=2 TORCH_CUDA_ARCH_LIST=8.7 FORCE_CUDA=1 CUDA_HOME=/usr/local/cuda
"$runtime/bin/python" -m pip install "numpy<2" ninja wheel 'setuptools<81' timm einops 'scipy==1.14.1' 'scikit-image==0.24.0' 'tifffile==2024.9.20' shapely h5py imageio termcolor tqdm pycocotools fvcore iopath omegaconf hydra-core yacs matplotlib pyquaternion
third_party="$repo/dafusion/third_party/detectron2"
[ -d "$third_party/.git" ] || git clone https://github.com/facebookresearch/detectron2.git "$third_party"
"$runtime/bin/python" -m pip install --no-build-isolation -e "$third_party"
cd "$repo/dafusion/dafusion/modeling/pixel_decoder/ops"
# PyTorch >= 2.6 removed the deprecated Tensor.type() dispatch API.
"$runtime/bin/python" - <<'PYCODE'
from pathlib import Path
for path in Path('src').rglob('*'):
    if path.suffix in ('.h', '.cu', '.cpp'):
        text = path.read_text().replace('.type().is_cuda()', '.is_cuda()')
        text = text.replace('AT_DISPATCH_FLOATING_TYPES(value.type(),',
                            'AT_DISPATCH_FLOATING_TYPES(value.scalar_type(),')
        path.write_text(text)
PYCODE
"$runtime/bin/python" setup.py build install
"$runtime/bin/python" -c 'from dafusion.engine.predictor import DAFusionPredictor; print("DA-Fusion imports OK")'
bash "$(dirname "$0")/setup_dafusion_checkpoints.sh"
