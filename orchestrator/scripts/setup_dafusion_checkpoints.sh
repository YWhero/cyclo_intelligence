#!/usr/bin/env bash
# Official DA-Fusion COCO initialization, for subsequent RGB-D training.
set -euo pipefail
repo=${DAFUSION_REPO:-/workspace/DA-Fusion}
runtime=${DAFUSION_PYTHON:-/workspace/dafusion-runtime/bin/python}
checkpoints="$repo/data/checkpoints/mask2former"
mkdir -p "$checkpoints" "$repo/data/checkpoints/dafusion" "$repo/data/UOIS"
checkpoint="$checkpoints/model_final_e5f453.pkl"
url=https://dl.fbaipublicfiles.com/maskformer/mask2former/coco/instance/maskformer2_swin_large_IN21k_384_bs16_100ep/model_final_e5f453.pkl
if [ ! -f "$checkpoint" ]; then
    curl --fail --location --retry 3 --connect-timeout 20 "$url" -o "$checkpoint.part"
    mv "$checkpoint.part" "$checkpoint"
fi
"$runtime" - "$checkpoint" <<'PY'
import hashlib
import sys
with open(sys.argv[1], 'rb') as handle:
    digest = hashlib.file_digest(handle, 'md5').hexdigest()
if not digest.startswith('e5f453'):
    raise SystemExit(f'Official checkpoint MD5 prefix mismatch: {digest}')
print(f'Official COCO initialization verified: MD5 {digest}')
PY
"$runtime" "$repo/dafusion/tools/remap_coco_init.py" \
    --src "$checkpoint" --dst "$checkpoints/dafusion_swinL_dualinit.pkl.part"
mv "$checkpoints/dafusion_swinL_dualinit.pkl.part" "$checkpoints/dafusion_swinL_dualinit.pkl"
echo "DA-Fusion initialization prepared. RGB-D fusion training is still required."
