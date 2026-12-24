#!/usr/bin/env bash
# Build one ARM64 image from a restored workspace. Never start containers.
set -euo pipefail
if [[ $# != 3 || ! $1 =~ ^(sw|nam)$ || ! $3 =~ ^(ai_worker|cyclo_intelligence|groot)$ ]]; then
    echo 'Usage: bash backups/build.sh {sw|nam} RESTORED_DIR {ai_worker|cyclo_intelligence|groot}' >&2
    exit 2
fi
profile=$1
workspace=$(cd -- "$2" && pwd -P)
component=$3
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
for recipe in ai_worker cyclo_intelligence; do
    cmp "$here/$profile/files/rebuild/$recipe.Dockerfile" "$workspace/rebuild/$recipe.Dockerfile"
done
if [[ $component == groot ]]; then
    context="$workspace/cyclo_intelligence/cyclo_brain/policy/groot"
    recipe="$context/Dockerfile.arm64"
    test -f "$context/Isaac-GR00T/pyproject.toml"
    # Dockerfile probes this folder with find before falling back to a source build.
    mkdir -p "$context/Isaac-GR00T/scripts/deployment/orin/wheels"
else
    context="$workspace/$component"
    recipe="$workspace/rebuild/$component.Dockerfile"
fi
docker build --platform linux/arm64 --network host \
    --tag "local/1109-$profile-$component:review" --file "$recipe" "$context"
