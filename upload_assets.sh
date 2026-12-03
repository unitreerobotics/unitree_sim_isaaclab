#!/bin/bash
# Upload ./assets file by file to the HuggingFace dataset unitreerobotics/unitree_sim_isaaclab_usds (folder assets/).
# Unchanged files are skipped by the Hub, so only new / modified files are transferred.
#
#   HF_TOKEN=hf_xxx bash upload_assets.sh                 # log in with this token, upload all of ./assets
#   bash upload_assets.sh scenes/kitchen objects/drawers   # only these folders / files (paths below assets/),
#                                                          # with the token already stored by `hf auth login`
#   bash upload_assets.sh -m "Add kitchen scene" scenes/kitchen
#
# The token needs write access to the unitreerobotics organization (fine-grained token: Org permissions ->
# unitreerobotics -> write). Never put the token into this file: it is part of the git repository.
# Local caches (assets/robots/.urdf_cache, .cache) and temporary test folders (*_test/) are not uploaded. The dataset is public.

set -e
set -o pipefail

REPO_ID="unitreerobotics/unitree_sim_isaaclab_usds"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ASSETS="$SCRIPT_DIR/assets"
MESSAGE="Update assets"

if [ "$1" = "-m" ]; then
    MESSAGE="$2"
    shift 2
fi

# login / upload must go to huggingface.co itself: a mirror (HF_ENDPOINT, e.g. hf-mirror.com) is read-only
unset HF_ENDPOINT
# httpx needs the socksio package for a SOCKS proxy; fall back to the HTTP(S) proxy if it is missing
case "${ALL_PROXY:-${all_proxy:-}}" in
    socks*)
        if ! python -c "import socksio" >/dev/null 2>&1 && [ -n "${https_proxy:-${HTTPS_PROXY:-}}" ]; then
            unset ALL_PROXY all_proxy
        fi
        ;;
esac

command -v hf >/dev/null 2>&1 || { echo "Error: 'hf' not found (pip install -U huggingface_hub)" >&2; exit 1; }
[ -d "$ASSETS" ] || { echo "Error: $ASSETS does not exist" >&2; exit 1; }

if [ -n "${HF_TOKEN:-}" ]; then
    # stores the token like `hf auth login` (it is not echoed)
    hf auth login --token "$HF_TOKEN" --force 2>&1 | grep -v "hf_" || true
fi
USER_NAME=$(hf auth whoami 2>/dev/null | head -1) || true
if [ -z "$USER_NAME" ] || echo "$USER_NAME" | grep -qi "not logged\|invalid"; then
    echo "Error: not logged in to HuggingFace. Run: HF_TOKEN=hf_xxx bash upload_assets.sh ..." >&2
    exit 1
fi
echo "Logged in as: $USER_NAME"

EXCLUDES=(--exclude "robots/.urdf_cache/*" --exclude ".cache/*" --exclude "*/.cache/*" --exclude "*_test/*")

upload() {  # $1 local path, $2 path in the repo
    echo "Uploading $1 -> $REPO_ID:$2"
    hf upload "$REPO_ID" "$1" "$2" --repo-type dataset --commit-message "$MESSAGE" "${EXCLUDES[@]}"
}

if [ $# -eq 0 ]; then
    upload "$ASSETS" assets
else
    for p in "$@"; do
        p="${p#assets/}"
        p="${p%/}"
        [ -e "$ASSETS/$p" ] || { echo "Error: $ASSETS/$p does not exist" >&2; exit 1; }
        upload "$ASSETS/$p" "assets/$p"
    done
fi
echo "✅ Upload finished: https://huggingface.co/datasets/$REPO_ID/tree/main/assets"

