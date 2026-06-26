#!/usr/bin/env bash
set -euo pipefail

OPENPI_ROOT="${OPENPI_ROOT:-/root/autodl-tmp/openpi}"
OPENPI_DATA_HOME="${OPENPI_DATA_HOME:-/root/autodl-tmp/openpi-cache}"

mkdir -p "$(dirname "$OPENPI_ROOT")" "$OPENPI_DATA_HOME" /root/autodl-tmp/openpi-checkpoints

if ! command -v uv >/dev/null 2>&1; then
  curl -LsSf https://astral.sh/uv/install.sh | sh
  export PATH="$HOME/.local/bin:$PATH"
fi

if [ ! -d "$OPENPI_ROOT/.git" ]; then
  git clone --recurse-submodules https://github.com/Physical-Intelligence/openpi.git "$OPENPI_ROOT"
else
  git -C "$OPENPI_ROOT" pull --ff-only
  git -C "$OPENPI_ROOT" submodule update --init --recursive
fi

cd "$OPENPI_ROOT"

export GIT_LFS_SKIP_SMUDGE=1
export OPENPI_DATA_HOME

uv sync
uv pip install -e .

cat <<EOF

OpenPI is ready.

Start a DROID policy server with:

  cd $OPENPI_ROOT
  export OPENPI_DATA_HOME=$OPENPI_DATA_HOME
  uv run scripts/serve_policy.py policy:checkpoint \\
    --policy.config=pi05_droid \\
    --policy.dir=gs://openpi-assets/checkpoints/pi05_droid \\
    --port=8000

From the Franka control machine, prefer SSH port forwarding:

  ssh -N -L 8000:127.0.0.1:8000 root@<AUTODL_HOST> -p <AUTODL_PORT>

EOF
