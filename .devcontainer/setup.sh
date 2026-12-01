#!/bin/bash
set -e # Exit immediately if any command fails

echo "=== Installing System Dependencies ==="
apt-get update && apt-get install -y universal-ctags bubblewrap

echo "=== Generating Ctags ==="
./scripts/regenerate_ctags.sh

echo "=== Installing Claude Code ==="
curl -fsSL https://claude.ai/install.sh | bash

echo "=== Installing OpenAI Codex ==="
curl -fsSL https://chatgpt.com/codex/install.sh | sh

echo "=== Installing Rust Token Killer ==="
curl -fsSL https://raw.githubusercontent.com/rtk-ai/rtk/refs/heads/master/install.sh | BINDIR=/usr/local/bin sh

echo "=== Registering RTK Claude/Codex Hook ==="
rtk init -g --auto-patch #--claude
rtk init -g --codex

echo "=== Installing Python Dependencies ==="
pip3 install --break-system-packages uv
uv tool install "headroom-ai[all]"

echo "=== Configuring Headroom ==="
headroom init -g claude
headroom init -g codex

# Patch the Headroom configuration to require OpenAI authentication
uv run --no-project --with tomlkit python -c "
from pathlib import Path
import tomlkit

path = Path('/root/.codex/config.toml')
config = tomlkit.parse(path.read_text())
config['model_providers']['headroom']['requires_openai_auth'] = True
path.write_text(tomlkit.dumps(config))

print('Headroom: OAuth configuration patched successfully')
"

echo "=== Configuring Workspace Aliases ==="
if ! grep -q "aliases.sh" ~/.bashrc; then
    echo 'source /workspace/.devcontainer/aliases.sh' >> ~/.bashrc
fi

echo "=== Setup Complete! ==="
