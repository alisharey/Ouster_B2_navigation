#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

mapfile -t shell_files < <(find "$ROOT" -type f -name '*.sh' \
  -not -path '*/tools/*' -not -path '*/build/*' -not -path '*/install/*')
for file in "${shell_files[@]}"; do
  bash -n "$file"
done

python3 - "$ROOT" <<'PY'
import ast
import pathlib
import sys
import xml.etree.ElementTree as et

import yaml

root = pathlib.Path(sys.argv[1])
for path in sorted((root / "b2_ouster_nav").rglob("*.py")):
    ast.parse(path.read_text(encoding="utf-8"), filename=str(path))

for path in sorted((root / "b2_ouster_nav" / "config").glob("*.yaml")):
    with path.open(encoding="utf-8") as stream:
        yaml.safe_load(stream)

et.parse(root / "b2_ouster_nav" / "package.xml")

nav = yaml.safe_load((root / "b2_ouster_nav" / "config" / "nav2.yaml").read_text())
controller = nav["controller_server"]["ros__parameters"]["FollowPath"]
assert controller["plugin"] == "nav2_mppi_controller::MPPIController"
assert controller["motion_model"] == "Omni"

required = [
    "setup/install_dependencies.sh",
    "b2_ouster_nav/scripts/record_map.sh",
    "b2_ouster_nav/scripts/start_navigation.sh",
    "b2_ouster_nav/scripts/status.sh",
    "b2_ouster_nav/scripts/stop_navigation.sh",
]
for relative in required:
    assert (root / relative).is_file(), relative
PY

echo "Release validation passed."
