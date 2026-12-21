#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
L2="${L2_ROOT:-$ROOT/../Project_002_RGBD_Object_Localizer}"

python3 -B - "$L2" <<'PY'
from pathlib import Path
import hashlib
import json
import subprocess
import sys
import tempfile
import shutil

base = "5f854126e171dbd9baaa1520577bee73c0f8c3c4"
repo = sys.argv[1]

root = (
    Path.home()
    / ".local/share/ai_lab/level2"
    / base
)

files = [
    "src/geometry/dbscan.py",
    "src/geometry/cluster_localization.py",
    "src/geometry/mask_to_pointcloud.py",
    "src/geometry/pointcloud_filter.py",
    "src/geometry/pointcloud_statistics.py",
    "src/pipeline/os01_single_sample.py",
]

contents = {}

for name in files:
    contents[name] = subprocess.check_output([
        "git", "-C", repo, "show",
        f"{base}:{name}",
    ])

# Explicit package boundaries for this isolated dependency.
for name in (
    "src/__init__.py",
    "src/geometry/__init__.py",
    "src/pipeline/__init__.py",
):
    contents[name] = b""

manifest = {
    "commit": base,
    "files": {
        name: hashlib.sha256(data).hexdigest()
        for name, data in contents.items()
    },
}

if not root.exists():
    root.parent.mkdir(parents=True, exist_ok=True)

    tmp = Path(tempfile.mkdtemp(
        prefix="prepare_",
        dir=root.parent,
    ))

    try:
        for name, data in contents.items():
            target = tmp / name
            target.parent.mkdir(
                parents=True, exist_ok=True
            )
            target.write_bytes(data)

        (tmp / "manifest.json").write_text(
            json.dumps(manifest, indent=2) + "\n"
        )

        tmp.rename(root)

    finally:
        if tmp.exists():
            shutil.rmtree(tmp)

# Never silently overwrite an existing snapshot.
assert json.loads(
    (root / "manifest.json").read_text()
) == manifest

for name, expected in manifest["files"].items():
    actual = hashlib.sha256(
        (root / name).read_bytes()
    ).hexdigest()

    if actual != expected:
        raise RuntimeError(
            f"DEPENDENCY_HASH_MISMATCH: {name}"
        )

print("LEVEL2_RUNTIME_ROOT=", root)
print("LEVEL2_BASELINE_SHA=", base)
print("LEVEL2_ALGORITHM_FILES=", len(files))
print("LEVEL2_RUNTIME_PREPARE_PASS")
PY
