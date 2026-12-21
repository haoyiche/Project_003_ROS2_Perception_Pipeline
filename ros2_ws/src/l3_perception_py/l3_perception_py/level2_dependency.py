import hashlib
import json
import sys
from pathlib import Path

BASELINE = "5f854126e171dbd9baaa1520577bee73c0f8c3c4"


def default_level2_root():
    return (
        Path.home()
        / ".local/share/ai_lab/level2"
        / BASELINE
    )


def load_localizer(root):
    root = Path(root).resolve()

    manifest = json.loads(
        (root / "manifest.json").read_text()
    )

    if manifest["commit"] != BASELINE:
        raise RuntimeError("LEVEL2_BASELINE_MISMATCH")

    for name, expected in manifest["files"].items():
        actual = hashlib.sha256(
            (root / name).read_bytes()
        ).hexdigest()

        if actual != expected:
            raise RuntimeError(
                f"LEVEL2_HASH_MISMATCH: {name}"
            )

    if any(
        name == "src" or name.startswith("src.")
        for name in sys.modules
    ):
        raise RuntimeError("LEVEL2_NAMESPACE_CONFLICT")

    sys.path.insert(0, str(root))

    from src.pipeline import os01_single_sample

    actual = Path(
        os01_single_sample.__file__
    ).resolve()

    expected = root / (
        "src/pipeline/os01_single_sample.py"
    )

    if actual != expected:
        raise RuntimeError("LEVEL2_IMPORT_MISMATCH")

    return os01_single_sample.localize_single_sample
