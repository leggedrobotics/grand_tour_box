"""Refuse to process inside RAW data.

Processing scripts write next to their inputs, and some rename, move or delete them (merge_mission), so they may only
run on a working copy. The RAW roots are the ledger configuration's raw_root and protected_roots
(compose/ledger.local.json) plus $GRANDTOUR_PROTECTED_ROOTS (paths separated by os.pathsep). Inside a RAW root only the
ledger's own folders and the scratch folder are allowed. Symlinks are resolved first, so a link into RAW is RAW.
"""
import json
import os
from pathlib import Path

LEDGER_CONFIG = Path(__file__).resolve().parents[3] / "compose" / "ledger.local.json"
ENV = "GRANDTOUR_PROTECTED_ROOTS"
ALLOWED = ("processing_work", "processing_ledger", "merged/_claude_scratch")  # relative to a RAW root


def protected_roots(config_path=LEDGER_CONFIG, environ=None):
    environ = os.environ if environ is None else environ
    roots = [path for path in environ.get(ENV, "").split(os.pathsep) if path]
    try:
        config = json.loads(Path(config_path).read_text())
    except (OSError, ValueError):
        config = {}
    roots += ([config["raw_root"]] if config.get("raw_root") else []) + list(config.get("protected_roots") or [])
    return [Path(os.path.realpath(os.path.expanduser(root))) for root in roots]


def require_not_raw(path, roots=None):
    """Return path unchanged, or stop the script when it lies in RAW data."""
    real = Path(os.path.realpath(path))
    for root in protected_roots() if roots is None else roots:
        if real != root and root not in real.parents:
            continue
        inside = real.relative_to(root)
        if any(inside == Path(allowed) or Path(allowed) in inside.parents for allowed in ALLOWED):
            return path
        raise SystemExit(f"Refusing to process inside RAW data: {path} is in {root}. Process a working copy "
                         f"(the ledger's {ALLOWED[0]}/) instead.")
    return path
