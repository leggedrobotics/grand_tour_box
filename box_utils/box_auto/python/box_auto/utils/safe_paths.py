"""Path checks shared by the mission registry and the processing tools (no ledger code): absolute paths without '..'
and without symlinked components, and the error they raise."""
from pathlib import Path


class SafetyError(RuntimeError):
    pass


def safe_path(value):
    path = Path(value).expanduser()
    if not path.is_absolute() or ".." in path.parts:
        raise SafetyError(f"Use an absolute path without '..': {path}")
    # Reject aliases, including symlinked ancestors, before any writable path is used.
    for component in [*reversed(path.parents), path]:
        if component.is_symlink():
            raise SafetyError(f"Symlink paths are not supported: {component}")
    return path
