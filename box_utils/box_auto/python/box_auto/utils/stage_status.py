"""Consistent CLI status without changing processing or warning exit semantics.

A green summary means the script completed its operations, not that a mission
has passed release review. Outputs are registered only after their writers close.
"""

import os
import sys
import time
import traceback
import json
from pathlib import Path

from box_auto.utils.atomic_file import atomic_output


def emit_status(level, stage, message):
    """Keep labels readable in plain logs; allow Compose to force ANSI colors."""
    stream = sys.stderr
    force = os.environ.get("FORCE_COLOR")
    color = force != "0" if force is not None else stream.isatty()
    if os.environ.get("NO_COLOR"):
        color = False
    colors = {"SUCCESS": "32", "FAILED": "31", "WARNING": "33", "SKIPPED": "33", "INFO": "36"}
    label = f"[{level}] {stage}"
    if color:
        label = f"\033[{colors[level]}m{label}\033[0m"
    sys.stdout.flush()
    print(f"{label}: {message}", file=stream, flush=True)


class StageError(RuntimeError):
    """An expected processing failure with a meaningful CLI exit code."""

    def __init__(self, message, exit_code=1):
        super().__init__(message)
        self.exit_code = exit_code


class StageReport:
    def __init__(self, stage):
        self.stage = stage
        self.started = time.monotonic()
        self.outputs = []
        self.warnings = 0
        self.skips = 0

    def info(self, message):
        emit_status("INFO", self.stage, message)

    def output(self, path, detail=""):
        self.outputs.append(str(path))
        self.info(f"Output: {path}" + (f" ({detail})" if detail else ""))

    def warning(self, message):
        self.warnings += 1
        emit_status("WARNING", self.stage, message)

    def skipped(self, message):
        self.skips += 1
        emit_status("SKIPPED", self.stage, message)

    def summary(self, failure=None, exit_code=0):
        level = (
            "FAILED" if failure is not None else "WARNING" if self.warnings else
            "SKIPPED" if not self.outputs else "WARNING" if self.skips else "SUCCESS"
        )
        # The ledger consumes a unique per-attempt record, never colored log text.
        # Publish before the final banner so report-write failure cannot look green.
        if os.environ.get("GT_STAGE_REPORT"):
            payload = dict(
                schema_version=1, stage=self.stage, status=level, exit_code=exit_code,
                attempt_id=os.environ.get("GT_ATTEMPT_ID"), outputs=self.outputs,
                warnings=self.warnings, skipped=self.skips, error=failure,
                elapsed_seconds=time.monotonic() - self.started,
            )
            with atomic_output(Path(os.environ["GT_STAGE_REPORT"]), overwrite=False) as pending:
                pending.write_text(json.dumps(payload, indent=2) + "\n")
        counts = (
            f"outputs={len(self.outputs)}, skipped={self.skips}, warnings={self.warnings}, "
            f"elapsed={time.monotonic() - self.started:.1f}s, exit={exit_code}"
        )
        if failure is not None:
            emit_status("FAILED", self.stage, f"{failure}; {counts}")
        elif self.warnings:
            emit_status("WARNING", self.stage, f"Completed with warnings; {counts}")
        elif not self.outputs:
            emit_status("SKIPPED", self.stage, f"No new outputs; {counts}")
        elif self.skips:
            emit_status("WARNING", self.stage, f"Completed with skipped items; {counts}")
        else:
            emit_status("SUCCESS", self.stage, f"Processing completed; {counts}")


def run_stage(stage, operation):
    """Return the CLI exit code and print exactly one final stage summary.

Earlier outputs may exist after a later failure. Listing them is useful evidence;
it must never turn a partially completed stage into a green success summary.
"""
    report = StageReport(stage)
    report.info("Starting")
    failure, code = None, 0
    try:
        operation(report)
    except StageError as error:
        failure, code = str(error), error.exit_code
    except SystemExit as error:
        code = error.code if isinstance(error.code, int) else (0 if error.code is None else 1)
        if code:
            failure = f"{error}; see preceding diagnostics"
        else:
            # argparse --help exits before doing work; it is not processing success.
            emit_status("SKIPPED", stage, "Command exited without completing processing; exit=0")
            return 0
    except KeyboardInterrupt:
        failure, code = "Interrupted by user", 130
    except Exception as error:
        traceback.print_exc()
        failure, code = f"{type(error).__name__}: {error}", 1
    try:
        report.summary(failure, code)
    except Exception as error:
        code = code or 1
        emit_status("FAILED", stage, f"Could not save final status: {error}; exit={code}")
    return code
