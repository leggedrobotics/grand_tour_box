#!/usr/bin/env python3
"""Prepare a GrandTour release locally; upload only with an explicit mission UUID."""

import argparse
import json
import os
from pathlib import Path

from box_auto.utils.dataset_settings import load_dataset_settings, resolve_dataset_config
from box_auto.utils.release_export import export_release, load_release_config, plan_release


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True, help="Reviewed local mission release YAML")
    parser.add_argument("--mission-data", type=Path, default=Path(os.environ.get("MISSION_DATA", "/tmp_disk")))
    parser.add_argument("--dataset-config", type=Path, help="High-level robot/radar settings")
    parser.add_argument("--output-directory", type=Path, help="New release directory; existing outputs are preserved")
    parser.add_argument("--outputs", nargs="+", help="Explicit subset of this mission's configured output bag names")
    parser.add_argument("--camera-review", type=Path, help="Hash-bound review manifest for anonymized image inputs")
    parser.add_argument("--plan", action="store_true", help="Report required inputs and blockers without writing bags")
    parser.add_argument(
        "--upload-mission-id", help="Explicit Kleinkram destination UUID; upload follows successful export"
    )
    args = parser.parse_args(argv)
    if args.plan and args.upload_mission_id:
        parser.error("--plan cannot upload")
    if not args.plan and args.output_directory is None:
        parser.error("--output-directory is required for export")
    config, mapping = load_release_config(args.config)
    settings = load_dataset_settings(resolve_dataset_config(args.mission_data, args.dataset_config))
    review = args.camera_review
    if review is None and config.get("camera_review"):
        review = args.config.parent / config["camera_review"]
    plan = plan_release(config, mapping, args.mission_data, settings, args.outputs, review)
    if args.plan:
        print(json.dumps(plan, indent=2))
        return 2 if plan["errors"] else 0
    report = export_release(config, plan, args.output_directory)
    print(json.dumps(report, indent=2))
    if args.upload_mission_id:
        from uuid import UUID
        import kleinkram

        destination = UUID(args.upload_mission_id)
        files = [args.output_directory / name for name in report["outputs"]]
        kleinkram.upload(mission_id=destination, files=files, verbose=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
