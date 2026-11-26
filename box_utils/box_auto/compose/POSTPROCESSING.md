# Local processing with Docker Compose

This workflow covers the first three processing stages only:

| Service | Existing script | Outputs in the working directory |
| --- | --- | --- |
| `hdr_convert` | `general/mcap_to_rosbag.py` | Three `*_jetson_hdr_{front,left,right}.bag` files |
| `merge_mission` | `general/merge_mission.py` | Merged ROS1 bags with a common mission prefix; source splits moved to `ORIGINAL_FILES/`; SVO2 renamed |
| `hdr_process` | `camera/combined_hdr_camera_processing.py` | Three `*_jetson_hdr_{front,left,right}_encoding.bag` files and a review collage |

The scripts are loaded from the current checkout through a read-only mount.
The image supplies ROS Noetic and Python dependencies. Custom ROS1 bag message
definitions are read from the bags; these three stages do not need a compiled
driver workspace. The image uses `rosbags==0.9.23`, matching the local review
environment and supporting Python 3.8. It does not run a cloud-login entrypoint.

**Validation at creation: Compose configuration, shell syntax, and host-side
utility-import/CameraInfo-path checks. The image has not been built and the
containers have not been run.** Its first
build and isolated processing test remain required before production use.
Status reporting is additionally covered by host-side synthetic regression
tests, including real temporary bag I/O and CLI failure exit codes.

## Status messages

The three scripts use the same final summary, both directly and through Compose:

| Label | Color | Meaning |
| --- | --- | --- |
| `[SUCCESS]` | Green | All requested operations completed with new outputs and no reported warnings/skips |
| `[FAILED]` | Red | Processing failed; the exit code is nonzero and earlier outputs may still exist |
| `[WARNING]` | Yellow | Completed with warnings or a mixture of completed/skipped items; exit code remains zero |
| `[SKIPPED]` | Yellow | No new outputs; existing files were not revalidated, or help was requested |

Output paths are listed as they finish. The final processing summary includes
output count, skipped/warning counts, elapsed seconds and exit code. Warnings
about optional collages or `--skip_update` remain visible in the final yellow
summary. An empty MCAP input is a failure, including when running outside Docker.
Successful execution is not a release-quality certification; the inspection
steps below still apply. With automatic dependencies, warning/skipped runs retain
exit zero and allow the next service to start; manual review uses `--no-deps`.

Compose forces colored labels by default. Set `GT_FORCE_COLOR=0` in
`postprocessing.env` for plain logs. Direct script runs detect a terminal;
`FORCE_COLOR=1` enables colors in redirected output, and nonempty `NO_COLOR`
disables them. Labels remain readable without ANSI color support.

## Prepare a working copy and configuration

Follow steps 1–2 of [RAW_TO_RELEASE.md](../../box_kleinkram/configs/RAW_TO_RELEASE.md)
to verify a separate SSD backup and make a full working copy on ext4. Only the
working copy is mounted writable; keep RAW and the backup outside that directory.
Set `GT_WORK_DIR` to that working copy. This workflow neither creates nor verifies
the backup. Use full copies rather than hard links to RAW/backup files.

Run the following commands from this directory:

```bash
cd /home/tutuna/clean_box_ws/src/grand_tour_box/box_utils/box_auto/compose
cp -n postprocessing.env.example postprocessing.env
id -u
id -g
```

Edit `postprocessing.env`: set `GT_WORK_DIR`, `GT_UID` and `GT_GID`. The IDs make
generated files belong to your host user. The directory must already exist and
be writable by that user. `GT_REPO_DIR` defaults to this checkout; set it only
when selecting another checkout. The local `.env` file is ignored by Git.

For a reviewed release prefix, place exactly one
`YYYY-MM-DD-HH-MM-SS__original__<original-mission-name>.yml` marker in the working
directory before conversion, as described in the runbook. Without that marker,
conversion retains the source name; merging derives the UTC prefix from the
first Livox bag and creates the marker. Confirm the chosen prefix before
downstream processing. Copy `postprocessing.yaml` from the **repository root**
into the working directory for later radar/robot TF settings; those settings
are separate from this Compose file and are not consumed by these first stages.

## Validate and build when ready

This command only checks configuration; it does not start containers:

```bash
docker compose --env-file postprocessing.env -f postprocessing.yaml --profile processing config --quiet
```

Build the shared image once when ready:

```bash
docker compose --env-file postprocessing.env -f postprocessing.yaml build hdr_convert
```

Building downloads the base image and dependencies. Runtime networking is
disabled, and all services use the locally built image with `pull_policy: never`.
Rebuild after changing the Dockerfile, dependencies or entrypoint. Script changes
in the mounted checkout are used on the next invocation.

## Run one stage, inspect, then continue

Run each command separately after checking the preceding stage. `--no-deps`
deliberately avoids rerunning earlier services; the operator controls progress.
`--rm` removes the finished container and retains outputs in the working copy.
Save terminal output externally if a persistent processing log is required.

Stage 1 — convert HDR MCAP:

```bash
docker compose --env-file postprocessing.env -f postprocessing.yaml run --rm --no-deps hdr_convert
```

Check all three output bags, image/CameraInfo/timestamp topic counts, and MCAP
metadata counts. The converter uses the existing bundled HDR CameraInfo YAML;
this format-conversion step is not a mission calibration approval. MCAP sources
remain in their directories. Temporary `*_raw.bag` conversion files are removed
by the existing converter. It skips existing final outputs, so inspect partial
outputs after an interrupted run before retrying.

Stage 2 — merge split bags:

```bash
docker compose --env-file postprocessing.env -f postprocessing.yaml run --rm --no-deps merge_mission
```

Check the mission prefix, every merged topic's count against its original splits,
and split-boundary duplicates. The explicit options preserve existing merged
outputs and disable upload. Source splits are archived inside the working copy.

Stage 3 — validate HDR timing and normalize encoding:

```bash
docker compose --env-file postprocessing.env -f postprocessing.yaml run --rm --no-deps hdr_process
```

Check timing validation, image counts and the generated collage. The default
processor retains source bags and enforces timestamp checks; its encoding
outputs may be replaced on a rerun. A nonzero exit requires review before
continuing. For **Tunnel 2 long**, the marked front-camera problem is expected
to fail this stage, which currently attempts front first. The existing
`KNOWN_ISSUES_HDR_FRONT.txt` explains the unresolved timestamps. A separately
reviewed recovery or camera exclusion is still required for that dataset.

All services belong to an opt-in `processing` profile. The Compose dependency
chain also records `hdr_convert → merge_mission → hdr_process`, using
[`service_completed_successfully`](https://docs.docker.com/compose/how-tos/startup-order/).
When dependencies are enabled, each stage waits for its predecessor's successful
exit. Successful exit does not replace the data checks above. Process only one
stage against a working directory at a time.

Later steps—Alphasense, ZED, calibration, AP20, CPT7, LiDAR, anonymization and
release export—remain in the ordered runbook and are not services in this file.
