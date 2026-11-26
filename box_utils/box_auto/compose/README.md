# Processing entry points

For the first three local stages (HDR conversion, bag merging and HDR timing),
use [`postprocessing.yaml`](postprocessing.yaml) and follow the
[step-by-step Compose instructions](POSTPROCESSING.md). The accompanying
`postprocessing.env.example` selects a separate working copy and host user IDs.

Follow the [ordered RAW-to-RELEASE runbook](../../box_kleinkram/configs/RAW_TO_RELEASE.md)
for local dataset processing, output names and validation. It includes the
Chiyun radar example and identifies remaining manual prerequisites.

`kleinkram.yaml` retains legacy service definitions. Its dependency graph does
not describe the complete release workflow: merging, ZED replay and camera
anonymization are separate, and some services expect robot/GNSS inputs. Use
individual services after satisfying their runbook prerequisites. The build
paths in the Compose file also need to match the local checkout.

## Dataset settings

The repository-root [`postprocessing.yaml`](../../../postprocessing.yaml) is
the high-level configuration for public TF post-processing:

```yaml
robot_type: anymal
radar: false
```

Set `radar: true` for the existing Chiyun radar installation. `anymal` is currently
the only supported robot type; it uses the existing ANYmal TF presets. Unknown
robot types, unknown or duplicate keys, missing settings and non-boolean radar
values cause an error before processing starts.

For per-dataset settings, copy this file into the dataset's **working directory**
as `postprocessing.yaml`. Selection order is:

1. A file explicitly selected with `--dataset-config /path/to/postprocessing.yaml`.
2. `postprocessing.yaml` in `--mission-data` (or `$MISSION_DATA`, default `/tmp_disk`).
3. The repository-root file.

The selected file is read in full; settings are not merged across files. Explicit
`--radar` / `--no-radar` and `--robot-type anymal` (also `--robot_type`) override
its values for that run. The effective settings and selected path are printed.
The Compose TF services use the same selection automatically through their
existing mission and repository mounts. These settings currently govern the
public TF export stage; other processing stages retain their existing settings.

## Optional radar TF during post-processing

After setting `radar: true` in the working copy's `postprocessing.yaml` and
sourcing the ROS workspace, run:

```bash
python3 ../python/box_auto/scripts/special/prepare_tf_transforms_for_public.py \
  --mission-data /path/to/working-copy \
  --output-folder /path/to/new-tf-output
```

The default presets are `tf_minimal` and `tf_model`. The existing input patterns
are retained. Use `--tf-bags /path/to/first.bag /path/to/second.bag` to select
recorded or split TF bags explicitly. Date-prefixed input filenames retain that
mission prefix; otherwise the first input's stem is used, as in the TF processor.
Existing output bags are preserved. Processing uses a private ROS master and
stages both presets before publishing their completed bags.

Enabling radar selects `cfg/radar_calibration.yaml`, which contains the existing
Chiyun installation's extrinsic from `boxi_standalone.launch`. The added static
chain is:

```text
cpt7_imu -> radar -> ti_mmwave_pcl -> ti_mmwave_0
```

The last two edges are explicitly configured coincident-frame aliases. Recorded
radar clouds retain their coordinates, fields, timestamps and `ti_mmwave_0`
headers. Existing matching radar edges are consolidated into `/tf_static`, so
the connection also covers radar timestamps outside the recorded identity-TF
samples. Every source sample is checked before TF filtering: conflicting
parents, different geometry or moving aliases cause failure. The calibrated
parent must already connect to `box_base` in the exported TF tree.

Each output bag records the selected profile, profile SHA-256, input time range
and validity decision on `/boxi/postprocessing/radar_calibration` (`std_msgs/String`
containing JSON). The existing radar extrinsic has no specified validity dates;
the camera-calibration archive's expiration does not apply to this profile.
Selecting the profile records use of the existing calibration, not a new
calibration or a measurement of its physical accuracy.

A different installation can select `--radar-calibration /path/to/profile.yaml`.
Profiles with `valid_from`/`valid_until` use ISO-8601 timestamps with an explicit
UTC offset. An out-of-range profile requires
`--accept-radar-calibration-outside-validity`; that acceptance is recorded in
the output. This option applies only to the radar profile.

With `radar: false` (the shipped default), or an explicit `--no-radar`, the normal
TF presets run without adding radar calibration or provenance. No sensor bags
are modified by this stage.

## Local release export

Use the [reviewed release configuration](../../box_kleinkram/configs/README.md)
to produce the published GrandTour topic and bag names from local processed
inputs. It includes the Chiyun radar mission and preserves the existing public
ZED left/right convention. A plan reports missing processing outputs and camera
review requirements before any release bags are written.

Replay ZED with `scripts/camera/zed2i.py`: it saves native unrectified RGB,
SDK CameraInfo, numeric depth/confidence and a convention marker. The final
export rotates pixels and optical geometry together. Older replay bags without
that marker require a fresh replay because their headers do not establish
whether a historical pixel rotation was already applied.

Replay with `--video-time <grandtour>/merged/ZED_VIDEO_TIME.json` (or set
`GRANDTOUR_ZED_VIDEO_TIME`). Per SVO2 it applies the recording's ZED IMU
offset (the old recording driver mis-mapped that clock) and the measured
frame delay (0–50 ms; the SDK stamps frames before their image content).
Seven SVO2 files have frame times that are not the capture times. A replay
of one of them without a correction is refused rather than written wrong.

DLIO's ZED IMU input prefers a time-corrected copy of the recorded IMU when
the working copy holds one: `*_jetson_zed_sensors_{stepfixed,curvefixed,
timefixed,recovered}.bag` from the grandtour `merged/` folder.

The STIM driver sometimes loses a serial datagram and then stamps every later
sample one period (2 ms) early. The RAW checker reports these slips as
"Capture clock steps". Slips before a recording starts leave the whole
recording 2 ms early per slip. Both kinds come from the recording's `stim`
entry in the mission registry `box_auto/cfg/missions.yaml` (only slips are
corrected; the sensors' own delays stay in the data and are documented in
`<grandtour>/merged/STIM_TIME_v3.json`, the measurement table the entries come
from). `update_imu_intrinsics.py` applies them in
`*_jetson_stim_intrinsics.bag`, counts the slips of an unlisted recording
against the ADIS, and stops when neither works. `STIM_TIME.json` and
`STIM_TIME_v2.json` are earlier tables (v2 aligned the STIM to the CPT7).

## CPT7 time convention for indoor and outdoor recordings

The RAWIMUSX exporter and `cpt7_update_live_header_time.py` now resolve the
GPS-to-mission time convention from the original CPT7 bag's `TIME` and `CORRIMU`
records. Valid UTC normally selects GPS−18 seconds. Correctly initialized indoor
recordings also keep GPS−18; the historical indoor clock-setting sign error
selects GPS+18 only when the recorded evidence agrees, adding exactly 36 seconds
relative to the old export. Message delivery/filter delays are not subtracted.
Indoor alignment restores the recorded mission timeline, not independently
verified absolute UTC. The current `boxi set_cpt7_time` already has the correct
startup GPS/UTC conversion.

For RAW IMU, keep the matching ASCII and original `*_nuc_cpt7.bag` (or numbered
splits) in the working mission directory. Use `--reference-bag PATH` repeatedly
when the original reference bags are elsewhere. Identical six-axis samples must
confirm the ASCII/reference association. Missing references, inconsistent clocks,
or a clock-convention transition stop conversion before replacing an output.
For standalone ASCII with an independently verified convention, `--utc-offset`
remains available: `-18` is ordinary GPS-to-UTC, `18` adds 36 seconds, and `19`
adds 37 seconds. The additional 37-second adjustment is never automatic.
`--all` resolves each ASCII beside its source unless references or an explicit
verified offset are supplied.

Rebuild `novatel_oem7_driver` with these changes. The live-message runner passes
the same decision to its replayer for IMU, GNSS, odometry and TF headers/bag times;
raw receiver-domain GPS fields remain unchanged. Direct `cpt7_replay.launch`
invocations must supply `gps_to_mission_offset_seconds`. The runner verifies the
generated receiver-time headers and rejects an older binary ignoring that
parameter. Each export saves a `.time.json` decision/evidence file. For local
replay use `--input-bag PATH --no-upload`; staging preserves previous outputs if
the replayer fails.
