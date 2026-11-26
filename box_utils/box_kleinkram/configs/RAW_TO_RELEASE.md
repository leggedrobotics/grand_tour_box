# RAW collection to GrandTour RELEASE

This is the ordered local ROS1 bag workflow. The target names are the published
GrandTour names in [the release mapping](grandtour_release_mapping.yaml), taken
from the spreadsheet's `topic_overview` rows marked `Yes` or `ROSBAG`. `No`,
`MAYBE` and `LATER` rows are not release requirements. Several public bags combine
topics from different intermediate bags. Radar and optional CPT7 heading are
extensions to that vocabulary.

Run one numbered stage at a time and check its outputs before proceeding. This
is a runbook, **not a claim that a full mission has passed every stage**. The
existing Compose file is not a complete dependency graph: it omits merging,
ZED replay and anonymization, has stale calibration comments, and enables
robot/GNSS-dependent services. The commands below make those dependencies
explicit. The output of this workflow is ROS1 `.bag`; ROS2/MCAP and Hugging Face
distribution conversions are separate downstream workflows.

## 1. Preserve RAW and create a separate working copy

Use three separate directories: immutable RAW, a verified SSD backup, and a
disposable processing directory. The example's existing backup is:

```text
/media/tutuna/X10/grand_tour_raw_backups/chiyun_radar_test_hall_long_REAL_20261028T173051Z/raw
```

For a new collection, copy RAW to a new SSD backup directory first. Use a full
copy rather than hard links: some stages replace or move working inputs.
For the example, reuse the existing backup after verifying it:

```bash
export GT_RAW=/home/tutuna/Music/chiyun_radar/chiyun_radar_test_hall_long_REAL
export GT_BACKUP=/media/tutuna/X10/grand_tour_raw_backups/chiyun_radar_test_hall_long_REAL_20261028T173051Z/raw
python3 - <<'PY'
import hashlib, os
from pathlib import Path

def manifest(root):
    result = {}
    for path in sorted(root.rglob('*')):
        if path.is_file():
            digest = hashlib.sha256()
            with path.open('rb') as stream:
                for block in iter(lambda: stream.read(8 * 1024 * 1024), b''):
                    digest.update(block)
            result[str(path.relative_to(root))] = (path.stat().st_size, digest.hexdigest())
    if not result:
        raise RuntimeError('Empty data directory: ' + str(root))
    return result

raw, backup = (Path(os.environ[key]).resolve(strict=True) for key in ('GT_RAW', 'GT_BACKUP'))
assert raw != backup
assert manifest(raw) == manifest(backup), 'Backup differs from RAW'
print('RAW and SSD backup match byte-for-byte')
PY
```

Check free SSD space for intermediate bags, a private SVO replay copy and a
complete staged release. Create a **new** work directory; `mkdir` below fails
if it already exists. Choose an ext4 filesystem for processing/anonymization:
the current anonymizer publishes with a hard link, which exFAT cannot provide.
The RAW backup can remain on exFAT.

```bash
export MISSION_DATA=/path/on/ext4/new-chiyun-processing
mkdir "$MISSION_DATA"
rsync -rlt -- "$GT_BACKUP/" "$MISSION_DATA/"
```

Keep test runs in their own directory. After testing, remove the generated test
directory and any previews/collages; retain the verified RAW backup and text
validation report. Production working data should remain until the release has
been verified and archived.

## 2. Set the environment, mission identity and release settings

Use a built ROS Noetic workspace with this repository and its pinned submodules.
The compiled Hesai, DLIO, TF processor and undistorter nodes must be available.
ZED replay additionally needs a compatible installed ZED SDK/GPU. Ordinary
processing uses the ROS environment; anonymization uses `christian_grandtour`.
The examples below use Bash in a terminal:

```bash
export WS=/home/tutuna/clean_box_ws
source "$WS/devel/setup.bash"
export GT_REPO="$WS/src/grand_tour_box"
export GT_SCRIPTS="$GT_REPO/box_utils/box_auto/python/box_auto/scripts"
export GT_CONFIGS="$GT_REPO/box_utils/box_kleinkram/configs"
export KLEINKRAM_ACTIVE=False
export PYTHONDONTWRITEBYTECODE=1
cd "$GT_REPO"

export GT_MISSION=2026-01-19-10-04-30
export GT_ORIGINAL=chiyun_radar_test_hall_long_REAL
test ! -e "$MISSION_DATA/${GT_MISSION}__original__${GT_ORIGINAL}.yml"
touch "$MISSION_DATA/${GT_MISSION}__original__${GT_ORIGINAL}.yml"
cp "$GT_REPO/postprocessing.yaml" "$MISSION_DATA/postprocessing.yaml"
cp "$GT_CONFIGS/grandtour_release_mapping.yaml" "$MISSION_DATA/grandtour_release_mapping.yaml"
cp "$GT_CONFIGS/chiyun_radar_test_hall_long_REAL.yaml" "$MISSION_DATA/release.yaml"
export GT_RELEASE_CONFIG="$MISSION_DATA/release.yaml"
```

The marker selects the reviewed **UTC** mission prefix before conversion and
merging. Without it, the merger derives a prefix from the first Livox bag;
for this example that would be `2026-01-19-10-04-32`, whereas the reviewed
release profile uses `2026-01-19-10-04-30`. Keep the marker, `mission_id`, input
filenames and camera-review filenames consistent. For another collection,
update `GT_MISSION`, `GT_ORIGINAL`, `mission_id`, `source_recording`, output
selection and source overrides in a copied profile.

Edit the work copy of `postprocessing.yaml`: `robot_type: anymal` is currently
the only supported type. Set `radar: true` for the Chiyun radar installation;
the repository default remains `false`. This selects TF/release handling and the
radar inspection and does not create ANYmal robot recordings. In the mission
explorer this is the opt-in **Radar** tick next to "Run processing…" (unticked
for every new selection): the ledger writes `postprocessing.yaml` with that
choice into the new working copy, and a resumed attempt keeps it. The example profile omits nine ANYmal
output types and two Inertial Explorer output types that have no source here.

`KLEINKRAM_ACTIVE=False` disables legacy automatic download/upload helpers.
Some older scripts manage ROS masters globally; run those sequentially in a
dedicated processing session with no unrelated ROS workloads.

## 3. Convert the three HDR ROS2/MCAP recordings to ROS1

```bash
python3 "$GT_SCRIPTS/general/mcap_to_rosbag.py"
```

Requires `rosbags-convert`, the ROS1/ROS2 message definitions, and each MCAP
directory's `metadata.yaml`. Produces `${GT_MISSION}_jetson_hdr_{front,left,right}.bag`
in the working directory. The converter normalizes CameraInfo to ROS1 and
removes its temporary `_raw.bag`. Confirm image, CameraInfo, kernel timestamp
and V4L2 timestamp counts against the MCAP metadata.

## 4. Merge indexed ROS1 bags and normalize mission prefixes

```bash
python3 "$GT_SCRIPTS/general/merge_mission.py" --overwrite False --upload No
```

Produces one bag per source group, for example `_nuc_cpt7.bag`, `_nuc_hesai.bag`,
`_nuc_livox.bag`, `_nuc_radar.bag`, `_jetson_ap20_aux.bag`, `_jetson_stim.bag`
and `_jetson_zed_sensors.bag`. It moves completed source splits into
`ORIGINAL_FILES` and renames the SVO2 to the selected UTC prefix. Existing
outputs are preserved. Check that each merged topic's count equals the sum of
its original splits and that split boundaries have no duplicate measurements.

## 5. Correct HDR timestamps and image encoding

```bash
python3 "$GT_SCRIPTS/camera/combined_hdr_camera_processing.py"
```

Inputs: the three `_jetson_hdr_*.bag` files. Outputs: corresponding
`_encoding.bag` files. The default path validates/corrects timestamps and
normalizes encoding; `--skip_update` would bypass timestamp validation.
Inspect the time checks and the generated camera collage. Original inputs
are retained by default. The collage contains original imagery and belongs
in working/test data, outside the release.

## 6. Apply Alphasense color processing

```bash
python3 "$GT_SCRIPTS/camera/color_correction.py"
```

Input: `_nuc_alphasense.bag`, and the processed HDR bags of step 5 (`_jetson_hdr_{front,left,right}_encoding.bag`)
with the recorded `_nuc_tf.bag`: run step 5 first. Output: `_nuc_alphasense_color.bag`, with the five
`/gt_box/alphasense_driver_node/camN/color_corrected/image/compressed` topics.

White balance (default `--white-balance hdr`, `box_auto/utils/hdr_white_balance.py`): the driver's frames carry no
white balance (a green cast). Each colour camera (cam1 front centre, cam4 left, cam5 right) is matched to the HDR
camera looking the same way (optical axes 10-14 deg apart, 3-4 cm offset): fixed pixel correspondences from the two
fisheye models and the recorded rotation; every 2 s a frame pair gives the median chromaticity difference over points
well exposed in both, i.e. one R and one B gain (G = 1, so the recorded exposure stays). The gains are smoothed over
30 s and applied to every frame; no saturation boost. An HDR camera marked unusable in the mission registry (the
Chiyun tunnels' blank front HDR) is skipped: that Alphasense camera takes the other cameras' gains; without any HDR
reference, grey world over the mission. The stage writes `_nuc_alphasense_color_white_balance.json` (gains, source,
colour distance to the HDR before/after) and `_white_balance.png` (gains over time; as recorded / balanced / HDR).
`--white-balance ccc` keeps the 2024 method (`raw_image_pipeline`, learned colour constancy, saturation x1.5, with
`box_auto/cfg/color_calib_file.yaml`). Median colour distance to the HDR camera (frames not used for the estimate,
2026-11-09):

| Collection | as recorded | 2024 method (ccc) | HDR-anchored |
|---|---|---|---|
| dubendorf_1, outdoor overcast | 54-59 % | 36-42 % (blue cast) | 13-14 % |
| Chiyun radar_tunnel5, lamps | 80-84 % | 14-16 % | 10-12 % |
| ETNA cave_3, lava tube | 35-37 % | 102-112 % (dark frames tinted red/blue) | 19-20 % |
| Oxford math_inst, evening | 62-65 % | 23-25 % | 12 % |

The remaining 10-20 % is what two different cameras disagree on (sensor, lens, the HDR tone mapping, parallax of near
objects); a camera's gain can drift up to ~10 % for a few seconds when its view and the HDR's differ. The two mono cameras (cam2 front right, cam3 front left;
recorded as `mono8` JPEG) are not colour-processed: their recorded JPEG bytes and format are kept unchanged, since
white balance and saturation would only invent a colour cast (they came out purple before 2026-11-09). Check all five
cameras, their CameraInfo, image counts and the generated collage (it shows every camera as written). Those corrected
image topics are the inputs to later anonymization and release remapping.

## 7. Replay ZED SVO2 into mounted (upright) camera/VIO bags

```bash
python3 "$GT_SCRIPTS/camera/zed2i.py" --mission-data "$MISSION_DATA"
```

Outputs: `_jetson_zed2i_images.bag`, `_depth.bag`, `_prop.bag`, `_tf.bag`.
The runner uses a private copy of the SVO2 and checks required nonempty topics.

The ZED hangs upside down. The replay (`zed2i_dataset_replay.launch`, `flip_images`) rotates RGB, depth and
confidence by an exact 180° (`cv::flip`, index reversal) after the SDK and before the single JPEG/PNG encode. It
puts the physical left camera on the public `right` topics, which is the camera the SDK depth belongs to. No second
encode happens anywhere downstream. The runner then finishes the bags with `utils/zed_calibration.py mount_replay`:
- it checks that each topic's CameraInfo K is that physical camera's SDK calibration (the left/right association);
- it writes the SDK's own raw calibration (`rational_polynomial`, eight terms, `P[3] = 0`) rotated with the pixels;
- it rotates the depth CameraInfo (the SDK's rectified K) the same way;
- it sets the public frames `zed2i_left` / `zed2i_right` (depth and confidence: `zed2i_right`).

The provenance marker records `pixel_convention: grandtour_mounted` and `camera_info: sdk_raw_calibration`. The
release export copies these bags unchanged and refuses native or older replays. The intrinsics are the ZED SDK's
internal values on purpose: the depth is computed with them. With them, depth edges land within about 1 px of
the RGB edges (inspection stage `zed_depth_alignment.py`). The published 2024 release is off by 30 px because its
depth CameraInfo kept the unrotated principal point.

The example's auxiliary IMU/magnetometer/barometer are in the independent
`_jetson_zed_sensors.bag`; they are not recovered by replaying its SVO2. The
mission profile already selects those sources. Check SDK image counts and
CameraInfo timestamps against the SVO frame count.

## 8. Apply a reviewed camera/TF calibration

**Manual prerequisite:** confirm the calibration applies to the physical
installation and recording date. `update_calibration.py` currently selects the
nearest earlier calibration start date; it does not enforce the validity end
date. For this January 2026 example, the bundled archive ends in December 2025.
Document acceptance of the existing geometry or supply a reviewed applicable
calibration before treating the output as calibrated.

```bash
python3 "$GT_SCRIPTS/calibration/update_calibration.py"
```

Inputs: the three HDR `_encoding.bag` files, `_nuc_alphasense_color.bag`, the
merged Livox bag for timing, and the calibration archive. This updates
CameraInfo in the working camera bags, also writes CameraInfo-only `_calib.bag`
files, and creates `_tf_static.bag` and `_tf_static_start_end.bag`.
Check camera intrinsics/extrinsics and connected frames before continuing.
The release mapping reads CameraInfo from the later anonymized copies of these
updated working bags. ZED retains the SDK intrinsics corresponding to its
actual RGB/depth geometry; its historical calibration replacement scripts are
not part of this path.

Radar uses the separately reviewed existing profile described in
[the dataset settings guide](../../box_auto/compose/README.md#optional-radar-tf-during-post-processing).
Its connection is added when building the public TF presets in step 15.

## 9. Synchronize AP20 measurements

```bash
python3 "$GT_SCRIPTS/ap20/ap20_python_online_matcher.py" \
  --input "$MISSION_DATA/${GT_MISSION}_jetson_ap20_aux.bag" \
  --output "$MISSION_DATA/${GT_MISSION}_jetson_ap20_synced.bag" --no-upload
```

Retain the default FIFO association (`--window-size 1`) unless a different mode
has been independently validated. The default start offset is two seconds.
Review the reported input, matched and unpublished counts, reconstructed
timestamps and gaps. The example has a 3.005-second IMU gap near its beginning
and several prism-position gaps, the largest 61.931 seconds. Synchronization
cannot replace absent measurements.

## 10. Validate and select AP20 prism positions

```bash
python3 "$GT_SCRIPTS/ap20/ap20_validate.py"
```

Input: `_jetson_ap20_synced.bag`. Output: `_jetson_ap20_robot.bag` with
`/gt_box/ap20/prism_position`, plus review plots. This validator assumes a
recording whose initial/final stationary prism positions agree within 3 mm
and has configured jump trimming. Inspect the plots and suitability of that
assumption for the mission. A failed check needs a reviewed mission-specific
decision; an exit failure is not a usable prism release. Evaluation uses only
intervals with actual reference measurements.

## 11. Prepare CPT7 IMU and optional GNSS/heading products

For the existing offline IMU path, place exactly one matching
`*RAWIMUSX.ASCII` file under the working directory, then run:

```bash
python3 "$GT_SCRIPTS/cpt7/export_raw_imu_bag.py" \
  --mission-data "$MISSION_DATA" \
  --output_bag "$MISSION_DATA/${GT_MISSION}_cpt7_raw_imu.bag"
```

This also compares against Livox IMU unless explicitly skipped. Review scale,
axis and timestamp agreement. The matching original `_nuc_cpt7.bag` (or its
numbered splits) supplies recorded `TIME`/`CORRIMU` evidence for automatic clock
selection. Outdoor valid UTC and correctly initialized indoor recordings keep
GPS−18 seconds. A verified historical indoor sign error instead adds 36 seconds
relative to that conversion. Identical raw IMU samples validate the ASCII/bag
association; missing/conflicting evidence stops conversion. References outside
the working directory can be supplied with repeated `--reference-bag PATH`.
The `.time.json` sidecar records the decision and absolute-UTC limitation.

Run `cpt7/cpt7_update_live_header_time.py --input-bag PATH --no-upload` for local
live-message replay after rebuilding `novatel_oem7_driver`. It uses the same
clock selection for IMU, GNSS, odometry and TF headers and bag timestamps.
See [CPT7 clock conventions](../../box_auto/compose/README.md#cpt7-time-convention-for-indoor-and-outdoor-recordings)
for explicit standalone offsets. The additional 37-second adjustment remains
an independently verified manual override; it is not automatic.

**Example prerequisite:** the supplied directory has 37,809 RAWIMUSX binary
packets in `/gt_box/cpt7/oem7raw`, but no receiver `.LOG` or `RAWIMUSX.ASCII`.
Supply the matching receiver files or implement/validate conversion of those
packets before running this ASCII-based command. That adapter is not currently
implemented. The live `/gt_box/cpt7/gps/imu` values in this recording are zero;
the nonzero raw IMU and RAWIMUSX packets are the relevant sources.

For outdoor missions with receiver logs and suitable GNSS observations,
`cpt7/gnss_process.py --processing-interval 0.05` runs the licensed Inertial
Explorer workflow at 20 Hz. It also needs the configured Waypoint installation,
export profile, credentials and correction sources. Its export conversion is
`cpt7/export_gps_gt_trajectory_bag.py`; review that script's mission-specific
paths/configuration before running it. Enable `cpt7_ie_tc.bag`
in the release profile only after those products exist. This is an optional
external workflow, not a prerequisite for the indoor Boxi/radar subset.

Heading is the Inertial Explorer TC attitude, not HEADING2: `cpt7_ie_tc.bag` carries it as the odometry
orientation (`cpt7_imu` in ENU; its +x is the robot's forward axis) and as `raw/orientation_hrp.x` (IE Heading,
degrees clockwise from north) with `orientation_hrp_std.x`. It is valid where IE has converged.
`cpt7/verify_ie_heading.py` (explorer stage "Verify IE heading") checks each mission: quaternion vs Heading column,
body rates vs the CPT7 raw gyro, attitude vs DLIO through the static TF, robot forward axis vs travel direction,
and heading standard deviation <= 1 degree; it writes `<prefix>_cpt7_ie_heading_check.json`. There is no PPP
(`cpt7_ie_rt`) product in this release.

### Raw GNSS measurements (explorer stage "CPT7 receiver log → raw GNSS (RINEX)")

`cpt7/export_gnss_raw.py` (`box_auto/utils/novatel_gnss.py`) writes the CPT7's raw GNSS as RINEX 3.04:
`<prefix>_cpt7_gnss_raw.obs` holds 1 Hz pseudorange, carrier phase, Doppler and C/N0 per satellite and signal (GPS L1C/A,
L2C, L2P(Y), L5; Galileo E1, E5a, E5b; BeiDou B1I, B2I, B2a, B2b; SBAS), exactly as the receiver measured them: no SBAS,
base-station or Inertial Explorer corrections. `<prefix>_cpt7_gnss_raw.nav` holds the GPS, Galileo and BeiDou broadcast
ephemerides the receiver decoded. The source is the receiver log (`*.LOG`: RANGECMP; identical copies count once), else
the raw receiver messages the driver forwarded into the recording (`/gt_box/cpt7/oem7raw`: RANGE). ETNA has only the
latter and no ephemerides in it, so it gets observations only (use the IGS broadcast navigation file of the day). Every
message's CRC is checked.

`<prefix>_cpt7_gnss_raw.json` reports counts per system and a check against IE TC: single-point positions per
constellation from these pseudoranges and ephemerides. OK below 30 m median, CHECK to 100 m, FAIL beyond (a decoding or
time-tag error is kilometres). On 2026-11-09 over all 65 SSD recordings: 63 have a source (43 receiver logs, 20 live
bags; zero CRC failures); 33 checked OK (worst constellation median 6.5 m; dubendorf_1: GPS L1+L2 1.4 m, Galileo E1+E5b
0.5-0.6 m, BeiDou B1I 1.8 m); the others have no IE TC, no ephemerides (ETNA) or no satellites (tunnels, caves, lab).
Checked as well: code and carrier change together to 1-5 cm per second and Doppler matches the carrier rate to 3-4 cm/s
on every signal; RANGE and RANGECMP of the same epochs agree within RANGECMP's resolution (C/N0 floors at 20 dB-Hz in
RANGECMP); F/NAV and I/NAV give the same orbits; `georinex` reads the files back. The release ships both files next to
the bags (mapping `files:`), the observations cut to the release interval.

## 12. Apply IMU covariance metadata and reviewed time corrections

```bash
python3 "$GT_SCRIPTS/calibration/update_imu_intrinsics.py"
```

Two corrections found from the data itself, so they hold for every dataset:

- ZED IMU and magnetometer are expressed in `zed2i_imu`. The recorder's SDK coordinate system depends on the
  driver version, so the stage fits the ZED gyro to the STIM320 (else the CPT7) through the calibration TF, names
  the frame the data is in (within 2°; the Feb 2026 recordings use the native left optical frame), and rotates the
  data from it. No matching frame stops the stage.
- ADIS16475: the driver multiplied the counts by the IIO sysfs scale, which has nine decimals only (gyro −9.9 %,
  accel −1.1 %). Data on that truncated value grid is rescaled by exact/truncated (gyro ×1.10965 and accel ×1.01106
  for the -2 variant); data from the fixed driver (exact scales, adis16475.cpp) is left alone. The ADIS Allan
  parameters are scaled to the same units.

The script's `CONFIG` currently requires all seven inputs: merged STIM320,
ADIS, Livox and Alphasense; synchronized AP20; offline CPT7 RAWIMU; and replayed
ZED IMU. Outputs have `_intrinsics.bag` suffixes. Noise parameters come from
`box_calibration/calibration/allan_variances/<sensor>/imu.yaml`.

STIM time, per recording: only the driver's FIFO slips are corrected, the one STIM timing error: slips during
the recording, and 2 ms per slip before it started (0 to 6 in 2025-26). Both come from the recording's `stim`
entry in the mission registry `box_auto/cfg/missions.yaml` (51 SSD recordings, from the measurement table
`merged/STIM_TIME_v3.json`; 2024 missions carry the 2024 release's constant); the working copy finds its entry by
the registry key in `known_gaps.json`, else by its merge marker, STIM prefix or an alias. An unlisted recording has its slips before start counted on the working copy against the ADIS
(`utils/stim_offset.py`: STIM-ADIS = -1.353 ms + 2 ms per slip); if that fails the stage stops. The value and its
evidence are written to `/boxi/postprocessing/stim_time`. The sensors' own delays stay in the data and are
documented in the table (`documented_delays`): STIM gyro 2.2 ms and accelerometer 3.0 ms behind the motion
(TS1665, 262 Hz filter), the other IMUs relative to it. `--stim-offset-ms` replaces the constant; the 2024 sheet
is no longer read. The legacy `special/box_imu_processor.py` (one constant, in place) reads the same registry
offset and refuses an entry with slips during the recording.

**Manual prerequisites for this example:** the example's auxiliary ZED source also needs a reviewed adaptation
to this covariance step because its replay `_prop.bag` lacks IMU. The script
currently has no `--sensors` or local STIM-offset option. These requirements
must be resolved before invoking the all-sensor command; raw fallback inputs
accepted by DLIO do not establish completed release covariance processing.

Keep `zed2i_prop.bag` blocked until the historical pressure scale and covariance
metadata have been resolved. Its first recorded pressure is 9,722,794.53125 Pa.
Magnetometer/barometer TF presence is not a release requirement.

## 13. Decode Hesai and prepare LiDAR clouds

```bash
python3 "$GT_SCRIPTS/lidar/hesai.py"
python3 "$GT_SCRIPTS/lidar/filter_pointclouds.py" --lidars hesai livox
```

Hesai input: `_nuc_hesai.bag` packets. Decoded output:
`_nuc_hesai_post_processed.bag`. Filtering produces `_nuc_hesai_ready.bag` and
`_nuc_livox_ready.bag`. Check cloud counts, fields, timestamp ranges and
nonempty range/intensity images expected by `hesai.bag`.

For robot collections with Velodyne, first run `lidar/velodyne.py`, then include
`velodyne` in `--lidars`. Its filtered output is `_npc_velodyne_ready.bag`.
The example has no Velodyne input and selects Hesai/Livox explicitly.

## 14. Generate and validate the Hesai DLIO trajectory

```bash
python3 "$GT_SCRIPTS/application/dlio.py" --lidar hesai --imu stim320
```

Requires filtered Hesai clouds, reviewed static TF and the selected IMU. This
example selects STIM320, which is present; `--imu cpt7` is available after the
offline CPT7 input is prepared. The resolver prefers calibrated inputs and
checks the internal topics. Output: `${GT_MISSION}_hesai_dlio.bag`.

Review `/dlio/lidar_map_odometry`, `/dlio/deskewed_point_cloud` and `/tf` for
coverage, discontinuities and alignment with the sensors. Indoor runs without
an IE GNSS origin use standard gravity. Correct filenames/topic types alone
do not validate trajectory accuracy. This trajectory supplies the dynamic
motion required by the subsequent TF/undistortion stages.

## 15. Build public TF presets, including the selected radar connection

```bash
python3 "$GT_SCRIPTS/special/prepare_tf_transforms_for_public.py" \
  --mission-data "$MISSION_DATA" --output-folder "$MISSION_DATA" \
  --tf-bags "$MISSION_DATA/${GT_MISSION}_tf_static_start_end.bag" \
            "$MISSION_DATA/${GT_MISSION}_nuc_tf.bag" \
            "$MISSION_DATA/${GT_MISSION}_hesai_dlio.bag"
```

Explicit inputs include the example's recorded static sensor geometry as well
as the reviewed calibration and trajectory. Conflicting static geometries must
be resolved from calibration provenance. For robot/outdoor missions, include
the appropriate `_lpc_tf.bag` and validated IE TF sources too.

Outputs: `_tf_minimal.bag` and `_tf_model.bag`. Check the presets separately
because they intentionally contain different trees. Check dynamic trajectory
coverage and lookup paths for the camera and LiDAR timestamps. With radar
enabled, also check every radar timestamp and the calibration provenance topic.
The runner adds the existing `cpt7_imu → radar → ti_mmwave_pcl → ti_mmwave_0`
connection. The ZED frames need nothing here: the mounted replay already publishes `zed2i_left`/`zed2i_right`.

It then applies the deployment's fixed extrinsic corrections, `box_auto/cfg/extrinsic_corrections.yaml`: every
entry valid at the mission start, recorded on `/boxi/postprocessing/tf_corrections`. The robot's VLP-16 has one
entry per deployment (ETNA 2025-06, Oxford 2025-09, radar/Chiyun 2026-02): against the box it sits ~0.6° roll,
~0.2° pitch and ~2.2 cm low everywhere, and -1.58°, -1.49° and -1.80° off in yaw. The box Hesai has one entry
for the 2024-11-25 box calibration: yaw -0.40° (measured against Livox, VLP-16 and all cameras, before and after,
on two deployments). The robot's RealSense depth cameras have one entry per camera and deployment where the missions
agree (roll/pitch only; a floor gives no yaw): Chiyun all six, 0.7-3.1° (rear_upper 2.83° roll, 1.30° pitch); Oxford
front_upper and right, 0.8° and 1.2°; ETNA rear_lower, 1.1°. Measured against the Livox floor through the robot's
footholds on 45 missions (`scripts/inspection/estimate_depth_extrinsics.py`). On dubendorf_1 against the Hesai, the
tilts drop from 0.5-3.2° to 0.03-0.3° for four cameras. The side cameras keep 0.4° (left) and 0.7° (right) of roll
there: their roll changes with the ground across the path by up to 0.8° between missions, and the entry uses the
median. Not corrected: Oxford front_lower, left, rear_upper, rear_lower, and the other ETNA cameras (missions
disagree or the tilt is within the method's spread). It also keeps exactly one parent
per frame (`preferredParents` in the preset for real conflicts; same-pose duplicates keep the longer chain).
For a new deployment, measure over many of its missions with `scripts/inspection/estimate_lidar_extrinsics.py --tf
<tf_minimal> <tf_model> --missions <dirs> --output <dir>`. It reads RAW bags only, proposes an entry only when the
missions agree, and separates a mount offset from a clock offset (yaw against turn rate). `--repool <json>` pools an
earlier run again without decoding. Add the entry with the deployment's dates, then check it with the inspection
stage. For the depth cameras: `scripts/inspection/estimate_depth_extrinsics.py --tf <box calibration TF> --missions
<dirs> --output <dir> --name <deployment tag>` (RAW only, needs the robot's state estimator, depth cameras and the
Livox; also `--repool`). It writes one entry per camera that passes. `--no-extrinsic-corrections` exports the recorded geometry.

## 16. Deskew and synchronize LiDAR clouds

```bash
python3 "$GT_SCRIPTS/lidar/pointcloud_undistortion.py"
```

Requires `_tf_minimal.bag`, static calibration, the Alphasense color bag and
both filtered LiDAR bags. Outputs: `_nuc_hesai_undist.bag` and
`_nuc_livox_undist.bag`. The default path synchronizes to Alphasense cam1 image
timestamps. Verify those timestamps, cloud counts and spatial consistency
against the reviewed trajectory. The earlier controlled stationary test of
the undistorter does not replace a full mission trajectory/deskew review.

## 17. Anonymize the calibrated RGB inputs and review the full outputs

Use an ext4 working filesystem and the existing `christian_grandtour` environment.
Set `GT_MODELS` to the reviewed EgoBlur weights directory. These are **full
production commands**; execution on the example is pending the separate full
anonymization/review step. The previous test used one image only.

```bash
export GT_ANON="$GT_REPO/box_utils/box_converter/image-anonymization-pipeline"
export GT_MODELS=/path/to/reviewed/egoblur/models
for camera in front left right; do
  conda run -n christian_grandtour python "$GT_ANON/anonimization_standalone_chat.py" \
    "$MISSION_DATA/${GT_MISSION}_jetson_hdr_${camera}_encoding.bag" \
    --camera "hdr_${camera}" --model gen1 --models "$GT_MODELS" \
    --face-threshold 0.4 --plate-threshold 0.85 \
    --output "$MISSION_DATA/${GT_MISSION}_jetson_hdr_${camera}_anon.bag"
done
conda run -n christian_grandtour python "$GT_ANON/anonimization_standalone_chat.py" \
  "$MISSION_DATA/${GT_MISSION}_nuc_alphasense_color.bag" \
  --camera alphasense --model gen1 --models "$GT_MODELS" \
  --face-threshold 0.4 --plate-threshold 0.85 \
  --output "$MISSION_DATA/${GT_MISSION}_nuc_alphasense_anon.bag"
conda run -n christian_grandtour python "$GT_ANON/anonimization_standalone_chat.py" \
  "$MISSION_DATA/${GT_MISSION}_jetson_zed2i_images.bag" \
  --camera zed2i --model gen1 --models "$GT_MODELS" \
  --face-threshold 0.4 --plate-threshold 0.85 \
  --output "$MISSION_DATA/${GT_MISSION}_jetson_zed2i_images_anon.bag"
```

These parameters match the deployed Gen1 choice; they are not a guarantee of
recall. Review the **entire** output of each camera for missed faces/plates and
adequate redaction. Verify preserved CameraInfo, timestamps, image dimensions,
counts and ZED provenance. The anonymizer handles upright ZED inference and
returns pixels to their native orientation for the final exporter.

Copy `camera_review.example.yaml` into the working directory as
`camera_review.yaml`. Add entries for all five anonymized bags (three HDR,
one five-camera Alphasense, one stereo ZED), with exact SHA-256 hashes, reviewed
topic names, reviewer and review time. Set `reviewed: true` only after review.
Detection counts alone are insufficient. Changed files require another review.

### Multi-modal inspection (explorer stage "Inspect IMUs, INS, trajectories, lidars, cameras, radar")

```bash
python3 "$GT_SCRIPTS/inspection/run_all.py"
```

Writes figures and JSON to `inspection/` and an overview, `inspection/inspection_overview.png`. A FAIL makes the
stage WARNING (review the mission); it never blocks the processing outputs.

- `imu_agreement.py`: every IMU rotated into `base` through the frame it carries in the release, against the CPT7
  (gyro axes vs TF, gyro scale, gravity direction, |g|, time lag over the mission).
- `trajectory_agreement.py`: IE TC against DLIO, the ANYmal state estimator and the released prism
  (`*_jetson_ap20_robot.bag`), all at the prism (time lag, IE vs prism error and IE's own 3σ, 10 s relative motion,
  IE position vs velocity, top speed). It repeats `ap20_validate.py`'s static-prism test with its constants: the
  first and last 20 synced positions measure a static prism, and their medians must agree within 3 mm per axis, or
  the total station moved. It also checks that those static-prism samples are not in the released robot bag.
- `lidar_camera_overlay.py`: Hesai, Livox and the robot's VLP-16 projected into all ten box cameras (the ZED
  as released, rotated). It searches rotation and time offsets that put lidar silhouettes on image edges, and an
  offset is graded only when independent quarters of the moments agree. It also matches every lidar against the
  Hesai on above-ground structures (yaw) and floor cells (tilt), and flags ZED camera_info problems: P[3] with the
  camera's own frame (box #1181), and a rational distortion cut to 5 plumb_bob terms. The robot's six released
  depth cameras see only to ~4 m, mostly smooth floor, so edges cannot judge them; their floor cells against the
  Hesai's give roll, pitch and height (`depth_vs_hesai.png`). The lower and side cameras see floor closer than the
  Hesai's nearest floor returns and are N/A. The check reads the corrected public TF, so after the depth corrections
  (section 15) it shows what remains. The robot's wide-angle cameras are not released and not checked.
- `lidar_on_camera.py` (for eyes, verdict N/A): examples to judge the calibration and the deskewing by looking. The
  deskewed Hesai, Livox and VLP-16 clouds, moved to each image's own time with the state-estimator pose, drawn on the
  colour images of the three HDR cameras and the three front Alphasense cameras at full resolution. Per camera three
  moments: standing (the calibration alone), walking, and the fastest turn (deskewing and time sync add up), each the
  one with the most nearby structure in view. The undistortion stage deskews the Hesai and Livox to the front-centre
  Alphasense image times (dubendorf_1: all clouds exactly on an image stamp), so on the Alphasense they are used as they
  are; the HDR images are ~16 ms earlier and the clouds are moved to them. Each example states how far that move and
  the deskewing moved its points (px). The Hesai's sweep starts and ends inside the front cameras' view (HDR front
  u ~1300 px, Alphasense ~930 px): there, neighbouring points were captured ~100 ms apart and only the deskewing joins
  them, so the seam is marked; a step across it in a turn is a deskew error. Outputs in `inspection/lidar_on_camera/`:
  a sheet per camera (`<camera>.png`), the original images and the points as transparent PNGs of the same size
  (`frames/`: coloured by distance, and `*_time.png` coloured by capture time in the lidar's sweep, start cyan, end
  magenta, so an object drawn twice at the seam, once in each colour, shows as a step), and `lidar_on_camera.json`. The
  explorer's **Lidar on camera** tab lays the points over the image (on/off, opacity, blink, seam, colour by distance or
  sweep time) and zooms both together.
- `zed_depth_alignment.py`: ZED depth edges on its RGB image with the published CameraInfo.
- `ins_quality.py`: averages of the IE TC solution's own uncertainty (3D position std mean/p95, heading std p95)
  and, when IE wrote statistics, Q1+Q2 share and forward/reverse separation.
- `radar_check.py` (only with radar enabled): per scan, the radar's own velocity from the Doppler of its static
  points, against the radar frame's velocity from the IE TC and the public TF (`radar_calibration.yaml`). Reports
  the radar's time offset (graded) and, reported but not graded, the fitted rotation and Doppler speed scale.
  Radar (D3 RS-1843AOPU: TI AWR1843AOP, UART over USB, azimuth-optimised antenna-on-package with 38° elevation
  separation), checked 2026-11-09 on dubendorf_1-5 and glastt_2-3:
  - Time: the radar measures 118 ms (114.5-123.1) before its stamp, from the Doppler speed alone (no rotation can bias
    it), independent of the points per frame (so not the serial transfer), the same with the leg odometry: a 10 Hz frame
    published when the next one starts plus ~18 ms. Corrected: `radar_calibration.yaml` `time_offset_s: -0.118`, applied
    by the stage "Radar time correction" (`calibration/radar_time.py` -> `*_nuc_radar_timefixed.bag`, which the release
    and the check read). dubendorf_1 after the correction: +5 ms.
  - Rotation 9° (pitch) and speed x0.968 from the Doppler fit: not applied. A fit of the radar points to the Hesai map
    disagrees (+4.5° on all points, -3..-6° on structures), the reported elevations are compressed (slope 0.7-0.9 against
    the Doppler-implied ones), and the strongest Doppler per frame reaches the full speed (p90 0.99). Both come from the
    radar's elevation estimates, not the mount; the nominal extrinsic stays.

### Overview visualizations (explorer stage "Overview")

`scripts/overview/run_all.py` writes result visualizations into `<mission>/overview/` after the inspection; a
missing input leaves an item out with the reason, a failing one makes the stage WARNING, nothing blocks:

- GNSS map: `<prefix>_gps_map_tc.html` (folium; satellite tiles load when it is opened in a browser) and
  `<prefix>_tc.gpx` from the IE TC solution (`cpt7/gpx_converter_automated.py`, offline: no sheet, no geocoding).
- Preview video: `<prefix>_preview_video.mp4` + poster PNG, the GrandTour YouTube preview
  (`box_converter/youtube/preview_video.py`): the anonymized HDR cameras, the leg odometry path and the Livox and
  Hesai clouds from above.
- Alphasense and ground truth: `<prefix>_alphasense_gt.mp4` + poster PNG (`box_converter/youtube/alphasense_gt_video.py`):
  the five anonymized Alphasense cameras in their mounting layout with the IE TC path (else the AP20 prism) between
  the side cameras.

Videos take one frame per 0.5 s of the mission at 10 fps (5x real time), H.264 in the processing image, over the
mission registry's cut (else the whole recording). On dubendorf_1 (6 min) both videos take about 5-8 min each.

## Mission registry

`box_auto/cfg/missions.yaml` is the one place for mission-specific settings: every recording on the grandtour SSD
(keys as the explorer lists them) and the 71 missions of the 2024 release (`on_ssd: false`, keyed by mission id).
Per entry: `kind`, `robot`/`radar` for the RAW check, `note`, `aliases`, `cut` (release and overview interval, UNIX
seconds; null = whole recording), `stim` (offset and slips), `marked`, `fixed`; 2024 entries also `tags` and
`sheet_2024`, the Google sheet's mission_overview row as it was on 2026-11-09. `read_sheet_data()` returns those rows
and `cfg/topic_overview_2024.json` instead of reading the sheet, so the 2024 scripts work offline. The ledger reads
the registry through its `mission_profiles` setting and writes the entry's key into each working copy
(`known_gaps.json`). The release takes `start_time`/`stop_time` from the registry's cut; a release config that also
sets them is refused.

## 18. Plan the complete release

```bash
python3 "$GT_REPO/box_utils/box_kleinkram/upload_clean_mission.py" \
  --config "$GT_RELEASE_CONFIG" --mission-data "$MISSION_DATA" \
  --camera-review "$MISSION_DATA/camera_review.yaml" --plan
```

Exit 0 means the configured input/topic/review prerequisites pass; exit 2
reports blockers. Geometric/image-pair checks also run during export. The
mission's `blocked_outputs` contains explicit unresolved data requirements;
update it only after their recorded resolution. An absent required output
cannot be made valid by changing its public name.

Streams that were never recorded (for example silver1, where the robot's npc
computer did not start: no VLP-16, no left/right depth cameras, no elevation
map) are marked per recording in the mission registry `box_auto/cfg/missions.yaml`
(`marked: {stream key: why}`). The ledger copies these marks into the working
copy as `known_gaps.json`, skips stages that only process such a stream and runs
multi-sensor stages without it (stage status `SKIPPED_MARKED`). The plan then
leaves exactly those topics out, still exports everything else in the same bag,
and lists them with their reason under `not_recorded` in `release_manifest.json`.
A marked stream whose input does exist is processed and released normally; an
unmarked missing stream is still a blocker.

For a genuinely scoped partial delivery, select an explicit subset with
`--outputs`, including a TF preset when exporting radar or ZED cameras. Label
the result as a subset. The complete example profile has 24 outputs when radar
is enabled; optional heading would be additional for another recording.

## 19. Export and verify the published bags

```bash
export GT_RELEASE=/path/to/new-chiyun-release
python3 "$GT_REPO/box_utils/box_kleinkram/upload_clean_mission.py" \
  --config "$GT_RELEASE_CONFIG" --mission-data "$MISSION_DATA" \
  --camera-review "$MISSION_DATA/camera_review.yaml" \
  --output-directory "$GT_RELEASE"
```

The destination must be new. Export stages all selected bags and publishes the
directory after validation. The result uses `${GT_MISSION}_<public_bag_name>`
and the sheet's public topics. The manifest records input configuration/review
hashes, output topic counts and bag hashes. Verify hashes after copying it:

```bash
python3 - <<'PY'
import hashlib, json, os
from pathlib import Path
root = Path(os.environ['GT_RELEASE'])
report = json.loads((root / 'release_manifest.json').read_text())
for name, expected in report['outputs'].items():
    digest = hashlib.sha256()
    with (root / name).open('rb') as stream:
        for block in iter(lambda: stream.read(8 * 1024 * 1024), b''):
            digest.update(block)
    assert digest.hexdigest() == expected['sha256'], name
print('Verified', len(report['outputs']), 'release bag hashes')
PY
```

Check the final topic/type/frame inventory against the selected mapping, inspect
image/depth orientation and TF, and record coverage gaps and calibration
decisions with the release. The legacy `verify_release.py` checks for a fixed
34-file cloud release and is not the completeness test for this variable
Boxi/radar profile. Local export does not upload; remote publication is a
separate deliberate action using the reviewed destination mission.

## Validation status of the example

Already exercised: full raw ROS1/MCAP readability and backup hashes; short actual
ZED replay; public camera projection/pixel checks; both TF presets and all
3,784 radar timestamps; unchanged radar cloud payloads; DLIO input selection;
compiled Livox undistortion on controlled geometry; one-image Gen1 inference.

Still required for a full release: calibration applicability decision; CPT7
RAWIMUSX input conversion; measured STIM time metadata; ZED auxiliary pressure/
covariance handling; execution and review of the full derived pipeline and
camera anonymization. AP20 coverage gaps are retained as recording limitations.
Optional heading is implemented and tested with synthetic messages; this
indoor example provides no heading measurements for real-data validation.
