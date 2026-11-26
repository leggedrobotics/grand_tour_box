# Local GrandTour release configuration

Start with the [numbered RAW-to-RELEASE runbook](RAW_TO_RELEASE.md) for the full
processing sequence. This page describes the final export contracts.

The public dataset's output names are the contract. `grandtour_release_mapping.yaml`
retains those topic/bag names, the ZED side swap and the SDK-left/public-right
depth reference. Its input names describe the current processing scripts:

- ZED depth/confidence: `/compressed`, plain 16-bit PNG, not `compressedDepth`.
- ZED RGB and CameraInfo: the same anonymized native replay bag. Raw SDK
  intrinsics are retained for raw RGB; SDK rectified intrinsics are retained for
  depth. Archived raw intrinsics are never substituted into rectified depth.
- HDR and Alphasense CameraInfo: the anonymized bags retain the calibration
  applied in place by `update_calibration.py`.
- Radar extension: `radar.bag`, `/boxi/radar/points`, original `ti_mmwave_0` frame.
- Optional heading extension: `cpt7_heading.bag`, `/boxi/cpt7/heading2`, complete
  `novatel_oem7_msgs/HEADING2` messages with their original source frame.

`chiyun_radar_test_hall_long_REAL.yaml` lists 24 applicable output bags. It omits
ANYmal sensor bags and GNSS trajectories absent from this indoor recording.
The bag prefix is `2026-01-19-10-04-30` (UTC); null time bounds retain all samples.
The raw recording stays separate from the working directory.

From the repository root, after sourcing the ROS workspace:

```bash
python3 box_utils/box_kleinkram/upload_clean_mission.py \
  --config box_utils/box_kleinkram/configs/chiyun_radar_test_hall_long_REAL.yaml \
  --mission-data /path/to/processed-working-copy \
  --plan
```

The high-level `postprocessing.yaml` selects `robot_type` and `radar` using the
same precedence as TF preparation. Radar is disabled in repository defaults.
For this radar mission, set `radar: true` in the working copy's settings before
both TF preparation and release export. The exporter requires a calibrated
radar connection in each selected TF preset and retains its provenance topic.

To export after completing the reported prerequisites:

```bash
python3 box_utils/box_kleinkram/upload_clean_mission.py \
  --config box_utils/box_kleinkram/configs/chiyun_radar_test_hall_long_REAL.yaml \
  --mission-data /path/to/processed-working-copy \
  --camera-review /path/to/camera_review.yaml \
  --output-directory /path/to/new-release
```

`--outputs radar.bag tf_model.bag` selects an explicit subset for testing or
separate delivery. Without it, all configured, enabled outputs are required.
Missing topics, conflicting TF, stale reviews, bad image geometry or empty time
windows fail the export. Every output is staged before the complete directory
is published. Existing release directories are preserved. The manifest records
configuration/review hashes, topic counts and output hashes.

The script performs local export by default and has no import-time network or
spreadsheet access. `--upload-mission-id UUID` explicitly requests upload after
a complete export. `--plan` cannot upload.

## ZED mounting convention

The dataset replay launch fixes SDK `camera_flip=OFF`, `flip_images=false`, and
`save_unrectified=true`. Its convention marker survives anonymization. At final
export, native left becomes public right and native right becomes public left.
Pixels rotate exactly 180 degrees by index reversal. CameraInfo K/P/R and
tangential distortion coefficients undergo the corresponding transformation.
TF receives native-optical-to-public aliases with Rz(pi); all original extrinsics
remain intact. Existing incompatible public camera frames cause an error.

Depth/confidence use lossless pixel reversal without interpolation or a unit
change. Depth remains in millimetres and confidence in the SDK's [1, 100] units.
Every ZED image must have CameraInfo with the same timestamp, dimensions and
public frame. The minimal/model TF presets are validated independently because
their trees intentionally differ.

## Optional CPT7 heading

Add `cpt7_heading.bag` to a mission profile's `outputs` list when the merged
`*_nuc_cpt7.bag` contains `/gt_box/cpt7/heading2`. This uses the existing driver
and recording support; only the public export is new. The Chiyun example has
no HEADING2 messages or corresponding OEM7 packets and leaves it unselected.
Explicit selection with a missing/empty/wrong-type source fails the plan.

The exporter renames the topic to `/boxi/cpt7/heading2` and preserves the entire
message byte-for-byte, including the original frame, solution status/type,
baseline length, heading/pitch, standard deviations, source IDs, satellite
counts and `nov_header`. Invalid-status messages remain in the stream so that
loss of solution is visible. Consumers must check status and uncertainty.

Time has two meanings here: the driver's ROS header is stamped at publication,
while `nov_header` retains the receiver's GPS week/milliseconds and time status.
As for other header-bearing release topics, the exported bag record time is
the unchanged ROS header stamp; it is not silently replaced by GPS time. Use
the receiver timestamp only with a validated GPS-to-UTC conversion and clock
status. Neither a 37-second adjustment nor a heading offset is applied.

HEADING2 describes the antenna-baseline direction clockwise from true north.
Document the baseline/source and any receiver HEADINGOFFSET before interpreting
it as body orientation. Preserve this measurement alongside the existing IE
orientation; no new body quaternion or TF is inferred from it. The applicable
sensor definition is [NovAtel HEADING2](https://docs.novatel.com/OEM7/Content/Logs/HEADING2.htm).

## Anonymization and review

Run the existing anonymizer for HDR, Alphasense and both ZED RGB topics. Native
ZED provenance selects upright inference; redacted images are returned to native
orientation so their CameraInfo stays valid until release export. Preserve all
CameraInfo and provenance messages. Use the output filenames in the mapping;
standalone runs can select them with `--output`.

Complete a review for **each entire anonymized input bag**, including checks for
missed faces/plates and adequate obscuration. Detection counts or a successful
single-image smoke test do not establish full recording quality. Copy
`camera_review.example.yaml` to a working location and fill it after review.
The exporter requires matching SHA-256, reviewed topics, reviewer and review
time, plus one detection-count record per image. Changed bags require a new
review. Test samples must remain separate from full release inputs.

## Remaining mission-specific data requirements

This recording's SVO replay provides VIO but its sensor readings are in
`*_jetson_zed_sensors*.bag`. The mission profile therefore overrides the sensor
input mapping. Its auxiliary barometer starts at **9,722,794.53125 Pa**.
The current SDK header documents hPa while the stored value is implausible for
ambient pressure. A scale correction cannot be justified from the value alone.
`zed2i_prop.bag` has an explicit block until recorded SDK pressure units
and reviewed IMU covariance metadata are resolved. Magnetometer and barometer
frames are not required in TF for this release. Other output subsets can be
prepared independently.

Full release also requires the configured derived inputs (calibrated/anonymized
cameras, IMU processing, LiDAR processing and trajectories). The planner reports
their exact filenames/topics. The configuration does not claim that these
processing stages or a full camera review have already completed.
