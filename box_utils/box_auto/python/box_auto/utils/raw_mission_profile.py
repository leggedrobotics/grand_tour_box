"""RAW capture contract, traced from recording YAML and the active sensor drivers.

No release-topic or postprocessing filenames belong here. References are relative
repository paths so a reviewer can trace each expectation to its producer.
"""
from dataclasses import dataclass
import re


@dataclass(frozen=True)
class Sensor:
    key: str
    label: str
    topics: tuple
    required: bool = True
    clock: str = 'epoch'
    companion: tuple = ()
    evidence: str = 'box_utils/box_recording/cfg/box_default.yaml'
    # May start some seconds late and cover less of the mission (AP20): coverage is reported, not judged, and the
    # stream does not set the mission's recording interval.
    lenient_interval: bool = False


# Checked items that are not topic streams (files, the hosts' clock sync): profile keys for marking or fixing them, and
# their row label.
FILE_SENSORS = {'zed_svo': 'ZED stereo SVO', 'box_clock': 'Box clocks · PTP sync'}
# Recorded streams without a checker row (a missing robot bag is information there) that a mission profile can still
# mark as not recorded, so processing and the release leave them out: key -> (label, source topics).
EXTRA_MARKS = {'elevation_map': ('ANYmal elevation map', ('/near_field_mapping/elevation_map',)),
               # Inertial Explorer's GNSS+INS solution (made outside the pipeline): marked where there is none (indoors, no
               # receiver log or no CPT7 IMU), so its absence is a known fact, not a problem.
               'ie_tc': ('Inertial Explorer TC solution', tuple('/boxi/inertial_explorer/tc/' + name for name in (
                   'odometry', 'navsatfix', 'navsatfix_origin', 'origin', 'raw', 'cpt7_imu_acc_bias', 'cpt7_imu_gyro_drift')))}
# Marks that cover whole processed inputs (the release leaves every topic of a missing marked input out).
MARKED_INPUTS = {'ie_tc': ('*_cpt7_ie_tc.bag', '*_cpt7_ie_tc_stepfixed.bag')}


def marked_topics(key):
    """RAW topics a profile mark covers: the stream's topics and companions (camera_info, timestamps)."""
    if key in EXTRA_MARKS:
        return EXTRA_MARKS[key][1]
    sensor = next((s for s in sensors(robot=True, radar=True) if s.key == key), None)
    return tuple(sensor.topics) + tuple(sensor.companion) if sensor else ()


def sensors(robot=False, radar=False):
    result = []
    for camera in ('front', 'left', 'right'):
        prefix = '/gt_box/hdr_' + camera
        result.append(Sensor('hdr_' + camera, 'HDR ' + camera, (prefix + '/image_raw/compressed',),
                             companion=(prefix + '/camera_info', prefix + '/kernel_timestamp', prefix + '/v4l2_timestamp')))
    for number in range(1, 6):
        prefix = f'/gt_box/alphasense_driver_node/cam{number}/color'
        result.append(Sensor('alpha' + str(number), f'Alphasense camera {number}', (prefix + '/image/compressed',),
                             companion=(prefix + '/camera_info',)))
    result += [
        Sensor('hesai', 'Hesai lidar · raw packets', ('/gt_box/hesai/packets',),
               evidence='box_bringup/bringup_hesai/config/hesaiXT32_config.yaml'),
        Sensor('livox', 'Livox lidar', ('/gt_box/livox/lidar',)),
        Sensor('adis', 'ADIS IMU', ('/gt_box/adis16475_node/imu',)),
        Sensor('stim', 'STIM IMU', ('/gt_box/stim320/imu',)),
        Sensor('alpha_imu', 'Alphasense IMU', ('/gt_box/alphasense_driver_node/imu',)),
        Sensor('livox_imu', 'Livox IMU', ('/gt_box/livox/imu',)),
        Sensor('cpt7_imu', 'CPT7 IMU', ('/gt_box/cpt7/imu/data_raw', '/gt_box/cpt7/corrimu'), clock='cpt7'),
        Sensor('cpt7_clock', 'CPT7 receiver clock', ('/gt_box/cpt7/time',), clock='publication'),
        Sensor('cpt7_gnss', 'CPT7 GNSS observations', ('/gt_box/cpt7/bestgnsspos', '/gt_box/cpt7/bestpos', '/gt_box/cpt7/gps/fix'), clock='publication'),
        Sensor('ap20', 'AP20 IMU · device clock', ('/ap20/imu', '/gt_box/ap20/imu_debug'), clock='device',
               companion=('/gt_box/ap20/timestamp_debug',), lenient_interval=True),
        Sensor('ap20_trigger', 'AP20 GPIO timing reference', ('/gt_box/ap20/timestamp_debug',), lenient_interval=True),
        Sensor('ap20_prism', 'AP20 prism observations', ('/ap20/tps', '/gt_box/ap20/position_debug'), required=False, clock='device',
               lenient_interval=True),
        Sensor('zed_imu', 'ZED auxiliary IMU · USB', ('/gt_box/zed2i_recording_driver/imu',), clock='usb'),
    ]
    if radar:
        result.append(Sensor('radar', 'TI radar', ('/ti_mmwave/radar_scan_pcl_0',), evidence='box_utils/box_recording/cfg/box_radar.yaml'))
    if robot:
        result.append(Sensor('anymal_imu', 'ANYmal IMU', ('/sensors/imu',), evidence='box_utils/box_recording/cfg/robot.yaml'))
        result.append(Sensor('velodyne', 'ANYmal Velodyne · raw packets', ('/lidar/packets',), evidence='box_utils/box_recording/cfg/robot.yaml'))
        for camera in ('front_upper', 'front_lower', 'rear_upper', 'rear_lower', 'left', 'right'):
            prefix = '/depth_camera_' + camera
            result.append(Sensor('depth_' + camera, 'ANYmal depth ' + camera.replace('_', ' '), (prefix + '/depth/image_rect_raw',),
                                 companion=(prefix + '/depth/camera_info',), evidence='box_utils/box_recording/cfg/robot.yaml'))
        # These topics were recorded on older missions but are commented out in
        # today's robot.yaml. Inspect if present; their absence is not a failure.
        for camera in ('front', 'rear'):
            prefix = '/wide_angle_camera_' + camera
            result.append(Sensor('wide_' + camera, 'ANYmal wide-angle ' + camera, (prefix + '/image_color/compressed',),
                                 required=False, companion=(prefix + '/camera_info',), evidence='box_utils/box_recording/cfg/robot.yaml'))
    return result


RAW_GROUPS = {
    'jetson': ('adis', 'ap20_aux', 'stim', 'zed_sensors', 'hdr', 'hdr_front', 'hdr_left', 'hdr_right'),
    'nuc': ('alphasense', 'cpt7', 'hesai', 'livox', 'radar'),
    'lpc': ('anymal_imu', 'depth_cameras'),
    'npc': ('depth_cameras', 'velodyne', 'wide_angle_cameras'),
}
RAW_BAG = re.compile(r'^(?P<prefix>.+)_(?P<host>jetson|nuc|lpc|npc)_(?P<group>' +
                     '|'.join(sorted({name for names in RAW_GROUPS.values() for name in names}, key=len, reverse=True)) +
                     r')(?:_(?P<part>\d+))?\.bag$')


def raw_bag_identity(path):
    match = RAW_BAG.fullmatch(path.name)
    if match and match['group'] in RAW_GROUPS[match['host']]:
        return (match['prefix'], match['host'], match['group']), int(match['part']) if match['part'] else None
    return None


MESSAGE_TYPES = {
    'hesai': ('UdpFrame',),
    'livox': ('PointCloud2', 'CustomMsg'),
    'radar': ('PointCloud2',),
    'velodyne': ('VelodyneScan',),
    'cpt7_imu': ('Imu', 'CORRIMU'),
    'cpt7_clock': ('TIME',),
    'cpt7_gnss': ('BESTPOS', 'BESTGNSSPOS', 'NavSatFix'),
    'ap20': ('Imu', 'ImuDebug'),
    'ap20_trigger': ('TimestampDebug',),
    'ap20_prism': ('PointStamped', 'PositionDebug'),
    **{key: ('Imu',) for key in ('adis', 'stim', 'alpha_imu', 'livox_imu', 'zed_imu', 'anymal_imu')},
}


# Recording start restarts AP20 streaming: box_recording rosbag_record_coordinator.py (ap20_stop_recording) disables
# it 2 s after the jetson recorder starts, and the driver (ap20_driver_ros simple_ap20_node.cpp, RUNNING ->
# RESTARTING_STREAMING) re-enables it, so a short burst and a ~3 s pause precede continuous data. The AP20 matcher
# (box_auto/scripts/ap20/ap20_python_online_matcher.py, BAG_START_OFFSET_SEC) skips that start of the bag.
AP20_START_OFFSET_S = 2.0
AP20_TOPICS = ('/ap20/imu', '/ap20/tps', '/gt_box/ap20/imu_debug', '/gt_box/ap20/position_debug', '/gt_box/ap20/timestamp_debug')

# AP20 may pause and come back (driver streaming restart, device reset, missing or out-of-sequence GPIO stamps); the
# matcher resumes after each pause. Pauses longer than AP20_PAUSE_S are listed, not judged. Only data that stops and
# does not come back is judged: the jetson recorder closes ap20_aux first (box_default.yaml order,
# rosbag_record_node.py stop_bag_process), so AP20 normally ends some seconds (0.9-7.8 s on the GrandTour SSD) before
# the other jetson bags. AP20 ending more than AP20_STOP_TOLERANCE_S before them stopped before the recording did.
AP20_STREAMED = ('/ap20/imu', '/gt_box/ap20/imu_debug', '/gt_box/ap20/timestamp_debug')
AP20_PAUSE_S = 0.1
AP20_STOP_TOLERANCE_S = 15.0

# ANYmal recorder bags outside the sensor contract (box_utils/box_recording/cfg/robot.yaml). Their coverage is
# reported; their absence is not a failure.
ROBOT_BAGS = (('lpc', 'state_estimator', 'ANYmal state estimator'), ('lpc', 'tf', 'ANYmal TF'),
              ('lpc', 'general', 'ANYmal general (actuators, battery, joystick)'),
              ('lpc', 'locomotion', 'ANYmal locomotion debug'), ('npc', 'elevation_mapping', 'ANYmal elevation map'))
RECORDER_CONFIGS = ('box_default.yaml', 'box_radar.yaml', 'robot.yaml')
# Recorded on older missions; commented out in today's robot.yaml (see the wide-angle sensors above).
LEGACY_PRODUCERS = {f'/wide_angle_camera_{camera}/{name}': 'npc_wide_angle_cameras'
                    for camera in ('front', 'rear') for name in ('image_color/compressed', 'camera_info')}
_PRODUCERS = []


def recorder_producers():
    """Topic -> {'<host>_<bag group>'} from the recording YAML; empty when the checkout's configs are absent."""
    if not _PRODUCERS:
        import yaml
        from pathlib import Path
        producers = {}
        folder = Path(__file__).resolve().parents[5] / 'box_utils/box_recording/cfg'
        for name in RECORDER_CONFIGS:
            path = folder / name
            if not path.is_file():
                continue
            for host, entry in (yaml.safe_load(path.read_text()) or {}).items():
                for group, topics in ((entry or {}).get('bags') or {}).items() if isinstance(entry, dict) else ():
                    for topic in topics or ():
                        producers.setdefault(topic, set()).add(f'{host}_{group}')
        for topic, group in LEGACY_PRODUCERS.items():
            producers.setdefault(topic, set()).add(group)
        _PRODUCERS.append(producers)
    return _PRODUCERS[0]


def expected_message_types(sensor):
    if sensor.key in MESSAGE_TYPES:
        return MESSAGE_TYPES[sensor.key]
    if sensor.key.startswith(('hdr_', 'alpha', 'depth_', 'wide_')):
        return ('CompressedImage', 'Image')
    return ()  # Observed additional streams have no declared type contract.
