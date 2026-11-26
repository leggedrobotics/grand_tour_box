"""ROS1 bag -> MCAP converter (scripts/special/generizableROS2conversion.py) end to end: small ROS 1 bags are written
and converted in the converter's conda environment (rosbags 0.10, mcap 1.3); the MCAP is read back with the schemas
stored in it. Skipped when that environment is not installed."""
import json
from pathlib import Path
import subprocess
import tempfile
import textwrap
import unittest

CONDA_PYTHON = Path.home() / 'anaconda3/envs/boxi_ros2_convert/bin/python'
CONVERTER = Path(__file__).resolve().parents[1] / 'python/box_auto/scripts/special/generizableROS2conversion.py'

WRITE_BAGS = textwrap.dedent('''
    import sys
    from pathlib import Path
    import numpy as np
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg
    folder = Path(sys.argv[1])
    ts = get_typestore(Stores.ROS1_NOETIC)
    ts.register(get_types_from_msg("""std_msgs/Header header
    float64 resolution
    float64 length_x
    float64 length_y
    geometry_msgs/Pose pose""", "grid_map_msgs/msg/GridMapInfo"))
    ts.register(get_types_from_msg("""grid_map_msgs/GridMapInfo info
    string[] layers
    string[] basic_layers
    std_msgs/Float32MultiArray[] data
    uint16 outer_start_index
    uint16 inner_start_index""", "grid_map_msgs/msg/GridMap"))
    ts.register(get_types_from_msg("time stamp\\nuint8[] data", "test_driver/msg/Packet"))
    ts.register(get_types_from_msg("Header header\\ntest_driver/Packet[] packets", "test_driver/msg/Frame"))
    ts.register(get_types_from_msg("float32 pcCurrent\\nfloat32 batteryVoltage", "test_driver/msg/Power"))  # ROS 1 camelCase
    T = ts.types
    Time = T["builtin_interfaces/msg/Time"]
    def header(sec, frame):
        return T["std_msgs/msg/Header"](seq=7, stamp=Time(sec=sec, nanosec=5), frame_id=frame)
    pose = T["geometry_msgs/msg/Pose"](T["geometry_msgs/msg/Point"](1.0, 2.0, 3.0), T["geometry_msgs/msg/Quaternion"](0.0, 0.0, 0.0, 1.0))

    def write(name, items):
        with Writer(folder / name) as writer:
            connections = {}
            for topic, typename, msg, sec in items:
                if topic not in connections:
                    connections[topic] = writer.add_connection(topic, typename, typestore=ts)
                writer.write(connections[topic], sec * 10**9 + 100, ts.serialize_ros1(msg, typename))

    layout = T["std_msgs/msg/MultiArrayLayout"]([T["std_msgs/msg/MultiArrayDimension"]("column_index", 2, 4),
                                                 T["std_msgs/msg/MultiArrayDimension"]("row_index", 2, 2)], 0)
    grid = T["grid_map_msgs/msg/GridMap"](
        T["grid_map_msgs/msg/GridMapInfo"](header(100, "map"), 0.04, 0.08, 0.08, pose), ["elevation"], [],
        [T["std_msgs/msg/Float32MultiArray"](layout, np.array([1.5, np.nan, -2.0, 4.25], dtype=np.float32))], 0, 1)
    marker = T["visualization_msgs/msg/Marker"](
        header=header(101, "base"), ns="test", id=3, type=2, action=0, pose=pose,
        scale=T["geometry_msgs/msg/Vector3"](1.0, 1.0, 1.0), color=T["std_msgs/msg/ColorRGBA"](1.0, 0.0, 0.0, 1.0),
        lifetime=T["builtin_interfaces/msg/Duration"](sec=0, nanosec=0), frame_locked=False,
        points=[T["geometry_msgs/msg/Point"](0.0, 1.0, 2.0)], colors=[], text="hello", mesh_resource="",
        mesh_use_embedded_materials=False)
    packets = [T["test_driver/msg/Packet"](Time(sec=102, nanosec=i), np.arange(i, i + 1206, dtype=np.uint8)) for i in range(3)]
    status = T["sensor_msgs/msg/NavSatStatus"](status=2, service=1)
    fix = T["sensor_msgs/msg/NavSatFix"](header(103, "gnss"), status, 47.4, 8.5, 450.0, np.arange(9, dtype=np.float64), 2)
    write("mixed.bag", [
        ("/elevation_map", "grid_map_msgs/msg/GridMap", grid, 100),
        ("/marker", "visualization_msgs/msg/Marker", marker, 101),
        ("/lidar/packets", "test_driver/msg/Frame", T["test_driver/msg/Frame"](header(102, "lidar"), packets), 102),
        ("/gnss/fix", "sensor_msgs/msg/NavSatFix", fix, 103),
        ("/notes", "std_msgs/msg/String", T["std_msgs/msg/String"]("radar calibration applied"), 104),
        ("/power", "test_driver/msg/Power", T["test_driver/msg/Power"](1.5, 48.25), 105),
    ])
    write("empty.bag", [])
''')

READ_MCAP = textwrap.dedent('''
    import json, sys
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    out = {}
    with open(sys.argv[1], "rb") as handle:
        reader = make_reader(handle, decoder_factories=[DecoderFactory()])
        chunks = {chunk.compression for chunk in reader.get_summary().chunk_indexes}
        for schema, channel, message, ros in reader.iter_decoded_messages():
            out[channel.topic] = dict(schema=schema.name, publish=message.publish_time, log=message.log_time, msg=repr(ros))
            if channel.topic == "/elevation_map":
                out[channel.topic].update(frame=ros.header.frame_id, resolution=ros.info.resolution, data=[str(v) for v in ros.data[0].data],
                                          dims=[(d.label, d.size, d.stride) for d in ros.data[0].layout.dim], inner=ros.inner_start_index)
            if channel.topic == "/marker":
                out[channel.topic].update(text=ros.text, texture=ros.texture_resource, uv=len(ros.uv_coordinates), mesh=ros.mesh_file.filename)
            if channel.topic == "/lidar/packets":
                out[channel.topic].update(frame=ros.header.frame_id, packets=[(p.stamp.nanosec, list(p.data[:3]), len(p.data)) for p in ros.packets])
            if channel.topic == "/gnss/fix":
                out[channel.topic].update(lat=ros.latitude, status=ros.status.status, cov=list(ros.position_covariance))
            if channel.topic == "/notes":
                out[channel.topic].update(data=ros.data)
            if channel.topic == "/power":
                out[channel.topic].update(values=[ros.pc_current, ros.battery_voltage])
    out["_chunks"] = sorted(chunks)
    print(json.dumps(out))
''')


@unittest.skipUnless(CONDA_PYTHON.is_file(), 'converter environment (boxi_ros2_convert) not installed')
class ConverterEndToEndTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        subprocess.run([str(CONDA_PYTHON), '-c', WRITE_BAGS, str(self.folder)], check=True, capture_output=True)

    def convert(self, bag, *options):
        return subprocess.run([str(CONDA_PYTHON), str(CONVERTER), '--inbag', str(bag), '--print-random-sample', '0', *options],
                              capture_output=True, text=True)

    def read(self, path):
        done = subprocess.run(['python3', '-c', READ_MCAP, str(path)], capture_output=True, text=True, check=True)
        return json.loads(done.stdout)

    def test_every_type_is_converted_with_its_values(self):
        done = self.convert(self.folder / 'mixed.bag', '--zstd-level', '19')
        self.assertEqual(done.returncode, 0, done.stderr)
        out = self.read(self.folder / 'mixed.mcap')
        grid = out['/elevation_map']  # ROS 1 GridMap keeps its header in info
        self.assertEqual((grid['frame'], grid['resolution'], grid['inner']), ('map', 0.04, 1))
        self.assertEqual(grid['data'], ['1.5', 'nan', '-2.0', '4.25'])
        self.assertEqual(grid['dims'], [['column_index', 2, 4], ['row_index', 2, 2]])
        self.assertEqual(grid['publish'], 100 * 10**9 + 5)
        marker = out['/marker']  # ROS 2 Jazzy Marker: the fields ROS 1 lacks are empty
        self.assertEqual((marker['text'], marker['texture'], marker['uv'], marker['mesh']), ('hello', '', 0, ''))
        packets = out['/lidar/packets']  # a type ROS 2 does not know: defined from the bag
        self.assertEqual(packets['schema'], 'test_driver/msg/Frame')
        self.assertEqual(packets['packets'], [[0, [0, 1, 2], 1206], [1, [1, 2, 3], 1206], [2, [2, 3, 4], 1206]])
        self.assertEqual((packets['frame'], packets['publish']), ('lidar', 102 * 10**9 + 5))
        fix = out['/gnss/fix']
        self.assertEqual((fix['lat'], fix['status'], fix['cov']), (47.4, 2, [float(i) for i in range(9)]))
        self.assertEqual((out['/notes']['data'], out['/notes']['publish']), ('radar calibration applied', 104 * 10**9 + 100))
        self.assertEqual(out['/power']['values'], [1.5, 48.25])  # field names ROS 2 forbids: snake_case
        self.assertIn('pcCurrent -> pc_current', done.stderr)
        self.assertEqual(out['_chunks'], ['zstd'])
        self.assertIn('converted field by field', done.stderr)

    def test_failures_leave_no_file_and_keep_an_existing_one(self):
        done = self.convert(self.folder / 'empty.bag')
        self.assertEqual(done.returncode, 1)
        self.assertIn('no messages', done.stderr)
        self.assertEqual(sorted(path.name for path in self.folder.iterdir()), ['empty.bag', 'mixed.bag'])
        broken = self.folder / 'broken.bag'
        broken.write_bytes((self.folder / 'mixed.bag').read_bytes()[:600])
        (self.folder / 'broken.mcap').write_bytes(b'an earlier conversion')
        self.assertEqual(self.convert(broken).returncode, 1)
        self.assertEqual((self.folder / 'broken.mcap').read_bytes(), b'an earlier conversion')
        self.assertFalse(any(path.name.endswith('.partial') for path in self.folder.iterdir()))


if __name__ == '__main__':
    unittest.main()
