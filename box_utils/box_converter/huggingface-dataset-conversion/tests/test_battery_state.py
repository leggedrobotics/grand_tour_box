"""Round-trip pdb_msgs/BatteryState through a real bag, the bag reader and the battery parser."""

import ast
import __future__
from pathlib import Path
import sys
import tempfile
import unittest

import genpy.dynamic
import numpy as np
import rosbag
import rospy

sys.path.insert(0, str(Path(__file__).parents[1]))
from dataset_builder.dataset_config import ArrayType  # noqa: E402
from dataset_builder.dataset_config import BatteryStateTopic  # noqa: E402
from dataset_builder.dataset_config import _build_battery_state_single_topic_attributes  # noqa: E402
from dataset_builder.utils import messages_in_bag_with_topic  # noqa: E402

ROOT = Path(__file__).parents[1] / "dataset_builder"


def load_functions(path, names):
    nodes = [n for n in ast.parse(path.read_text()).body if isinstance(n, ast.FunctionDef) and n.name in names]
    namespace = {"np": np}
    exec(
        compile(ast.Module(body=nodes, type_ignores=[]), str(path), "exec", flags=__future__.annotations.compiler_flag),
        namespace,
    )
    return namespace


parse_battery_state = load_functions(ROOT / "message_parsing.py", ["_parse_battery_state"])["_parse_battery_state"]
np_arrays_from_buffer = load_functions(ROOT / "build_data.py", ["_np_arrays_from_buffered_messages"])[
    "_np_arrays_from_buffered_messages"
]

# Definition as recorded in the GrandTour *_anymal_state.bag files (comments stripped).
PDB_BATTERY_STATE = """\
Header header
bool is_connected
SensorValue cell_temperature
SensorValue fet_temperature
SensorValue bms_temperature
SensorValue voltage
float32 cell_voltage_imbalance
SensorValues cell_voltages
SensorValue current
SensorValue state_of_charge
SensorValue humidity
SensorValue pressure
SensorValue no_valid_messages
uint8 status
uint16 battery_status
uint32 safety_status
================================================================================
MSG: std_msgs/Header
uint32 seq
time stamp
string frame_id
================================================================================
MSG: pdb_msgs/SensorValue
float32 value
uint8 status
================================================================================
MSG: pdb_msgs/SensorValues
float32[] values
uint8 status
"""

TOPIC = BatteryStateTopic(
    alias="anymal_state_battery",
    topic="/anymal/battery_state",
    file="",
    description="",
    number_of_cells=12,
)


class BatteryState(unittest.TestCase):
    def setUp(self):
        classes = genpy.dynamic.generate_dynamic("pdb_msgs/BatteryState", PDB_BATTERY_STATE)
        sensor_value = classes["pdb_msgs/SensorValue"]
        self.msg = classes["pdb_msgs/BatteryState"]()
        self.msg.header.stamp = rospy.Time(1730638811, 500)
        self.msg.is_connected = True
        self.msg.cell_temperature = sensor_value(23.75, 1)
        self.msg.fet_temperature = sensor_value(33.25, 1)
        self.msg.bms_temperature = sensor_value(30.99, 1)
        self.msg.voltage = sensor_value(45.766, 1)
        self.msg.cell_voltage_imbalance = 0.013
        self.msg.cell_voltages.values = [3.81 + 0.001 * i for i in range(12)]
        self.msg.current = sensor_value(-32.767, 1)
        self.msg.state_of_charge = sensor_value(0.6646, 1)
        self.msg.humidity = sensor_value(32.6846, 1)
        self.msg.pressure = sensor_value(78.0, 1)
        self.msg.status = 2
        self.msg.battery_status = 199
        self.msg.safety_status = 0

    def test_values_survive_bag_reader_and_parser(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "battery.bag"
            with rosbag.Bag(str(path), "w") as bag:
                bag.write(TOPIC.topic, self.msg, self.msg.header.stamp)
            (msg,) = list(messages_in_bag_with_topic(path, TOPIC.topic, progress_bar=False))

        parsed = parse_battery_state(msg, TOPIC)
        f32 = np.float32
        self.assertEqual(parsed["cell_temperature"], f32(23.75))
        self.assertEqual(parsed["fet_temperature"], f32(33.25))
        self.assertEqual(parsed["bms_temperature"], f32(30.99))
        self.assertEqual(parsed["voltage"], f32(45.766))
        self.assertEqual(parsed["current"], f32(-32.767))
        self.assertEqual(parsed["state_of_charge"], f32(0.6646))
        self.assertEqual(parsed["humidity"], f32(32.6846))
        self.assertEqual(parsed["pressure"], f32(78.0))
        self.assertEqual(parsed["cell_voltage_imbalance"], f32(0.013))
        np.testing.assert_array_equal(parsed["cell_voltages"], np.array(self.msg.cell_voltages.values, dtype=f32))
        self.assertEqual((parsed["status"], parsed["battery_status"], parsed["safety_status"]), (2, 199, 0))

        attributes = _build_battery_state_single_topic_attributes(TOPIC)
        self.assertEqual(set(parsed), set(attributes))
        record = {"timestamp": msg.header.stamp.to_sec(), "sequence_id": msg.header.seq, **parsed}
        attributes = {
            "timestamp": ArrayType(tuple(), np.float64),
            "sequence_id": ArrayType(tuple(), np.uint64),
            **attributes,
        }
        arrays = np_arrays_from_buffer([record], attributes)
        self.assertEqual(arrays["cell_voltages"].shape, (1, 12))
        self.assertEqual(arrays["current"][0], f32(-32.767))

    def test_rejects_unexpected_cell_count(self):
        self.msg.cell_voltages.values = [3.8] * 11
        with self.assertRaises(AssertionError):
            parse_battery_state(self.msg, TOPIC)


if __name__ == "__main__":
    unittest.main()
