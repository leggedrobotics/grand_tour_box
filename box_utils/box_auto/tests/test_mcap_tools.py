"""MCAP export stage and "Further compress":
- release_export.release_input_bags: the release mapping's inputs a working copy has (radar, marked and missing inputs);
- general/mcap_export.py: the check that refuses an MCAP whose counts disagree with its bag, and (with the converter's
  conda environment) the whole stage on two small bags;
- general/mcap_recompress.py: messages unchanged, smaller or equal files, level recorded and skipped, failures keep
  the original, only .mcap files in the folder, never RAW."""
from collections import Counter
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import textwrap
import unittest

from mcap.writer import Writer

from box_auto.utils.release_export import release_input_bags

SCRIPTS = Path(__file__).resolve().parents[1] / 'python/box_auto/scripts/general'
CONDA_PYTHON = Path.home() / 'anaconda3/envs/boxi_ros2_convert/bin/python'


def load(name):
    spec = importlib.util.spec_from_file_location('test_' + name, SCRIPTS / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


recompress = load('mcap_recompress')
export = load('mcap_export')


def write_mcap(path, messages=3000, chunk_size=64 * 1024, metadata=True):
    with open(path, 'wb') as stream:
        writer = Writer(stream, chunk_size=chunk_size)
        writer.start('ros2', 'test')
        schema = writer.register_schema('std_msgs/msg/String', 'ros2msg', b'string data')
        first = writer.register_channel('/a', 'cdr', schema, {'offered_qos_profiles': ''})
        second = writer.register_channel('/b', 'cdr', schema)
        for i in range(messages):
            writer.add_message(first if i % 3 else second, log_time=i * 1000, publish_time=i * 1000 + 7, sequence=i,
                               data=(b'%06d' % i) * 40 + os.urandom(8))
        if metadata:
            writer.add_metadata('rosbag2', {'serialized_metadata': 'x'})
            writer.add_attachment(1, 2, 'notes.txt', 'text/plain', b'attached')
        writer.finish()


def messages(path):
    from mcap.reader import make_reader
    with open(path, 'rb') as stream:
        return [(c.topic, m.sequence, m.log_time, m.publish_time, m.data) for _, c, m in make_reader(stream).iter_messages()]


class Temporary(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)


class ReleaseInputTests(Temporary):
    def test_inputs_radar_marks_and_missing(self):
        prefix = '2026-01-01-00-00-00'
        for name in ('jetson_stim', 'nuc_radar_timefixed', 'tf_minimal', 'tf_model', 'nuc_livox_ready'):
            (self.folder / f'{prefix}_{name}.bag').write_bytes(b'')
        (self.folder / 'known_gaps.json').write_text(json.dumps(dict(schema_version=1, marked={'ie_tc': 'no IE solution'})))
        bags, absent, missing = release_input_bags(self.folder, radar=False)
        names = sorted(path.name for path in bags)
        self.assertEqual(names, [f'{prefix}_{n}.bag' for n in ('jetson_stim', 'nuc_livox_ready', 'tf_minimal', 'tf_model')])
        self.assertEqual(absent['*_nuc_radar_timefixed.bag'], 'radar disabled')
        self.assertTrue(absent['*_cpt7_ie_tc.bag'].startswith('not recorded'))
        self.assertIn('*_nuc_hesai_ready.bag', missing)
        self.assertNotIn('*_cpt7_ie_tc.bag', missing)
        self.assertIn('stim320_imu.bag', bags[self.folder / f'{prefix}_jetson_stim.bag'])
        bags, absent, _ = release_input_bags(self.folder, radar=True)
        self.assertIn(self.folder / f'{prefix}_nuc_radar_timefixed.bag', bags)
        self.assertNotIn('*_nuc_radar_timefixed.bag', absent)


class ExportCheckTests(Temporary):
    def report(self, **changes):
        report = dict(left_out={}, read={'/a': 2000, '/b': 1000, '/state': 5}, kinds={'/a': 'generic', '/b': 'generic', '/state': 'astate'},
                      dropped_empty={})
        report.update(changes)
        return report

    def test_counts_must_match_the_bag(self):
        path = self.folder / 'x.mcap'
        write_mcap(path, metadata=False)
        index = Counter({'/a': 2000, '/b': 1000})
        report = self.report(read={'/a': 2000, '/b': 1000}, kinds={'/a': 'generic', '/b': 'generic'})
        self.assertEqual(export.verify(index, report, path)['mcap_messages'], 3000)
        with self.assertRaisesRegex(RuntimeError, '/b: 999 of 1000 messages read'):
            export.verify(index, dict(report, read={'/a': 2000, '/b': 999}), path)
        with self.assertRaisesRegex(RuntimeError, 'not converted'):
            export.verify(index, dict(report, left_out={'/a': {'why': 1}}), path)
        with self.assertRaisesRegex(RuntimeError, '/a: 2000 messages in the MCAP, 1999 expected'):
            export.verify(Counter({'/a': 1999, '/b': 1000}), dict(report, read={'/a': 1999, '/b': 1000}), path)
        with self.assertRaisesRegex(RuntimeError, 'topics not from the bag'):
            export.verify(Counter({'/a': 2000}), dict(report, read={'/a': 2000}, kinds={'/a': 'generic'}), path)
        # Empty TF messages are dropped by design and accounted for.
        self.assertEqual(export.verify(Counter({'/a': 2004, '/b': 1000}), dict(report, read={'/a': 2004, '/b': 1000},
                                                                             dropped_empty={'/a': 4}), path)['dropped_empty_tf'], 4)


WRITE_BAGS = textwrap.dedent('''
    import sys
    from pathlib import Path
    import numpy as np
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg
    folder = Path(sys.argv[1])
    ts = get_typestore(Stores.ROS1_NOETIC)
    if "tf2_msgs/msg/TFMessage" not in ts.types:
        ts.register(get_types_from_msg("geometry_msgs/TransformStamped[] transforms", "tf2_msgs/msg/TFMessage"))
    T = ts.types
    def header(sec, frame):
        return T["std_msgs/msg/Header"](seq=0, stamp=T["builtin_interfaces/msg/Time"](sec=sec, nanosec=5), frame_id=frame)
    v = T["geometry_msgs/msg/Vector3"](0.1, 0.2, 9.8)
    q = T["geometry_msgs/msg/Quaternion"](0.0, 0.0, 0.0, 1.0)
    with Writer(folder / "2026-01-01-00-00-00_jetson_stim.bag") as writer:
        imu = writer.add_connection("/gt_box/stim320/imu", "sensor_msgs/msg/Imu", typestore=ts)
        for i in range(50):
            zero = np.zeros(9)
            msg = T["sensor_msgs/msg/Imu"](header(100 + i, "stim320_imu"), q, zero, v, zero, v, zero)
            writer.write(imu, (100 + i) * 10**9, ts.serialize_ros1(msg, "sensor_msgs/msg/Imu"))
    with Writer(folder / "2026-01-01-00-00-00_tf_minimal.bag") as writer:
        tf = writer.add_connection("/tf_static", "tf2_msgs/msg/TFMessage", typestore=ts)
        transform = T["geometry_msgs/msg/TransformStamped"](header(100, "box_base"), "imu", T["geometry_msgs/msg/Transform"](v, q))
        writer.write(tf, 100 * 10**9, ts.serialize_ros1(T["tf2_msgs/msg/TFMessage"]([transform]), "tf2_msgs/msg/TFMessage"))
        writer.write(tf, 101 * 10**9, ts.serialize_ros1(T["tf2_msgs/msg/TFMessage"]([]), "tf2_msgs/msg/TFMessage"))
''')


@unittest.skipUnless(CONDA_PYTHON.is_file(), 'converter environment (boxi_ros2_convert) not installed')
class ExportStageTests(Temporary):
    def test_stage_converts_checks_and_reports(self):
        subprocess.run([str(CONDA_PYTHON), '-c', WRITE_BAGS, str(self.folder)], check=True, capture_output=True)
        (self.folder / 'postprocessing.yaml').write_text('robot_type: anymal\nradar: false\n')
        environment = dict(os.environ, MISSION_DATA=str(self.folder), GT_STAGE_REPORT=str(self.folder / 'report.json'))
        done = subprocess.run([sys.executable, str(SCRIPTS / 'mcap_export.py'), '--jobs', '2'], env=environment,
                              capture_output=True, text=True)
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)
        report = json.loads((self.folder / 'report.json').read_text())
        self.assertEqual(report['status'], 'WARNING')  # the release reads more inputs than this folder has
        self.assertEqual(sorted(Path(p).name for p in report['outputs']),
                         ['2026-01-01-00-00-00_jetson_stim.mcap', '2026-01-01-00-00-00_tf_minimal.mcap', 'mcap_export.json'])
        summary = json.loads((self.folder / 'mcap/mcap_export.json').read_text())
        stim = summary['bags']['2026-01-01-00-00-00_jetson_stim.mcap']
        self.assertEqual((stim['bag_messages'], stim['mcap_messages'], stim['level']), (50, 50, 3))
        tf = summary['bags']['2026-01-01-00-00-00_tf_minimal.mcap']
        self.assertEqual((tf['bag_messages'], tf['mcap_messages'], tf['dropped_empty_tf']), (2, 1, 1))
        self.assertEqual(summary['absent']['*_nuc_radar_timefixed.bag'], 'radar disabled')
        self.assertFalse([p for p in (self.folder / 'mcap').iterdir() if p.name.endswith('.partial')])
        again = subprocess.run([sys.executable, str(SCRIPTS / 'mcap_export.py')], env=dict(environment, GT_STAGE_REPORT=''),
                               capture_output=True, text=True)
        self.assertEqual(again.returncode, 0)
        self.assertIn('Existing output retained', again.stderr)

    def test_groups_convert_their_bags_and_the_last_takes_the_early_ones(self):
        subprocess.run([str(CONDA_PYTHON), '-c', WRITE_BAGS, str(self.folder)], check=True, capture_output=True)
        (self.folder / 'postprocessing.yaml').write_text('robot_type: anymal\nradar: false\n')
        environment = dict(os.environ, MISSION_DATA=str(self.folder))

        def stage(group, name):
            report = self.folder / f'{name}.json'
            done = subprocess.run([sys.executable, str(SCRIPTS / 'mcap_export.py'), '--jobs', '2', *(['--group', group] if group else [])],
                                  env=dict(environment, GT_STAGE_REPORT=str(report)), capture_output=True, text=True)
            return done, json.loads(report.read_text())

        done, early = stage('early', 'early')  # the IMU bag; the public TF is the last stage's
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)
        self.assertEqual((early['stage'], sorted(Path(p).name for p in early['outputs'])),
                         ('mcap_export_early', ['2026-01-01-00-00-00_jetson_stim.mcap', 'mcap_export_early.json']))
        self.assertNotIn('tf_minimal', done.stdout + done.stderr)  # neither converted nor reported missing here
        done, dlio = stage('dlio', 'dlio')  # no DLIO bag in this folder: nothing converted, the missing input warned
        self.assertEqual((done.returncode, dlio['status'], dlio['outputs']), (0, 'WARNING', []))
        self.assertIn('*_hesai_dlio.bag: the release reads it', done.stdout + done.stderr)
        done, last = stage(None, 'last')
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)
        self.assertEqual(sorted(Path(p).name for p in last['outputs']), ['2026-01-01-00-00-00_tf_minimal.mcap', 'mcap_export.json'])
        self.assertIn('made by mcap_export_early', done.stdout + done.stderr)
        self.assertNotIn('Existing output retained', done.stdout + done.stderr)  # taken, not a kept unknown file
        summary = json.loads((self.folder / 'mcap/mcap_export.json').read_text())['bags']
        self.assertEqual(sorted(summary), ['2026-01-01-00-00-00_jetson_stim.mcap', '2026-01-01-00-00-00_tf_minimal.mcap'])
        self.assertEqual(summary['2026-01-01-00-00-00_jetson_stim.mcap']['made_by'], 'mcap_export_early')
        # a bag rewritten after the early export converted it is refused, not silently kept
        (self.folder / 'mcap/2026-01-01-00-00-00_tf_minimal.mcap').unlink()
        (self.folder / 'mcap/mcap_export.json').unlink()
        bag = self.folder / '2026-01-01-00-00-00_jetson_stim.bag'
        os.utime(bag, ns=(bag.stat().st_atime_ns, bag.stat().st_mtime_ns + 10**9))
        done, refused = stage(None, 'refused')
        self.assertNotEqual(done.returncode, 0)
        self.assertIn('changed after mcap_export_early converted it', refused.get('error', '') + done.stdout + done.stderr)

    def test_group_of_names(self):
        self.assertEqual([export.group_of(name) for name in ('p_hesai_dlio.bag', 'p_nuc_alphasense_anon.bag', 'p_tf_model.bag',
                                                             'p_nuc_livox_undist.bag', 'p_nuc_hesai_ready.bag', '*_jetson_hdr_front_anon.bag')],
                         ['dlio', 'final', 'final', 'final', 'early', 'final'])


class RecompressTests(Temporary):
    def test_messages_unchanged_level_recorded_and_skipped(self):
        folder = self.folder / 'mcap'
        folder.mkdir()
        write_mcap(folder / 'one.mcap')
        (folder / 'notes.txt').write_text('not an mcap')
        (folder / '.hidden.mcap').write_bytes(b'not touched')
        before = messages(folder / 'one.mcap')
        size = (folder / 'one.mcap').stat().st_size
        original = (folder / 'one.mcap').read_bytes()
        (self.folder / 'copy.mcap').write_bytes(original)
        self.assertEqual(recompress.main([str(folder), '--level', '19', '--threads', '3']), 0)
        self.assertEqual(messages(folder / 'one.mcap'), before)
        self.assertLessEqual((folder / 'one.mcap').stat().st_size, size)
        self.assertEqual(recompress.verify(self.folder / 'copy.mcap', folder / 'one.mcap', 19), 3000)
        self.assertEqual(recompress.describe(folder / 'one.mcap')['level'], 19)
        self.assertEqual((folder / 'notes.txt').read_text(), 'not an mcap')
        self.assertEqual((folder / '.hidden.mcap').read_bytes(), b'not touched')
        stamp = (folder / 'one.mcap').stat().st_mtime_ns
        self.assertEqual(recompress.main([str(folder), '--level', '19']), 0)  # already at 19: skipped
        self.assertEqual((folder / 'one.mcap').stat().st_mtime_ns, stamp)
        self.assertEqual(recompress.main([str(folder), '--level', '22']), 0)
        self.assertEqual(messages(folder / 'one.mcap'), before)
        self.assertEqual(recompress.describe(folder / 'one.mcap')['level'], 22)
        with open(folder / 'one.mcap', 'rb') as stream:
            from mcap.reader import make_reader
            names = [m.name for m in make_reader(stream).iter_metadata()]
        self.assertEqual(names, ['rosbag2', 'grandtour_recompress'])  # one level record, the original metadata kept

    def test_failure_keeps_the_original_and_links_are_ignored(self):
        folder = self.folder / 'mcap'
        folder.mkdir()
        write_mcap(folder / 'good.mcap', messages=500)
        broken = folder / 'broken.mcap'
        broken.write_bytes((folder / 'good.mcap').read_bytes()[:3000])
        outside = self.folder / 'outside.mcap'
        write_mcap(outside, messages=100)
        (folder / 'link.mcap').symlink_to(outside)
        stamp = outside.stat().st_mtime_ns
        self.assertEqual([p.name for p in recompress.mcap_files(folder)], ['broken.mcap', 'good.mcap'])
        self.assertEqual(recompress.main([str(folder), '--level', '9']), 1)
        self.assertEqual(len(broken.read_bytes()), 3000)
        self.assertEqual(recompress.describe(folder / 'good.mcap')['level'], 9)
        self.assertEqual(outside.stat().st_mtime_ns, stamp)
        self.assertFalse([p for p in folder.iterdir() if p.name.endswith('.partial')])

    def test_a_changed_message_is_caught(self):
        source, target = self.folder / 'a.mcap', self.folder / 'b.mcap'
        write_mcap(source, messages=200, metadata=False)
        recompress.rewrite(source, target, 9, 2)
        recompress.verify(source, target, 9)
        other = self.folder / 'c.mcap'
        write_mcap(other, messages=200, metadata=False)  # same layout, different random bytes
        with self.assertRaisesRegex(ValueError, 'Message 0 differs'):
            recompress.verify(other, target, 9)

    def test_refuses_raw(self):
        folder = self.folder / 'raw_root' / 'mission'
        folder.mkdir(parents=True)
        write_mcap(folder / 'x.mcap', messages=10)
        os.environ['GRANDTOUR_PROTECTED_ROOTS'] = str(self.folder / 'raw_root')
        self.addCleanup(os.environ.pop, 'GRANDTOUR_PROTECTED_ROOTS')
        with self.assertRaises(SystemExit) as refusal:
            recompress.main([str(folder)])
        self.assertIn('RAW', str(refusal.exception))


if __name__ == '__main__':
    unittest.main()
