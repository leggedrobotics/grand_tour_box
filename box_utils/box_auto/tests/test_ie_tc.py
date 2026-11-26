"""The ie_tc stage: Inertial Explorer run on the host by the IE runner (a stand-in for WPGCMDIMU here), the SmartNet
login kept out of every file, and the converted bag named as the release reads it."""
import json
import os
from pathlib import Path
import stat
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from box_auto.utils import ie_runner

STAND_IN = '''#!/bin/bash
# WPGCMDIMU stand-in: prints its arguments (the password among them), writes what IE writes, keeps the password in its
# project file as IE may
args=("$@")
for ((i = 0; i < ${#args[@]}; i++)); do
  case "${args[$i]}" in
    -proccfg) project="${args[$((i + 1))]}" ;;
    -expfile1) export="${args[$((i + 1))]}" ;;
    -snpassword) secret="${args[$((i + 1))]}" ;;
  esac
done
echo "Processing with $*"
read answer
folder="$(dirname "$project")"
echo "<Setting cmd=\\"SN\\" value=\\"$secret\\"/>" > "$project"
echo "End-of-file Reached" > "$folder/ie_tc.ftl"
echo "End-of-file Reached" > "$folder/ie_tc.rtl"
echo "epoch data" > "$export"
exit ${STAND_IN_EXIT:-0}
'''


class IeRunnerTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        root = Path(self.folder.name)
        self.app, self.work_root, self.channel = root / "ie_app", root / "processing_work", root / "channel"
        (self.app / "bin").mkdir(parents=True)
        (self.app / "bin" / "WPGCMDIMU").write_text(STAND_IN)
        (self.app / "bin" / "WPGCMDIMU").chmod(0o755)
        self.work = self.work_root / "a1"
        (self.work / "ie").mkdir(parents=True)
        self.log = self.work / "ie" / "NMZT.LOG"
        self.log.write_bytes(b"receiver log")
        self.channel.mkdir()
        self.credentials = root / "config" / "smartnet.json"
        for target, value in (("APP", self.app), ("CREDENTIALS", self.credentials)):
            patcher = patch.object(ie_runner, target, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.runner = ie_runner.Runner(self.channel, self.work_root)
        threading.Thread(target=self.runner.serve, daemon=True).start()
        self.addCleanup(self.runner.stopped.set)
        time.sleep(0.2)

    def ask(self, log=None, region="ch"):
        return ie_runner.ask(self.channel, self.work, log or self.log, region, progress=lambda line: None, poll=0.1)

    def test_a_login_is_saved_for_this_user_only_and_never_shown(self):
        ie_runner.save_credentials("ch", "", "s3cret-pw")
        self.assertEqual(stat.S_IMODE(self.credentials.stat().st_mode), 0o600)
        state = ie_runner.credential_state()
        self.assertEqual((state["ch"]["saved"], state["ch"]["username"], state["uk"]["saved"]), (True, "RSL_02", False))
        self.assertNotIn("s3cret", json.dumps(state))

    def test_the_runner_on_its_own_asks_for_the_password_and_never_shows_it(self):
        import contextlib
        import io
        shown = io.StringIO()
        with patch("getpass.getpass", return_value="s3cret-pw") as asked, contextlib.redirect_stdout(shown):
            self.assertEqual(ie_runner.main(["login", "uk"]), 0)
        self.assertIn("United Kingdom", asked.call_args[0][0])
        self.assertEqual(json.loads(self.credentials.read_text())["uk"], dict(username="RSL_03", password="s3cret-pw"))
        self.assertEqual(stat.S_IMODE(self.credentials.stat().st_mode), 0o600)
        self.assertNotIn("s3cret", shown.getvalue())
        with patch("getpass.getpass", return_value=""), self.assertRaises(SystemExit):  # nothing typed: nothing saved
            ie_runner.main(["login", "ch"])
        self.assertNotIn("ch", json.loads(self.credentials.read_text()))

    def test_ie_runs_and_the_password_is_in_no_file(self):
        ie_runner.save_credentials("ch", "RSL_02", "s3cret-pw")
        record = self.ask()
        self.assertEqual((record["state"], record["returncode"], record["server"]), ("done", 0, "ch-xpos.nrtk.eu"))
        self.assertIn("<redacted>", record["command"])
        self.assertEqual(record["redacted"], ["tc/ie_tc.proj"])
        folder = self.work / "ie_tc" / "ie"
        self.assertTrue((folder / "output_tc_GrandTour-LocalFrame-extended.txt").is_file())
        self.assertIn("-procprofile SPAN Pedestrian (CPT7-HG4930)", (folder / "console.log").read_text())
        self.assertIn("-imula -0.0371 0.1387 0.182", (folder / "console.log").read_text())
        for path in [*folder.rglob("*"), *self.channel.rglob("*")]:
            if path.is_file():
                self.assertNotIn(b"s3cret", path.read_bytes(), path)

    def test_without_a_saved_password_the_stage_is_told_what_to_do(self):
        record = self.ask(region="uk")
        self.assertEqual((record["state"], record["kind"]), ("failed", "no_login"))
        self.assertIn("United Kingdom", record["error"])
        self.assertFalse((self.work / "ie_tc").exists())

    def test_requests_outside_the_working_copies_are_refused(self):
        ie_runner.save_credentials("ch", "RSL_02", "s3cret-pw")
        elsewhere = Path(self.folder.name) / "other.LOG"
        elsewhere.write_bytes(b"x")
        record = self.ask(log=elsewhere)
        self.assertEqual(record["state"], "failed")
        self.assertIn("not a .LOG file in the working copy", record["error"])
        self.runner.work_root = Path(self.folder.name) / "somewhere_else"
        self.assertIn("not in the ledger's work folder", self.ask()["error"])

    def test_the_country_follows_the_position(self):
        self.assertEqual([ie_runner.region_of(*p) for p in ((47.40, 8.63), (51.75, -1.26), (0.0, 0.0))], ["ch", "uk", None])


class EarlierIeRunTests(unittest.TestCase):
    """An IE TC solution made already (the 3 Nov 2026 runs) is found and kept: by its bytes, or, after the IE attitude
    stage rewrote the bag in place, by the same receiver log and positions."""

    def setUp(self):
        import rosbag
        import rospy
        from sensor_msgs.msg import NavSatFix
        from std_msgs.msg import String
        from box_auto.utils import ie_runs
        self.ie_runs = ie_runs
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        root = Path(folder.name)
        run = root / "runs" / "chiyun" / "sequences" / "dubendorf_2" / "attempts" / "L1L2_multi_solve"
        (run / "release").mkdir(parents=True)
        (run / "ie" / "tc").mkdir(parents=True)
        (run / "ie" / "N.LOG").write_bytes(b"receiver log")
        for suffix in ("ftl", "rtl"):
            (run / "ie" / "tc" / f"ie_tc.{suffix}").write_text("End-of-file Reached\n")
        (run / "command.json").write_text(json.dumps(["WPGCMDIMU", "-procmode", "tc"]))
        self.release = run / "release" / "dubendorf_2_cpt7_ie_tc.bag"

        def bag(path, extra):
            with rosbag.Bag(str(path), "w") as writer:
                for k in range(5):
                    fix = NavSatFix(latitude=47.4 + k * 1e-6, longitude=8.63, altitude=482.0)
                    fix.header.stamp = rospy.Time(100 + k)
                    writer.write("/boxi/inertial_explorer/tc/navsatfix", fix, fix.header.stamp)
                writer.write("/boxi/inertial_explorer/tc/odometry", String(data=extra), rospy.Time(100))
        bag(self.release, "attitude in the old order")
        self.work = root / "processing_work" / "a1"
        (self.work / "ie").mkdir(parents=True)
        (self.work / "ie" / "N.LOG").write_bytes(b"receiver log")
        self.copy = self.work / "2026-02-06-15-45-27_cpt7_ie_tc.bag"
        self.copy.write_bytes(self.release.read_bytes())  # as copied from RAW
        self.rewrite = lambda: bag(self.copy, "attitude recomposed in IE's order")
        patcher = patch.object(ie_runs, "RUNS", root / "runs")
        patcher.start()
        self.addCleanup(patcher.stop)
        ie_runs._made_by.cache_clear()

    def test_the_same_bytes_are_that_runs_solution(self):
        origin = self.ie_runs.made_by(self.copy, self.ie_runs.receiver_log(self.work))
        self.assertEqual((origin["matched_by"], origin["same_receiver_log"], origin["passes_complete"]), ("the same bytes", True, True))
        self.assertTrue(self.ie_runs.reusable(self.work))

    def test_rewritten_in_place_since_it_is_found_by_its_receiver_log_and_positions(self):
        self.rewrite()
        origin = self.ie_runs.made_by(self.copy, self.ie_runs.receiver_log(self.work))
        self.assertTrue(origin["matched_by"].startswith("the same receiver log and the same positions"))
        self.assertTrue(self.ie_runs.reusable(self.work))

    def test_another_receiver_log_or_an_unfinished_run_is_not_kept(self):
        (self.work / "ie" / "N.LOG").write_bytes(b"another recording")
        self.assertEqual(self.ie_runs.made_by(self.copy, self.ie_runs.receiver_log(self.work))["same_receiver_log"], False)
        self.assertFalse(self.ie_runs.reusable(self.work))
        (self.work / "ie" / "N.LOG").write_bytes(b"receiver log")
        (Path(self.release).parent.parent / "ie" / "tc" / "ie_tc.rtl").write_text("FATAL ERROR\n")
        self.ie_runs._made_by.cache_clear()
        self.assertFalse(self.ie_runs.reusable(self.work))

    def chosen_run(self, station="OXFR", complete=True):
        run = Path(self.ie_runs.RUNS).parent / "chosen" / "2025-09-14-18-30-49"
        (run / "ie" / "tc").mkdir(parents=True)
        (run / "ie" / "N.LOG").write_bytes(b"receiver log")
        (run / "ie" / self.ie_runs.CHOSEN_EXPORT).write_text("epoch data\n")
        for suffix in ("ftl", "rtl"):
            (run / "ie" / "tc" / f"ie_tc.{suffix}").write_text("End-of-file Reached\n" if complete else "FATAL ERROR\n")
        (run / "run_spec.json").write_text(json.dumps(dict(station=station, base_coordinate_llh=[51.82, -1.29, 119.75],
                                                           base_coordinate_source="whole-day IE PPP", lever_arm="fixed")))
        (run / "qc.json").write_text(json.dumps(dict(fixed_pct=97.0, sd3d_m=dict(median=0.02))))
        patcher = patch.object(self.ie_runs, "CHOSEN", run.parent)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.ie_runs._chosen.cache_clear()
        return run

    def test_a_chosen_solution_takes_the_place_of_the_bag_from_raw_until_it_is_converted(self):
        run = self.chosen_run()
        choice = self.ie_runs.chosen(self.ie_runs.receiver_log(self.work))
        self.assertEqual((choice["run"], choice["station"], choice["fixed_pct"]), (str(run), "OXFR", 97.0))
        self.assertFalse(self.ie_runs.reusable(self.work))  # the 3 Nov bag from RAW is no longer the one to keep
        summary = self.work / "2026-02-06-15-45-27_cpt7_ie_tc_processing.json"
        summary.write_text(json.dumps(dict(chosen=choice)))
        self.assertFalse(self.ie_runs.reusable(self.work))  # converted at IE's 200 Hz (before the release rate): made again
        summary.write_text(json.dumps(dict(chosen=choice, release_rate_hz=20)))
        self.assertTrue(self.ie_runs.reusable(self.work))  # converted from the chosen solution at the release rate: kept

    def test_only_complete_solutions_on_a_chosen_base_are_chosen(self):
        run = self.chosen_run(station="HABG")  # a base no chosen solution uses
        self.assertIsNone(self.ie_runs.chosen(self.ie_runs.receiver_log(self.work)))
        self.assertTrue(self.ie_runs.reusable(self.work))  # not chosen: the 3 Nov solution stays
        spec = json.loads((run / "run_spec.json").read_text())
        (run / "run_spec.json").write_text(json.dumps(dict(spec, station="OXFR")))
        (run / "ie" / "tc" / "ie_tc.rtl").write_text("FATAL ERROR\n")
        self.ie_runs._chosen.cache_clear()
        self.assertIsNone(self.ie_runs.chosen(self.ie_runs.receiver_log(self.work)))

    def test_an_ie_run_this_stage_made_is_kept(self):
        self.release.unlink()  # no earlier run made this bag: Inertial Explorer made it in this working copy
        ie_tc_summary = self.work / "2026-02-06-15-45-27_cpt7_ie_tc_processing.json"
        self.assertFalse(self.ie_runs.reusable(self.work))
        ie_tc_summary.write_text(json.dumps(dict(command=["WPGCMDIMU"], profile="stock")))
        self.assertTrue(self.ie_runs.reusable(self.work))

class LeverArmTests(unittest.TestCase):
    def test_new_ie_runs_use_the_measured_2025_26_lever_arm_the_registry_names(self):
        from box_auto.utils import ie_runner, ie_runs
        from box_auto.utils.gnss_lever_arms import LEVER_ARMS_RFU_M
        self.assertEqual(ie_runner.LEVER_ARM_RFU_M, LEVER_ARMS_RFU_M["measured_2025_26"])
        self.assertIs(ie_runs.LEVER_ARMS_RFU_M, LEVER_ARMS_RFU_M)
        self.assertEqual(str(ie_runs.CHOSEN), "/media/tutuna/grandtour/grandtour_2025_26_ie_tc/runs")


class IeTcStageTests(unittest.TestCase):
    def test_the_converted_bag_gets_the_release_topics_and_only_those(self):
        import sys
        import rosbag
        import rospy
        from sensor_msgs.msg import NavSatFix
        from std_msgs.msg import String
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python/box_auto/scripts/cpt7"))
        import ie_tc
        import yaml
        rules = yaml.safe_load(ie_tc.MAPPING.read_text())["outputs"]["cpt7_ie_tc.bag"]
        with tempfile.TemporaryDirectory() as folder:
            source, target = Path(folder) / "converted.bag", Path(folder) / "release.bag"
            with rosbag.Bag(str(source), "w") as bag:
                for rule in rules:
                    topic = rule["topic"].replace("/boxi/", "/gt_box/", 1)
                    message = NavSatFix() if "navsatfix" in topic else String(data="x")
                    bag.write(topic, message, rospy.Time(1))
                bag.write("/gt_box/inertial_explorer/tc/gps_path", String(data="not released"), rospy.Time(1))
            counts = ie_tc.release_topics(source, target)
            self.assertEqual(set(counts), {rule["output_topic"] for rule in rules})
            with rosbag.Bag(str(target)) as bag:
                self.assertNotIn("/gt_box/inertial_explorer/tc/gps_path", bag.get_type_and_topic_info().topics)

    def test_the_export_is_cut_to_the_release_rate_and_raw_files_step_aside(self):
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python/box_auto/scripts/cpt7"))
        import ie_tc
        with tempfile.TemporaryDirectory() as folder:
            mission = Path(folder)
            export = mission / "output_tc_GrandTour-LocalFrame-extended.txt"
            rows = [f"{1757874649.0 + k * 0.005:.9f}, 1, 2, 3\n" for k in range(400)]
            export.write_text("UTC-Corr, X, Y, Z\n" + "".join(rows))
            self.assertEqual(ie_tc.release_rate(export), (40, 400))  # 2 s at 200 Hz -> 40 epochs at 20 Hz
            self.assertEqual(len(export.read_text().splitlines()), 41)
            self.assertTrue((mission / "output_tc_GrandTour-LocalFrame-extended.full.txt").is_file())
            (mission / "P_cpt7_ie_tc.bag").write_bytes(b"from RAW")
            (mission / "2025-09-15-15-14-54_cpt7_ie_tc_statistics.json").write_text("{}")  # named after the recording folder
            ie_tc.keep_from_raw(mission, "P")
            self.assertEqual(sorted(p.name for p in (mission / "ie_tc" / "from_raw").iterdir()),
                             ["2025-09-15-15-14-54_cpt7_ie_tc_statistics.json", "P_cpt7_ie_tc.bag"])

    def test_copies_of_one_receiver_log_are_one(self):
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python/box_auto/scripts/cpt7"))
        import ie_tc
        with tempfile.TemporaryDirectory() as folder:
            mission = Path(folder)
            for sub in ("ie", "ie_l1", "ie_tc/ie"):
                (mission / sub).mkdir(parents=True)
                (mission / sub / "N.LOG").write_bytes(b"log" if sub != "ie_tc/ie" else b"IE's own copy")
            self.assertEqual(ie_tc.receiver_log(mission).relative_to(mission), Path("ie/N.LOG"))
            (mission / "ie_l1" / "N.LOG").write_bytes(b"another log")
            with self.assertRaises(Exception):
                ie_tc.receiver_log(mission)


if __name__ == "__main__":
    unittest.main()
