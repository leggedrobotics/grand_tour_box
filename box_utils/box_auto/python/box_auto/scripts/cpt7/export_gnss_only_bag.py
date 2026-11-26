"""GNSS-only bag of a mission (GNSS handover of 2026-11-24, sections 5 and 6.2-6.6): <prefix>_cpt7_gnss.bag, with no CPT7
IMU in any product, plus the per-antenna RINEX and gnss_metadata.yaml.

Inputs, from the mission folder:
- the receiver log (*.LOG; ie/ first), else the raw driver bag (*_nuc_cpt7.bag or its split parts _0, _1, ...;
  /gt_box/cpt7/oem7raw): both antennas' observations, BESTGNSSPOS, HEADING2, ephemerides;
- IE's GNSS-only exports, when present (gnss_process.py --modes dgps / ppp, with --base-rinex for a local base):
  ie/output_dgps_GrandTour-LocalFrame-extended.txt (front antenna RTK), ie/output_dgps_rover_...txt (the back antenna's
  RINEX as a second rover: --back-rtk), ie/output_ppp_...txt (--with-ppp).

Outputs (into --out, default <mission>/gnss/): <prefix>_cpt7_gnss.bag; rinex/<prefix>_front.obs, _back.obs, .nav;
<prefix>_cpt7_gnss_metadata.yaml. A log without satellites writes nothing (the reason is logged), and exits 0.

Topics (handover 5.2): /boxi/gnss/front/rtk/{navsatfix,solution}, /boxi/gnss/back/rtk/... (optional),
/boxi/gnss/front/ppp/... (optional), /boxi/gnss/front/receiver/{navsatfix,solution}, /boxi/gnss/front/single_point/navsatfix,
/boxi/gnss/dual_antenna_heading. Conventions (5.3): frame_id = the antenna, stamps = UTC of the measurement epoch
(GPS - 18 s), RTK / PPP / single point with the full ENU covariance, receiver diagonal, unsolved epochs dropped, no
odometry, pose, TF, path, attitude, IMU bias or origin topics."""
import argparse
from datetime import datetime, timezone
import json
import logging
from pathlib import Path
import subprocess
import sys

import hashlib

from box_auto.utils import cpt7_gnss_products as gp
from box_auto.utils.gnss_lever_arms import BACK_ANTENNA_2024_FRD_M, LEVER_ARMS_RFU_M

EXPORT = "GrandTour-LocalFrame-extended"
LOG = logging.getLogger("export_gnss_only_bag")


def find_log(mission):
    """The receiver log: ie/*.LOG, else the one *.LOG of the mission (copies of one log count as one); None if none."""
    ie_logs = sorted((mission / "ie").glob("*.LOG"))
    if len(ie_logs) == 1:
        return ie_logs[0]
    logs = sorted(p for p in mission.rglob("*.LOG") if "ORIGINAL_FILES" not in p.parts)
    if len({hashlib.sha256(p.read_bytes()).hexdigest() for p in logs}) == 1:
        return logs[0]
    if logs:
        raise SystemExit(f"Several different receiver logs in {mission}: {[str(p) for p in logs]} (name one with --log)")
    return None


def raw_bags(mission):
    """The raw driver bag of the CPT7, whole or in its split parts (<prefix>_nuc_cpt7_0.bag, _1.bag, ...), in order."""
    whole = sorted(mission.glob("*_nuc_cpt7.bag"))
    parts = sorted(mission.glob("*_nuc_cpt7_[0-9]*.bag"), key=lambda p: int(p.stem.rsplit("_", 1)[1]))
    return whole or parts


def prefix_of(mission, log):
    for pattern in ("*_nuc_cpt7.bag", "*_cpt7_ie_tc.bag", "*_jetson_*.bag", "*_nuc_*.bag"):
        found = sorted(mission.glob(pattern))
        if found:
            return found[0].name.split("_jetson_")[0].split("_nuc_")[0].split("_cpt7_")[0]
    return log.stem if log else mission.name


def lever_arms(week, tow):
    """Front (and, for the 2024 box, back) antenna in cpt7_imu forward / right / down (m), measured with the total station."""
    when = datetime.fromtimestamp(gp.utc(week, tow), timezone.utc)
    rfu = LEVER_ARMS_RFU_M["measured_2024" if when.year < 2025 else "measured_2025_26"]
    arms = {gp.FRONT: [rfu[1], rfu[0], -rfu[2]]}
    if when.year < 2025:
        arms[gp.BACK] = list(BACK_ANTENNA_2024_FRD_M)
    return arms


def git_head():
    try:
        return subprocess.run(["git", "-C", str(Path(__file__).resolve().parent), "rev-parse", "HEAD"],
                              capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--mission", default=None, help="Mission folder (default: MISSION_DATA)")
    parser.add_argument("--out", default=None, help="Output folder (default: <mission>/gnss)")
    parser.add_argument("--prefix", default=None, help="Mission prefix of the bag name (default: from the mission's bags)")
    parser.add_argument("--log", default=None, help="Receiver .LOG (default: found in the mission)")
    parser.add_argument("--raw-bag", default=None, help="Raw driver bag when there is no .LOG (default: *_nuc_cpt7.bag)")
    parser.add_argument("--back-rtk", action="store_true", help="Add the back antenna's RTK (ie/output_dgps_rover_...)")
    parser.add_argument("--with-ppp", action="store_true", help="Add IE's GNSS-only PPP of the front antenna (float)")
    parser.add_argument("--no-single-point", action="store_true", help="Skip the epoch-wise single point")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    if args.mission is None:
        from box_auto.utils import MISSION_DATA
        args.mission = MISSION_DATA
    mission = Path(args.mission).resolve()
    out = Path(args.out).resolve() if args.out else mission / "gnss"

    log = Path(args.log).resolve() if args.log else find_log(mission)
    source = log
    if log is None:
        raw = [Path(args.raw_bag)] if args.raw_bag else raw_bags(mission)
        if not raw:
            LOG.info("No receiver log and no raw driver bag in %s: nothing written", mission)
            return 0
        source = gp.raw_bag_bytes(raw)
    decoded = gp.decode(source)
    receiver = gp.computed_positions(decoded["receiver"])
    if not decoded["front"] and not receiver:
        LOG.info("The receiver tracked no satellites (%s): nothing written", log or raw)
        return 0
    prefix = args.prefix or prefix_of(mission, log)
    out.mkdir(parents=True, exist_ok=True)
    approx = gp.ng.first_fix(decoded["found"])
    rinex = gp.write_rinex(decoded, out / "rinex", prefix, approx)
    single = [] if args.no_single_point else gp.single_point_solutions(decoded["found"], approx)

    ie = mission / "ie"
    exports = {"front": ie / f"output_dgps_{EXPORT}.txt", "back": ie / f"output_dgps_rover_{EXPORT}.txt", "ppp": ie / f"output_ppp_{EXPORT}.txt"}
    rtk = {"front": gp.ie_export_rows(exports["front"]) if exports["front"].is_file() else []}
    if args.back_rtk and exports["back"].is_file():
        rtk["back"] = gp.ie_export_rows(exports["back"])
    ppp = gp.ie_export_rows(exports["ppp"]) if args.with_ppp and exports["ppp"].is_file() else None
    if not rtk["front"]:
        LOG.info("No IE GNSS-only RTK export (%s): run gnss_process.py --modes dgps first; the bag has no RTK", exports["front"])

    bag = out / f"{prefix}_cpt7_gnss.bag"
    counts = gp.write_gnss_bag(bag, rtk=rtk, receiver=decoded["receiver"], single_point=single, heading=decoded["heading"], ppp_front=ppp)
    base = {}
    for mode in ("dgps", "dgps_rover", "ppp"):
        p = ie / mode / "base_used.json"
        if p.is_file():
            base[mode] = json.loads(p.read_text())
    first = (decoded["front"] or [(0, receiver[0]["week"], receiver[0]["tow"], b"")])[0]
    meta = dict(
        mission=prefix, receiver_log=log.name if log else None, raw_bag=None if log else [p.name for p in raw],
        made=datetime.now(timezone.utc).strftime("%Y-%m-%d"), exporter=f"box_auto export_gnss_only_bag.py (git {git_head()})",
        time="header.stamp = UTC of the measurement epoch = GPS time - 18 s; receiver products restamped from the NovAtel header",
        frame="latitude, longitude, ellipsoidal height in the frame of the base position (WGS84 at the epoch)",
        antennas={gp.FRONT: "primary antenna, position = its phase centre (no rover antenna model)",
                  gp.BACK: "secondary antenna, position = its phase centre"},
        lever_arms_in_cpt7_imu_frd_m=lever_arms(first[1], first[2]),
        rtk=dict(tool="Inertial Explorer WPGCMDIMU -procmode dgps, -procdir both, L1L2", exports={k: str(v) for k, v in exports.items() if v.is_file()},
                 base=base or None),
        receiver="BESTGNSSPOS, SOL_COMPUTED only, integer GPS seconds; diagonal covariance (east = longitude sigma)",
        single_point=None if args.no_single_point else "epoch-wise least squares, GPS + Galileo ionosphere-free, broadcast ephemerides, "
                                                       "Saastamoinen, 10 deg mask, C/N0 and elevation weighting, outlier rejection",
        heading="HEADING2 NARROW_INT only: baseline from the front (primary) to the back (secondary) antenna, degrees",
        rinex={k: dict(file=v[0].name, epochs_or_records=v[1]) for k, v in rinex.items()},
        topics=counts, crc_failed=decoded["crc_failed"])
    import yaml
    (out / f"{prefix}_cpt7_gnss_metadata.yaml").write_text(yaml.safe_dump(meta, sort_keys=False, allow_unicode=True))
    LOG.info("%s: %s", bag, counts)
    return 0


if __name__ == "__main__":
    sys.exit(main())
