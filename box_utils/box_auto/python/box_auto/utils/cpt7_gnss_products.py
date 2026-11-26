"""GNSS-only products of the CPT7 (the 2026-11-24 GNSS handover, sections 2, 5 and 6): no CPT7 IMU in any of them.

- Receiver log decoding: both antennas' observations (front: binary RANGECMP, or RANGE in the raw driver bag; back: the abbreviated-ASCII
  '<RANGECMP_1' records between the binary messages), broadcast ephemerides, the receiver's own GNSS position
  (BESTGNSSPOS) and the dual-antenna heading (HEADING2); RINEX 3.04 per antenna + navigation (handover 6.5).
- The same receiver messages from the raw driver bag (/gt_box/cpt7/oem7raw) when there is no .LOG (handover 6.4).
- Epoch-wise single point of the front antenna from its own pseudoranges (handover 6.6).
- The GNSS-only bag (handover 5.2, 5.3, 6.2-6.4): RTK (IE dgps) and PPP positions, receiver position, single point and
  HEADING2, each at the antenna's frame, stamped with the UTC of the measurement epoch (GPS time - 18 s), full ENU
  covariance where the solver gives one, epochs without a solution dropped, no INS topics and no origin topic.

The decoding and the solver need only numpy; writing the bag needs ROS (rosbag, sensor_msgs, gnss_msgs,
novatel_oem7_msgs). Positions are latitude, longitude and ellipsoidal height in the frame of the base position
(GrandTour: IE's whole-day PPP of the station, ITRF2020 / IGS20 at the observation epoch)."""
import math
import re
import struct
from pathlib import Path

import numpy as np

from box_auto.utils import novatel_gnss as ng

BESTGNSSPOS, HEADING2 = 1429, 1335
FRONT, BACK = "cpt7_antenna_front", "cpt7_antenna_back"
LEAP = ng.GPS_MINUS_UTC
SOL_COMPUTED, NARROW_INT, SBAS = 0, 50, 18
FIXED_TYPES = {48, 49, 50}  # L1_INT, WIDE_INT, NARROW_INT
RAW_TOPIC = "/gt_box/cpt7/oem7raw"
TOPICS = {  # handover 5.2 (rtk_rtklib and ppp: the optional cross-check products)
    "rtk_front": ("/boxi/gnss/front/rtk/navsatfix", "/boxi/gnss/front/rtk/solution"),
    "rtk_back": ("/boxi/gnss/back/rtk/navsatfix", "/boxi/gnss/back/rtk/solution"),
    "ppp_front": ("/boxi/gnss/front/ppp/navsatfix", "/boxi/gnss/front/ppp/solution"),
    "receiver": ("/boxi/gnss/front/receiver/navsatfix", "/boxi/gnss/front/receiver/solution"),
    "single_point": ("/boxi/gnss/front/single_point/navsatfix",),
    "heading": ("/boxi/gnss/dual_antenna_heading",),
}
ASCII_RANGECMP_1 = re.compile(rb"<RANGECMP_1 \S+ \S+ \S+ (\S+) (\d+) ([\d.]+) [^\r\n]*\r?\n<\s+(\d+)\s*\r?\n")


# ---------------------------------------------------------------------------------------------- receiver messages
def back_antenna(data):
    """[(RANGECMP id, week, seconds, body)] of the back antenna from the abbreviated-ASCII RANGECMP_1 logs: each record
    is one line '<' + 48 hex digits, the same 24 bytes as a binary RANGECMP record."""
    found = []
    for m in ASCII_RANGECMP_1.finditer(data):
        week, tow, count = int(m.group(2)), float(m.group(3)), int(m.group(4))
        pos, records = m.end(), []
        for _ in range(count):
            end = data.find(b"\n", pos)
            line = data[pos:end if end >= 0 else len(data)].strip()
            if not line.startswith(b"<"):
                break
            try:
                records.append(bytes.fromhex(line[1:].strip().decode()))
            except ValueError:
                break
            pos = (end if end >= 0 else len(data)) + 1
        if len(records) == count and all(len(r) == 24 for r in records):
            found.append((ng.MESSAGES["RANGECMP"], week, tow, struct.pack("<I", count) + b"".join(records)))
    return found


def receiver_positions(found):
    """BESTGNSSPOS messages as dicts (every field of the log, ellipsoidal height added)."""
    out = []
    for mid, week, tow, b in found:
        if mid != BESTGNSSPOS or len(b) < 72:
            continue
        sol, ptype = struct.unpack_from("<II", b, 0)
        lat, lon, hgt = struct.unpack_from("<ddd", b, 8)
        und, = struct.unpack_from("<f", b, 32)
        datum, = struct.unpack_from("<I", b, 36)
        slat, slon, shgt = struct.unpack_from("<fff", b, 40)
        stn = b[52:56].split(b"\0")[0].decode(errors="replace")
        diff_age, sol_age = struct.unpack_from("<ff", b, 56)
        nsv, nsol, nl1, nmulti, res, ext, galbds, gpsglo = b[64:72]
        out.append(dict(week=week, tow=tow, sol_status=sol, pos_type=ptype, lat=lat, lon=lon, hgt=hgt, undulation=und, datum_id=datum,
                        lat_stdev=slat, lon_stdev=slon, hgt_stdev=shgt, stn_id=stn, diff_age=diff_age, sol_age=sol_age, num_svs=nsv,
                        num_sol_svs=nsol, num_sol_l1_svs=nl1, num_sol_multi_svs=nmulti, reserved=res, ext_sol_stat=ext,
                        galileo_beidou_sig_mask=galbds, gps_glonass_sig_mask=gpsglo, ellipsoidal_height=hgt + und))
    return out


def headings(found):
    """HEADING2 messages as dicts: heading/pitch of the baseline from the primary (front) to the secondary (back) antenna."""
    out = []
    for mid, week, tow, b in found:
        if mid != HEADING2 or len(b) < 48:
            continue
        sol, ptype = struct.unpack_from("<II", b, 0)
        length, heading, pitch, res, shd, spt = struct.unpack_from("<ffffff", b, 8)
        rover, master = b[32:36].split(b"\0")[0].decode(errors="replace"), b[36:40].split(b"\0")[0].decode(errors="replace")
        ntrk, nsol, nobs, nmulti, source, ext, galbds, gpsglo = b[40:48]
        out.append(dict(week=week, tow=tow, sol_status=sol, pos_type=ptype, length=length, heading=heading, pitch=pitch, reserved=res,
                        heading_stdev=shd, pitch_stdev=spt, rover_stn_id=rover, master_stn_id=master, num_sv_tracked=ntrk,
                        num_sv_in_sol=nsol, num_sv_obs=nobs, num_sv_multi=nmulti, sol_source=source, ext_sol_status=ext,
                        galileo_beidou_sig_mask=galbds, gps_glonass_sig_mask=gpsglo))
    return out


def whole_second(m):
    return abs(m["tow"] - round(m["tow"])) < 1e-6


def computed_positions(receiver):
    """The receiver positions to publish: SOL_COMPUTED only, on integer GPS seconds (the 10 Hz stream holds at most 1 Hz
    of information; the receiver repeats its last position when it cannot compute one)."""
    return [m for m in receiver if m["sol_status"] == SOL_COMPUTED and whole_second(m)]


def narrow_int_headings(heading):
    """The headings to publish: SOL_COMPUTED and NARROW_INT only, on integer GPS seconds."""
    return [m for m in heading if m["sol_status"] == SOL_COMPUTED and m["pos_type"] == NARROW_INT and whole_second(m)]


def raw_bag_bytes(bag_paths, topic=RAW_TOPIC):
    """The receiver's binary messages from the raw driver bag (novatel_oem7_msgs/Oem7RawMsg; one path or the split parts
    in order), concatenated: the same input as a .LOG for ng.messages (restamped from the NovAtel header, never from
    the driver's host arrival time)."""
    import rosbag
    chunks = []
    for bag_path in ([bag_paths] if isinstance(bag_paths, (str, Path)) else bag_paths):
        with rosbag.Bag(str(bag_path)) as bag:
            for _, msg, _ in bag.read_messages(topics=[topic]):
                chunks.append(bytes(bytearray(msg.message_data)))
    return b"".join(chunks)


def front_observations(found):
    """The front antenna's observation messages: RANGECMP (receiver log), else RANGE (the raw driver bag logs the full
    message)."""
    for kind in (ng.MESSAGES["RANGECMP"], ng.MESSAGES["RANGE"]):
        msgs = [m for m in found if m[0] == kind and m[1] > 2000]
        if msgs:
            return msgs
    return []


def decode(source):
    """A receiver log (.LOG path or the bytes of the raw driver bag): every message, both antennas' RANGECMP epochs,
    the receiver positions and the headings."""
    data = source if isinstance(source, (bytes, bytearray)) else Path(source).read_bytes()
    found, failed = ng.messages(bytes(data))
    front = front_observations(found)
    back = [m for m in back_antenna(bytes(data)) if m[1] > 2000]
    return dict(found=found, crc_failed=failed, front=front, back=back, receiver=receiver_positions(found), heading=headings(found))


def write_rinex(decoded, out_dir, prefix, approx_xyz):
    """<prefix>_front.obs, <prefix>_back.obs (when the back antenna saw satellites) and <prefix>.nav: {name: (path, count)}."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    written = {}
    for name, msgs in (("front", decoded["front"]), ("back", decoded["back"])):
        epochs, codes = ng.observations(msgs)
        epochs = [e for e in epochs if e[2]]
        if not epochs:
            continue
        path = out_dir / f"{prefix}_{name}.obs"
        ng.write_rinex_obs(path, epochs, codes, marker=f"cpt7_antenna_{name}", approx_xyz=approx_xyz)
        written[name] = (path, len(epochs))
    eph = ng.ephemerides(decoded["found"])
    if eph:
        path = out_dir / f"{prefix}.nav"
        ng.write_rinex_nav(path, eph)
        written["nav"] = (path, len(eph))
    return written


# ---------------------------------------------------------------------------------------------- geometry and time
def llh(x):
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)
    lon = math.atan2(x[1], x[0])
    p = math.hypot(x[0], x[1])
    lat = math.atan2(x[2], p * (1 - e2))
    h = 0.0
    for _ in range(6):
        n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(x[2], p * (1 - e2 * n / (n + h)))
    return lat, lon, h


def enu_rotation(lat, lon):
    return np.array([[-math.sin(lon), math.cos(lon), 0], [-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat)],
                     [math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat)]])


def utc(week, tow):
    """UNIX seconds (UTC) of a GPS week and time of week."""
    return ng.unix_seconds(week, tow)


# ---------------------------------------------------------------------------------------------- single point (6.6)
MASK = math.radians(10.0)
COMBOS = {"G": [("1C", "2W")], "E": [("1C", "5Q"), ("1C", "7Q")]}


def saastamoinen(lat, h, el):
    """RTKLIB's tropmodel with the standard atmosphere (humidity 0.7 at sea level)."""
    if h < -100 or h > 1e4 or el <= 0:
        return 0.0
    hgt = max(h, 0.0)
    pres = 1013.25 * (1.0 - 2.2557e-5 * hgt) ** 5.2568
    temp = 15.0 - 6.5e-3 * hgt + 273.16
    e = 6.108 * 0.7 * math.exp((17.15 * temp - 4684.0) / (temp - 38.45))
    z = math.pi / 2.0 - el
    trph = 0.0022768 * pres / (1.0 - 0.00266 * math.cos(2.0 * lat) - 0.00028 * hgt / 1e3) / math.cos(z)
    trpw = 0.002277 * (1255.0 / temp + 0.05) * e / math.cos(z)
    return trph + trpw


def measurements(epoch, eph_index):
    """[(system, satellite, position at transmission, ionosphere-free pseudorange corrected for the satellite clock, C/N0)]:
    GPS L1 C/A + L2 P(Y); Galileo E1 + E5a with F/NAV, else E1 + E5b with I/NAV."""
    week, tow, sats = epoch
    out = []
    for sat, codes in sats.items():
        system = sat[0]
        for a, b in COMBOS.get(system, []):
            if a not in codes or b not in codes:
                continue
            fa, fb = ng.CLIGHT / codes[a][5], ng.CLIGHT / codes[b][5]
            pr = (fa ** 2 * codes[a][0] - fb ** 2 * codes[b][0]) / (fa ** 2 - fb ** 2)
            cands = eph_index.get(sat, [])
            if system == "E":
                cands = [e for e in cands if e["inav"] != (b == "5Q")]
            if not cands:
                continue
            eph = min(cands, key=lambda e: abs(tow - e["toe"] + 604800.0 * (week - e["week"])))
            if abs(tow - eph["toe"] + 604800.0 * (week - eph["week"])) > 4 * 3600:
                continue
            t = tow - pr / ng.CLIGHT
            st = ng.satellite_state(eph, t)
            if st is None:
                continue
            st = ng.satellite_state(eph, t - st[1])
            if st is None:
                continue
            pos, clk = st
            out.append((system, sat, np.array(pos), pr + ng.CLIGHT * clk, min(codes[a][3], codes[b][3])))
            break
    return out


def solve(meas, x0):
    """Weighted least squares per epoch, independent of every other epoch (no filter): position, receiver clock and a
    Galileo-GPS system offset; Saastamoinen; 10 deg mask; code sigma 0.3 m x 10^((40 - C/N0)/20) below 40 dB-Hz / sin(el),
    x 3 for the ionosphere-free combination; up to three rejections of the worst residual (> 4 sigma); covariance =
    a posteriori variance factor (at least 1) x (A'WA)^-1. Needs >= 6 satellites.
    Returns (state, covariance 3x3, satellites used, systems, s0, pdop) or None."""
    x = np.array(list(x0) + [0.0, 0.0], dtype=float)
    keep = list(range(len(meas)))
    for rejection in range(4):
        for _ in range(10):
            known = np.linalg.norm(x[:3]) > 1e6
            lat, lon, h = llh(x[:3]) if known else (0.0, 0.0, 0.0)
            up = np.array([math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat)])
            H, v, w, used = [], [], [], []
            for k in keep:
                system, sat, pos, pr, cn0 = meas[k]
                th = ng.OMEGA_E[system if system in ng.OMEGA_E else "G"] * np.linalg.norm(pos - x[:3]) / ng.CLIGHT
                rp = np.array([pos[0] * math.cos(th) + pos[1] * math.sin(th), -pos[0] * math.sin(th) + pos[1] * math.cos(th), pos[2]])
                los = rp - x[:3]
                rng = np.linalg.norm(los)
                el = math.asin(float(np.dot(los, up) / rng)) if known else math.pi / 2
                if el < MASK:
                    continue
                trop = saastamoinen(lat, h, el) if known else 0.0
                H.append(list(-los / rng) + [1.0, 1.0 if system == "E" else 0.0])
                v.append(pr - rng - x[3] - (x[4] if system == "E" else 0.0) - trop)
                sig = 3.0 * 0.3 * max(1.0, 10.0 ** ((40.0 - cn0) / 20.0)) / math.sin(max(el, 0.05))
                w.append(1.0 / sig ** 2)
                used.append(k)
            H, v, w = np.array(H), np.array(v), np.array(w)
            if len(v) < 6:
                return None
            cols = [0, 1, 2, 3] + ([4] if (H[:, 4] != 0).any() and (H[:, 4] != 1).any() else [])
            Hc = H[:, cols]
            N = Hc.T @ (Hc * w[:, None])
            try:
                dx = np.linalg.solve(N, Hc.T @ (w * v))
            except np.linalg.LinAlgError:
                return None
            x[cols] += dx
            if np.linalg.norm(dx[:3]) < 1e-4:
                break
        z = (v - Hc @ dx) * np.sqrt(w)
        red = len(v) - len(cols)
        s0 = float(np.sqrt(np.sum(z ** 2) / red)) if red > 0 else 1.0
        worst = int(np.argmax(np.abs(z)))
        if red > 1 and abs(z[worst]) / max(s0, 1.0) > 4.0 and rejection < 3:
            keep.remove(used[worst])
            continue
        cov = np.linalg.inv(N) * max(s0, 1.0) ** 2
        pdop = float(np.sqrt(np.trace(np.linalg.inv(Hc.T @ Hc)[:3, :3])))
        return x, cov[:3, :3], len(used), {meas[k][0] for k in used}, s0, pdop
    return None


def single_point_solutions(found, approx):
    """Epoch-wise single point of the front antenna for every RANGECMP epoch with enough satellites."""
    epochs = ng.attach_wavelengths(front_observations(found))
    eph = ng.index_ephemerides(ng.ephemerides(found))
    out, x0 = [], np.array(approx, dtype=float)
    for ep in epochs:
        r = solve(measurements(ep, eph), x0)
        if r is None:
            continue
        x, cov, n, systems, s0, pdop = r
        if np.linalg.norm(x[:3] - x0) < 1e5:
            x0 = x[:3]
        out.append(dict(week=ep[0], tow=ep[1], xyz=x[:3].tolist(), cov=cov.tolist(), nsat=n, systems=sorted(systems), s0=s0, pdop=pdop))
    return out


# ---------------------------------------------------------------------------------------------- IE GNSS-only exports
def ie_export_rows(path):
    """Solved epochs of an IE GrandTour-LocalFrame-extended export (dgps or ppp): epochs without a position or
    covariance (IE did not solve them) are dropped."""
    lines = Path(path).read_text(errors="replace").splitlines()
    names = [h.strip() for h in lines[0].split(",")]
    rows = []
    for line in lines[1:]:
        row = {}
        for name, value in zip(names, line.split(",")):
            try:
                row[name] = float(value)
            except ValueError:
                row[name] = None
        if all(row.get(k) is not None for k in ("UTC-Corr", "X-ECEF", "Y-ECEF", "Z-ECEF", "Cx11", "Cx22", "Cx33")):
            rows.append(row)
    return rows


# ---------------------------------------------------------------------------------------------- the bag
def write_gnss_bag(path, rtk=None, receiver=(), single_point=(), heading=(), ppp_front=None):
    """<prefix>_cpt7_gnss.bag. rtk: {"front": rows, "back": rows} of IE dgps exports; ppp_front: rows of an IE ppp export;
    receiver / heading: decoded BESTGNSSPOS / HEADING2 dicts (filtered here); single_point: single_point_solutions().
    Returns {topic: count}."""
    import rosbag
    import rospy
    from gnss_msgs.msg import GnssRaw
    from novatel_oem7_msgs.msg import BESTGNSSPOS as BestMsg, HEADING2 as HeadingMsg
    from sensor_msgs.msg import NavSatFix, NavSatStatus

    counts = {}
    every = NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GALILEO | NavSatStatus.SERVICE_COMPASS

    def put(bag, topic, msg, t):
        bag.write(topic, msg, rospy.Time.from_sec(t))
        counts[topic] = counts.get(topic, 0) + 1

    def navsat(t, lat, lon, h, cov, cov_type, status, service, frame):
        m = NavSatFix()
        m.header.stamp, m.header.frame_id = rospy.Time.from_sec(t), frame
        m.latitude, m.longitude, m.altitude = lat, lon, h
        m.position_covariance = [float(v) for v in np.asarray(cov).reshape(9)]
        m.position_covariance_type = cov_type
        m.status.status, m.status.service = status, service
        return m

    def ie_products(bag, rows, topics, frame, fixed_possible):
        for x in rows:
            t = x["UTC-Corr"]
            xyz = np.array([x["X-ECEF"], x["Y-ECEF"], x["Z-ECEF"]])
            C = np.array([[x["Cx11"], x["Cx21"], x["Cx31"]], [x["Cx21"], x["Cx22"], x["Cx32"]], [x["Cx31"], x["Cx32"], x["Cx33"]]])
            lat, lon, h = llh(xyz)
            R = enu_rotation(lat, lon)
            fixed = fixed_possible and x.get("Q") == 1
            put(bag, topics[0], navsat(t, math.degrees(lat), math.degrees(lon), h, R @ C @ R.T, NavSatFix.COVARIANCE_TYPE_KNOWN,
                                       NavSatStatus.STATUS_GBAS_FIX if fixed else NavSatStatus.STATUS_FIX, every, frame), t)
            g = GnssRaw()
            g.header.stamp, g.header.frame_id = rospy.Time.from_sec(t), frame
            g.position_ecef.x, g.position_ecef.y, g.position_ecef.z = xyz
            g.position_ecef_std.x, g.position_ecef_std.y, g.position_ecef_std.z = (x.get(k) or 0.0 for k in ("SDX-ECEF", "SDY-ECEF", "SDZ-ECEF"))
            if x.get("VX-ECEF") is not None:
                g.velocity_ecef.x, g.velocity_ecef.y, g.velocity_ecef.z = x["VX-ECEF"], x["VY-ECEF"], x["VZ-ECEF"]
                g.velocity_ecef_std.x, g.velocity_ecef_std.y, g.velocity_ecef_std.z = (
                    math.sqrt(max(x.get(k) or 0.0, 0.0)) for k in ("Vel-Cx11", "Vel-Cx22", "Vel-Cx33"))
            g.number_of_satellites.data = int(x.get("NS") or 0)
            g.quality_indicator.data = int(x.get("Q") or 0)
            g.position_dilution_of_precision.data = float(x.get("PDOP") or 0.0)
            g.course_over_ground.data = float(x.get("COG") or 0.0)
            g.ambiguity_status.data = GnssRaw.FIXED if fixed else GnssRaw.FLOAT
            put(bag, topics[1], g, t)

    with rosbag.Bag(str(path), "w", compression="lz4") as bag:
        for side, frame in (("front", FRONT), ("back", BACK)):
            if rtk and rtk.get(side):
                ie_products(bag, rtk[side], TOPICS[f"rtk_{side}"], frame, True)
        if ppp_front:
            ie_products(bag, ppp_front, TOPICS["ppp_front"], FRONT, False)
        for m in computed_positions(receiver):
            t = utc(m["week"], m["tow"])
            status = (NavSatStatus.STATUS_GBAS_FIX if m["pos_type"] in FIXED_TYPES else
                      NavSatStatus.STATUS_SBAS_FIX if m["pos_type"] == SBAS else NavSatStatus.STATUS_FIX)
            service = ((NavSatStatus.SERVICE_GPS if m["gps_glonass_sig_mask"] & 0x0F else 0)
                       | (NavSatStatus.SERVICE_GLONASS if m["gps_glonass_sig_mask"] & 0xF0 else 0)
                       | (NavSatStatus.SERVICE_GALILEO if m["galileo_beidou_sig_mask"] & 0x0F else 0)
                       | (NavSatStatus.SERVICE_COMPASS if m["galileo_beidou_sig_mask"] & 0xF0 else 0))
            put(bag, TOPICS["receiver"][0], navsat(t, m["lat"], m["lon"], m["ellipsoidal_height"],
                                                   np.diag([m["lon_stdev"] ** 2, m["lat_stdev"] ** 2, m["hgt_stdev"] ** 2]),
                                                   NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN, status, service, FRONT), t)
            b = BestMsg()
            b.header.stamp, b.header.frame_id = rospy.Time.from_sec(t), FRONT
            b.nov_header.message_name, b.nov_header.message_id = "BESTGNSSPOS", BESTGNSSPOS
            b.nov_header.gps_week_number, b.nov_header.gps_week_milliseconds = m["week"], int(round(m["tow"] * 1000))
            b.sol_status.status, b.pos_type.type = m["sol_status"], m["pos_type"]
            for k in ("lat", "lon", "hgt", "undulation", "datum_id", "lat_stdev", "lon_stdev", "hgt_stdev", "stn_id", "diff_age", "sol_age",
                      "num_svs", "num_sol_svs", "num_sol_l1_svs", "num_sol_multi_svs", "reserved", "galileo_beidou_sig_mask", "gps_glonass_sig_mask"):
                setattr(b, k, m[k])
            b.ext_sol_stat.status = m["ext_sol_stat"]
            put(bag, TOPICS["receiver"][1], b, t)
        for s in single_point:
            t = utc(s["week"], s["tow"])
            lat, lon, h = llh(np.array(s["xyz"]))
            R = enu_rotation(lat, lon)
            service = (NavSatStatus.SERVICE_GPS if "G" in s["systems"] else 0) | (NavSatStatus.SERVICE_GALILEO if "E" in s["systems"] else 0)
            put(bag, TOPICS["single_point"][0], navsat(t, math.degrees(lat), math.degrees(lon), h, R @ np.array(s["cov"]) @ R.T,
                                                       NavSatFix.COVARIANCE_TYPE_KNOWN, NavSatStatus.STATUS_FIX, service, FRONT), t)
        for m in narrow_int_headings(heading):
            t = utc(m["week"], m["tow"])
            h2 = HeadingMsg()
            h2.header.stamp, h2.header.frame_id = rospy.Time.from_sec(t), FRONT
            h2.nov_header.message_name, h2.nov_header.message_id = "HEADING2", HEADING2
            h2.nov_header.gps_week_number, h2.nov_header.gps_week_milliseconds = m["week"], int(round(m["tow"] * 1000))
            h2.sol_status.status, h2.pos_type.type = m["sol_status"], m["pos_type"]
            for k in ("length", "heading", "pitch", "reserved", "heading_stdev", "pitch_stdev", "rover_stn_id", "master_stn_id", "num_sv_tracked",
                      "num_sv_in_sol", "num_sv_obs", "num_sv_multi", "galileo_beidou_sig_mask", "gps_glonass_sig_mask"):
                setattr(h2, k, m[k])
            h2.sol_source.source, h2.ext_sol_status.status = m["sol_source"], m["ext_sol_status"]
            put(bag, TOPICS["heading"][0], h2, t)
    return counts
