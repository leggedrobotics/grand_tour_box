"""Raw GNSS measurements from the CPT7's NovAtel OEM7 receiver log (.LOG), written as RINEX 3.04.

The receiver log holds, besides RAWIMUSX: RANGECMP (1 Hz raw observations per satellite and signal: pseudorange,
carrier phase as accumulated Doppler range, Doppler, C/N0, lock time), the broadcast ephemerides it decoded (GPSEPHEM,
GALINAVEPHEMERIS, GALFNAVEPHEMERIS, BDSEPHEMERIS) and its real-time positions (BESTGNSSPOS: GNSS only, here with SBAS
corrections). Nothing in the observations is corrected: they are what the receiver measured. Every message's CRC is
checked; a message that fails it is skipped and counted.

Decoding follows the OEM7 firmware reference (RANGECMP bit layout, channel tracking status, signal types; ADR rollover
as in RTKLIB's novatel.c). Times are the receiver's GPS time (week, seconds); BeiDou ephemerides are in BDT.
"""
from bisect import bisect_right
from collections import defaultdict
from datetime import datetime, timedelta
import math
import struct
import zlib

GPS_EPOCH, BDT_EPOCH = datetime(1980, 1, 6), datetime(2006, 1, 1)  # BDT = GPS time - 14 s; BDT week 0 = GPS week 1356
CLIGHT = 299792458.0
SYSTEMS = {0: "G", 1: "R", 2: "S", 3: "E", 4: "C", 5: "J", 6: "I"}
# OEM7 signal type (channel tracking status bits 21-25) -> (RINEX 3 code, frequency Hz), per system
SIGNALS = {
    "G": {0: ("1C", 1575.42e6), 5: ("2P", 1227.60e6), 9: ("2W", 1227.60e6), 14: ("5Q", 1176.45e6), 16: ("1L", 1575.42e6),
          17: ("2S", 1227.60e6)},
    "R": {0: ("1C", None), 1: ("2C", None), 5: ("2P", None), 6: ("3Q", 1202.025e6)},
    "S": {0: ("1C", 1575.42e6), 6: ("5I", 1176.45e6)},
    "E": {2: ("1C", 1575.42e6), 6: ("6B", 1278.75e6), 7: ("6C", 1278.75e6), 12: ("5Q", 1176.45e6), 17: ("7Q", 1207.14e6),
          20: ("8Q", 1191.795e6)},
    "C": {0: ("2I", 1561.098e6), 1: ("7I", 1207.14e6), 2: ("6I", 1268.52e6), 4: ("2I", 1561.098e6), 5: ("7I", 1207.14e6),
          6: ("6I", 1268.52e6), 7: ("1P", 1575.42e6), 9: ("5P", 1176.45e6), 11: ("7D", 1207.14e6)},
    "J": {0: ("1C", 1575.42e6), 14: ("5Q", 1176.45e6), 16: ("1L", 1575.42e6), 17: ("2S", 1227.60e6), 27: ("6L", 1278.75e6)},
    "I": {0: ("5A", 1176.45e6)},
}
ADR_ROLLOVER = 8388608.0  # cycles: RANGECMP keeps the accumulated Doppler range modulo 2^23
MESSAGES = dict(RANGECMP=140, RANGE=43, GPSEPHEM=7, GALINAV=1309, GALFNAV=1310, BDSEPHEMERIS=1696, BESTGNSSPOS=1429, VERSION=37)


def crc32(buffer):
    """NovAtel's CRC-32: reflected polynomial 0xEDB88320, initial value 0, no final XOR."""
    return zlib.crc32(buffer, 0xFFFFFFFF) ^ 0xFFFFFFFF


def messages(path_or_bytes):
    """(message id, GPS week, seconds of week, body bytes) of every CRC-valid long-header message, and the number of
    messages that failed their CRC. Takes a receiver log path or the raw bytes (e.g. the driver's oem7raw stream)."""
    data = bytes(path_or_bytes) if isinstance(path_or_bytes, (bytes, bytearray)) else open(path_or_bytes, "rb").read()
    found, failed, i = [], 0, 0
    while True:
        i = data.find(b"\xaa\x44", i)
        if i < 0 or i + 28 > len(data):
            break
        if data[i + 2] == 0x12:
            header = data[i + 3]
            message_id, length = struct.unpack_from("<H", data, i + 4)[0], struct.unpack_from("<H", data, i + 8)[0]
            week, milliseconds = struct.unpack_from("<HI", data, i + 14)
            end = i + header + length
        elif data[i + 2] == 0x13:  # short header (e.g. RAWIMUSX): not needed here, but stepped over
            length = data[i + 3]
            end, message_id = i + 12 + length, None
        else:
            i += 1
            continue
        if end + 4 > len(data):
            break
        if crc32(data[i:end]) != struct.unpack_from("<I", data, end)[0]:
            failed += 1
            i += 1
            continue
        if message_id is not None:
            found.append((message_id, week, milliseconds / 1000.0, data[i + header:end]))
        i = end + 4
    return found, failed


def wavelength(system, code_frequency, glonass_channel=0):
    code, frequency = code_frequency
    if system == "R":  # FDMA: L1 1602 + k*0.5625 MHz, L2 1246 + k*0.4375 MHz
        frequency = frequency or (1602e6 + glonass_channel * 0.5625e6 if code[0] == "1" else 1246e6 + glonass_channel * 0.4375e6)
    return CLIGHT / frequency


def satellite_id(system, prn):
    if system == "S":
        return f"S{prn - 100:02d}"
    if system == "J":
        return f"J{prn - 192:02d}"
    if system == "R":
        return f"R{prn - 37:02d}" if prn > 37 else f"R{prn:02d}"
    return f"{system}{prn:02d}"


def rangecmp(body):
    """[(satellite, RINEX code, pseudorange m, carrier phase cycles or None, Doppler Hz, C/N0 dB-Hz, lock time s,
    half-cycle known)] of one RANGECMP message."""
    count, = struct.unpack_from("<I", body, 0)
    rows = []
    for k in range(count):
        p = 4 + 24 * k
        status, = struct.unpack_from("<I", body, p)
        system = SYSTEMS.get((status >> 16) & 7)
        signal = SIGNALS.get(system, {}).get((status >> 21) & 31)
        if signal is None:
            continue
        doppler_raw = struct.unpack_from("<I", body, p + 4)[0] & 0x0FFFFFFF
        doppler = (doppler_raw - (1 << 28) if doppler_raw & (1 << 27) else doppler_raw) / 256.0
        pseudorange = (struct.unpack_from("<I", body, p + 7)[0] >> 4) / 128.0 + body[p + 11] * 2097152.0
        adr = struct.unpack_from("<i", body, p + 12)[0] / 256.0
        prn = body[p + 17]
        lock_cn0, = struct.unpack_from("<I", body, p + 18)
        lock_time = (lock_cn0 & 0x1FFFFF) / 32.0
        cn0 = ((lock_cn0 >> 21) & 0x1F) + 20.0
        glonass_channel = ((lock_cn0 >> 26) & 0x3F) - 7 if system == "R" else 0
        phase = None
        if (status >> 10) & 1:  # phase locked: undo the 2^23-cycle rollover with the pseudorange (RTKLIB novatel.c)
            lam = wavelength(system, signal, glonass_channel)
            rolls = (pseudorange / lam + adr) / ADR_ROLLOVER
            phase = -adr + ADR_ROLLOVER * math.floor(rolls + (-0.5 if rolls <= 0 else 0.5))
        rows.append((satellite_id(system, prn), signal[0], pseudorange, phase, doppler, cn0, lock_time, bool((status >> 11) & 1),
                     wavelength(system, signal, glonass_channel)))
    return rows


def range_full(body):
    """Like rangecmp(), for the uncompressed RANGE message (the live driver forwards this one): 44 bytes per signal,
    the full accumulated Doppler range (no rollover)."""
    count, = struct.unpack_from("<I", body, 0)
    rows = []
    for k in range(count):
        p = 4 + 44 * k
        prn, frequency_slot = struct.unpack_from("<HH", body, p)
        pseudorange, = struct.unpack_from("<d", body, p + 4)
        adr, = struct.unpack_from("<d", body, p + 16)
        doppler, cn0, lock_time = struct.unpack_from("<fff", body, p + 28)
        status, = struct.unpack_from("<I", body, p + 40)
        system = SYSTEMS.get((status >> 16) & 7)
        signal = SIGNALS.get(system, {}).get((status >> 21) & 31)
        if signal is None:
            continue
        glonass_channel = frequency_slot - 7 if system == "R" else 0
        phase = -adr if (status >> 10) & 1 else None
        rows.append((satellite_id(system, prn), signal[0], pseudorange, phase, float(doppler), float(cn0), float(lock_time),
                     bool((status >> 11) & 1), wavelength(system, signal, glonass_channel)))
    return rows


def signals(message_id, body):
    """Decoded signals of a RANGECMP or RANGE message, else None."""
    return rangecmp(body) if message_id == MESSAGES["RANGECMP"] else range_full(body) if message_id == MESSAGES["RANGE"] else None


def _doubles(body, offset, count):
    return struct.unpack_from("<" + "d" * count, body, offset)


def ephemerides(found):
    """Broadcast ephemerides [dict] decoded from GPSEPHEM, GALINAV/GALFNAVEPHEMERIS and BDSEPHEMERIS (one per change)."""
    out, seen = [], set()
    for message_id, week, tow, body in found:
        if message_id == MESSAGES["GPSEPHEM"]:
            prn, = struct.unpack_from("<I", body, 0)
            health, iode1, _, eph_week = struct.unpack_from("<IIII", body, 12)
            toe, a, dn, m0, ecc, omega, cuc, cus, crc, crs, cic, cis, i0, idot, omega0, omegadot = _doubles(body, 32, 16)
            iodc, = struct.unpack_from("<I", body, 160)
            toc, tgd, af0, af1, af2 = _doubles(body, 164, 5)
            ura_variance, = _doubles(body, 216, 1)
            item = dict(sat=f"G{prn:02d}", system="G", week=eph_week, toe=toe, toc=toc, sqrta=math.sqrt(a), dn=dn, m0=m0, ecc=ecc,
                        omega=omega, cuc=cuc, cus=cus, crc=crc, crs=crs, cic=cic, cis=cis, i0=i0, idot=idot, omega0=omega0,
                        omegadot=omegadot, af0=af0, af1=af1, af2=af2, iode=iode1, iodc=iodc, tgd=tgd, health=health,
                        accuracy=math.sqrt(max(ura_variance, 0.0)), transmission=tow, transmission_week=week)
        elif message_id in (MESSAGES["GALINAV"], MESSAGES["GALFNAV"]):
            inav = message_id == MESSAGES["GALINAV"]
            prn, = struct.unpack_from("<I", body, 0)
            if inav:
                e5b_health, e5b_dvs, e1b_health, e1b_dvs = body[4:8]
                iod, = struct.unpack_from("<H", body, 12)  # bytes 8-11 reserved
                sisa = body[14]
                toe, toc = struct.unpack_from("<II", body, 16)
                values = _doubles(body, 24, 20)
                health = (e1b_dvs & 1) | (e1b_health & 3) << 1 | (e5b_dvs & 1) << 6 | (e5b_health & 3) << 7
                sources = 0b1000000101  # I/NAV E1-B and E5b, clock for E5b/E1
            else:
                e5a_health, e5a_dvs = body[4:6]
                iod, = struct.unpack_from("<H", body, 8)
                sisa = body[10]
                toe, toc = struct.unpack_from("<II", body, 12)
                values = _doubles(body, 20, 19) + (0.0,)
                health = (e5a_dvs & 1) << 3 | (e5a_health & 3) << 4
                sources = 0b100000010  # F/NAV E5a-I, clock for E5a/E1
            m0, dn, ecc, sqrta, i0, idot, omega0, omega, omegadot, cuc, cus, crc, crs, cic, cis, af0, af1, af2, bgd_a, bgd_b = values
            eph_week = week + (-1 if toe - tow > 302400 else 1 if tow - toe > 302400 else 0)
            item = dict(sat=f"E{prn:02d}", system="E", week=eph_week, toe=float(toe), toc=float(toc), sqrta=sqrta, dn=dn, m0=m0,
                        ecc=ecc, omega=omega, cuc=cuc, cus=cus, crc=crc, crs=crs, cic=cic, cis=cis, i0=i0, idot=idot,
                        omega0=omega0, omegadot=omegadot, af0=af0, af1=af1, af2=af2, iode=iod, sources=sources,
                        bgd_e5a=bgd_a, bgd_e5b=bgd_b if inav else 0.0, health=health, accuracy=sisa_metres(sisa),
                        transmission=tow, transmission_week=week, inav=inav)
        elif message_id == MESSAGES["BDSEPHEMERIS"]:
            prn, bdt_week = struct.unpack_from("<II", body, 0)
            ura, = _doubles(body, 8, 1)
            health, = struct.unpack_from("<I", body, 16)
            tgd1, tgd2 = _doubles(body, 20, 2)
            aodc, toc = struct.unpack_from("<II", body, 36)
            af0, af1, af2 = _doubles(body, 44, 3)
            aode, toe = struct.unpack_from("<II", body, 68)
            sqrta, ecc, omega, dn, m0, omega0, omegadot, i0, idot, cuc, cus, crc, crs, cic, cis = _doubles(body, 76, 15)
            bdt_tow = tow - 14.0
            item = dict(sat=f"C{prn:02d}", system="C", week=bdt_week, toe=float(toe), toc=float(toc), sqrta=sqrta, dn=dn, m0=m0,
                        ecc=ecc, omega=omega, cuc=cuc, cus=cus, crc=crc, crs=crs, cic=cic, cis=cis, i0=i0, idot=idot,
                        omega0=omega0, omegadot=omegadot, af0=af0, af1=af1, af2=af2, iode=aode, iodc=aodc, tgd1=tgd1,
                        tgd2=tgd2, health=health, accuracy=ura, transmission=bdt_tow % 604800, transmission_week=bdt_week)
        else:
            continue
        key = (item["sat"], item["toe"], item["toc"], item["iode"], item.get("inav"))
        if key not in seen:
            seen.add(key)
            out.append(item)
    return out


def sisa_metres(index):
    """Galileo SISA index -> metres (-1: no accuracy prediction available)."""
    if index <= 49:
        return index / 100.0
    if index <= 74:
        return 0.5 + (index - 50) * 0.02
    if index <= 99:
        return 1.0 + (index - 75) * 0.04
    if index <= 125:
        return 2.0 + (index - 100) * 0.16
    return -1.0


def observations(found):
    """Epochs [(GPS week, seconds of week, {satellite: {code: (C, L, D, S, LLI)}})] and the codes seen per system. LLI
    bit 0: lock lost since the previous epoch (lock time went down), bit 1: half-cycle ambiguity not resolved."""
    epochs, codes, last_lock = [], defaultdict(set), {}
    kind = MESSAGES["RANGECMP"] if any(m == MESSAGES["RANGECMP"] for m, *_ in found) else MESSAGES["RANGE"]
    for message_id, week, tow, body in found:
        if message_id != kind:
            continue
        satellites = defaultdict(dict)
        for sat, code, pseudorange, phase, doppler, cn0, lock, half_known, _ in signals(message_id, body):
            key = (sat, code)
            lli = (1 if key in last_lock and lock < last_lock[key] else 0) | (0 if half_known else 2)
            last_lock[key] = lock
            satellites[sat][code] = (pseudorange, phase, doppler, cn0, lli if phase is not None else 0)
            codes[sat[0]].add(code)
        epochs.append((week, tow, dict(satellites)))
    return epochs, {system: sorted(found_codes, key=lambda c: (c[0], c)) for system, found_codes in codes.items()}


def gps_datetime(week, seconds):
    return GPS_EPOCH + timedelta(weeks=week, seconds=seconds)


def _f14(value):
    return " " * 14 if value is None else f"{value:14.3f}"


def _header_line(text, label):
    return f"{text:<60.60}{label:<20}\n"


def write_rinex_obs(path, epochs, codes, receiver=("", "NOVATEL CPT7", ""), marker="", approx_xyz=(0.0, 0.0, 0.0),
                    created=None):
    """RINEX 3.04 observation file (mixed): C, L, D, S per signal, epoch times in GPS time."""
    created = created or datetime.utcnow()
    systems = [s for s in "GRECJSI" if s in codes]
    types = {s: [kind + code for code in codes[s] for kind in "CLDS"] for s in systems}
    lines = [_header_line(f"{'3.04':>9}{'':11}{'OBSERVATION DATA':<20}{'M':<20}", "RINEX VERSION / TYPE"),
             _header_line(f"{'grandtour':<20}{'GrandTour':<20}{created:%Y%m%d %H%M%S} UTC", "PGM / RUN BY / DATE"),
             _header_line("Raw CPT7 receiver measurements (NovAtel RANGECMP)", "COMMENT"),
             _header_line("Uncorrected: no SBAS, base station or IE corrections", "COMMENT"),
             _header_line(marker, "MARKER NAME"), _header_line("GROUND_CRAFT", "MARKER TYPE"),
             _header_line(f"{'':<20}{'GrandTour':<40}", "OBSERVER / AGENCY"),
             _header_line(f"{receiver[0]:<20}{receiver[1]:<20}{receiver[2]:<20}", "REC # / TYPE / VERS"),
             _header_line(f"{'':<20}{'':<20}", "ANT # / TYPE"),
             _header_line("".join(f"{v:14.4f}" for v in approx_xyz), "APPROX POSITION XYZ"),
             _header_line("".join(f"{0.0:14.4f}" for _ in range(3)), "ANTENNA: DELTA H/E/N")]
    for system in systems:
        names = types[system]
        for start in range(0, len(names), 13):
            chunk = "".join(f" {name:>3}" for name in names[start:start + 13])
            lines.append(_header_line((f"{system}  {len(names):3d}" if start == 0 else " " * 6) + chunk, "SYS / # / OBS TYPES"))
    lines.append(_header_line("DBHZ", "SIGNAL STRENGTH UNIT"))
    if len(epochs) > 1:
        lines.append(_header_line(f"{epochs[1][1] - epochs[0][1]:10.3f}", "INTERVAL"))
    first = gps_datetime(epochs[0][0], epochs[0][1])
    lines.append(_header_line(f"{first.year:6d}{first.month:6d}{first.day:6d}{first.hour:6d}{first.minute:6d}"
                              f"{first.second + first.microsecond / 1e6:13.7f}     GPS", "TIME OF FIRST OBS"))
    for system in systems:
        lines.append(_header_line(system, "SYS / PHASE SHIFT"))
    lines += [_header_line("  0", "GLONASS SLOT / FRQ #"), _header_line("", "GLONASS COD/PHS/BIS"), _header_line("", "END OF HEADER")]
    with open(path, "w") as out:
        out.writelines(lines)
        for week, tow, satellites in epochs:
            moment = gps_datetime(week, tow)
            sats = sorted((s for s in satellites if s[0] in types), key=lambda s: ("GRECJSI".index(s[0]), s))
            out.write(f"> {moment.year:4d} {moment.month:02d} {moment.day:02d} {moment.hour:02d} {moment.minute:02d}"
                      f"{moment.second + moment.microsecond / 1e6:11.7f}  0{len(sats):3d}\n")
            for sat in sats:
                fields = []
                for name in types[sat[0]]:
                    entry = satellites[sat].get(name[1:])
                    if entry is None:
                        fields.append(" " * 16)
                        continue
                    pseudorange, phase, doppler, cn0, lli = entry
                    value = {"C": pseudorange, "L": phase, "D": doppler, "S": cn0}[name[0]]
                    flag = str(lli) if name[0] == "L" and value is not None and lli else " "
                    fields.append(_f14(value) + flag + " ")
                out.write(sat + "".join(fields).rstrip() + "\n")


def _d19(value):
    return f"{value:19.12E}"


def write_rinex_nav(path, items, created=None):
    """RINEX 3.04 navigation file (mixed) of GPS, Galileo and BeiDou broadcast ephemerides."""
    created = created or datetime.utcnow()
    lines = [_header_line(f"{'3.04':>9}{'':11}{'N: GNSS NAV DATA':<20}{'M: MIXED':<20}", "RINEX VERSION / TYPE"),
             _header_line(f"{'grandtour':<20}{'GrandTour':<20}{created:%Y%m%d %H%M%S} UTC", "PGM / RUN BY / DATE"),
             _header_line("Broadcast ephemerides decoded by the CPT7 receiver", "COMMENT"), _header_line("", "END OF HEADER")]
    order = {"G": 0, "E": 1, "C": 2}
    for e in sorted(items, key=lambda e: (order[e["system"]], e["sat"], e["week"], e["toc"])):
        epoch = (BDT_EPOCH if e["system"] == "C" else GPS_EPOCH) + timedelta(weeks=e["week"], seconds=e["toc"])
        record = [f"{e['sat']} {epoch:%Y %m %d %H %M %S}" + "".join(_d19(v) for v in (e["af0"], e["af1"], e["af2"]))]
        if e["system"] == "G":
            orbit = [(e["iode"], e["crs"], e["dn"], e["m0"]), (e["cuc"], e["ecc"], e["cus"], e["sqrta"]),
                     (e["toe"], e["cic"], e["omega0"], e["cis"]), (e["i0"], e["crc"], e["omega"], e["omegadot"]),
                     (e["idot"], 0.0, e["week"], 0.0), (e["accuracy"], e["health"], e["tgd"], e["iodc"]),
                     (e["transmission"] + 604800.0 * (e["transmission_week"] - e["week"]), 4.0)]
        elif e["system"] == "E":
            orbit = [(e["iode"], e["crs"], e["dn"], e["m0"]), (e["cuc"], e["ecc"], e["cus"], e["sqrta"]),
                     (e["toe"], e["cic"], e["omega0"], e["cis"]), (e["i0"], e["crc"], e["omega"], e["omegadot"]),
                     (e["idot"], e["sources"], e["week"], 0.0), (e["accuracy"], e["health"], e["bgd_e5a"], e["bgd_e5b"]),
                     (e["transmission"] + 604800.0 * (e["transmission_week"] - e["week"]),)]
        else:
            orbit = [(e["iode"], e["crs"], e["dn"], e["m0"]), (e["cuc"], e["ecc"], e["cus"], e["sqrta"]),
                     (e["toe"], e["cic"], e["omega0"], e["cis"]), (e["i0"], e["crc"], e["omega"], e["omegadot"]),
                     (e["idot"], 0.0, e["week"], 0.0), (e["accuracy"], e["health"], e["tgd1"], e["tgd2"]),
                     (e["transmission"] + 604800.0 * (e["transmission_week"] - e["week"]), e["iodc"])]
        record += ["    " + "".join(_d19(float(v)) for v in row) for row in orbit]
        lines += [line + "\n" for line in record]
    with open(path, "w") as out:
        out.writelines(lines)


# ---- checks: satellite positions from the decoded ephemerides, single-point positions from the raw pseudoranges ----
GM = {"G": 3.986005e14, "E": 3.986004418e14, "C": 3.986004418e14}
OMEGA_E = {"G": 7.2921151467e-5, "E": 7.2921151467e-5, "C": 7.292115e-5}


def satellite_state(e, t_system):
    """ECEF position (m) and clock offset (s, incl. relativity) of a satellite from its ephemeris at system time t
    (seconds of the ephemeris week; BDT for BeiDou). GEO BeiDou satellites are not handled (None)."""
    if e["system"] == "C" and (e["sat"] in {f"C{n:02d}" for n in (1, 2, 3, 4, 5, 59, 60, 61, 62, 63)}):
        return None
    mu, omega_e = GM[e["system"]], OMEGA_E[e["system"]]
    a = e["sqrta"] ** 2
    tk = t_system - e["toe"]
    tk -= 604800.0 * round(tk / 604800.0)
    n = math.sqrt(mu / a ** 3) + e["dn"]
    m = e["m0"] + n * tk
    ecc_anomaly = m
    for _ in range(30):
        ecc_anomaly = m + e["ecc"] * math.sin(ecc_anomaly)
    nu = math.atan2(math.sqrt(1 - e["ecc"] ** 2) * math.sin(ecc_anomaly), math.cos(ecc_anomaly) - e["ecc"])
    phi = nu + e["omega"]
    u = phi + e["cus"] * math.sin(2 * phi) + e["cuc"] * math.cos(2 * phi)
    r = a * (1 - e["ecc"] * math.cos(ecc_anomaly)) + e["crs"] * math.sin(2 * phi) + e["crc"] * math.cos(2 * phi)
    i = e["i0"] + e["idot"] * tk + e["cis"] * math.sin(2 * phi) + e["cic"] * math.cos(2 * phi)
    x, y = r * math.cos(u), r * math.sin(u)
    big_omega = e["omega0"] + (e["omegadot"] - omega_e) * tk - omega_e * e["toe"]
    position = (x * math.cos(big_omega) - y * math.cos(i) * math.sin(big_omega),
                x * math.sin(big_omega) + y * math.cos(i) * math.cos(big_omega), y * math.sin(i))
    tc = t_system - e["toc"]
    tc -= 604800.0 * round(tc / 604800.0)
    clock = e["af0"] + e["af1"] * tc + e["af2"] * tc ** 2 - 2 * math.sqrt(mu) * e["ecc"] * e["sqrta"] * math.sin(ecc_anomaly) / CLIGHT ** 2
    return position, clock


def ecef_from_llh(lat, lon, height):
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)
    lat, lon = math.radians(lat), math.radians(lon)
    n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    return ((n + height) * math.cos(lat) * math.cos(lon), (n + height) * math.cos(lat) * math.sin(lon),
            (n * (1 - e2) + height) * math.sin(lat))


def single_point(epoch, ephemeris_index, system, combination, approx):
    """Least-squares position (ECEF) of one epoch from one system's pseudoranges: combination is a code like "1C" or a
    pair ("1C", "2W") for the ionosphere-free combination. Returns (position, number of satellites) or None."""
    import numpy as np
    week, tow, satellites = epoch
    t_system = tow - 14.0 if system == "C" else tow
    rows = []
    for sat, codes in satellites.items():
        if sat[0] != system:
            continue
        if isinstance(combination, tuple):
            a, b = combination
            if a not in codes or b not in codes:
                continue
            fa, fb = CLIGHT / codes[a][5], CLIGHT / codes[b][5]
            pseudorange = (fa ** 2 * codes[a][0] - fb ** 2 * codes[b][0]) / (fa ** 2 - fb ** 2)
        elif combination in codes:
            pseudorange = codes[combination][0]
        else:
            continue
        group_delay = 0.0  # single frequency: the broadcast group delay to the clock's reference signal(s)
        candidates = ephemeris_index.get(sat, [])
        if system == "E":  # the clock must match the signals: F/NAV for E1/E5a, I/NAV otherwise
            candidates = [e for e in candidates if e["inav"] != ("5Q" in (combination if isinstance(combination, tuple) else (combination,)))]
        if not candidates:
            continue
        eph = min(candidates, key=lambda e: abs(t_system - e["toe"] + 604800.0 * (week - e["week"] if system != "C" else 0)))
        transmit = t_system - pseudorange / CLIGHT
        state = satellite_state(eph, transmit)
        if state is None:
            continue
        position, clock = state
        state = satellite_state(eph, transmit - clock)
        position, clock = state
        if not isinstance(combination, tuple):
            group_delay = {"G": {"1C": eph.get("tgd", 0.0)}, "E": {"1C": eph.get("bgd_e5b" if eph.get("inav") else "bgd_e5a", 0.0)},
                           "C": {"2I": eph.get("tgd1", 0.0), "7I": eph.get("tgd2", 0.0)}}.get(system, {}).get(combination, 0.0)
        rows.append((np.array(position), pseudorange + CLIGHT * (clock - group_delay), eph["system"]))
    if len(rows) < 5:
        return None
    x = np.array(list(approx) + [0.0])
    for _ in range(8):
        h, residual = [], []
        for position, pseudorange, sys in rows:
            travel = np.linalg.norm(position - x[:3]) / CLIGHT
            theta = OMEGA_E[sys] * travel  # Earth rotation during the signal's travel
            rotated = np.array([position[0] * math.cos(theta) + position[1] * math.sin(theta),
                                -position[0] * math.sin(theta) + position[1] * math.cos(theta), position[2]])
            line = rotated - x[:3]
            distance = np.linalg.norm(line)
            up = x[:3] / max(np.linalg.norm(x[:3]), 1.0)
            elevation = math.asin(float(np.dot(line, up) / distance))
            if elevation < math.radians(10):
                continue
            troposphere = 2.3 / math.sin(max(elevation, 0.1))
            h.append(list(-line / distance) + [1.0])
            residual.append(pseudorange - distance - x[3] - troposphere)
        if len(h) < 5:
            return None
        delta, *_ = np.linalg.lstsq(np.array(h), np.array(residual), rcond=None)
        x += delta
        if np.linalg.norm(delta[:3]) < 1e-3:
            break
    return x[:3], len(h)


def index_ephemerides(items):
    index = defaultdict(list)
    for e in items:
        index[e["sat"]].append(e)
    return index


def attach_wavelengths(found):
    """Like observations(), but each signal entry ends with its wavelength (for combinations in single_point)."""
    epochs = []
    kind = MESSAGES["RANGECMP"] if any(m == MESSAGES["RANGECMP"] for m, *_ in found) else MESSAGES["RANGE"]
    for message_id, week, tow, body in found:
        if message_id != kind:
            continue
        satellites = defaultdict(dict)
        for sat, code, pseudorange, phase, doppler, cn0, lock, half_known, lam in signals(message_id, body):
            satellites[sat][code] = (pseudorange, phase, doppler, cn0, 0, lam)
        epochs.append((week, tow, dict(satellites)))
    return epochs


def nearest(times, values, t):
    k = bisect_right(times, t)
    candidates = [j for j in (k - 1, k) if 0 <= j < len(times)]
    return values[min(candidates, key=lambda j: abs(times[j] - t))] if candidates else None


GPS_MINUS_UTC = 18.0  # leap seconds, constant since 2017 (all GrandTour recordings)


def first_fix(found):
    """ECEF of the receiver's first real-time GNSS position (BESTGNSSPOS: latitude, longitude, height above MSL +
    undulation), or zeros; only for the RINEX header's approximate position."""
    for message_id, _, _, body in found:
        if message_id == MESSAGES["BESTGNSSPOS"]:
            solution, = struct.unpack_from("<I", body, 0)
            lat, lon, height = struct.unpack_from("<ddd", body, 8)
            undulation, = struct.unpack_from("<f", body, 32)
            if solution == 0 and (lat, lon) != (0.0, 0.0):
                return ecef_from_llh(lat, lon, height + undulation)
    return (0.0, 0.0, 0.0)


def unix_seconds(week, tow):
    return (gps_datetime(week, tow) - datetime(1970, 1, 1)).total_seconds() - GPS_MINUS_UTC


def cut_rinex_obs(source, destination, start=None, stop=None):
    """Copy a RINEX 3 observation file keeping only epochs with start <= UTC (UNIX s) <= stop; returns the epochs kept.
    TIME OF FIRST OBS is updated."""
    kept, header, body, keep, first = 0, [], [], False, None
    with open(source) as lines:
        for line in lines:
            header.append(line)
            if line[60:].startswith("END OF HEADER"):
                break
        for line in lines:
            if line.startswith(">"):
                moment = datetime(int(line[2:6]), int(line[7:9]), int(line[10:12]), int(line[13:15]), int(line[16:18])) + \
                    timedelta(seconds=float(line[18:29]))
                unix = (moment - datetime(1970, 1, 1)).total_seconds() - GPS_MINUS_UTC
                keep = (start is None or unix >= start) and (stop is None or unix <= stop)
                if keep:
                    kept += 1
                    first = first or moment
            if keep:
                body.append(line)
    if first is not None:
        header = [_header_line(f"{first.year:6d}{first.month:6d}{first.day:6d}{first.hour:6d}{first.minute:6d}"
                               f"{first.second + first.microsecond / 1e6:13.7f}     GPS", "TIME OF FIRST OBS")
                  if line[60:].startswith("TIME OF FIRST OBS") else line for line in header]
    with open(destination, "w") as out:
        out.writelines(header + body)
    return kept
