import os
from pathlib import Path
from box_auto.utils import MISSION_DATA, get_file
import time
import subprocess
import shlex
import logging
import shutil
import getpass
import sys
import argparse
import math

# Set up logging to a file (or configure as needed)
logging.basicConfig(filename="process_output.log", level=logging.INFO)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Process IE GNSS logs.")
    parser.add_argument(
        "--processing-interval",
        type=float,
        default=None,
        help="Processing interval in seconds, including retries (default: 0.05 / 20 Hz for the INS modes tc, lc, ppptc; "
             "1.0, the observation rate, for the GNSS-only modes dgps and ppp)",
    )
    parser.add_argument(
        "--modes", nargs="+", choices=["ppptc", "tc", "lc", "ppp", "dgps"],
        default=["ppptc", "tc", "lc", "ppp", "dgps"],
        help="Processing modes to run; use --modes tc for a SmartNet correction test",
    )
    parser.add_argument(
        "--max-attempts", type=int,
        help="Limit attempts per mode; default is eight for tc and one for other modes",
    )
    # A local base station instead of IE's SmartNet download (GNSS handover 6.1): the numbered options; the un-numbered
    # -basefile is silently ignored by IE, which then downloads a far station. The coordinate is the antenna reference
    # point (latitude, longitude, ellipsoidal height in -procdatum); IE takes the antenna model from the RINEX header
    # unless --base-antenna names one. dgps and the INS modes use it; ppp has no base.
    parser.add_argument("--base-rinex", help="Base station RINEX (covering the receiver log) instead of the SmartNet download")
    parser.add_argument("--base-coord", nargs=3, type=float, metavar=("LAT", "LON", "HEIGHT"),
                        help="Base antenna reference point (degrees, degrees, ellipsoidal height in m); default: IE's PPP of the base")
    parser.add_argument("--base-antenna", help="Base antenna model (IE's name, e.g. 'LEIAR25 LEIT'); default: from the RINEX header")
    parser.add_argument("--base-height", type=float, help="Base antenna height above the reference point (m)")
    parser.add_argument("--rover-rinex", help="GNSS-only modes only: process this RINEX (e.g. the back antenna's) as the rover "
                                              "instead of the receiver log; outputs go to ie/<mode>_rover/")
    args = parser.parse_args(argv)
    if args.processing_interval is not None and (not math.isfinite(args.processing_interval) or args.processing_interval <= 0):
        parser.error("--processing-interval must be positive")
    if args.base_coord and not args.base_rinex:
        parser.error("--base-coord needs --base-rinex")
    if args.rover_rinex and set(args.modes) - {"dgps", "ppp"}:
        parser.error("--rover-rinex is for the GNSS-only modes (dgps, ppp)")
    gnss_only = ("dgps", "ppp")
    if args.max_attempts is not None and args.max_attempts < 1:
        parser.error("--max-attempts must be positive")
    print("CLI REFERENCE: https://docs.novatel.com/Waypoint/Content/Appendix/WPGCMD.htm")

    execution_results = []

    for PROCMODE in dict.fromkeys(args.modes):
        for EXP_PROFILE in ["GrandTour-LocalFrame-extended"]:
            # Ensure the /ie/ directory exists
            ie_path = Path(MISSION_DATA) / "ie"
            ie_path.mkdir(parents=True, exist_ok=True)
            print(f"Using directory: {ie_path}")

            # Look for a *.LOG file in the /ie/ directory
            ie_log_files = list(ie_path.glob("*.LOG"))
            if len(ie_log_files) == 1:
                log_file = ie_log_files[0]
                print(f"Using existing LOG file in /ie/ directory: {log_file}")
            elif len(ie_log_files) > 1:
                raise ValueError(f"Multiple LOG files found in /ie/ directory: {ie_log_files}")
            else:
                external_log_files = [s for s in Path(MISSION_DATA).rglob("*.LOG") if ie_path not in s.parents]
                if len(external_log_files) == 1:
                    log_file = external_log_files[0]
                    print(f"Found LOG file outside /ie/ directory: {log_file}")
                elif len(external_log_files) == 0:
                    raise ValueError("No LOG file found in MISSION_DATA.")
                else:
                    raise ValueError(f"Multiple LOG files found outside /ie/ directory: {external_log_files}")

                destination = ie_path / log_file.name
                shutil.copy(str(log_file), str(destination))
                print(f"Copied LOG file to /ie/ directory: {destination}")
                log_file = destination

            log_file, success = get_file("*.LOG", str(ie_path))
            if not success:
                raise ValueError("Failed to retrieve LOG file from /ie/ directory.")

            max_retries = args.max_attempts if args.max_attempts is not None else (8 if PROCMODE == "tc" else 1)
            procInterval = args.processing_interval if args.processing_interval is not None else (1.0 if PROCMODE in gnss_only else 0.05)
            tag = PROCMODE + ("_rover" if args.rover_rinex else "")
            rover = Path(args.rover_rinex).resolve() if args.rover_rinex else Path(log_file)
            local_base = bool(args.base_rinex) and PROCMODE != "ppp"
            attempt = 0
            success = False

            while attempt < max_retries:
                attempt += 1

                # Set up paths again in case needed per retry
                PROC_PATH = Path(MISSION_DATA) / "ie" / tag
                PROJ = PROC_PATH / f"ie_{PROCMODE}.proj"
                OUTPUT = Path(MISSION_DATA) / "ie" / f"output_{tag}_{EXP_PROFILE}.txt"
                IE_API_KEY = None if local_base or PROCMODE == "ppp" and args.base_rinex else os.environ["IE_API_KEY"]
                PROJ.parent.mkdir(parents=True, exist_ok=True)

                cmd = "./WPGCMDIMU "
                cmd += f"-remfile {shlex.quote(str(rover))} "
                if args.rover_rinex:
                    cmd += "-remtype GPS_RINEX "
                cmd += f"-procmode {PROCMODE} "
                cmd += f"-proccfg {PROJ} "
                cmd += '-procprofile "SPAN Pedestrian (CPT7-HG4930)" '
                if local_base:
                    cmd += f"-basefile1 {shlex.quote(str(Path(args.base_rinex).resolve()))} "
                    if args.base_coord:
                        cmd += "-basecoord1 {:.9f} {:.9f} {:.4f} ".format(*args.base_coord)
                    if args.base_antenna:
                        cmd += f"-baseant1 {shlex.quote(args.base_antenna)} "
                    if args.base_height is not None:
                        cmd += f"-baseht1 {args.base_height} "
                elif IE_API_KEY is not None:
                    cmd += "-downloadbase 1 50 "
                    # cmd += "-snserver ch-xpos.nrtk.eu "
                    cmd += "-snserver uk-xpos.nrtk.eu "  # For UK server
                cmd += "-procdatum WGS84 "
                cmd += f"-procint {procInterval} "
                cmd += "-procdata L1L2 "
                if PROCMODE in gnss_only:
                    cmd += "-procdir both "  # forward and reverse combined
                if IE_API_KEY is not None:
                    # cmd += "-snusername RSL_02 "
                    cmd += "-snusername RSL_03 "  # For UK server
                    cmd += f"-snpassword {shlex.quote(IE_API_KEY)} "
                cmd += f"-expprofile1 {EXP_PROFILE} "
                cmd += "-expsrc1 epochs "
                cmd += "-expkml on "
                if PROCMODE == "tc":
                    cmd += '-procdir "multi" '
                    cmd += "-expsbet on "
                    cmd += "-expsbetimuframe on "
                    cmd += "-expsbetsmrmsg on "
                cmd += "-procmsg on "
                cmd += f"-expsbetkernel {PROCMODE} "
                cmd += f"-expfile1 {OUTPUT} "

                print(f"\033[32m[{PROCMODE}] Attempt {attempt} | procint = {procInterval:.5f}\033[0m")

                username = getpass.getuser()
                if username == "tutuna":
                    os.chdir(f"/home/{username}/Documents/IE_CLI_10/Inertial Explorer/waypoint_ie_10_00_1206/bin")
                else:
                    os.chdir(f"/home/{username}/ie_turcan/waypoint_ie_10_00_1206/bin")

                print(cmd.replace(shlex.quote(IE_API_KEY), "<redacted>") if IE_API_KEY else cmd)
                results = subprocess.run(
                    shlex.split(cmd),
                    input="y\n",
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                )

                # The CLI can echo connection details. Redact its output before
                # persisting logs, as well as redacting our command display.
                if IE_API_KEY:
                    results.stdout = results.stdout.replace(IE_API_KEY, "<redacted>")
                    results.stderr = results.stderr.replace(IE_API_KEY, "<redacted>")

                # Log output
                logging.info("STDOUT:\n%s", results.stdout)
                logging.info("STDERR:\n%s", results.stderr)

                log_filename = PROC_PATH / f"{PROCMODE}_terminal_logs_attempt{attempt}.txt"
                with open(log_filename, "w") as f:
                    f.write("STDOUT:\n")
                    f.write(results.stdout)
                    f.write("\n\nSTDERR:\n")
                    f.write(results.stderr)

                time.sleep(2)

                status = {
                    "mode": PROCMODE,
                    "profile": EXP_PROFILE,
                    "returncode": results.returncode,
                    "message": "\033[32mSuccess\033[0m",
                    "attempt": attempt,
                    "procint": procInterval,
                }

                if results.returncode == 0:
                    success = True
                    execution_results.append(status)
                    import json  # which base and rover this solution used (handover 6.1: record it)
                    (PROC_PATH / "base_used.json").write_text(json.dumps(dict(
                        mode=PROCMODE, rover=str(rover), rover_is_rinex=bool(args.rover_rinex), procint_s=procInterval,
                        base="none (ppp)" if PROCMODE == "ppp" else ("local RINEX" if local_base else "SmartNet download (IE)"),
                        base_rinex=str(Path(args.base_rinex).resolve()) if local_base else None,
                        base_coordinate_llh=list(args.base_coord) if local_base and args.base_coord else None,
                        base_coordinate_source="given (antenna reference point)" if local_base and args.base_coord else
                        ("IE's PPP of the base" if PROCMODE != "ppp" else None),
                        base_antenna=args.base_antenna or ("from the base RINEX header" if local_base else None),
                        base_height_m=args.base_height, procdatum="WGS84"), indent=1) + "\n")
                    break
                else:
                    if "_ERROR_ No records were decoded" in results.stdout:
                        status["message"] = "Failed: No records were decoded"
                    elif "_ERROR_ Failed to download base station data from " in results.stdout:
                        status["message"] = "Failed: Base station download error"
                    else:
                        status["message"] = "Failed: Unknown error"

                    # Retrying must preserve the requested sampling rate. A
                    # transient failure is not permission to downsample data.

                    if attempt == max_retries:
                        execution_results.append(status)

    # Final Report
    print("\n=== PROCESSING REPORT ===", flush=True)
    for result in execution_results:
        print(
            f"[{result['mode']} | {result['profile']}] → {result['message']} "
            f"(code: {result['returncode']}, procint: {result.get('procint')}, attempt: {result['attempt']})",
            flush=True,
        )
    return 0 if execution_results and all(result["returncode"] == 0 for result in execution_results) else 1


if __name__ == "__main__":
    sys.exit(main())
