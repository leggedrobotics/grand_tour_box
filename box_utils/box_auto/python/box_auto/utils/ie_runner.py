"""Inertial Explorer (IE) TC processing for the ie_tc stage, run on the host (by the explorer's launcher, or on its own).

IE (NovAtel Waypoint, Linux command line WPGCMDIMU) is licensed to this computer, so it runs here and never in the
processing container; the SmartNet login it downloads the base-station data with stays here too. The stage (in the
container) asks through a channel folder, as the Kleinkram broker does: requests/<id>.json in, jobs/<id>.json out
(state, the last console lines, the return code), heartbeat.json kept fresh.

On its own, on the host:
    python3 -m box_auto.utils.ie_runner login ch          # once per region (ch, uk): asks for the password, not shown
    python3 -m box_auto.utils.ie_runner serve --channel DIR --work-root DIR
then run the stage with GT_IE_CHANNEL=DIR (in a container: DIR mounted there and GT_IE_CHANNEL set to the mount point)
and MISSION_DATA = a working copy inside the work root. The login is saved in CREDENTIALS (this user only), never in
the repository, the command line or a log.

The processing is the one of the delivered IE TC bags (grandtour_ie_runs/chiyun_day2_20261103T170733Z, run_ie.py):
TC, both directions, L1+L2, IE's stock CPT7 profile with the front antenna's lever arm fixed to its measured value
(LEVER_ARM_RFU_M; until 2026-11-26 IE solved it from a seed, as on 3 Nov), the
GrandTour-LocalFrame-extended export at the solution epochs and SBET + SMRMSG. The SmartNet server follows where the
mission was recorded (Switzerland or the UK).

Requests are untrusted: the working copy must lie in the ledger's work folder, the receiver log inside it; IE writes
only into <working copy>/ie_tc/ie, which must not exist yet. The password is never written: it is redacted from the
console and from every file IE wrote."""
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import threading
import time
import uuid

from box_auto.utils import ie_runs

CREDENTIALS = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "grandtour-explorer" / "smartnet.json"
APP = Path(os.environ.get("GRANDTOUR_IE_APP", "/home/tutuna/Documents/IE_CLI_10/Inertial Explorer/waypoint_ie_10_00_1206"))
REGIONS = {  # SmartNet per country: server and the account's user name (the password comes from CREDENTIALS)
    "ch": dict(label="Switzerland", server="ch-xpos.nrtk.eu", username="RSL_02", box=((45.8, 47.9), (5.9, 10.6))),
    "uk": dict(label="United Kingdom", server="uk-xpos.nrtk.eu", username="RSL_03", box=((49.8, 59.0), (-8.7, 1.9))),
}
PROFILE = "SPAN Pedestrian (CPT7-HG4930)"  # IE's stock CPT7 profile: the lever arm is FIXED to LEVER_ARM_RFU_M
# Front antenna in the CPT7 IMU axes (right, forward, up), MEASURED with the AP20 total station (prism test 2025-26,
# grandtour_2025_26_ie_tc/antenna_offsets_prism_test): horizontal from 7 missions, up from the prism fits and IE's own
# estimates. Chosen 2026-11-26 from five choices, each a full IE TC on the 7 missions with prism tracks, scored by the
# prism position each TC implies against the camera-calibrated prism (calibration bundle tf_static_metadata_new_9):
# this one 0.1 / 1.6 / 2.2 mm (right / forward / up); CAD of _9 (-0.03895, 0.13887, 0.19302) -1.6 / 1.8 / 9.1 mm;
# IE solving the lever arm per run (the 3 Nov profile Chiyun_CPT7_solve_lever_20261103T170733Z, used here until then)
# 2.7 / -4.4 / 1.4 mm with the worst fit (variance factor 0.89 against 0.80; on Oxford alone 33 mm off in height),
# since short walks leave the lever arm weakly observed (2-8 cm scatter in 2024).
# For the 2025-26 box only (the pipeline processes the SSD's 2025-26 recordings); the 2024 box has its own measured
# value (ie_runs.LEVER_ARMS_RFU_M["measured_2024"]).
LEVER_ARM_RFU_M = ie_runs.LEVER_ARMS_RFU_M["measured_2025_26"]
EXPORT = "GrandTour-LocalFrame-extended"
CHANNEL_TARGET = "/run/grandtour-ie"  # the channel inside the explorer container (GT_IE_CHANNEL)
TIMEOUT_S = 3600
JOB_ID = re.compile(r"^[0-9a-f]{32}$")


def region_of(latitude, longitude):
    """The SmartNet region whose box holds the position, else None."""
    for key, region in REGIONS.items():
        (south, north), (west, east) = region["box"]
        if south <= latitude <= north and west <= longitude <= east:
            return key
    return None


def load_credentials():
    """{region: {username, password}} as saved by the explorer (CREDENTIALS, readable by this user only)."""
    try:
        return json.loads(CREDENTIALS.read_text())
    except (OSError, ValueError):
        return {}


def save_credentials(region, username, password):
    """Store one region's SmartNet login (created readable by this user only, replaced in one step)."""
    if region not in REGIONS:
        raise ValueError(f"Unknown SmartNet region: {region}")
    saved = load_credentials()
    saved[region] = dict(username=username.strip() or REGIONS[region]["username"], password=password)
    CREDENTIALS.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    pending = CREDENTIALS.with_name("." + CREDENTIALS.name + ".tmp")
    descriptor = os.open(str(pending), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(descriptor, "w") as stream:
        json.dump(saved, stream, indent=1)
    os.replace(pending, CREDENTIALS)


def credential_state():
    """Per region: label, server, user name and whether a password is saved (never the password)."""
    saved = load_credentials()
    return {key: dict(label=region["label"], server=region["server"], username=(saved.get(key) or {}).get("username") or region["username"],
                      saved=bool((saved.get(key) or {}).get("password")))
            for key, region in REGIONS.items()}


def command(log, folder, region, login):
    """The WPGCMDIMU call (the password as its own argument: redact it before showing the command)."""
    return [str(APP / "bin/WPGCMDIMU"), "-remfile", str(folder / log.name), "-procmode", "tc", "-proccfg", str(folder / "tc/ie_tc.proj"),
            "-procprofile", PROFILE, "-downloadbase", "1", "50", "-snserver", REGIONS[region]["server"],
            "-snusername", login["username"], "-snpassword", login["password"], "-procdatum", "WGS84",
            "-imula", *[str(value) for value in LEVER_ARM_RFU_M], "-procint", "1.0", "-procdata", "L1L2", "-procdir", "multi",
            "-expprofile1", EXPORT, "-expsrc1", "epochs", "-expkml", "on", "-expsbet", "on", "-expsbetimuframe", "on",
            "-expsbetsmrmsg", "on", "-expsbetkernel", "tc", "-procmsg", "on", "-expfile1", str(folder / f"output_tc_{EXPORT}.txt")]


def write_json(path, value):
    pending = path.with_name("." + path.name + ".tmp")
    pending.write_text(json.dumps(value, default=str))
    os.replace(pending, path)


class Runner:
    """Answers the ie_tc stage's requests in channel; work_root: the only folder working copies may lie in."""

    def __init__(self, channel, work_root):
        self.channel, self.work_root = Path(channel), Path(work_root).resolve()
        for name in ("requests", "jobs"):
            (self.channel / name).mkdir(mode=0o700, exist_ok=True)
        self.stopped = threading.Event()

    def serve(self):
        while not self.stopped.is_set():
            write_json(self.channel / "heartbeat.json", dict(at=time.time(), pid=os.getpid()))
            for request in sorted((self.channel / "requests").glob("*.json")):
                job = request.stem
                if not JOB_ID.match(job) or (self.channel / "jobs" / request.name).exists():
                    continue
                try:
                    asked = json.loads(request.read_text())
                except (OSError, ValueError):
                    continue
                write_json(self.channel / "jobs" / request.name, dict(state="queued"))
                threading.Thread(target=self.run, args=(job, asked), daemon=True, name="ie-" + job[:8]).start()
            self.stopped.wait(1.0)

    def check(self, asked):
        """(working copy, receiver log, region) of a request, or ValueError."""
        work = Path(str(asked.get("work", "")))
        if not work.is_absolute() or ".." in work.parts or work.is_symlink() or not work.is_dir():
            raise ValueError("The working copy is not a folder")
        work = work.resolve()
        if self.work_root not in work.parents:
            raise ValueError(f"The working copy is not in the ledger's work folder {self.work_root}")
        log = Path(str(asked.get("log", "")))
        if log.suffix.upper() != ".LOG" or log.is_symlink() or not log.is_file() or work not in log.resolve().parents:
            raise ValueError("The receiver log is not a .LOG file in the working copy")
        region = asked.get("region")
        if region not in REGIONS:
            raise ValueError(f"Unknown SmartNet region: {region}")
        return work, log.resolve(), region

    def run(self, job, asked):
        status = self.channel / "jobs" / (job + ".json")
        lines = []

        def say(state, **more):
            write_json(status, dict(state=state, lines=lines[-40:], **more))
        try:
            work, log, region = self.check(asked)
            login = load_credentials().get(region) or {}
            if not login.get("password"):
                return say("failed", kind="no_login", error=f"No SmartNet password for {REGIONS[region]['label']} "
                                                            f"({REGIONS[region]['server']}): enter it in the explorer "
                                                            f"or with: python3 -m box_auto.utils.ie_runner login {region}")
            if not (APP / "bin/WPGCMDIMU").is_file():
                return say("failed", error=f"Inertial Explorer is not installed at {APP}")
            folder = work / "ie_tc" / "ie"
            folder.mkdir(parents=True)  # fails if it exists: an earlier run's folder is set aside by the ledger first
            (folder / "tc").mkdir()
            shutil.copy2(log, folder / log.name)
            secret = login["password"]
            call = command(log, folder, region, login)
            shown = [part if part != secret else "<redacted>" for part in call]
            write_json(folder / "command.json", shown)
            started = time.monotonic()
            env = {key: value for key, value in os.environ.items() if key not in ("IE_API_KEY", "KLEINKRAM_ACTIVE")}
            process = subprocess.Popen(call, cwd=str(APP / "bin"), env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                       stderr=subprocess.STDOUT, text=True, errors="replace", start_new_session=True)
            process.stdin.write("y\n")
            process.stdin.close()
            timer = threading.Timer(TIMEOUT_S, process.kill)
            timer.start()
            with (folder / "console.log").open("w") as console:
                for line in process.stdout:
                    line = line.replace(secret, "<redacted>").rstrip("\n")
                    console.write(line + "\n")
                    console.flush()
                    lines.append(line)
                    if len(lines) % 10 == 0:
                        say("running")
            code = process.wait()
            timer.cancel()
            redacted = []
            for path in folder.rglob("*"):  # IE may keep connection parameters in its project or sidecar files
                if path.is_file() and path.stat().st_size < 50 * 1024**2:
                    data = path.read_bytes()
                    if secret.encode() in data:
                        path.write_bytes(data.replace(secret.encode(), b"<redacted>"))
                        redacted.append(str(path.relative_to(folder)))
            say("done", returncode=code, seconds=round(time.monotonic() - started, 1), command=shown,
                errors=[line for line in lines if "_ERROR_" in line], redacted=redacted, region=region,
                server=REGIONS[region]["server"], username=login["username"])
        except Exception as problem:  # the stage reads why
            say("failed", error=f"{type(problem).__name__}: {problem}")


def start(runtime, port, work_root):
    """A runner for one explorer launcher: its own channel folder (removed with it), served in a thread."""
    for old in Path(runtime).glob(f"grandtour-explorer-{port}-ie-*"):
        pid = old.name.rpartition("-")[2]
        if not (pid.isdigit() and Path(f"/proc/{pid}").exists()):
            shutil.rmtree(old, ignore_errors=True)
    channel = Path(runtime) / f"grandtour-explorer-{port}-ie-{os.getpid()}"
    channel.mkdir(mode=0o700)
    runner = Runner(channel, work_root)
    threading.Thread(target=runner.serve, daemon=True, name="ie-runner").start()
    return runner


def ask(channel, work, log, region, progress=print, poll=2.0):
    """From the stage: ask the runner in channel to process log, pass IE's console on as it comes (it writes it into the
    working copy, ie_tc/ie/console.log); returns the runner's final record."""
    channel = Path(channel)
    beat = channel / "heartbeat.json"
    try:
        alive = time.time() - json.loads(beat.read_text())["at"] < 30
    except (OSError, ValueError, KeyError):
        alive = False
    if not alive:
        raise RuntimeError("The IE runner does not answer (it runs on the host): open the explorer from the taskbar, or start "
                           "python3 -m box_auto.utils.ie_runner serve --channel <this channel> --work-root <work folder>, and run again")
    job = uuid.uuid4().hex
    write_json(channel / "requests" / (job + ".json"), dict(work=str(work), log=str(log), region=region))
    status, console, offset = channel / "jobs" / (job + ".json"), Path(work) / "ie_tc" / "ie" / "console.log", 0
    while True:
        time.sleep(poll)
        try:
            record = json.loads(status.read_text())  # read before the console: its last lines are in the file by then
        except (OSError, ValueError):
            record = {}
        try:
            with console.open("rb") as stream:
                stream.seek(offset)
                data = stream.read()
            done = data.rfind(b"\n") + 1
            for line in data[:done].decode(errors="replace").splitlines():
                progress(line)
            offset += done
        except OSError:
            pass
        if record.get("state") in ("done", "failed"):
            return record


def main(argv=None):
    """The runner without the explorer: `login <region>` saves a SmartNet login (password asked, never echoed or passed as
    an argument), `serve` answers the stage's requests until Ctrl-C."""
    import argparse
    import getpass
    parser = argparse.ArgumentParser(description="Inertial Explorer runner for the ie_tc stage (on the host)")
    commands = parser.add_subparsers(dest="action", required=True)
    login = commands.add_parser("login", help="Save the SmartNet login of a region (the password is asked for)")
    login.add_argument("region", choices=sorted(REGIONS))
    login.add_argument("--username", default="", help="SmartNet user name (default: the region's account)")
    serve = commands.add_parser("serve", help="Answer the ie_tc stage's requests")
    serve.add_argument("--channel", required=True, help="Channel folder (the stage's GT_IE_CHANNEL)")
    serve.add_argument("--work-root", required=True, help="The only folder the stage's working copies may lie in")
    args = parser.parse_args(argv)
    if args.action == "login":
        password = getpass.getpass(f"SmartNet password for {REGIONS[args.region]['label']} ({REGIONS[args.region]['server']}): ")
        if not password:
            parser.error("no password given: nothing saved")
        save_credentials(args.region, args.username, password)
        print(f"Saved in {CREDENTIALS} (readable by this user only)")
        return 0
    channel = Path(args.channel)
    channel.mkdir(mode=0o700, parents=True, exist_ok=True)
    runner = Runner(channel, args.work_root)
    print(f"IE runner: channel {channel.resolve()}, working copies in {runner.work_root}; "
          f"SmartNet login saved for {sorted(k for k, v in credential_state().items() if v['saved']) or 'no region'}", flush=True)
    try:
        runner.serve()
    except KeyboardInterrupt:
        runner.stopped.set()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
