"""Own a private ROS master without changing another pipeline's ROS session.

Processing stages run side by side in one container. A stage that needs ROS starts its own master on a free port
(private_ros_session), runs its nodes with that session's environment and stops only that master: no stage uses the
default port 11311 or stops another stage's master (never utils.kill_roscore). A bag replay starts paused and is
released as soon as its consumers are connected (start_playback): no fixed start-up wait, and no message is lost
because playback began before a subscriber had connected (rosbag play waits only 0.2 s after advertising)."""

import os
import signal
import socket
import struct
import subprocess
import tempfile
import threading
import time
import xmlrpc.client
from contextlib import contextmanager

CALLER = "/box_auto"
PLAYER = "box_auto_play"  # the replay's node name inside a private session (one replay per session)
# Seconds a node may take to subscribe: a replay node first reads its whole input bag (minutes on large missions).
STARTUP_TIMEOUT = 900.0
FINISH_TIMEOUT = 600.0  # s a replay node may still work after the player has sent its last message
POLL = 0.05
MASTER_STOP_TIMEOUT = 20.0  # s roscore may take to stop rosmaster and rosout (roslaunch: 15 s SIGINT + 2 s SIGTERM)


def _free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def _parent_pid(pid):
    """The parent of process pid (None when it has gone)."""
    try:
        with open("/proc/%d/stat" % pid) as stat:
            return int(stat.read().rsplit(")", 1)[1].split()[1])
    except (OSError, ValueError, IndexError):
        return None


def _started(pid):
    """Start time of process pid (clock ticks since boot; None when it has gone): with the pid it names one process."""
    try:
        with open("/proc/%d/stat" % pid) as stat:
            return int(stat.read().rsplit(")", 1)[1].split()[19])
    except (OSError, ValueError, IndexError):
        return None


def _stop_group(process):
    # roscore's process group holds roslaunch only: roslaunch starts rosmaster and rosout in sessions of their own (setsid)
    # and stops them itself, allowing each up to 15 s + 2 s (MASTER_STOP_TIMEOUT covers that). A roscore that has to be
    # killed would leave them running after the stage, so the ones still there are stopped by process id and start time.
    if process.poll() is None:
        children = [(pid, _started(pid)) for pid in _descendants(process.pid)]
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=MASTER_STOP_TIMEOUT)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        for pid, started in children:
            if started is not None and _started(pid) == started:
                try:
                    os.kill(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass


def _start_master(directory):
    """A roscore on a free port with the session environment; (None, env) when that port turned out to be taken.

    Another stage may pick the same free port at the same moment. Only a master whose process is this roscore's own
    child is accepted, so a stage never talks to (or later stops) another stage's master."""
    port = _free_port()
    env = dict(
        os.environ,
        ROS_MASTER_URI="http://127.0.0.1:%d" % port,
        ROS_HOSTNAME="127.0.0.1",
        ROS_HOME=directory,
        ROS_LOG_DIR=os.path.join(directory, "log"),
    )
    env.pop("ROS_IP", None)
    process = subprocess.Popen(
        ["roscore", "-p", str(port)],
        env=env,
        start_new_session=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.STDOUT,
    )
    try:
        server = xmlrpc.client.ServerProxy(env["ROS_MASTER_URI"])
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            if process.poll() is not None:
                return None, env  # e.g. the port was taken before roscore bound it
            try:
                code, _, pid = server.getPid(CALLER)
            except OSError:
                code = 0
            if code == 1:
                if _parent_pid(pid) == process.pid:
                    return process, env
                _stop_group(process)
                return None, env  # another session's master answers on this port
            time.sleep(0.1)
        raise RuntimeError("Private ROS master failed to start")
    except BaseException:
        _stop_group(process)
        raise


def _exit_on_sigterm(number, frame):
    raise SystemExit(128 + number)


@contextmanager
def private_ros_session(attempts=5, root="/tmp"):
    """Yield the environment (ROS_MASTER_URI, ROS_HOME, ...) of a new master that only this caller uses."""
    # A cancelled stage gets SIGTERM (its whole process group; the master runs in its own session): exit through the
    # cleanup below instead of dying at once and leaving this master running in the container.
    previous = None
    if threading.current_thread() is threading.main_thread() and signal.getsignal(signal.SIGTERM) == signal.SIG_DFL:
        previous = signal.signal(signal.SIGTERM, _exit_on_sigterm)
    try:
        # ROS logging creates symlinks. Keep control files on the host filesystem (root),
        # even when TMPDIR points at a removable dataset drive without symlinks.
        with tempfile.TemporaryDirectory(prefix="box_auto_ros_", dir=root) as directory:
            for _ in range(attempts):
                process, env = _start_master(directory)
                if process is not None:
                    break
            else:
                raise RuntimeError("Private ROS master exited during startup (%d free ports tried)" % attempts)
            try:
                yield env
            finally:
                _stop_group(process)
    finally:
        if previous is not None:
            signal.signal(signal.SIGTERM, previous)


def master(env):
    return xmlrpc.client.ServerProxy(env["ROS_MASTER_URI"])


def set_parameters(env, parameters):
    """Set parameters ({name: value}, names absolute) on the session's master."""
    server = master(env)
    for name, value in parameters.items():
        if server.setParam(CALLER, name, value)[0] != 1:
            raise RuntimeError("Could not set ROS parameter " + name)


def subscribed_topics(env):
    """{topic: [subscriber node, ...]} registered at the session's master."""
    code, message, state = master(env).getSystemState(CALLER)
    if code != 1:
        raise RuntimeError("ROS master: " + message)
    return {topic: nodes for topic, nodes in state[1]}


def connected_topics(env, node):
    """Topics on which node has an established outgoing connection (its publisher links); empty before it registers."""
    try:
        code, _, uri = master(env).lookupNode(CALLER, node)
        if code != 1:
            return set()
        code, _, links = xmlrpc.client.ServerProxy(uri).getBusInfo(CALLER)
    except OSError:
        return set()
    return {link[4] for link in links if code == 1 and link[2] == "o"}


def check_running(watch):
    """Raise if a watched process ({name: Popen}) has ended."""
    for name, process in watch.items():
        if process.poll() is not None:
            raise RuntimeError("%s exited (code %s) before its input was played" % (name, process.returncode))


def _descendants(pid):
    """Process ids of all descendants of pid (from /proc)."""
    children = {}
    for entry in os.listdir("/proc"):
        if entry.isdigit():
            parent = _parent_pid(int(entry))
            if parent is not None:
                children.setdefault(parent, []).append(int(entry))
    found, todo = [], [pid]
    while todo:
        for child in children.get(todo.pop(), []):
            found.append(child)
            todo.append(child)
    return found


def stop_tree(process, timeout=30):
    """Stop roslaunch whose result is complete: its nodes first (SIGTERM; roslaunch would wait up to 15 s for a node
    ignoring SIGINT, e.g. a nodelet manager whose nodelet ended itself), then roslaunch itself. Only this launch's own
    descendants are signalled."""
    if process.poll() is None:
        for pid in _descendants(process.pid):
            try:
                os.kill(pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
    return stop(process, timeout)


def stop(process, timeout=30):
    """End a child (rosbag play, roslaunch, a node) like Ctrl-C would, escalating if it does not stop; return its code."""
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
    return process.returncode


def start_playback(env, bag, consumers, rate, watch=None, clock=True, topics=None, timeout=STARTUP_TIMEOUT):
    """rosbag play of bag in the session env, released once every topic in consumers is connected to a subscriber.

    The player starts paused (--pause) and is resumed with the space key on its stdin (rosbag play's own control) as
    soon as its bus shows a connection on each consumer topic: the replay starts when the consumers are ready, not
    after a fixed wait, and their first messages cannot be lost. watch: {name: Popen} of nodes that must keep running
    meanwhile (a clear error instead of waiting for the timeout). Returns the running player; stop it with stop()."""
    watch = dict(watch or {})
    command = ["rosbag", "play", "--pause", "-r", str(rate)] + (["--clock"] if clock else [])
    command += [str(bag), "__name:=" + PLAYER] + (["--topics"] + list(topics) if topics else [])
    player = subprocess.Popen(command, env=env, stdin=subprocess.PIPE)
    try:
        deadline = time.monotonic() + timeout
        while True:
            check_running(dict(watch, **{"rosbag play": player}))
            missing = sorted(set(consumers) - connected_topics(env, "/" + PLAYER))
            if not missing:
                break
            if time.monotonic() > deadline:
                registered = subscribed_topics(env)
                waiting = [topic for topic in missing if not registered.get(topic)]
                raise TimeoutError(
                    "No subscriber connected within %.0f s on %s%s"
                    % (timeout, ", ".join(missing), " (never subscribed: %s)" % ", ".join(waiting) if waiting else "")
                )
            time.sleep(POLL)
        print("Consumers connected on %s; starting the replay" % ", ".join(sorted(consumers)), flush=True)
        player.stdin.write(b" ")
        player.stdin.close()  # the player reads the space, then end of input (no further key presses)
    except BaseException:
        stop(player)
        raise
    return player


def bag_closed(path):
    """True once a bag being written has been closed: rosbag writes the index position into its header only on close."""
    try:
        with open(path, "rb") as bag:
            head = bag.read(8192)
        if not head.startswith(b"#ROSBAG V2.0\n"):
            return False
        (length,) = struct.unpack_from("<I", head, 13)
        position, end = 17, 17 + length
        while position < end:
            (size,) = struct.unpack_from("<I", head, position)
            name, _, value = head[position + 4:position + 4 + size].partition(b"=")
            if name == b"index_pos":
                return struct.unpack("<Q", value)[0] > 0
            position += 4 + size
    except (OSError, struct.error):
        pass
    return False


def finish(node, player, done=None, timeout=FINISH_TIMEOUT):
    """Wait until a replay's node (a node process or its roslaunch) has finished, instead of a fixed wait.

    Returns "exited" when node ended by itself, "done" when done() reports its result complete first (e.g. its output
    bag closed). Raises if the player failed, or if node is still running timeout seconds after the player sent its
    last message. The caller stops what is still running (stop/stop_tree)."""
    played = None
    while True:
        if node.poll() is not None:
            return "exited"
        if done is not None and done():
            return "done"
        if player.poll() is not None:
            if player.returncode != 0:
                raise RuntimeError("rosbag play failed (exit %d)" % player.returncode)
            played = played or time.monotonic()
            if time.monotonic() - played > timeout:
                raise TimeoutError("Still running %.0f s after the last message was played" % timeout)
        time.sleep(POLL)
