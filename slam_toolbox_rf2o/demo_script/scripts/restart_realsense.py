#!/usr/bin/env python3
"""Find the demo's RealSense launch or recover it after a crash."""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

ROS = "/opt/ros/jazzy"
LAUNCH = [ROS + "/bin/ros2", "launch", "realsense2_camera", "rs_launch.py"]
NODE = ROS + "/lib/realsense2_camera/realsense2_camera_node"
# Recovery profile from start_demo_amcl.sh when /proc/<pid> is gone.
DEFAULTS = [
    "enable_gyro:=true", "gyro_fps:=200", "enable_accel:=true", "enable_rgbd:=true",
    "enable_sync:=true", "align_depth.enable:=true", "enable_color:=true",
    "enable_depth:=true", "enable_infra1:=false", "enable_infra2:=false",
    "rgb_camera.color_profile:=640x480x15", "depth_module.depth_profile:=640x480x15",
]


def command(pid):
    try:
        return os.fsdecode(Path(f"/proc/{pid}/cmdline").read_bytes()).rstrip("\0").split("\0")
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return []


def is_launch(cmd):
    return cmd[:4] == LAUNCH or (cmd[1:5] == LAUNCH and Path(cmd[0]).name.startswith("python3"))


def discover():
    launches, nodes = [], []
    for proc in Path("/proc").glob("[0-9]*"):
        cmd = command(proc.name)
        if is_launch(cmd):
            launches.append(int(proc.name))
        elif cmd and Path(cmd[0]).name == "realsense2_camera_node":
            nodes.append(int(proc.name))
    if len(launches) > 1 or len(nodes) > 1:
        raise SystemExit(f"Ambiguous cameras: launches={launches}, nodes={nodes}")
    pid = launches[0] if launches else None
    if nodes and (not pid or os.getpgid(nodes[0]) != pid):
        raise SystemExit(f"Unmanaged camera PID {nodes[0]}; refusing duplicate launch")
    return pid, nodes


def find_owner(files, pid):
    # A stale PID alone cannot prove that a demo is running.
    owners = []
    for path in files:
        if not path.is_file():
            continue
        text = path.read_text()
        for line in text.splitlines():
            fields = line.split()
            if len(fields) != 2 or not fields[0].isdigit():
                continue
            num, name = int(fields[0]), fields[1]
            if ((name == "realsense" and num == pid) or
                    (name == "ekf" and "ekf_node" in command(num))):
                owners.append(path)
                break
    if len(owners) != 1:
        raise SystemExit(f"Expected one active demo PID file, found {owners}")
    return owners[0]


def replace_pid(path, original, pid):
    rows = [row for row in original.splitlines() if row.split()[1:] != ["realsense"]]
    rows.append(f"{pid} realsense")
    with tempfile.NamedTemporaryFile(dir=path.parent, mode="w", delete=False) as tmp:
        tmp.write("\n".join(rows) + "\n")
    try:
        os.chmod(tmp.name, path.stat().st_mode & 0o777)
        if path.read_text() != original:
            raise RuntimeError("Demo PID file changed during restart")
        os.replace(tmp.name, path)
    finally:
        Path(tmp.name).unlink(missing_ok=True)


def stop_launch(pid, cmd):
    if pid <= 1 or os.getsid(pid) != pid or not is_launch(cmd) or command(pid) != cmd:
        raise SystemExit("Launch changed or is not a dedicated session; refusing to signal")
    print(f"Stopping RealSense launch {pid}", flush=True)
    os.killpg(pid, signal.SIGINT)
    for _ in range(75):
        try:
            os.killpg(pid, 0)
        except ProcessLookupError:
            return
        time.sleep(0.2)
    raise SystemExit("Old group still present, refusing duplicate launch")


def restart(args, files, run):
    pid, nodes = discover()
    path = find_owner(files, pid)
    original = path.read_text()
    tracked = [row.split()[0] for row in original.splitlines() if row.split()[1:] == ["realsense"]]
    print(f"{path}: recorded={tracked}, live launch={pid}, node={nodes}", flush=True)
    if args.status:
        return
    if pid:
        cmd = command(pid)
        proc = Path(f"/proc/{pid}")
        env = dict(item.split(b"=", 1) for item in (proc / "environ").read_bytes().split(b"\0") if item)
        cwd = (proc / "cwd").resolve(strict=True)
    else:
        print("No live launch. Recovering with demo 640x480@15 RGB-D + IMU profile.", flush=True)
        env = os.environ.copy()
        for key in ("AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH",
                    "LD_LIBRARY_PATH", "PYTHONPATH", "ROS_LOCALHOST_ONLY"):
            env.pop(key, None)
        ekf = next(int(r.split()[0]) for r in original.splitlines()
                   if r.split()[1:] == ["ekf"] and "ekf_node" in command(r.split()[0]))
        peer = dict(x.split(b"=", 1) for x in Path(f"/proc/{ekf}/environ").read_bytes().split(b"\0") if x)
        for key, default in [("ROS_DOMAIN_ID", b"99"), ("ROS_AUTOMATIC_DISCOVERY_RANGE", b"SUBNET")]:
            env[key] = peer.get(key.encode(), default).decode()
        cwd = Path(__file__).resolve().parent
        cmd = ["bash", "-c", 'source /opt/ros/jazzy/setup.bash && exec "$@"', "bash", *LAUNCH, *DEFAULTS]
    if not os.access(NODE, os.X_OK):
        raise SystemExit(f"Missing {NODE}")
    default_logs = run / "logs" if path == files[0] else path.parent / "logs"
    if path == run / "ai_pids":
        default_logs = run
    log = Path(os.environ.get("LOG_DIR", default_logs)) / "realsense.log"
    log.parent.mkdir(parents=True, exist_ok=True)
    with log.open("ab") as stream:
        if pid:
            stop_launch(pid, cmd)
        if path.read_text() != original or discover()[0]:
            raise SystemExit("Demo changed during restart, aborting")
        cmd = [arg for arg in cmd if not arg.startswith("initial_reset:=")]
        if args.reset:
            cmd.append("initial_reset:=true")
        stream.write(f"\n--- restart {time.ctime()} reset={args.reset} ---\n".encode())
        stream.flush()
        offset = stream.tell()
        child = subprocess.Popen(cmd, env=env, cwd=cwd, start_new_session=True,
                                 stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT)
        try:
            replace_pid(path, original, child.pid)
        except Exception:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
            raise
    print(f"New launch {child.pid}, log {log}", flush=True)
    deadline = time.monotonic() + 60
    ready = None
    with log.open("rb") as reader:
        reader.seek(offset)
        while time.monotonic() < deadline:
            if child.poll() is not None:
                raise SystemExit(f"Launch exited ({child.returncode}); inspect {log}")
            for line in reader:
                if b"RealSense Node Is Up!" in line:
                    ready = time.monotonic()
                if b"process has died" in line:
                    raise SystemExit(f"Camera process died; inspect {log}")
            if ready and time.monotonic() - ready >= 3:
                launch, nodes = discover()
                if launch == child.pid and nodes:
                    print(f"RealSense initialized: launch={launch}, node={nodes[0]}")
                    return
            time.sleep(0.5)
    raise SystemExit(f"Initialization not confirmed within 60s; check {log} before retrying")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--reset", action="store_true", help="request a camera hardware reset on launch")
    group.add_argument("--status", action="store_true", help="show recorded and live PIDs without restarting")
    args = parser.parse_args()
    run = Path(os.environ.get("RUN_DIR", "/tmp/demo_script"))
    files = [Path(os.environ.get("AI_PID_FILE", run / "pids/stack.pids")), run / "ai_pids",
             Path("/tmp/slam_toolbox_rf2o_ekf/pids")]
    files = list(dict.fromkeys(files))
    run.mkdir(parents=True, exist_ok=True)
    with (run / "control.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        restart(args, files, run)


if __name__ == "__main__":
    main()
