"""Run missions sequentially on private local ROS and Gazebo masters."""

import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

from layouts import LIMIT, NAMES


ENDURANCE_LIMIT = 480
HOLDOUT = ["study_bend", "study_pair", "study_fork", "study_turn"]


def record(limit):
    import rospy
    from std_msgs.msg import String

    rospy.init_node("capture_layout", anonymous=True)
    start = None
    elapsed_startup = False

    def handle(message):
        nonlocal start, elapsed_startup
        r = json.loads(message.data)
        print(message.data, flush=True)
        if (
            start is not None
            and not elapsed_startup
            and r["mode"] == "DEPTH"
            and r["time"] - start < 5
        ):
            elapsed_startup = True
            start = None
        if start is None and r["mode"] in ("SCAN", "TRACK", "TURN"):
            start = r["time"]
        if r["mode"] == "ARRIVED" or (start is not None and r["time"] - start >= limit):
            rospy.signal_shutdown("done")

    rospy.Subscriber("/navigator/report", String, handle)
    rospy.spin()


def run(
    directory,
    scene,
    port,
    planner="hierarchical",
    bag=False,
    clear_after=1,
    *,
    guard=False,
    recover=False,
    peak=False,
):
    for number in (port, port + 1):
        for retry in range(11):
            with socket.socket() as sock:
                if sock.connect_ex(("127.0.0.1", number)) != 0:
                    break
            time.sleep(0.5)
        else:
            raise RuntimeError(f"Port {number} already occupied")
    env = dict(
        os.environ,
        ROS_MASTER_URI=f"http://localhost:{port}",
        GAZEBO_MASTER_URI=f"http://localhost:{port + 1}",
        OPENBLAS_NUM_THREADS="1",
    )
    limit = ENDURANCE_LIMIT if scene == "endurance" else LIMIT
    command = [
        "roslaunch",
        "-p",
        str(port),
        "underwater_obstacle_avoidance",
        "obstacle_avoidance.launch",
        "gui:=false",
        "rviz:=false",
        "autonomous:=true",
        "planner:=" + planner,
        "near_peak:=" + str(peak).lower(),
        "guard_returns:=" + str(guard).lower(),
        "recover_branch:=" + str(recover).lower(),
        "scene:=" + scene,
    ]
    command.append("clear_after:=" + str(clear_after))
    for ext in (".jsonl", ".log", ".bag", ".bag.active", ".contacts"):
        if (directory / (scene + ext)).exists():
            raise FileExistsError(directory / (scene + ext))
    print("Running", scene, planner, clear_after, flush=True)
    data_path = directory / (scene + ".jsonl")
    log_path = directory / (scene + ".log")
    with data_path.open("x") as data, log_path.open("x") as log:
        sim = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=env)
        recorder = contacts = None
        try:
            time.sleep(10 if bag else 4)
            if bag and sim.poll() is None:
                recorder = subprocess.Popen(
                    [
                        "rosbag",
                        "record",
                        "--lz4",
                        "-O",
                        str(directory / (scene + ".bag")),
                        "/tf",
                        "/tf_static",
                        "/rexrov2/pose_gt",
                        "/navigator/report",
                        "/rexrov2/blueview_p900/sonar_image_raw",
                        "/rexrov2/cmd_vel",
                        "/clock",
                    ],
                    stdout=log,
                    stderr=log,
                    env=env,
                )
                # Contact streams include empty time ticks. Check full coverage offline.
                with (directory / (scene + ".contacts")).open("x") as stream:
                    contacts = subprocess.Popen(
                        ["gz", "topic", "-e", "/gazebo/" + scene + "/physics/contacts"],
                        stdout=stream,
                        stderr=log,
                        env=env,
                    )
            time.sleep(2)
            if sim.poll() is not None:
                raise RuntimeError(f"Launch failed for {scene}")
            subprocess.run(
                [sys.executable, __file__, "--record", str(limit)],
                env=env,
                stdout=data,
                stderr=log,
                timeout=2 * limit + 80,
                check=True,
            )
        finally:
            if contacts is not None and contacts.poll() is None:
                time.sleep(0.5)
                contacts.terminate()
                contacts.wait()
            if recorder is not None and recorder.poll() is None:
                recorder.send_signal(signal.SIGINT)
                recorder.wait()
            if sim.poll() is None:
                sim.send_signal(signal.SIGINT)
            sim.wait()
        if bag and (not (directory / (scene + ".bag")).is_file() or recorder.returncode):
            raise RuntimeError(f"Recording failed for {scene}")


if __name__ == "__main__":
    if sys.argv[1:2] == ["--record"]:
        record(int(sys.argv[2]))
    else:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("directory", type=Path)
        parser.add_argument("--port", type=int, default=11542)
        parser.add_argument(
            "--scenes",
            nargs="+",
            choices=list(NAMES) + HOLDOUT + ["endurance"],
            default=list(NAMES),
        )
        parser.add_argument("--bag", action="store_true")
        parser.add_argument(
            "--planner", choices=["hierarchical", "baseline"], default="hierarchical"
        )
        parser.add_argument("--clear-after", choices=[1, 2, 3], type=int, default=1)
        parser.add_argument("--peak", action="store_true")
        parser.add_argument("--guard", action="store_true")
        parser.add_argument("--recover", action="store_true")
        args = parser.parse_args()
        if args.planner == "baseline" and (
            args.clear_after != 1 or args.guard or args.recover or args.peak
        ):
            parser.error("evidence and recovery options require hierarchical")
        args.directory.mkdir(parents=True, exist_ok=True)
        for name in args.scenes:
            run(
                args.directory,
                name,
                args.port,
                args.planner,
                args.bag,
                args.clear_after,
                guard=args.guard,
                recover=args.recover,
                peak=args.peak,
            )
