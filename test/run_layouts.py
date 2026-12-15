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


def record(limit):
    import rospy
    from std_msgs.msg import String

    rospy.init_node("capture_layout", anonymous=True)
    start = None

    def handle(message):
        nonlocal start
        r = json.loads(message.data)
        print(message.data, flush=True)
        if start is None and r["mode"] in ("SCAN", "TRACK", "TURN"):
            start = r["time"]
        if r["mode"] == "ARRIVED" or (start is not None and r["time"] - start >= limit):
            rospy.signal_shutdown("done")

    rospy.Subscriber("/navigator/report", String, handle)
    rospy.spin()


def run(directory, scene, port):
    for number in (port, port + 1):
        with socket.socket() as sock:
            if sock.connect_ex(("127.0.0.1", number)) == 0:
                raise RuntimeError(f"Port {number} already occupied")
    env = dict(os.environ, ROS_MASTER_URI=f"http://localhost:{port}",
               GAZEBO_MASTER_URI=f"http://localhost:{port+1}", OPENBLAS_NUM_THREADS="1")
    limit = ENDURANCE_LIMIT if scene == 'endurance' else LIMIT
    command = ["roslaunch", "-p", str(port), "underwater_obstacle_avoidance",
               "obstacle_avoidance.launch", "gui:=false", "rviz:=false",
               "autonomous:=true", "planner:=hierarchical", "scene:=" + scene]
    print("Running", scene, flush=True)
    with (directory / (scene + ".jsonl")).open("x") as data, (
            directory / (scene + ".log")).open("x") as log:
        sim = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=env)
        try:
            time.sleep(6)
            if sim.poll() is not None:
                raise RuntimeError(f"Launch failed for {scene}")
            subprocess.run([sys.executable, __file__, "--record", str(limit)], env=env,
                           stdout=data, stderr=log, timeout=2 * limit + 80, check=True)
        finally:
            if sim.poll() is None:
                sim.send_signal(signal.SIGINT)
            sim.wait()


if __name__ == "__main__":
    if sys.argv[1:2] == ["--record"]:
        record(int(sys.argv[2]))
    else:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("directory", type=Path)
        parser.add_argument("--port", type=int, default=11542)
        parser.add_argument("--scenes", nargs="+", choices=list(NAMES) + ['endurance'], default=list(NAMES))
        args = parser.parse_args()
        args.directory.mkdir(parents=True, exist_ok=True)
        for name in args.scenes:
            run(args.directory, name, args.port)
