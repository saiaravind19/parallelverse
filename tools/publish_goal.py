#!/usr/bin/env python3
"""Tell a running parallelverse what a robot is meant to do (protobuf over ZeroMQ).

This does not move the robot. The window uses it to show held-up robots and
deadlocks: a robot far from its goal that stands still is held up, and robots
that wait for each other in a circle are a deadlock. A planner sends the same
message (sim2d_msgs.RobotGoal on /robot_goal) whenever a goal or a wait changes.

Usage:
    uv run publish_goal.py 0 1 "8.5,3.5"                  # world 0, robot 1
    uv run publish_goal.py 0 1 "8.5,3.5" --waits-for 2    # robot 2 is in its way
    uv run publish_goal.py 0 1 "8.5,3.5" --parcel         # it carries a parcel
    uv run publish_goal.py 0 1 ""                         # nothing to do
"""
import argparse
import sys
import time

import zmq

from sim2d_msgs_pb2 import RobotGoal


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("world", type=int)
    ap.add_argument("robot", type=int)
    ap.add_argument("goal", help='"x,y" in metres; "" = nothing to do')
    ap.add_argument("--waits-for", type=int, help="robot that has to drive on first")
    ap.add_argument("--parcel", action="store_true", help="the robot carries a parcel")
    ap.add_argument("--host", default="localhost", help="machine running parallelverse")
    ap.add_argument("--port", type=int, default=5556)
    args = ap.parse_args()

    msg = RobotGoal()
    msg.header.frame_id = "map"
    msg.world_id = args.world
    msg.robot_id = args.robot
    msg.has_parcel = args.parcel
    if args.goal.strip():
        try:
            msg.goal.x, msg.goal.y = (float(v) for v in args.goal.split(","))
        except ValueError:
            sys.exit(f"Could not read the goal '{args.goal}': write x,y in metres")
    if args.waits_for is not None:
        msg.waits_for = args.waits_for

    ctx = zmq.Context.instance()
    pub = ctx.socket(zmq.PUB)
    pub.connect(f"tcp://{args.host}:{args.port}")
    time.sleep(0.5)  # let the connection set up before sending
    pub.send_multipart([b"/robot_goal", msg.SerializeToString()])
    pub.close(linger=500)
    ctx.term()
    print(f"Sent to world {args.world}, robot {args.robot}: goal {args.goal or 'none'}")


if __name__ == "__main__":
    main()
