"""Simulation-side commands and feedback for an optional ROS 2 operator panel."""

from collections import deque
import json
import time

import numpy as np
import mujoco
import rclpy
from std_msgs.msg import String


def control(sim, command, connect):
    """Only the simulation loop may apply controls, between physics batches."""
    if command == "reset":
        sim.reset()
        connect(sim)
    elif command == "estop":
        sim.estop()
    elif not sim.estopped and not sim.finished:
        if command in ("pause", "resume"):
            sim.paused = command == "pause"
            sim.log(command)
        elif command == "reverse":
            sim.reverse()
            sim.log("reverse requested")


def feedback(sim, run_no):
    report = sim.report()
    velocity = np.zeros(6)
    mujoco.mj_objectVelocity(sim.model, sim.data, mujoco.mjtObj.mjOBJ_SITE,
                             sim.tcp_id, velocity, 0)
    report.update(run_no=run_no, paused=sim.paused, joints_deg=np.degrees(sim.data.qpos[:6]).tolist(),
                  tcp_mm_s=round(float(1000*np.linalg.norm(velocity[3:])), 2))
    return report


def operator_loop(node, sim, seconds, connect):
    commands = deque()
    subscription = node.create_subscription(String, "command", lambda msg: commands.append(msg.data), 10)
    publisher = node.create_publisher(String, "status", 2)
    run_no, previous, last_sent = 1, None, 0.
    try:
        while rclpy.ok():
            start = time.monotonic()
            rclpy.spin_once(node, timeout_sec=0.)
            while commands:
                command = commands.popleft()
                if command == "quit":
                    return
                control(sim, command, connect)
                if command == "reset":
                    run_no += 1
            if not (sim.paused or sim.estopped or sim.finished):
                for _ in range(10):
                    sim.step()
                    if sim.finished or sim.estopped:
                        break
                if sim.data.time >= seconds and not sim.finished:
                    sim.log("Time limit reached")
                    sim.estop()
            state = run_no, sim.paused, sim.estopped, sim.stage, sim.finished
            if state != previous or start-last_sent >= .095:
                publisher.publish(String(data=json.dumps(feedback(sim, run_no), allow_nan=False)))
                previous, last_sent = state, start
            time.sleep(max(0., .02-(time.monotonic()-start)))
    finally:
        node.destroy_subscription(subscription)
        node.destroy_publisher(publisher)
