#!/usr/bin/env python3
"""Print how far the EKF estimate is from ground truth, live (for the EKF demo).

Every `period` sim-seconds prints: horizontal (xy) error, height error, yaw error, distance flown and xy
error as a % of distance flown. Ctrl-C prints a summary. Assumes the EKF starts at the spawn pose
(build_scenario sets initial_state), so both are in the world frame and no alignment is needed.

  python3 scripts/ekf_error_monitor.py --ros-args -p use_sim_time:=true -p agent:=blimp

Params: agent, gt_topic (/<agent>/odom_gt), ekf_topic (/<agent>/odometry/filtered), period (5.0 s).
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Monitor(Node):
    def __init__(self):
        super().__init__("ekf_error_monitor")
        a = self.declare_parameter("agent", "blimp").value
        gt = self.declare_parameter("gt_topic", f"/{a}/odom_gt").value
        ekf = self.declare_parameter("ekf_topic", f"/{a}/odometry/filtered").value
        self.period = float(self.declare_parameter("period", 5.0).value)
        self.gt = None
        self.last_gt_xy = None
        self.dist = 0.0
        self.t0 = self.t_last = None
        self.rows = []
        self.create_subscription(Odometry, gt, self.on_gt, 20)
        self.create_subscription(Odometry, ekf, self.on_ekf, 20)
        print(f"{'t [s]':>6} {'xy err [m]':>11} {'z err [m]':>10} {'yaw err [deg]':>14} {'flown [m]':>10} {'xy err / flown':>15}",
              flush=True)

    def on_gt(self, m):
        p = m.pose.pose.position
        if self.last_gt_xy is not None:
            self.dist += math.hypot(p.x - self.last_gt_xy[0], p.y - self.last_gt_xy[1])
        self.last_gt_xy = (p.x, p.y)
        self.gt = (p.x, p.y, p.z, yaw_of(m.pose.pose.orientation))

    def on_ekf(self, m):
        if self.gt is None:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = self.t_last = t
        if t - self.t_last < self.period:
            return
        self.t_last = t
        p = m.pose.pose.position
        gx, gy, gz, gyaw = self.gt
        exy = math.hypot(p.x - gx, p.y - gy)
        ez = p.z - gz
        eyaw = math.degrees(wrap(yaw_of(m.pose.pose.orientation) - gyaw))
        pct = f"{100 * exy / self.dist:.1f} %" if self.dist > 1 else "-"
        self.rows.append((t - self.t0, exy, ez, eyaw, self.dist))
        print(f"{t - self.t0:6.0f} {exy:11.2f} {ez:10.2f} {eyaw:14.1f} {self.dist:10.1f} {pct:>15}", flush=True)

    def summary(self):
        if not self.rows:
            print("no EKF output received: is the EKF running (odom_source:=ekf)?")
            return
        t, exy, ez, eyaw, d = self.rows[-1]
        print(f"\nafter {t:.0f} s and {d:.1f} m flown: xy error {exy:.2f} m ({100 * exy / max(d, 1e-6):.1f} % of distance), "
              f"z error {ez:+.2f} m, yaw error {eyaw:+.1f} deg")


def main():
    rclpy.init()
    n = Monitor()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # Humble shutdown race after Ctrl-C
        if rclpy.ok():
            raise
    n.summary()


if __name__ == "__main__":
    main()
