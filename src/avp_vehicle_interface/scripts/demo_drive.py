#!/usr/bin/env python3
"""Scripted drive that pretends to be Autoware's control output.

Drives forward, tries (and fails) to shift into reverse while moving, stops,
shifts properly, reverses on a curve like a parking manoeuvre, then parks.
Prints what the vehicle interface reports back so you can see the velocity
go NEGATIVE while reversing.

    ros2 run avp_vehicle_interface demo_drive.py
"""
import rclpy
from rclpy.node import Node

from autoware_control_msgs.msg import Control
from autoware_vehicle_msgs.msg import GearCommand, GearReport, SteeringReport, VelocityReport

D, R, P = GearCommand.DRIVE, GearCommand.REVERSE, GearCommand.PARK
GEAR_NAMES = {GearReport.DRIVE: "D", GearReport.REVERSE: "R",
              GearReport.PARK: "P", GearReport.NEUTRAL: "N"}

# (until_time_s, gear, velocity_mps, steer_rad, note)
SCRIPT = [
    (1.0, D, 0.0, 0.0, "shift to DRIVE"),
    (5.0, D, 2.0, 0.0, "drive forward 2 m/s"),
    (6.5, R, 2.0, 0.0, "ask for REVERSE while moving (should be refused)"),
    (9.0, D, 0.0, 0.0, "brake to a stop"),
    (10.0, R, 0.0, 0.0, "shift to REVERSE while stopped"),
    (15.0, R, -1.0, 0.4, "reverse on a curve at 1 m/s"),
    (17.0, R, 0.0, 0.0, "stop"),
    (19.0, P, 0.0, 0.0, "PARK"),
]


class DemoDriver(Node):
    def __init__(self):
        super().__init__("demo_driver")
        self.ctrl_pub = self.create_publisher(Control, "/control/command/control_cmd", 1)
        self.gear_pub = self.create_publisher(GearCommand, "/control/command/gear_cmd", 1)
        self.create_subscription(VelocityReport, "/vehicle/status/velocity_status", self.on_vel, 1)
        self.create_subscription(SteeringReport, "/vehicle/status/steering_status", self.on_steer, 1)
        self.create_subscription(GearReport, "/vehicle/status/gear_status", self.on_gear, 1)

        self.vel = self.steer = 0.0
        self.gear = "?"
        self.step_idx = -1
        self.t0 = self.get_clock().now()
        self.create_timer(1.0 / 30.0, self.tick)
        self.create_timer(0.5, self.report)
        self.done = False

    def on_vel(self, m):
        self.vel = m.longitudinal_velocity

    def on_steer(self, m):
        self.steer = m.steering_tire_angle

    def on_gear(self, m):
        self.gear = GEAR_NAMES.get(m.report, str(m.report))

    def elapsed(self):
        return (self.get_clock().now() - self.t0).nanoseconds * 1e-9

    def tick(self):
        t = self.elapsed()
        idx = next((i for i, s in enumerate(SCRIPT) if t < s[0]), None)
        if idx is None:
            self.done = True
            return
        _, gear, vel, steer, note = SCRIPT[idx]
        if idx != self.step_idx:
            self.step_idx = idx
            self.get_logger().info(f"--- t={t:4.1f}s  {note}")

        now = self.get_clock().now().to_msg()
        c = Control()
        c.stamp = now
        c.lateral.stamp = now
        c.lateral.steering_tire_angle = steer
        c.longitudinal.stamp = now
        c.longitudinal.velocity = vel
        c.longitudinal.acceleration = 1.0
        self.ctrl_pub.publish(c)

        g = GearCommand()
        g.stamp = now
        g.command = gear
        self.gear_pub.publish(g)

    def report(self):
        self.get_logger().info(
            f"    reported: gear={self.gear}  v={self.vel:+5.2f} m/s  steer={self.steer:+.2f} rad")


def main():
    rclpy.init()
    node = DemoDriver()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
