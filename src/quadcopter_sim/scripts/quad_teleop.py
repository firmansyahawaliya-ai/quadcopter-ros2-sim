#!/usr/bin/env python3
"""
Interactive ROS 2 keyboard & autonomous demo controller for compact_quadcopter.

Controls:
  t       : Auto Takeoff (climb smoothly to 1.2 m and hover)
  g       : Auto Land (descend smoothly and disarm motors)
  w / s   : Forward / Backward
  a / d   : Strafe Left / Right
  r / f   : Up / Down
  q / e   : Yaw Left / Right
  space   : Hover in place (zero velocity)
  1       : Autonomous Square Flight Demo (around the indoor arena)
  Ctrl+C  : Quit
"""

import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


BANNER = """
============================================================
   QUADCOPTER 3D FLIGHT CONTROLLER (ROS 2 Lyrical + Gazebo)
============================================================
  [t]     : Auto TAKEOFF (naik ke 1.2 m & hover)
  [g]     : Auto LAND (mendarat & matikan motor)
  [w / s] : Maju / Mundur
  [a / d] : Geser Kiri / Kanan
  [r / f] : Naik / Turun
  [q / e] : Putar Kiri / Kanan (Yaw)
  [Space] : HOVER diam di tempat
  [1]     : Demo Terbang Kotak Otonom (Auto Square Patrol)
  [Ctrl+C]: Keluar
============================================================
"""


class QuadTeleopNode(Node):
    def __init__(self):
        super().__init__("quad_teleop")
        self.cmd_pub = self.create_publisher(Twist, "/quadcopter/cmd_vel", 10)
        self.enable_pub = self.create_publisher(Bool, "/quadcopter/enable", 10)
        self.odom_sub = self.create_subscription(
            Odometry, "/quadcopter/odom", self._odom_cb, 10
        )

        self.z = 0.05
        self.x = 0.0
        self.y = 0.0
        self.armed = False
        self.mode = "IDLE"  # IDLE, MANUAL, TAKEOFF, LAND, DEMO
        self.target_z = 1.2
        self.manual_cmd = Twist()
        self.last_manual_time = 0.0
        self.demo_step = 0
        self.demo_step_start = 0.0

        self.speed_xy = 0.8
        self.speed_z = 0.6
        self.speed_yaw = 0.9

        self.timer = self.create_timer(0.05, self._control_loop)  # 20 Hz

    def _odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.z = msg.pose.pose.position.z

    def set_armed(self, state: bool):
        self.armed = state
        b = Bool()
        b.data = state
        self.enable_pub.publish(b)

    def start_takeoff(self, alt=1.2):
        self.target_z = alt
        self.set_armed(True)
        self.mode = "TAKEOFF"
        print(f"\r[TAKEOFF] Naik ke ketinggian {alt:.1f} m...           ", end="", flush=True)

    def start_land(self):
        self.mode = "LAND"
        print("\r[LAND] Mendarat perlahan...                           ", end="", flush=True)

    def start_square_demo(self):
        self.set_armed(True)
        self.mode = "DEMO"
        self.demo_step = 0
        self.demo_step_start = time.monotonic()
        print("\r[DEMO] Mulai terbang otonom pola kotak!               ", end="", flush=True)

    def set_manual(self, vx=0.0, vy=0.0, vz=0.0, wz=0.0, label="HOVER"):
        if not self.armed:
            self.set_armed(True)
        self.mode = "MANUAL"
        t = Twist()
        t.linear.x = float(vx)
        t.linear.y = float(vy)
        t.linear.z = float(vz)
        t.angular.z = float(wz)
        self.manual_cmd = t
        self.last_manual_time = time.monotonic()
        print(
            f"\r[{label:8s}] pos=({self.x:+.2f}, {self.y:+.2f}, z={self.z:.2f}m)   ",
            end="",
            flush=True,
        )

    def _control_loop(self):
        cmd = Twist()
        now = time.monotonic()

        if self.mode == "IDLE":
            return

        if self.mode == "TAKEOFF":
            self.set_armed(True)
            err_z = self.target_z - self.z
            if abs(err_z) < 0.06:
                self.mode = "MANUAL"
                self.manual_cmd = Twist()
                self.last_manual_time = now
                print(
                    f"\r[HOVER] Stabil di z={self.z:.2f} m! Siap dikendalikan.   ",
                    end="",
                    flush=True,
                )
            else:
                cmd.linear.z = max(-0.5, min(0.8, 1.2 * err_z))
            self.cmd_pub.publish(cmd)
            return

        if self.mode == "LAND":
            if self.z <= 0.10:
                self.cmd_pub.publish(Twist())
                self.set_armed(False)
                self.mode = "IDLE"
                print(
                    f"\r[LANDED] Mendarat aman di z={self.z:.2f} m. Motor OFF.   ",
                    end="",
                    flush=True,
                )
            else:
                self.set_armed(True)
                cmd.linear.z = -0.38
                self.cmd_pub.publish(cmd)
            return

        if self.mode == "MANUAL":
            self.set_armed(True)
            # Auto-return to hover 0.45s after last keypress
            if now - self.last_manual_time > 0.45:
                cmd = Twist()
            else:
                cmd = self.manual_cmd
            self.cmd_pub.publish(cmd)
            return

        if self.mode == "DEMO":
            self.set_armed(True)
            elapsed = now - self.demo_step_start
            # Sequence: (duration_s, vx, vy, vz_target_alt, wz, label)
            steps = [
                (3.0,  0.0,  0.0, 1.3, 0.0, "DEMO: Takeoff 1.3m"),
                (2.8,  0.65, 0.0, 1.3, 0.0, "DEMO: Maju (+X)"),
                (2.8,  0.0,  0.65, 1.3, 0.0, "DEMO: Kiri (+Y)"),
                (2.8, -0.65, 0.0, 1.3, 0.0, "DEMO: Mundur (-X)"),
                (2.8,  0.0, -0.65, 1.3, 0.0, "DEMO: Kanan (-Y)"),
                (2.0,  0.0,  0.0, 1.3, 0.8, "DEMO: Putar 360"),
            ]
            if self.demo_step >= len(steps):
                self.mode = "MANUAL"
                self.manual_cmd = Twist()
                self.last_manual_time = now
                print(
                    f"\r[DEMO DONE] Kembali hover di ({self.x:+.2f}, {self.y:+.2f}, z={self.z:.2f}m)   ",
                    end="",
                    flush=True,
                )
                self.cmd_pub.publish(Twist())
                return

            dur, vx, vy, z_ref, wz, label = steps[self.demo_step]
            if elapsed >= dur:
                self.demo_step += 1
                self.demo_step_start = now
            else:
                cmd.linear.x = vx
                cmd.linear.y = vy
                cmd.linear.z = max(-0.5, min(0.7, 1.2 * (z_ref - self.z)))
                cmd.angular.z = wz
                print(
                    f"\r[{label:20s}] pos=({self.x:+.2f}, {self.y:+.2f}, z={self.z:.2f}m)   ",
                    end="",
                    flush=True,
                )
            self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = QuadTeleopNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print(BANNER)
    print("Siap! Tekan [t] untuk Takeoff atau [1] untuk Demo Terbang Kotak.\n")

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while rclpy.ok():
            rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not rlist:
                continue
            ch = sys.stdin.read(1)
            if ch == "\x03":  # Ctrl+C
                break
            c = ch.lower()
            if c == "t":
                node.start_takeoff(1.2)
            elif c == "g":
                node.start_land()
            elif c == "1":
                node.start_square_demo()
            elif c == " ":
                node.set_manual(0.0, 0.0, 0.0, 0.0, "HOVER")
            elif c == "w":
                node.set_manual(vx=node.speed_xy, label="MAJU")
            elif c == "s":
                node.set_manual(vx=-node.speed_xy, label="MUNDUR")
            elif c == "a":
                node.set_manual(vy=node.speed_xy, label="KIRI")
            elif c == "d":
                node.set_manual(vy=-node.speed_xy, label="KANAN")
            elif c == "r":
                node.set_manual(vz=node.speed_z, label="NAIK")
            elif c == "f":
                node.set_manual(vz=-node.speed_z, label="TURUN")
            elif c == "q":
                node.set_manual(wz=node.speed_yaw, label="YAW KIRI")
            elif c == "e":
                node.set_manual(wz=-node.speed_yaw, label="YAW KANAN")
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        print("\nKeluar dari Quadcopter Flight Controller.")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
