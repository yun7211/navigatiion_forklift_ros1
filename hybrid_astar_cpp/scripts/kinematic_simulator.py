#!/usr/bin/env python3
"""Dynamic bicycle simulator for closed-loop MPC testing (ROS1 Noetic port).

Integrates the six-state dynamic bicycle plant (x, y, yaw, vx, vy, r) with
RK4; reads [a, delta] from /mpc_cmd and publishes /odom + TF.
"""

import math
import threading

import rospy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Quaternion
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float64MultiArray


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def smoothstep(edge0, edge1, value):
    if edge1 <= edge0:
        return 1.0
    t = clamp((value - edge0) / (edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def wrap_angle(yaw):
    return math.atan2(math.sin(yaw), math.cos(yaw))


def yaw_to_quat(yaw):
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class DynamicBicycleSimulator:
    def __init__(self):
        self.m = max(1.0, float(rospy.get_param("~mass", 1500.0)))
        self.Iz = max(1.0, float(rospy.get_param("~yaw_inertia", 2250.0)))
        self.lf = max(1e-3, float(rospy.get_param("~lf", 1.2)))
        self.lr = max(1e-3, float(rospy.get_param("~lr", 1.5)))
        self.Cf = float(rospy.get_param("~Cf", 60000.0))
        self.Cr = float(rospy.get_param("~Cr", 60000.0))
        self.vx_eps = max(1e-3, float(rospy.get_param("~vx_eps", 0.5)))
        self.slip_limit = abs(float(rospy.get_param("~slip_angle_limit", 0.5)))
        self.force_limit = abs(float(rospy.get_param("~tire_force_limit", 8000.0)))
        self.a_min = float(rospy.get_param("~a_min", -5.0))
        self.a_max = float(rospy.get_param("~a_max", 3.0))
        self.delta_min = float(rospy.get_param("~delta_min", -0.6))
        self.delta_max = float(rospy.get_param("~delta_max", 0.6))
        self.vx_min = float(rospy.get_param("~vx_min", -5.0))
        self.vx_max = float(rospy.get_param("~vx_max", 10.0))
        self.vy_limit = abs(float(rospy.get_param("~vy_limit", 4.0)))
        self.r_limit = abs(float(rospy.get_param("~yaw_rate_limit", 2.0)))
        self.int_rate = max(1.0, float(rospy.get_param("~integrate_rate_hz", 100.0)))
        self.pub_rate = max(1.0, float(rospy.get_param("~publish_rate_hz", 50.0)))
        self.odom_frame = str(rospy.get_param("~odom_frame", "map"))
        self.base_frame = str(rospy.get_param("~base_frame", "base_link"))
        cmd_topic = str(rospy.get_param("~cmd_topic", "/mpc_cmd"))

        self.wheelbase = self.lf + self.lr
        self.low_speed_tau = 0.35

        self.state_lock = threading.Lock()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.r = 0.0
        self.a_cmd = 0.0
        self.delta_cmd = 0.0
        self.last_alpha_f = 0.0
        self.last_alpha_r = 0.0
        self.last_Fyf = 0.0
        self.last_Fyr = 0.0
        self.has_pose = False

        self.odom_pub = rospy.Publisher("/odom", Odometry, queue_size=20)
        self.state_pub = rospy.Publisher("/dynamic_vehicle_state", Float64MultiArray, queue_size=20)
        self.force_pub = rospy.Publisher("/dynamic_tire_forces", Float64MultiArray, queue_size=20)
        self.slip_pub = rospy.Publisher("/dynamic_slip_angles", Float64MultiArray, queue_size=20)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()

        rospy.Subscriber("/initialpose", PoseWithCovarianceStamped, self.initial_pose_cb)
        rospy.Subscriber(cmd_topic, Float64MultiArray, self.cmd_cb)
        rospy.Subscriber("/astar_path_raw", Path, self.path_cb)

        rospy.Timer(rospy.Duration(1.0 / self.int_rate), self.integrate_step)
        rospy.Timer(rospy.Duration(1.0 / self.pub_rate), self.publish_state)

        rospy.loginfo(
            "Dynamic bicycle simulator up: m=%.0fkg Iz=%.0fkg*m^2 lf=%.2fm "
            "lr=%.2fm Cf=%.0fN/rad Cr=%.0fN/rad integrate=%.0fHz publish=%.0fHz",
            self.m, self.Iz, self.lf, self.lr, self.Cf, self.Cr,
            self.int_rate, self.pub_rate)

    # ---- Callbacks ----
    def initial_pose_cb(self, msg):
        with self.state_lock:
            self.x = msg.pose.pose.position.x
            self.y = msg.pose.pose.position.y
            self.yaw = yaw_from_quat(msg.pose.pose.orientation)
            self.vx = 0.0
            self.vy = 0.0
            self.r = 0.0
            self.a_cmd = 0.0
            self.delta_cmd = 0.0
            self.has_pose = True
        rospy.loginfo(
            "Reset dynamic bicycle pose to (%.2f, %.2f, %.2f rad)",
            self.x, self.y, self.yaw)

    def path_cb(self, msg):
        with self.state_lock:
            if self.has_pose or not msg.poses:
                return
            p = msg.poses[0].pose
            self.x = p.position.x
            self.y = p.position.y
            self.yaw = yaw_from_quat(p.orientation)
            self.vx = 0.0
            self.vy = 0.0
            self.r = 0.0
            self.has_pose = True
        rospy.loginfo(
            "Seeded dynamic bicycle pose from path start (%.2f, %.2f)",
            self.x, self.y)

    def cmd_cb(self, msg):
        if len(msg.data) < 2:
            return
        a = clamp(float(msg.data[0]), self.a_min, self.a_max)
        delta = clamp(float(msg.data[1]), self.delta_min, self.delta_max)
        with self.state_lock:
            self.a_cmd = a
            self.delta_cmd = delta

    # ---- Dynamic bicycle model ----
    def _tire_response(self, vx, vy, r, delta):
        denom = max(abs(vx), self.vx_eps)
        alpha_f = delta - math.atan2(vy + self.lf * r, denom)
        alpha_r = -math.atan2(vy - self.lr * r, denom)
        alpha_f = clamp(alpha_f, -self.slip_limit, self.slip_limit)
        alpha_r = clamp(alpha_r, -self.slip_limit, self.slip_limit)

        Fyf = clamp(self.Cf * alpha_f, -self.force_limit, self.force_limit)
        Fyr = clamp(self.Cr * alpha_r, -self.force_limit, self.force_limit)
        return alpha_f, alpha_r, Fyf, Fyr

    def _f(self, state, a, delta):
        x, y, yaw, vx, vy, r = state

        alpha_f, alpha_r, Fyf, Fyr = self._tire_response(vx, vy, r, delta)

        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)

        dyn = (
            vx * cos_yaw - vy * sin_yaw,
            vx * sin_yaw + vy * cos_yaw,
            r,
            a + vy * r,
            (Fyf + Fyr) / self.m - vx * r,
            (self.lf * Fyf - self.lr * Fyr) / self.Iz,
        )

        target_r = vx * math.tan(delta) / max(1e-3, self.wheelbase)
        low = (
            vx * cos_yaw,
            vx * sin_yaw,
            r,
            a,
            -vy / self.low_speed_tau,
            (target_r - r) / self.low_speed_tau,
        )

        w = smoothstep(0.0, self.vx_eps, abs(vx))
        return tuple((1.0 - w) * lo + w * hi for lo, hi in zip(low, dyn))

    def integrate_step(self, event):
        dt = 1.0 / self.int_rate
        with self.state_lock:
            if not self.has_pose:
                return
            state = (self.x, self.y, self.yaw, self.vx, self.vy, self.r)
            a = self.a_cmd
            delta = self.delta_cmd

        k1 = self._f(state, a, delta)
        k2_state = tuple(s + 0.5 * dt * k for s, k in zip(state, k1))
        k2 = self._f(k2_state, a, delta)
        k3_state = tuple(s + 0.5 * dt * k for s, k in zip(state, k2))
        k3 = self._f(k3_state, a, delta)
        k4_state = tuple(s + dt * k for s, k in zip(state, k3))
        k4 = self._f(k4_state, a, delta)

        next_state = tuple(
            s + dt / 6.0 * (a1 + 2.0 * a2 + 2.0 * a3 + a4)
            for s, a1, a2, a3, a4 in zip(state, k1, k2, k3, k4)
        )

        nx, ny, nyaw, nvx, nvy, nr = next_state
        nyaw = wrap_angle(nyaw)
        nvx = clamp(nvx, self.vx_min, self.vx_max)
        nvy = clamp(nvy, -self.vy_limit, self.vy_limit)
        nr = clamp(nr, -self.r_limit, self.r_limit)
        alpha_f, alpha_r, Fyf, Fyr = self._tire_response(nvx, nvy, nr, delta)

        with self.state_lock:
            self.x = nx
            self.y = ny
            self.yaw = nyaw
            self.vx = nvx
            self.vy = nvy
            self.r = nr
            self.last_alpha_f = alpha_f
            self.last_alpha_r = alpha_r
            self.last_Fyf = Fyf
            self.last_Fyr = Fyr

    # ---- Publishing ----
    def publish_state(self, event):
        with self.state_lock:
            if not self.has_pose:
                return
            x = self.x
            y = self.y
            yaw = self.yaw
            vx = self.vx
            vy = self.vy
            r = self.r
            Fyf = self.last_Fyf
            Fyr = self.last_Fyr
            alpha_f = self.last_alpha_f
            alpha_r = self.last_alpha_r

        stamp = rospy.Time.now()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = yaw_to_quat(yaw)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = r
        self.odom_pub.publish(odom)

        vehicle_state = Float64MultiArray()
        vehicle_state.data = [x, y, yaw, vx, vy, r]
        self.state_pub.publish(vehicle_state)

        tire_forces = Float64MultiArray()
        tire_forces.data = [Fyf, Fyr]
        self.force_pub.publish(tire_forces)

        slip_angles = Float64MultiArray()
        slip_angles.data = [alpha_f, alpha_r]
        self.slip_pub.publish(slip_angles)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = x
        tf_msg.transform.translation.y = y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation = yaw_to_quat(yaw)
        self.tf_broadcaster.sendTransform(tf_msg)


def main():
    rospy.init_node("dynamic_bicycle_simulator")
    sim = DynamicBicycleSimulator()
    rospy.spin()


if __name__ == "__main__":
    main()
