#!/usr/bin/env python3
"""Fake rover on the real topic names, to try the pose graph without hardware.

  ros2 run rover_pose_graph sim_rover.py --ros-args -p duration:=120.0 -p ramp:=false

Drives figure-of-eights with wheel slip, a drifting VO that lags and gets lost, and an IMU mounted
90 degrees off. Prints the error of every estimate at the end. Never run it next to the real rover.
"""
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def expm(w):
    a = np.linalg.norm(w)
    if a < 1e-12:
        return np.eye(3)
    k = w / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def quat(R):
    """x, y, z, w"""
    K = np.array([
        [R[0, 0] - R[1, 1] - R[2, 2], 0, 0, 0],
        [R[1, 0] + R[0, 1], R[1, 1] - R[0, 0] - R[2, 2], 0, 0],
        [R[2, 0] + R[0, 2], R[2, 1] + R[1, 2], R[2, 2] - R[0, 0] - R[1, 1], 0],
        [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], np.trace(R)]])
    return np.linalg.eigh(K)[1][:, -1]  # eigh reads the lower triangle


def fill(pose, R, p):
    pose.position.x, pose.position.y, pose.position.z = map(float, p)
    q = pose.orientation
    q.x, q.y, q.z, q.w = map(float, quat(R))


class Sim(Node):
    DT = 0.01
    IMU_MOUNT = rz(np.pi / 2)

    def __init__(self):
        super().__init__('sim_rover')
        self.duration = self.declare_parameter('duration', 120.0).value
        self.ramp = self.declare_parameter('ramp', False).value
        self.fixes = self.declare_parameter('fixes', False).value  # noisy /rf/position at 2 Hz
        self.wheels_die_at = self.declare_parameter('wheels_die_at', -1.0).value
        self.vo_lost = self.declare_parameter('vo_lost', [40.0, 43.0]).value
        self.rng = np.random.default_rng(1)
        self.wheel_pub = self.create_publisher(Odometry, '/r1a001/wheel_odom', 10)
        self.ekf_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.vo_pub = self.create_publisher(Odometry, '/vo/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
        self.fix_pub = self.create_publisher(PoseWithCovarianceStamped, '/rf/position', 10)
        self.truth_pub = self.create_publisher(Odometry, '/ground_truth', 10)
        self.tf = TransformBroadcaster(self)
        self.stf = StaticTransformBroadcaster(self)
        st = TransformStamped()
        st.header.frame_id, st.child_frame_id = 'base_link', 'imu_link'
        q = quat(self.IMU_MOUNT)
        st.transform.rotation.x, st.transform.rotation.y, st.transform.rotation.z, st.transform.rotation.w = map(float, q)
        self.stf.sendTransform(st)
        self.R, self.p = np.eye(3), np.zeros(3)
        self.wheel = np.zeros(3)  # x, y, yaw
        self.ekf = np.zeros(3)
        self.vo_R, self.vo_p, self.vo_was_lost = np.eye(3), np.zeros(3), False
        self.vo_queue = deque()
        self.truth, self.wheel_log = [], []
        self.path = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/pose_graph/path', lambda m: setattr(self, 'path', m), latched)
        self.k, self.t0, self.done = 0, self.get_clock().now().nanoseconds * 1e-9, False
        self.create_timer(self.DT, self.tick)

    def odom(self, pub, frame, stamp, R, p):
        m = Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, frame, 'base_link'
        fill(m.pose.pose, R, p)
        pub.publish(m)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.t0 + self.k * self.DT <= now and not self.done:
            self.advance()

    def advance(self):
        t, dt = self.k * self.DT, self.DT
        self.k += 1
        stamp = rclpy.time.Time(nanoseconds=int((self.t0 + t) * 1e9)).to_msg()
        if t > self.duration:
            if t > self.duration + 2:
                self.report()
                self.done = True
            return
        v = 0.5 if t > 3 else 0.0  # still at the start, for the gyro bias
        w = 0.35 * (1 if (t // 18) % 2 == 0 else -1) if t > 3 else 0.0
        pitch_rate = 0.15 * 0.3 * np.cos(0.3 * t) * (1 if self.ramp and t > 3 else 0)
        om = np.array([0, pitch_rate, w])
        dR = expm(om * dt)
        self.p = self.p + self.R @ np.array([v * dt, 0, 0])
        self.R = self.R @ dR
        self.truth.append((self.t0 + t, self.p.copy(), self.R.copy()))

        slip = 1 + 0.25 * (w != 0)  # skid steer: encoders over-report the turn
        dv = v * dt * 1.02 + self.rng.normal(0, 0.0005) * (v > 0)
        self.wheel += [np.cos(self.wheel[2]) * dv, np.sin(self.wheel[2]) * dv, w * slip * dt]
        self.ekf += [np.cos(self.ekf[2]) * dv, np.sin(self.ekf[2]) * dv, w * dt * 1.01]
        self.vo_p = self.vo_p + self.vo_R @ (np.array([v * dt * 0.99, 0, 0]) + self.rng.normal(0, 0.0004, 3) * (v > 0))
        self.vo_R = self.vo_R @ dR @ expm(self.rng.normal(0, 0.0004, 3) * (v > 0))

        if self.k % 2 == 0:
            if self.wheels_die_at < 0 or t < self.wheels_die_at:
                self.odom(self.wheel_pub, 'odom', stamp, rz(self.wheel[2]), [*self.wheel[:2], 0])
            self.odom(self.ekf_pub, 'odom', stamp, rz(self.ekf[2]), [*self.ekf[:2], 0])
            self.odom(self.truth_pub, 'map', stamp, self.R, self.p)
            m = TransformStamped()
            m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, 'odom', 'base_link'
            m.transform.translation.x, m.transform.translation.y = map(float, self.ekf[:2])
            q = quat(rz(self.ekf[2]))
            m.transform.rotation.z, m.transform.rotation.w = float(q[2]), float(q[3])
            self.tf.sendTransform(m)
            self.wheel_log.append((self.t0 + t, np.array([*self.wheel[:2], 0])))

        i = Imu()
        i.header.stamp, i.header.frame_id = stamp, 'imu_link'
        # its own heading reference, plus slow drift and noise
        R = rz(0.7 + 0.0002 * t) @ self.R @ expm(self.rng.normal(0, 0.003, 3)) @ self.IMU_MOUNT
        i.orientation.x, i.orientation.y, i.orientation.z, i.orientation.w = map(float, quat(R))
        g = self.IMU_MOUNT.T @ om + [0.004, -0.003, 0.01] + self.rng.normal(0, 0.003, 3)
        i.angular_velocity.x, i.angular_velocity.y, i.angular_velocity.z = map(float, g)
        self.imu_pub.publish(i)

        if self.k % 7 == 0:
            lost = self.vo_lost[0] <= t < self.vo_lost[1]
            if self.vo_was_lost and not lost:
                self.vo_R, self.vo_p = np.eye(3), np.zeros(3)  # RTAB-Map restarts from zero
            self.vo_was_lost = lost
            self.vo_queue.append((t + 0.12, stamp, None if lost else (self.vo_R.copy(), self.vo_p.copy())))
        while self.vo_queue and self.vo_queue[0][0] <= t:
            _, s, pose = self.vo_queue.popleft()
            if pose is None:
                m = Odometry()
                m.header.stamp, m.header.frame_id, m.child_frame_id = s, 'vo_odom', 'base_link'
                m.pose.pose.orientation.w = 0.0
                m.pose.covariance[0] = 9999.0
                self.vo_pub.publish(m)
            else:
                self.odom(self.vo_pub, 'vo_odom', s, *pose)

        if self.fixes and self.k % 50 == 0:
            m = PoseWithCovarianceStamped()
            m.header.stamp, m.header.frame_id = stamp, 'map'
            z = self.p + self.rng.normal(0, 0.3, 3)
            if self.rng.random() < 0.05:
                z[:2] += self.rng.normal(0, 4, 2)  # multipath outlier
            m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = map(float, z)
            m.pose.covariance[0] = m.pose.covariance[7] = m.pose.covariance[14] = 0.09
            self.fix_pub.publish(m)

    def report(self):
        tt = np.array([x[0] for x in self.truth])
        tp = np.array([x[1] for x in self.truth])

        def err(ts, ps):
            ref = np.stack([np.interp(ts, tt, tp[:, j]) for j in range(3)], 1)
            e = np.linalg.norm(np.asarray(ps) - ref, axis=1)
            return f'RMSE {np.sqrt((e ** 2).mean()):.2f} m, end {e[-1]:.2f} m'

        print(f'distance driven: {0.5 * (self.duration - 3):.0f} m', flush=True)
        print('wheel odometry:', err(*zip(*self.wheel_log)), flush=True)
        if self.path is None:
            print('pose graph: nothing received on /pose_graph/path', flush=True)
            return
        ts = [p.header.stamp.sec + p.header.stamp.nanosec * 1e-9 for p in self.path.poses]
        ps = [[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in self.path.poses]
        print(f'pose graph ({len(ps)} nodes):', err(ts, ps), flush=True)


def main():
    rclpy.init()
    n = Sim()
    while rclpy.ok() and not n.done:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
