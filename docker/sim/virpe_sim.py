#!/usr/bin/env python
"""Synthetic VI-RPE sequence publisher (sim time).

Publishes /clock, slave IMU (200 Hz, noise + bias), slave camera images of the master's LED
constellation (20 Hz, compressed PNG, lens distortion, anti-aliased blobs + pixel noise),
camera_info, master odometry (20 Hz, ground truth = master's own estimator, with an optional
communication dropout) and one relative goal for vi_rpe.
"""
import math, time, sys, os
import numpy as np
import cv2
import rospy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, CompressedImage, CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import virpe_traj as V

IMU_DT = 0.005
CAM_EVERY = 10          # 20 Hz
ODOM_EVERY = 10         # 20 Hz


def render(t, rng):
    T_CW = V.inv(V.slave_pose(t).dot(V.T_S_C))
    T_CMk = T_CW.dot(V.master_pose(t)).dot(V.T_M_MK)
    P = (T_CMk[:3, :3].dot(V.MARKERS.T) + T_CMk[:3, 3:4]).T
    img = np.full((V.CAM_H, V.CAM_W), 20.0)
    if np.all(P[:, 2] > 0.2):
        uv, _ = cv2.projectPoints(P.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), V.CAM_K, V.CAM_D)
        for (u, v), z in zip(uv.reshape(-1, 2), P[:, 2]):
            r = min(8.0, max(2.5, 425.0 * 0.035 / z))      # ~7 cm diffuser glow
            x0, x1 = int(max(0, u - r - 2)), int(min(V.CAM_W, u + r + 3))
            y0, y1 = int(max(0, v - r - 2)), int(min(V.CAM_H, v + r + 3))
            if x1 <= x0 or y1 <= y0:
                continue
            xs, ys = np.meshgrid(np.arange(x0, x1), np.arange(y0, y1))
            d = np.sqrt((xs - u) ** 2 + (ys - v) ** 2)
            blob = 255.0 * np.clip(r + 0.5 - d, 0.0, 1.0)
            img[y0:y1, x0:x1] = np.maximum(img[y0:y1, x0:x1], blob)
    img += rng.normal(0.0, 3.0, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def main():
    rospy.init_node('virpe_sim')
    duration = rospy.get_param('~duration', 60.0)
    rtf = rospy.get_param('~real_time_factor', 1.0)
    gap = rospy.get_param('~odom_gap', [30.0, 31.5])  # master->slave comm dropout (< 3 s, vi_rpe keeps offset)
    rng = np.random.RandomState(rospy.get_param('~seed', 1))
    pub_clock = rospy.Publisher('/clock', Clock, queue_size=10)
    pub_imu = rospy.Publisher('/slave/imu', Imu, queue_size=400)
    pub_img = rospy.Publisher('/slave/cam/image_raw/compressed', CompressedImage, queue_size=10)
    pub_info = rospy.Publisher('/slave/cam/camera_info', CameraInfo, queue_size=10, latch=True)
    pub_odom = rospy.Publisher('/master/odometry', Odometry, queue_size=10)
    pub_goal = rospy.Publisher('/command/rel_pose', PoseStamped, queue_size=1, latch=True)

    acc_bias = np.array([0.02, -0.01, 0.03]); gyr_bias = np.array([0.001, -0.002, 0.001])
    acc_sigma, gyr_sigma = 0.02, 0.001

    info = CameraInfo()
    info.header.frame_id = 'slave_cam'
    info.width, info.height = V.CAM_W, V.CAM_H
    info.distortion_model = 'plumb_bob'
    info.D = list(V.CAM_D); info.K = list(V.CAM_K.flatten())
    info.R = [1, 0, 0, 0, 1, 0, 0, 0, 1]
    info.P = [V.CAM_K[0, 0], 0, V.CAM_K[0, 2], 0, 0, V.CAM_K[1, 1], V.CAM_K[1, 2], 0, 0, 0, 1, 0]

    t0 = V.T0
    time.sleep(3.0)  # let subscribers connect (wall time)
    wall0 = time.time()
    n = int(duration / IMU_DT)
    n_img = 0
    for k in range(n + 1):
        t = k * IMU_DT
        stamp = rospy.Time.from_sec(t0 + t)
        pub_clock.publish(Clock(clock=stamp))
        if k % ODOM_EVERY == 0 and not (gap[0] <= t < gap[1]):
            o = Odometry(); o.header.stamp = stamp; o.header.frame_id = 'world'; o.child_frame_id = 'master'
            V.T_to_msg(V.master_pose(t), o.pose.pose)
            pub_odom.publish(o)
        w, f = V.imu_truth(t)
        m = Imu(); m.header.stamp = stamp; m.header.frame_id = 'slave_imu'
        w = w + gyr_bias + rng.normal(0, gyr_sigma, 3); f = f + acc_bias + rng.normal(0, acc_sigma, 3)
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = w
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = f
        m.orientation_covariance[0] = -1
        pub_imu.publish(m)
        if k % CAM_EVERY == 0 and k > 0:
            img = render(t, rng)
            c = CompressedImage(); c.header.stamp = stamp; c.header.frame_id = 'slave_cam'
            c.format = 'mono8; png compressed'
            c.data = cv2.imencode('.png', img)[1].tostring()
            info.header.stamp = stamp
            pub_info.publish(info)
            pub_img.publish(c)
            n_img += 1
            if n_img == 1:
                cv2.imwrite('/tmp/virpe_first_frame.png', img)
        if abs(t - 1.0) < 1e-9:
            g = PoseStamped(); g.header.stamp = stamp; g.header.frame_id = '/master'
            # paper Sec. V-E1 style goal in the master frame: (x:5, y:0, z:-1.3, yaw:180)
            g.pose.position.x, g.pose.position.y, g.pose.position.z = 5.0, 0.0, -1.3
            g.pose.orientation.z, g.pose.orientation.w = 1.0, 0.0
            pub_goal.publish(g)
        if rospy.is_shutdown():
            return
        lag = wall0 + (k + 1) * IMU_DT / rtf - time.time()
        if lag > 0:
            time.sleep(lag)
    rospy.loginfo('[sim] done: %d IMU, %d images, wall %.1f s for %.1f s sim', n + 1, n_img,
                  time.time() - wall0, duration)
    # keep the clock alive a bit so the evaluator can finish
    for k in range(400):
        pub_clock.publish(Clock(clock=rospy.Time.from_sec(t0 + duration + (k + 1) * IMU_DT)))
        time.sleep(IMU_DT / rtf)
        if rospy.is_shutdown():
            return


if __name__ == '__main__':
    main()
