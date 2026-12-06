"""Ground-truth trajectories and frames shared by the synthetic simulator and the evaluator.

World W: z up (gravity -z).  Master UAV body M, LED constellation frame Mk (= "marker"),
Slave UAV body/IMU S, slave camera C.  T_AB = pose of frame B expressed in frame A (4x4).
"""
import math
import numpy as np
from tf import transformations as tft

# T_M_Mk: hard-coded in vi_rpe.cc (tf_master_marker_), identity rotation.
T_M_MK = np.eye(4); T_M_MK[:3, 3] = [0.02, -0.4, -0.38]

# T_S_C: slave camera extrinsics = q_ic / p_ic of parameters/icarus/msf_parameters_sim_visensor_frontal.yaml
_q_ic = [0.5, -0.5, 0.5, -0.5]   # x,y,z,w  (yaml: w=-0.5 x=0.5 y=-0.5 z=0.5, same rotation)
T_S_C = tft.quaternion_matrix(_q_ic); T_S_C[:3, 3] = [0.1075, 0.055, -0.045]

# LED constellation: parameters/markers/s900_v1_frontal.yaml (frame Mk; the paper's DJI S900 master).
# pf_mpe's initialisation needs >= 5 detections (hard-coded "cd<5"), so the 4-LED set cannot be used.
MARKERS = np.array([[0.00, 0.00, 0.38],
                    [0.00, 0.80, 0.38],
                    [0.10, 0.35, 0.18],
                    [0.00, 0.14, 0.00],
                    [0.00, 0.64, 0.00]])

# camera: parameters/cameras/camera_info/mv_26805864.yaml (752x480, plumb_bob)
CAM_W, CAM_H = 752, 480
CAM_K = np.array([[425.073871293069, 0.0, 377.1950311244359],
                  [0.0, 425.2948891047137, 241.17743139961726],
                  [0.0, 0.0, 1.0]])
CAM_D = np.array([-0.27860103458562085, 0.06659488221839016, -0.00046312980647510925,
                  -0.0005601460764855554, 0.0])
GRAVITY = 9.81
# sim clock offset: vi_rpe only treats the first master odometry as "first" (anchoring L to the
# master) if its stamp is > max_time_gap_master_odom_ (3 s) after ros::Time(0).
T0 = 100.0


def make_T(p, rpy):
    T = tft.euler_matrix(rpy[0], rpy[1], rpy[2], 'sxyz')
    T[:3, 3] = p
    return T


def master_pose(t):
    """Master hovering with slow drift (the paper: master never perfectly still)."""
    p = [0.15 * math.sin(0.3 * t), 0.2 * math.sin(0.2 * t), 2.0 + 0.1 * math.sin(0.4 * t)]
    rpy = [0.03 * math.sin(0.5 * t), 0.03 * math.sin(0.45 * t), 0.1 * math.sin(0.15 * t)]
    return make_T(p, rpy)


def slave_pose(t):
    """Slave ~4 m in front of the master, facing it (yaw ~ 180 deg), moving."""
    p = [4.0 + 0.3 * math.sin(0.25 * t), 0.4 * math.sin(0.18 * t), 1.8 + 0.15 * math.sin(0.35 * t)]
    rpy = [0.04 * math.sin(0.6 * t), 0.04 * math.sin(0.55 * t), math.pi + 0.1 * math.sin(0.2 * t)]
    return make_T(p, rpy)


def imu_truth(t, h=1e-3):
    """Body-frame angular velocity and specific force of the slave at time t."""
    Tm, T0, Tp = slave_pose(t - h), slave_pose(t), slave_pose(t + h)
    R = T0[:3, :3]
    dR = (Tp[:3, :3] - Tm[:3, :3]) / (2 * h)
    W = R.T.dot(dR)
    w = np.array([W[2, 1] - W[1, 2], W[0, 2] - W[2, 0], W[1, 0] - W[0, 1]]) / 2.0
    acc_w = (Tp[:3, 3] - 2 * T0[:3, 3] + Tm[:3, 3]) / (h * h)
    f = R.T.dot(acc_w + np.array([0, 0, GRAVITY]))
    return w, f


def slave_velocity(t, h=1e-3):
    return (slave_pose(t + h)[:3, 3] - slave_pose(t - h)[:3, 3]) / (2 * h)


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T.dot(T[:3, 3])
    return Ti


def rot_angle_deg(Ra, Rb):
    c = (np.trace(Ra.T.dot(Rb)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def msg_to_T(pose):
    q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    T = tft.quaternion_matrix(q)
    T[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    return T


def T_to_msg(T, pose):
    q = tft.quaternion_from_matrix(T)
    pose.position.x, pose.position.y, pose.position.z = T[:3, 3]
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
