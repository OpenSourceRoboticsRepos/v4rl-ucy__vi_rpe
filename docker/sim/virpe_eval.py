#!/usr/bin/env python
"""Evaluator: initialises MSF, records the pipeline outputs and compares them to ground truth.

  pf_mpe   /pf_mpe/estimated_pose_UAV1        T_Mk_C  (camera in LED-constellation frame)
  vi_rpe   /vi_rpe/pose_with_covariance_out   T_L_C   (camera in the Local frame = master frame at first odom)
  msf      /msf_core/odometry                 T_L_S   (slave IMU in the Local frame, IMU rate)
  vi_rpe   /vi_rpe/command/pose               slave goal in L from a goal given in the master frame
"""
import math, time, sys, os, threading
import numpy as np
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Duration
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import virpe_traj as V
from tf import transformations as tft

T0 = V.T0
lock = threading.Lock()
D = {'pf_ms': [], 'pf': [], 'rpe': [], 'msf': [], 'cmd': [], 'img': 0, 'odom0': None}


def cb(key):
    def f(msg):
        with lock:
            D[key].append((msg.header.stamp.to_sec() - T0, V.msg_to_T(msg.pose.pose if hasattr(msg.pose, 'pose') else msg.pose)))
    return f


def img_cb(msg):
    with lock:
        D['img'] += 1


def dur_cb(msg):
    with lock:
        D['pf_ms'].append(msg.data.to_sec() * 1000.0)


def odom_cb(msg):
    with lock:
        if D['odom0'] is None:
            D['odom0'] = msg.header.stamp.to_sec() - T0
            D['vision_before_odom0'] = len(D['rpe']) > 0


def stats(errs):
    e = np.array(errs)
    return math.sqrt(np.mean(np.sum(e ** 2, axis=1))), np.sqrt(np.mean(e ** 2, axis=0)), np.max(np.linalg.norm(e, axis=1))


def main():
    rospy.init_node('virpe_eval')
    duration = rospy.get_param('~duration', 60.0)
    settle = rospy.get_param('~settle', 5.0)
    out_dir = rospy.get_param('~out_dir', '/tmp/virpe_out')
    rospy.Subscriber('/pf_mpe/estimated_pose_UAV1', PoseWithCovarianceStamped, cb('pf'), queue_size=100)
    rospy.Subscriber('/vi_rpe/pose_with_covariance_out', PoseWithCovarianceStamped, cb('rpe'), queue_size=100)
    rospy.Subscriber('/msf_core/odometry', Odometry, cb('msf'), queue_size=1000)
    rospy.Subscriber('/vi_rpe/command/pose', PoseStamped, cb('cmd'), queue_size=100)
    rospy.Subscriber('/slave/cam/image_raw/compressed', CompressedImage, img_cb, queue_size=100)
    rospy.Subscriber('/master/odometry', Odometry, odom_cb, queue_size=10)
    rospy.Subscriber('/pf_mpe/timePoseEst', Duration, dur_cb, queue_size=100)

    srv_name = '/msf_pose_sensor/pose_sensor/initialize_msf_scale'
    from sensor_fusion_comm.srv import InitScale
    rospy.wait_for_service(srv_name, timeout=120)
    init_t = None
    while not rospy.is_shutdown():
        with lock:
            n_rpe = len(D['rpe'])
        if init_t is None and n_rpe >= 10:
            rospy.ServiceProxy(srv_name, InitScale)(1.0)
            init_t = rospy.get_time() - T0
            print('[eval] MSF initialised at t=%.2f s from the latest VI-RPE pose' % init_t)
        if rospy.get_time() - T0 >= duration:
            break
        time.sleep(0.05)
    time.sleep(1.0)

    with lock:
        pf, rpe, msf, cmd = list(D['pf']), list(D['rpe']), list(D['msf']), list(D['cmd'])
        n_img, t_odom0 = D['img'], D['odom0']
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    ok = True
    print('[eval] ===================== VI-RPE synthetic sequence results =====================')
    print('[eval] images=%d  pf_mpe poses=%d  vi_rpe poses=%d  msf odometry=%d  goal commands=%d'
          % (n_img, len(pf), len(rpe), len(msf), len(cmd)))
    if t_odom0 is None or init_t is None or not pf or not msf:
        print('[demo] RESULT: FAIL (missing outputs: odom0=%s init=%s)' % (t_odom0, init_t))
        rospy.signal_shutdown('done'); return
    # Local frame as anchored by vi_rpe at the first master odometry (vi_rpe.cc masterOdometryCallback):
    # T_LM = T_L_C(last) * T_Mk_C(last)^-1 * T_M_Mk^-1, both 'last' poses still identity if no vision yet.
    T_LM0 = np.eye(4) if D.get('vision_before_odom0') else V.inv(V.T_M_MK)
    T_LW = T_LM0.dot(V.inv(V.master_pose(t_odom0)))
    print('[eval] Local frame L anchored at t=%.2f s (%s)' % (t_odom0, 'master frame' if D.get('vision_before_odom0')
                                                            else 'LED-marker frame: odometry arrived before vision'))

    def gt_mk_c(t):
        return V.inv(V.master_pose(t).dot(V.T_M_MK)).dot(V.slave_pose(t).dot(V.T_S_C))

    # --- PF-MPE (marker-based relative pose) ---
    rows = []
    for t, T in pf:
        G = gt_mk_c(t)
        rows.append((t, T[:3, 3] - G[:3, 3], V.rot_angle_deg(T[:3, :3], G[:3, :3]),
                     np.linalg.norm(G[:3, 3])))
    pe = [r[1] for r in rows if r[0] > settle]
    rot = np.array([r[2] for r in rows if r[0] > settle])
    rm, ax, mx = stats(pe)
    flips = int(np.sum(rot > 90))
    dist = np.mean([r[3] for r in rows])
    rate = float(len(pf)) / max(1, n_img)
    print('[eval] PF-MPE   (T_Mk_C, %d poses, %.0f%% of frames, mean range %.2f m): pos RMSE %.3f m '
          '[x %.3f y %.3f z %.3f], max %.3f m; rot RMSE %.2f deg; flipped(>90deg) %d'
          % (len(pf), 100 * rate, dist, rm, ax[0], ax[1], ax[2], mx, math.sqrt(np.mean(rot ** 2)), flips))
    if D['pf_ms']:
        print('[eval] pf_mpe processing time per frame (wall clock, CPU): mean %.2f ms, max %.2f ms'
              % (np.mean(D['pf_ms']), np.max(D['pf_ms'])))
    pf_rmse = rm
    ok &= rate > 0.8 and rm < 0.15

    # --- VI-RPE frame chaining output (camera in L) ---
    pe, rr = [], []
    for t, T in rpe:
        if t <= settle:
            continue
        G = T_LW.dot(V.slave_pose(t).dot(V.T_S_C))
        pe.append(T[:3, 3] - G[:3, 3]); rr.append(V.rot_angle_deg(T[:3, :3], G[:3, :3]))
    rm, ax, mx = stats(pe)
    print('[eval] VI-RPE   (T_L_C, %d poses): pos RMSE %.3f m [x %.3f y %.3f z %.3f], max %.3f m; rot RMSE %.2f deg'
          % (len(rpe), rm, ax[0], ax[1], ax[2], mx, math.sqrt(np.mean(np.array(rr) ** 2))))
    ok &= rm < 0.15

    # --- MSF fused slave pose (IMU + VI-RPE), relative to the master ---
    pe, rr, rel, csv = [], [], [], []
    for t, T in msf:
        G = T_LW.dot(V.slave_pose(t))
        e = T[:3, 3] - G[:3, 3]
        csv.append([t] + list(T[:3, 3]) + list(G[:3, 3]))
        if t <= init_t + settle:
            continue
        pe.append(e); rr.append(V.rot_angle_deg(T[:3, :3], G[:3, :3]))
        # slave pose expressed in the (moving) master frame, using the master odometry chain of vi_rpe
        T_LM = T_LW.dot(V.master_pose(t))
        rel.append(V.inv(T_LM).dot(T)[:3, 3] - V.inv(V.master_pose(t)).dot(V.slave_pose(t))[:3, 3])
    np.savetxt(os.path.join(out_dir, 'msf_vs_gt.csv'), np.array(csv), delimiter=',',
               header='t,est_x,est_y,est_z,gt_x,gt_y,gt_z (Local frame)', fmt='%.5f')
    rm, ax, mx = stats(pe)
    rrm, rax, rmx = stats(rel)
    rot_rmse = math.sqrt(np.mean(np.array(rr) ** 2))
    gap_err = [np.linalg.norm(p) for (t, _), p in zip([m for m in msf if m[0] > init_t + settle], pe) if 30.0 <= t < 31.5]
    print('[eval] VI-RPE+MSF (T_L_S at IMU rate, %d samples after t=%.1f s): pos RMSE %.3f m [x %.3f y %.3f z %.3f], '
          'max %.3f m; rot RMSE %.2f deg' % (len(pe), init_t + settle, rm, ax[0], ax[1], ax[2], mx, rot_rmse))
    print('[eval] Slave-in-master-frame position error: RMSE %.3f m [x %.3f y %.3f z %.3f], max %.3f m'
          % (rrm, rax[0], rax[1], rax[2], rmx))
    if gap_err:
        print('[eval] during the 1.5 s master-odometry dropout: mean error %.3f m, max %.3f m'
              % (np.mean(gap_err), np.max(gap_err)))
    ok &= rm < 0.15 and rot_rmse < 5.0

    # --- goal command (goal (5,0,-1.3,yaw 180) in the yaw-only master frame) ---
    if cmd:
        g = V.make_T([5.0, 0.0, -1.3], [0, 0, math.pi])
        ce = []
        for t, T in cmd:
            if t <= settle:
                continue
            Tm = T_LW.dot(V.master_pose(t))
            yaw = math.atan2(Tm[1, 0], Tm[0, 0])
            ce.append(T[:3, 3] - V.make_T(Tm[:3, 3], [0, 0, yaw]).dot(g)[:3, 3])
        if ce:
            print('[eval] goal command in L vs. ground-truth goal: RMSE %.3f m over %d commands' % (stats(ce)[0], len(ce)))
    print('[eval] paper (RA-L 2018, Sec. V-C/VI, real Mocap data, up to 5 m): relative error 2-15 cm (Fig. 8: within +-0.1 m)')
    print('[eval] outputs written to %s' % out_dir)
    print('[demo] RESULT: %s (pf_mpe RMSE %.3f m, VI-RPE+MSF RMSE %.3f m / %.2f deg)'
          % ('PASS' if ok else 'FAIL', pf_rmse, rm, rot_rmse))
    sys.stdout.flush()
    rospy.signal_shutdown('done')


if __name__ == '__main__':
    main()
