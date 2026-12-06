#!/usr/bin/env python3
"""Compare calibrations from run_demo.sh with the ground truth hard-coded in
src/simulate3d.cpp / src/simulate_ground.cpp:
  R = Rz(-pi/2) Ry(1/12) Rx(-3pi/4),  t = (0.5, 0.1, 1.0),  camera trajectory scale 0.5
Translations x,y (calibrate) and z (ground_calib) come out in the units of the scale-ambiguous
camera (x0.5); the estimated scale s (~2) maps them to metric, so metric t = s * (x, y, z).
Failed trials (calibrate abort) are stored as NaN and counted.
Errors: metric translation norm [cm], rotation angle of R_gt^T R_est [deg], scale relative error [%]."""
import sys
import numpy as np


def rz(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def ry(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rx(a):
    c, s = np.cos(a), np.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


GT = dict(x=0.5, y=0.1, z=1.0, yaw=-np.pi / 2, pitch=1.0 / 12, roll=-3 * np.pi / 4, scale=0.5)
R_GT = rz(GT['yaw']) @ ry(GT['pitch']) @ rx(GT['roll'])
t_GT = np.array([GT['x'], GT['y'], GT['z']])

data = np.loadtxt(sys.argv[1], ndmin=2)
print("\n[demo] ground truth: x=%.3f y=%.3f z=%.3f yaw=%.4f pitch=%.4f roll=%.4f scale=%.3f"
      % tuple(GT[k] for k in ['x', 'y', 'z', 'yaw', 'pitch', 'roll', 'scale']))
# the scale returned may be s or 1/s depending on convention: pick the matching one
ok_rows = data[~np.isnan(data).any(axis=1)]
inv = np.median(np.abs(ok_rows[:, 7] - 1.0 / GT['scale'])) < np.median(np.abs(ok_rows[:, 7] - GT['scale']))
s_gt = 1.0 / GT['scale'] if inv else GT['scale']
print("[demo] scale convention: estimated scale compared with %.3f" % s_gt)
print("%5s %6s %4s | %-62s | %8s %8s %8s" % ("noise", "ok", "fail", "median estimate  x y z [m]  yaw pitch roll [rad]  scale",
                                         "t_err cm", "R_err deg", "s_err %"))
ok = True
for n in np.unique(data[:, 0]):
    d_all = data[data[:, 0] == n][:, 1:]
    d = d_all[~np.isnan(d_all).any(axis=1)]
    nfail = len(d_all) - len(d)
    te, re, se = [], [], []
    for x, y, z, yaw, pitch, roll, s in d:
        R = rz(yaw) @ ry(pitch) @ rx(roll)
        t = np.array([x, y, z]) * (s if inv else 1.0 / s)
        te.append(100 * np.linalg.norm(t - t_GT))
        re.append(np.degrees(np.arccos(np.clip((np.trace(R_GT.T @ R) - 1) / 2, -1, 1))))
        se.append(100 * abs(s - s_gt) / s_gt)
    med = np.median(d, axis=0)
    print("%5g %6d %4d | %s | %8.2f %8.2f %8.2f   (median; mean %.2f / %.2f / %.2f)"
          % (n, len(d), nfail, " ".join("%7.3f" % v for v in med), np.median(te), np.median(re), np.median(se),
             np.mean(te), np.mean(re), np.mean(se)))
    if n == data[0, 0] and not (len(d) >= 0.8 * len(d_all) and np.median(te) < 5 and np.median(re) < 2 and np.median(se) < 5):
        ok = False
print("[demo] PASS criterion: lowest noise level >= 80 % trials succeed and median errors < 5 cm, < 2 deg, < 5 % scale")
print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
sys.exit(0 if ok else 1)
