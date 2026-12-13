"""3-RRS ball-balancer kinematics (geometry taken from the CAD model).
World frame: robot centre, z up (same as the CAD assembly).
Leg k lies in a vertical plane through the z axis; its servo axis is d_k (horizontal),
its radial direction is e_k.  Leg A = +Y (90 deg), B = 210 deg, C = 330 deg.
"""
import numpy as np, pickle
from scipy.optimize import fsolve

G = pickle.load(open('/home/claude/work/kgeo.pkl', 'rb'))
SH_R, SH_Z = 40.0, -9.79              # servo axis in leg plane (r, z)
L1 = 45.0                             # crank (Link2) shaft -> pin
PIN0 = np.array([65.25, 27.45])
L2 = float(np.hypot(71.402 - PIN0[0], 101.19 - PIN0[1]))   # Link1 pin -> ball centre (74.0)
RB = 71.402                           # ball circle radius on platform
PHI0 = np.degrees(np.arctan2(PIN0[1] - SH_Z, PIN0[0] - SH_R))   # 55.86 deg neutral crank
LIM = (-60.0, 30.0)                   # crank travel from neutral free of collisions (CAD sweep)
ANG = np.radians([90.0, 210.0, 330.0])
E = np.stack([np.cos(ANG), np.sin(ANG), 0 * ANG], 1)       # radial
D = np.stack([np.sin(ANG), -np.cos(ANG), 0 * ANG], 1)      # servo axis (horizontal, tangential)
# platform-frame ball positions (z = 0 plane, centre at origin)
B_P = np.stack([RB * np.cos(ANG), RB * np.sin(ANG), 0 * ANG], 1)

def rot(roll, pitch, yaw=0.0):
    """roll about X, pitch about Y (deg). Returns R = Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = np.radians([roll, pitch, yaw])
    Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx

def balls(z, roll, pitch, x=0.0, y=0.0, yaw=0.0):
    R = rot(roll, pitch, yaw)
    return (R @ B_P.T).T + np.array([x, y, z])

def solve_parasitic(z, roll, pitch):
    """x, y, yaw that keep each ball in its leg plane (exact 3-RRS constraint)."""
    f = lambda q: [D[k] @ balls(z, roll, pitch, q[0], q[1], q[2])[k] for k in range(3)]
    q, info, ok, _ = fsolve(f, [0, 0, 0], full_output=True, xtol=1e-10)
    return q, bool(np.max(np.abs(f(q))) < 1e-6)

def leg_ik(r_b, z_b):
    """crank angle (deg, from horizontal, outward positive) for a ball at (r_b, z_b) in leg plane."""
    dr, dz = r_b - SH_R, z_b - SH_Z
    d = np.hypot(dr, dz)
    c = (L1 ** 2 + d ** 2 - L2 ** 2) / (2 * L1 * d)
    if abs(c) > 1: return np.nan
    return np.degrees(np.arctan2(dz, dr) - np.arccos(c))

def ik(z, roll, pitch, exact=True):
    if exact:
        (x, y, yaw), ok = solve_parasitic(z, roll, pitch)
        if not ok: return np.full(3, np.nan), (np.nan,) * 3
    else:
        x = y = yaw = 0.0
    Bw = balls(z, roll, pitch, x, y, yaw)
    phis = np.array([leg_ik(E[k] @ Bw[k], Bw[k][2]) for k in range(3)])
    return phis, (x, y, yaw)

def pin(k, phi):
    a = np.radians(phi)
    r, zz = SH_R + L1 * np.cos(a), SH_Z + L1 * np.sin(a)
    return E[k] * r + np.array([0, 0, zz])

def shaft(k):
    return E[k] * SH_R + np.array([0, 0, SH_Z])

def feasible(phis):
    dp = phis - PHI0
    return np.all(np.isfinite(phis)) and np.all(dp >= LIM[0]) and np.all(dp <= LIM[1])

def transmission_angle(k, phi, Bw):
    """angle between crank and Link1 (deg); near 0/180 = singular."""
    p = pin(k, phi); s = shaft(k)
    a = p - s; b = Bw[k] - p
    return np.degrees(np.arccos(np.clip(a @ b / np.linalg.norm(a) / np.linalg.norm(b), -1, 1)))

PHI_ABS = (PHI0 + LIM[0], PHI0 + LIM[1])   # absolute crank limits (deg) from the CAD collision sweep
Z0 = 82.0     # chosen neutral ball-centre height (max symmetric tilt), see zopt.py
TMIN = 20.0   # min crank-Link1 angle kept away from the straight (singular) position

def ok(z, r, p):
    ph, (x, y, yaw) = ik(z, r, p)
    if not np.all(np.isfinite(ph)): return False
    if np.any(ph < PHI_ABS[0]) or np.any(ph > PHI_ABS[1]): return False
    Bw = balls(z, r, p, x, y, yaw)
    for k in range(3):
        ta = transmission_angle(k, ph[k], Bw)
        if ta < TMIN or ta > 180 - TMIN: return False
    return True
