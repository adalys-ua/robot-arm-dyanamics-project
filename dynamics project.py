"""
Planar 3-link robotic arm: shoulder -> elbow -> wrist -> tip.
Computes position, velocity, acceleration of each point using the
relative-motion equations (v_B = v_A + w x r, a_B = a_A + alpha x r - w^2 r)
and animates the motion.

Edit the numbers in the SETTINGS section to match your CAD model.
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

# ---------------- SETTINGS (mm, rad, s) ----------------
L1, L2, L3 = 80.0, 80.0, 50.0        # lower arm, upper arm, hand
T, FPS = 6.0, 30                      # duration (s), frames per second

# Joint angles (each relative to the previous link) and their derivatives.
# Smooth sinusoidal motion so velocity/acceleration are known analytically.
#   theta = theta0 + A*sin(w*t)
th0 = np.radians([50, -70, 30])       # starting angles
A   = np.radians([25,  40, 35])       # swing amplitudes
W   = 2*np.pi/np.array([6.0, 3.0, 2.0])  # angular frequencies (rad/s)

def joints(t):
    th    = th0 + A*np.sin(W*t)
    thd   = A*W*np.cos(W*t)
    thdd  = -A*W**2*np.sin(W*t)
    return th, thd, thdd

def kinematics(t):
    th, thd, thdd = joints(t)
    # absolute link angles, angular velocities, angular accelerations
    phi  = np.cumsum(th)
    w    = np.cumsum(thd)
    alph = np.cumsum(thdd)
    L = np.array([L1, L2, L3])
    # unit vectors along each link and perpendicular (z x e)
    e = np.stack([np.cos(phi), np.sin(phi)], axis=1)
    n = np.stack([-np.sin(phi), np.cos(phi)], axis=1)
    # relative vectors r_i (from joint i to joint i+1)
    r = L[:, None]*e
    # relative velocity/acceleration of each link end w.r.t. its start
    v_rel = (L*w)[:, None]*n                              # w x r
    a_rel = (L*alph)[:, None]*n - (L*w**2)[:, None]*e     # alpha x r - w^2 r
    # chain them: pos/vel/acc of shoulder(0), elbow, wrist, tip
    pos = np.vstack([[0, 0], np.cumsum(r, axis=0)])
    vel = np.vstack([[0, 0], np.cumsum(v_rel, axis=0)])
    acc = np.vstack([[0, 0], np.cumsum(a_rel, axis=0)])
    return pos, vel, acc

# ---------------- run simulation ----------------
t = np.arange(0, T, 1/FPS)
P, V, Acc = [], [], []
for ti in t:
    p, v, a = kinematics(ti)
    P.append(p); V.append(v); Acc.append(a)
P, V, Acc = np.array(P), np.array(V), np.array(Acc)

# sanity check: numerically differentiate tip position and compare
dt = 1e-5
num_v = (kinematics(1.0+dt)[0][3] - kinematics(1.0-dt)[0][3])/(2*dt)
print("Tip velocity at t=1s  analytic:", kinematics(1.0)[1][3], " numeric:", num_v)

# ---------------- plots ----------------
names = ["Shoulder", "Elbow", "Wrist", "Tip"]
fig, ax = plt.subplots(1, 3, figsize=(14, 4))
ax[0].plot(P[:, 3, 0], P[:, 3, 1]); ax[0].set_title("Tip path (mm)"); ax[0].axis("equal")
for i in (1, 2, 3):
    ax[1].plot(t, np.hypot(*V[:, i].T), label=names[i])
    ax[2].plot(t, np.hypot(*Acc[:, i].T), label=names[i])
ax[1].set_title("Speed (mm/s)"); ax[2].set_title("Acceleration magnitude (mm/s²)")
for a_ in ax[1:]: a_.set_xlabel("t (s)"); a_.legend()
plt.tight_layout(); plt.savefig("plots.png", dpi=150); plt.close()

# ---------------- animation ----------------
fig, ax = plt.subplots(figsize=(5, 5))
R = L1 + L2 + L3
ax.set_xlim(-R, R); ax.set_ylim(-R*0.3, R*1.1); ax.set_aspect("equal"); ax.grid(alpha=.3)
ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
line, = ax.plot([], [], "o-", lw=5, ms=9, color="steelblue")
trail, = ax.plot([], [], "-", lw=1, color="tomato")
txt = ax.text(0.02, 0.95, "", transform=ax.transAxes, va="top")

def update(k):
    line.set_data(P[k, :, 0], P[k, :, 1])
    trail.set_data(P[:k+1, 3, 0], P[:k+1, 3, 1])
    txt.set_text(f"t = {t[k]:.2f} s   |v_tip| = {np.hypot(*V[k, 3]):.0f} mm/s")
    return line, trail, txt

FuncAnimation(fig, update, frames=len(t), blit=True).save(
    "arm_animation.gif", writer=PillowWriter(fps=FPS))
print("Saved arm_animation.gif and plots.png")