"""
Trajectory Optimization of a 3-DOF Planar Robot Arm
----------------------------------------------------
- Robot: 3 revolute joints, link lengths L1, L2, L3
- Decision variables: joint angles at N waypoints (direct transcription)
- Cost: smoothness (sum of squared joint accelerations) + small velocity term
- Constraints:
    * start configuration fixed
    * end-effector must reach the goal position at the final waypoint
    * every link must stay outside a circular obstacle
    * joint limits
- Output: trajectory_3dof.png (arm path in workspace + joint profiles)
"""

import numpy as np
import matplotlib.pyplot as plt
from scipy.optimize import minimize

# ------------------ Robot & problem setup ------------------
L = np.array([1.0, 0.8, 0.6])          # link lengths
N = 30                                  # number of waypoints
T = 3.0                                 # total time [s]
dt = T / (N - 1)

q_start = np.array([np.deg2rad(150), np.deg2rad(-30), np.deg2rad(-30)])
goal_xy = np.array([1.6, 0.6])          # desired end-effector position

obs_c = np.array([0.4, 1.4])            # obstacle centre
obs_r = 0.35                            # obstacle radius
safety = 0.05

q_min = np.deg2rad([-180, -150, -150])
q_max = np.deg2rad([180, 150, 150])


# ------------------ Kinematics ------------------
def fk_points(q):
    """Return positions of base, joint2, joint3, end-effector (4x2)."""
    a1 = q[0]
    a2 = q[0] + q[1]
    a3 = q[0] + q[1] + q[2]
    p0 = np.zeros(2)
    p1 = p0 + L[0] * np.array([np.cos(a1), np.sin(a1)])
    p2 = p1 + L[1] * np.array([np.cos(a2), np.sin(a2)])
    p3 = p2 + L[2] * np.array([np.cos(a3), np.sin(a3)])
    return np.vstack([p0, p1, p2, p3])


def seg_point_dist(a, b, p):
    """Minimum distance from point p to segment ab."""
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0)
    return np.linalg.norm(a + t * ab - p)


# ------------------ Optimization pieces ------------------
def unpack(x):
    return x.reshape(N, 3)


def cost(x):
    Q = unpack(x)
    vel = np.diff(Q, axis=0) / dt
    acc = np.diff(Q, n=2, axis=0) / dt**2
    return np.sum(acc**2) * dt + 0.1 * np.sum(vel**2) * dt


def start_con(x):
    return unpack(x)[0] - q_start


def goal_con(x):
    return fk_points(unpack(x)[-1])[-1] - goal_xy


def obstacle_con(x):
    """>= 0 when every link of every waypoint is clear of the obstacle."""
    Q = unpack(x)
    out = []
    for q in Q:
        P = fk_points(q)
        for i in range(3):
            out.append(seg_point_dist(P[i], P[i + 1], obs_c) - (obs_r + safety))
    return np.array(out)


# Initial guess: linear interpolation toward an IK-ish guess for the goal
q_goal_guess = np.array([np.deg2rad(40), np.deg2rad(-40), np.deg2rad(-20)])
x0 = np.linspace(q_start, q_goal_guess, N).flatten()

constraints = [
    {"type": "eq", "fun": start_con},
    {"type": "eq", "fun": goal_con},
    {"type": "ineq", "fun": obstacle_con},
]
bounds = [(q_min[j], q_max[j]) for _ in range(N) for j in range(3)]

print("Optimizing trajectory...")
res = minimize(cost, x0, method="SLSQP", bounds=bounds,
               constraints=constraints,
               options={"maxiter": 500, "ftol": 1e-6, "disp": True})

Q = unpack(res.x)
t = np.linspace(0, T, N)
ee_path = np.array([fk_points(q)[-1] for q in Q])
print(f"Success: {res.success} | Final cost: {res.fun:.4f}")
print(f"Final EE position: {ee_path[-1]}  (goal {goal_xy})")


# ------------------ Plotting ------------------
fig = plt.figure(figsize=(15, 6))

# Workspace view
ax = fig.add_subplot(1, 2, 1)
ax.add_patch(plt.Circle(obs_c, obs_r, color="tomato", alpha=0.6, label="Obstacle"))
cmap = plt.cm.viridis
for k in range(0, N, 3):
    P = fk_points(Q[k])
    ax.plot(P[:, 0], P[:, 1], "-o", color=cmap(k / (N - 1)),
            lw=2, ms=4, alpha=0.75)
P = fk_points(Q[-1])
ax.plot(P[:, 0], P[:, 1], "-o", color=cmap(1.0), lw=3, ms=5)
ax.plot(ee_path[:, 0], ee_path[:, 1], "k--", lw=2, label="End-effector path")
ax.plot(*ee_path[0], "gs", ms=10, label="Start")
ax.plot(*goal_xy, "r*", ms=16, label="Goal")
ax.plot(0, 0, "ks", ms=12)
ax.set_aspect("equal")
ax.set_xlim(-2.6, 2.7)
ax.set_ylim(-1.0, 2.7)
ax.grid(alpha=0.3)
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")
ax.set_title("3-DOF Arm: Optimized Trajectory (colour = time)")
ax.legend(loc="upper right", fontsize=8)
sm = plt.cm.ScalarMappable(cmap=cmap, norm=plt.Normalize(0, T))
fig.colorbar(sm, ax=ax, label="time [s]")

# Joint profiles
vel = np.gradient(Q, dt, axis=0)
ax2 = fig.add_subplot(2, 2, 2)
ax3 = fig.add_subplot(2, 2, 4)
for j in range(3):
    ax2.plot(t, np.rad2deg(Q[:, j]), lw=2, label=f"q{j+1}")
    ax3.plot(t, np.rad2deg(vel[:, j]), lw=2, label=f"dq{j+1}")
ax2.set_ylabel("Angle [deg]")
ax2.set_title("Joint Angles")
ax2.grid(alpha=0.3)
ax2.legend()
ax3.set_xlabel("Time [s]")
ax3.set_ylabel("Velocity [deg/s]")
ax3.set_title("Joint Velocities")
ax3.grid(alpha=0.3)
ax3.legend()

plt.tight_layout()
plt.savefig("trajectory_3dof.png", dpi=150)
print("Saved: trajectory_3dof.png")
plt.show()
