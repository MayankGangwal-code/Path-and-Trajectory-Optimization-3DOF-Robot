
# 3-DOF Robotic Arm Path Planning and Trajectory Optimization

## Overview

This project implements trajectory optimization for a 3-DOF planar robotic manipulator with three revolute joints.

The objective is to generate a smooth joint-space trajectory that moves the robot from a predefined starting configuration to a desired end-effector position while avoiding a circular obstacle and respecting joint-angle limits.

The optimization is implemented in Python using numerical optimization techniques.

## Objectives

- Model a 3-DOF planar robotic arm.
- Calculate joint and end-effector positions using forward kinematics.
- Generate a trajectory across multiple waypoints.
- Minimize joint acceleration and velocity to obtain a smooth trajectory.
- Maintain clearance between the robot links and a circular obstacle.
- Enforce joint limits and the required end-effector goal position.
- Visualize the optimized robot motion and joint profiles.

## Technologies Used

- Python
- NumPy – Numerical computations and array operations.
- SciPy – Constrained optimization using SLSQP.
- Matplotlib – Robot trajectory and joint-profile visualization.

## Robot Configuration

The simulation uses a planar robotic arm with:

- 3 revolute joints.
- Link lengths: 1.0 m, 0.8 m and 0.6 m.
- 30 trajectory waypoints.
- Total trajectory duration: 3 seconds.
- A predefined starting joint configuration.
- A target end-effector position.
- A circular obstacle with an additional safety clearance.

## Methodology

### 1. Forward Kinematics

Forward kinematics calculates the Cartesian positions of the robot joints and end-effector from the three joint angles.

### 2. Trajectory Representation

The optimization variables are the joint angles at 30 discrete waypoints.

### 3. Objective Function

The cost function minimizes squared joint accelerations, with an additional weighted joint-velocity penalty.

This encourages a smooth trajectory.

### 4. Constraints

The optimization considers:

- Fixed initial joint configuration.
- Desired final end-effector position.
- Obstacle avoidance for all three robot links at every waypoint.
- Joint-angle limits.

### 5. Numerical Optimization

The constrained optimization problem is solved using the SLSQP method available in `scipy.optimize.minimize`.

## Project Structure

```text
Path-and-Trajectory-Optimization-3DOF-Robot/
│
├── Main Algo Code.py
├── trajectory_3dof_Output.png
└── README.md
```

## Installation

Install the required Python libraries:

```bash
pip install numpy scipy matplotlib
```

## How to Run

1. Clone the repository:

```bash
git clone https://github.com/MayankGangwal-code/Path-and-Trajectory-Optimization-3DOF-Robot.git
```

2. Navigate into the project directory:

```bash
cd Path-and-Trajectory-Optimization-3DOF-Robot
```

3. Run the Python script:

```bash
python "Main Algo Code.py"
```

The program performs trajectory optimization, prints the optimization status and final end-effector position, and generates visualization plots.

## Output and Visualization

The simulation generates visualizations showing:

- The robot arm at different trajectory waypoints.
- The end-effector path from start to goal.
- The circular obstacle and safety clearance.
- Joint-angle profiles over time.
- Joint-velocity profiles over time.

The generated plot is saved as:

`trajectory_3dof.png`

## Applications

The concepts demonstrated in this project are relevant to:

- Robotic manipulators.
- Industrial robot motion planning.
- Collision avoidance.
- Robot trajectory generation.
- Numerical optimization and control.

## Future Improvements

- Incorporate dynamic constraints such as torque and actuator limits.
- Compare multiple trajectory optimization methods.
- Extend the simulation to more complex obstacle environments.
- Implement real-time trajectory planning.
- Validate trajectories using a physical robotic manipulator.

## Author

**Mayank Gangwal**

GitHub: [MayankGangwal-code](https://github.com/MayankGangwal-code)
