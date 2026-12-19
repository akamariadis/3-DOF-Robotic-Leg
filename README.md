# 3-DOF Robotic Leg — Kinematic Analysis & Simulation

![MATLAB](https://img.shields.io/badge/MATLAB-R2023b%2B-0076A8?logo=mathworks&logoColor=white)
![LaTeX](https://img.shields.io/badge/Report-LaTeX-008080?logo=latex&logoColor=white)
![Course](https://img.shields.io/badge/NTUA%20ECE-Robotics%20I-1B365D)

Full kinematic modeling, singularity analysis, workspace trajectory planning, and MATLAB simulation of a **3-DOF rotational robotic mechanism** representing a single leg of a quadruped robot.

Developed for the course **"Robotics I: Analysis, Control, and Laboratory"** (Academic Year 2026–2027), School of Electrical and Computer Engineering, National Technical University of Athens (NTUA).

---

## 🎥 3D Kinematic Simulation

<!-- Tip: Drag and drop robot_leg_animation.mp4 directly into GitHub's README editor to auto-embed a playable video, or replace the path below with a .gif -->
> 🎬 **[Watch the 3D Animation (`robot_leg_animation.mp4`)](media/robot_leg_animation.mp4)**

The end-effector $O_E$ tracks a periodic ($T = 4\text{ s}$), $C^1$-smooth rectilinear trajectory between $P_A$ and $P_B$ on a horizontal plane ($z = -h$), staying strictly within the workspace and away from singularities.

---

## 📁 Repository Structure

```text
├── code/
│   ├── robot_leg_sim.m          # Full simulation, verification checks & 300 DPI plots
│   └── robot_leg_animation.m    # Standalone 3D animation & MP4 video exporter
├── media/
│   ├── robot_leg_animation.mp4  # Exported real-time 3D animation (25 FPS)
│   ├── fig_end_effector.png     # End-effector position & linear velocity profiles
│   ├── fig_joints.png           # Joint angles & angular velocities
│   ├── fig_motion_3d.png        # Stroboscopic 3D kinematic chain diagram (PA -> PB)
│   └── fig_verification.png     # det(Jv) & analytical vs. numerical velocity error
├── report/
│   └── robotics_report.pdf      # Complete technical report (in Greek)
└── README.md
