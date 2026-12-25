# AR4-MK5 6-DOF Robotic Arm — CATIA V5 CAD, DMU Kinematics & MATLAB Simulation

Complete 3D mechanical design, assembly verification, DMU Kinematics simulation, and MATLAB/Simulink kinematic modeling of the **AR4-MK5 6-DOF Robotic Arm** (based on Annin Robotics' open-source AR4-MK5 platform).

---

## DMU Kinematics Animation (CATIA V5)



https://github.com/user-attachments/assets/0833bc10-2e59-4079-a963-3c5038e0c638



> *(Click the video above or open [`AR4_MK5_DMU_Kinematics.mp4`](AR4_MK5_DMU_Kinematics.mp4) to watch the 6-DOF CATIA V5 DMU Kinematics simulation.)*

---

## CATIA V5 Assembly Showcase

| Full 6-DOF Zero-Pose (`AR4_MK5_MAIN`) | J1 Base & J2 Shoulder Drive | J4/J5/J6 Forearm & Wrist Internals |
| :---: | :---: | :---: |
| ![Full Assembly](catia_full_assembly.jpg) | ![J1-J2 Shoulder](catia_j1_j2_shoulder.jpg) | ![J4-J6 Wrist](catia_j4_j5_j6_wrist.jpg) |

---

## Project Architecture & Mechanical Scope

- **60+ total components** structured into **7 rigid CATIA V5 sub-assemblies** connected by **6 revolute joints (`J1`–`J6`)**
- **30+ custom parts** modeled natively in CATIA V5 Part Design (all 26 structural components + functional spacers, bearing covers, and timing hubs)
- **25+ COTS components** integrated from supplier CAD (Stepperonline geared stepper & linear motors, McMaster-Carr tapered/needle roller bearings, axial thrust stacks, timing pulleys, and guide rods)
- **Zero-overconstraint assembly tree** verified via CATIA V5 Degrees-of-Freedom analysis, Clash Analysis, and DMU Kinematics across all 6 joint limits

![Master CATIA Product Tree](fig00_master_tree.png)

---

## Standard Denavit-Hartenberg (DH) Parameters & Joint Limits

| Joint | Sub-Assembly Link | $\theta_i$ (deg) | $\alpha_i$ (deg) | $d_i$ (mm) | $a_i$ (mm) | Travel Limits |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| **J1** | `01_LINK1_TURRET` | $q_1 + 0^\circ$ | $-90^\circ$ | `169.77`* | `64.20` | `-170°` to `+170°` |
| **J2** | `02_LINK2_UPPER_ARM` | $q_2 - 90^\circ$ | $0^\circ$ | `0.00` | `305.00` | `-42°` to `+90°` |
| **J3** | `03_LINK3_ELBOW` | $q_3 + 180^\circ$ | $+90^\circ$ | `0.00` | `0.00` | `-89°` to `+52°` |
| **J4** | `04_LINK4_FOREARM` | $q_4 + 0^\circ$ | $-90^\circ$ | `222.63` | `0.00` | `-165°` to `+165°` |
| **J5** | `05_LINK5_WRIST_PITCH` | $q_5 + 0^\circ$ | $+90^\circ$ | `0.00` | `0.00` | `-105°` to `+105°` |
| **J6** | `06_LINK6_TOOL_FLANGE` | $q_6 + 0^\circ$ | $0^\circ$ | `41.00` | `0.00` | `-155°` to `+155°` |

*\*`d1 = 169.77 mm` includes the `18.00 mm` J1 Base Enclosure Front (`151.77 mm` from bottom of Part #01 J1 Base Plate).*

| Exploded 6-DOF Architecture | Zero-Pose DH Kinematic Stackup |
| :---: | :---: |
| ![Exploded Master](fig08_AR4_MK5_MAIN_exploded.png) | ![Assembled Master](fig08_AR4_MK5_MAIN_assembled.png) |

---

## Key Documentation & Scripts

- [`AR4_MK5_Visual_Assembly_Guide.pdf`](AR4_MK5_Visual_Assembly_Guide.pdf) — 8-chapter 300 DPI CATIA V5 visual assembly guide
- [`AR4_MK5_Extracted_Dimensions.md`](AR4_MK5_Extracted_Dimensions.md) — Complete STL metrology, datums & assembly traps
- [`ar4_assembly_kinematics.py`](ar4_assembly_kinematics.py) / [`ar4_3d_renderer.py`](ar4_3d_renderer.py) / [`generate_visual_assembly_guide.py`](generate_visual_assembly_guide.py) — Python 3D kinematics, 300 DPI CAD renderer & guide generator

---

## Roadmap

- [x] **Part 1 — Mechanical CAD & DMU Kinematics (CATIA V5):** Full 30+ custom parts modeling, COTS integration, clash-free assembly, DMU Kinematics simulation, and 300 DPI visual assembly documentation.
- [ ] **Part 2 — Kinematics & Control (MATLAB / Simulink):** `rigidBodyTree` digital twin, forward/inverse kinematics verification, 3D reachable workspace cloud, and smooth trajectory planning.

---

## Credits

Original open-source mechanical architecture and specifications by **Annin Robotics (AR4-MK5)**. All CATIA V5 native part models, assembly architecture, metrology documentation, and simulation scripts in this repository were independently created by **Younes Dinne**.
