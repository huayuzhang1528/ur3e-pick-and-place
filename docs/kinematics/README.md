# Kinematics of the UR3e

Everything in this document is reproducible with the `ur3e_kinematics` package
(see [How to reproduce](#how-to-reproduce)). All numbers below are copied from the files in
`docs/kinematics/data/`; all figures are in `docs/kinematics/figures/`.

**Reused code.** The DH table, `fk()` and a numerical single-pose `ik()` come from
Rishi Mehta's UR3e curve-tracer example [1] and are used unchanged. **The IK used for
trajectories is written for this project**: a resolved-rate (Jacobian) IK with the analytic geometric
Jacobian at the Hand-E TCP and closed-loop error correction (Section 5.1). The package also
adds frame assignment with joint rotation directions, an independent URDF-based FK,
geometric and in-simulation validation, a workspace study, and IK safety helpers
(`wrap`, `within_limits`, `ik_checked`, `azimuth_seed`).

---

## 1. Robot type, DOF and dimensions

| Item | Value |
|---|---|
| Robot | Universal Robots UR3e, 6-axis serial collaborative arm |
| Joint types | 6 revolute (R-R-R-R-R-R) |
| Structure | shoulder (pan + lift), elbow, 3-axis non-spherical wrist (consecutive wrist axes are offset by d5, d6) |
| Link lengths | upper arm a2 = 243.55 mm, forearm a3 = 213.20 mm |
| Offsets | base height d1 = 151.85 mm, d4 = 131.05 mm, d5 = 85.35 mm, d6 = 92.10 mm (to tool flange) |
| Joint limits (URDF) | ±360° for all joints except elbow ±180° |
| Datasheet reach / payload | 500 mm / 3 kg |
| End effector | Robotiq Hand-E parallel gripper, TCP 156.5 mm from the flange |

## 2. Frame assignment

Frames follow the **standard (distal) Denavit-Hartenberg convention**: `z_i` is the axis of
joint `i+1`, `x_i` is the common normal from `z_{i-1}` to `z_i`, and `y_i` completes a
right-handed frame.

* Frame {0} is the ROS-Industrial frame **`base`** (UR controller "Base" coordinates).
  Note that ROS also has **`base_link`**, which is `base` rotated **180° about z**. Mixing the
  two flips the sign of x and y. Every target pose in this project is expressed in `base`.
* Frame {6} is at the tool flange. It coincides exactly with URDF `wrist_3_link` and has the
  same pose as `tool0` (verified numerically, error 0).

![DH frames at q = 0](figures/frame_assignment_zero.png)
![DH frames at HOME](figures/frame_assignment_home.png)

**Joint rotation directions.** Joint *i* turns about `z_{i-1}`. A positive `q_i` is a
counter-clockwise rotation when looking down `z_{i-1}` towards the joint (right-hand rule).
The figure shows every joint axis and its positive direction at q = 0: q1 about the vertical
base axis, q2, q3 and q4 about three parallel horizontal axes (shoulder, elbow, wrist 1),
q5 about a vertical axis at q = 0, and q6 about the flange axis.

![Joint rotation directions](figures/joint_rotations.png)

**Check against the URDF used by Gazebo** (`data/dh_vs_urdf_frames.csv`). For every DH
frame *i*, the URDF link driven by joint *i+1* has the **same z-axis line** (off-axis
distance < 1e-7 mm). The two frames differ only by a shift along z equal to `d_{i+1}`
(151.85, 0, 0, 131.05, 85.35, 92.10 mm) and by a rotation about z equal to `q_{i+1}`.
That is exactly the `Rot_z(θ) Trans_z(d)` part of one DH step, so the DH frames and the
manufacturer's URDF describe the same geometry.

## 3. D-H parameters

| i | θᵢ | dᵢ [m] | aᵢ [m] | αᵢ [deg] | URDF joint |
|---|---|---|---|---|---|
| 1 | q1 | 0.15185 | 0 | +90 | `shoulder_pan_joint` |
| 2 | q2 | 0 | -0.24355 | 0 | `shoulder_lift_joint` |
| 3 | q3 | 0 | -0.21320 | 0 | `elbow_joint` |
| 4 | q4 | 0.13105 | 0 | +90 | `wrist_1_joint` |
| 5 | q5 | 0.08535 | 0 | -90 | `wrist_2_joint` |
| 6 | q6 | 0.09210 | 0 | 0 | `wrist_3_joint` |

The values match UR's published UR3e parameters [2] and the `ur_description` calibration
file used in the simulation [3]. The negative `a2`, `a3` are UR's convention: with
`base` x pointing backwards, the arm at q = 0 stretches along -x (see figure above).

## 4. Forward kinematics

Each joint contributes

```
A_i = Rot_z(θ_i) · Trans_z(d_i) · Trans_x(a_i) · Rot_x(α_i)

      [ cθ  -sθ·cα   sθ·sα   a·cθ ]
    = [ sθ   cθ·cα  -cθ·sα   a·sθ ]
      [ 0    sα      cα      d    ]
      [ 0    0       0       1    ]
```

and the tool pose is `T_0^6 = A_1 A_2 A_3 A_4 A_5 A_6`. The six numeric `A_i` matrices are
written out in LaTeX in `data/dh_matrices.md`.

Example values (`data/fk_validation_named.csv`):

| Pose | q [deg] | tool position in `base` [m] |
|---|---|---|
| zero | [0, 0, 0, 0, 0, 0] | (-0.45675, -0.22315, 0.06650) |
| HOME (tool down) | [0, -90, 90, -90, -90, 0] | (-0.29867, -0.13112, 0.30323) |
| upright | [0, -90, 0, -90, 0, 0] | (0, -0.22315, 0.69395) |

The upright pose is a quick hand check: the arm points straight up, so
z = d1 - a2 - a3 + d5 = 0.15185 + 0.24355 + 0.21320 + 0.08535 = 0.69395 m, and
y = -(d4 + d6) = -0.22315 m. Both match the FK result.

### 4.1 Tool offset: Robotiq Hand-E

The gripper is rigidly bolted to the flange, so its grasp point (TCP, midway between the
fingertips) is one constant transform after `tool0`:

$$T^{0}_{\mathrm{TCP}}(q) = T^{0}_{6}(q)\,T^{6}_{\mathrm{TCP}},\qquad
T^{6}_{\mathrm{TCP}} = \mathrm{Trans}_z(0.1565\ \mathrm{m})$$

| Part | Length along tool z |
|---|---|
| UR coupling (GRP-CPL-062) | 11.0 mm |
| Gripper body | 99.0 mm |
| Body top to TCP between fingertips | 46.5 mm |
| **tool0 → TCP** | **156.5 mm** (no rotation) |

Source: Hand-E ROS 2 description [8]; cross-checked with the Robotiq Hand-E manual [9]
(body height 100.5 mm without fingertips, stroke 0–50 mm, mass 1.07 kg with coupling).
For IK the TCP goal is converted to a flange goal, $T^{0}_{6} = T^{0}_{\mathrm{TCP}}\,(T^{6}_{\mathrm{TCP}})^{-1}$,
and solved as before (`ik_tcp_checked()`); in the HOME pose the TCP is 156.5 mm below the flange.

## 5. Inverse kinematics

### 5.1 Own IK: Jacobian (resolved-rate) method

**The Jacobian.** All joints are revolute, so column *i* of the geometric Jacobian is built
from the DH frames ($z_{i-1}$, $o_{i-1}$ from $T^0_{i-1}$) and the tool point $o_e$:

$$J_i = \begin{bmatrix} z_{i-1} \times (o_e - o_{i-1}) \\ z_{i-1} \end{bmatrix},\qquad
\begin{bmatrix} v \\ \omega \end{bmatrix} = J(q)\,\dot q .$$

The tool point is the Hand-E TCP, so the gripper itself follows the path. At HOME
($q = [0, -90, 90, -90, -90, 0]°$, rounded to 1.57 rad as in [1]):

$$J_{TCP}(HOME) = \begin{bmatrix}
  0.1312 &   0.0051 &   0.2487 &   0.2487 &   0.0000 &   0.0000 \\
 -0.2985 &   0.0000 &   0.0000 &   0.0000 &  -0.2486 &   0.0000 \\
  0.0000 &  -0.2985 &  -0.2984 &  -0.0852 &   0.0002 &   0.0000 \\
  0.0000 &   0.0000 &   0.0000 &   0.0000 &  -1.0000 &   0.0008 \\
  0.0000 &  -1.0000 &  -1.0000 &  -1.0000 &   0.0000 &  -0.0008 \\
  1.0000 &   0.0000 &   0.0000 &   0.0000 &  -0.0008 &  -1.0000
\end{bmatrix}$$

with cond(J) = 15.1, far from singular. The analytic Jacobian agrees with finite
differences of the FK to **3.5e-8** over 500 random configurations
(`data/jacobian.md`, also the flange Jacobian).

**From a path to joint angles.**

1. Choose the TCP path $x_d(t)$ and orientation $R_d(t)$; differentiate it analytically to
   get the required tool velocity $\dot x_d(t) = [v_d;\ \omega_d]$.
2. Map it to joint velocities: $\dot q = J^{-1}(q)\,(\dot x_d + K e)$, where
   $e = [p_d - p;\ \tfrac12 \sum_k x_k \times x_{k,d}]$ is the current pose error.
   With $K = 0$ this is pure open-loop integration; $K = 5\ \mathrm{s^{-1}}$ (closed-loop IK, CLIK)
   pulls the tool back to the path and removes the drift of numerical integration.
3. Integrate: $q_{k+1} = q_k + \dot q_k\,\Delta t$ with $\Delta t = 0.01$ s (100 Hz).

$J^{-1}$ is computed as the damped pseudo-inverse $J^T(JJ^T + \lambda^2 I)^{-1}$ with
$\lambda = 10^{-3}$, which equals $J^{-1}$ away from singularities and stays bounded near them.
Implementation: `geometric_jacobian_tcp()` and `resolved_rate_ik()` in `kinematics.py`.

### 5.2 Single-pose IK (reused from [1])

For one target pose without a path (e.g. jumping to an approach pose), the numerical
solver of [1] is used. It solves by **damped least squares** (DLS):

1. Pose error `e = [p_goal - p ; ½ Σ_k x_k × x_k,goal]`, where `x_k` are the columns of R.
   The rotation part is a small-angle rotation vector.
2. Jacobian `J` by finite differences (Δq = 1e-6 rad on each joint).
3. Update `Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e` with λ = 0.01, repeated until |e| < 1e-6 (at most 100 steps).

DLS is a Newton step on the pose error. The damping λ keeps the step bounded near
singularities, where `J⁻¹` would blow up. The solver is seeded with the previous solution,
which keeps consecutive trajectory points on the same configuration branch.
An analytic UR solution would give up to 8 solutions per pose. The numerical method
returns one, namely the branch closest to the seed.

**Additions for safe use.** Validation (Section 7) showed that the original
`ik()` can return angles outside the joint limits (e.g. q3 = 428°) and that it returns
silently when it fails. `ik_checked()` therefore wraps angles to [-180°, 180°), which does
not change the pose, checks convergence and joint limits, and returns an `ok` flag.
`azimuth_seed(p)` starts the solver from HOME with the base joint already turned
towards the target. **Callers should use `ik_checked(T, azimuth_seed(p))` and never send
a solution with `ok == False` to the robot.**

## 6. FK validation

**Geometric validation, 4 configurations.** In configurations where every link is
horizontal or vertical, the tool position follows from the link lengths alone. Each is
derived by hand and compared with the final transformation matrix $T^0_6$
(full matrices in `data/fk_geometric_validation.md`):

| Configuration, q [deg] | Hand derivation | p from $T^0_6$ [m] | Difference |
|---|---|---|---|
| zero, [0, 0, 0, 0, 0, 0] | x = a2 + a3, y = -(d4 + d6), z = d1 - d5 | [-0.45675, -0.22315, 0.0665] | 0 |
| upright, [0, -90, 0, -90, 0, 0] | x = 0, y = -(d4 + d6), z = d1 - a2 - a3 + d5 | [0, -0.22315, 0.69395] | 7e-14 mm |
| L-shape, tool down, [0, -90, 90, -90, -90, 0] | x = a3 - d5, y = -d4, z = d1 - a2 - d6 | [-0.29855, -0.13105, 0.3033] | 6e-14 mm |
| base +90, [90, 0, 0, 0, 0, 0] | x = d4 + d6, y = a2 + a3, z = d1 - d5 | [0.22315, -0.45675, 0.0665] | 6e-14 mm |

The tool z-axis from $T^0_6$ also points where the drawing says: -y, -y, -z (down), +x.

![FK geometric validation](figures/fk_geometric_validation.png)

**Numerical validation against two independent references:**

1. **URDF tree FK** (`urdf_fk.py`). It walks the manufacturer URDF joint by joint,
   `T = T_origin(xyz, rpy) · Rot(axis, q)`, as robot_state_publisher/tf2 do, without using
   the DH table.
2. **Gazebo physics** (`gazebo_validation.py`). The arm is moved in the running simulation.
   The script reads the measured joint angles, and also the pose of `wrist_3_link` reported
   by the Gazebo physics engine (`/world/…/pose/info`). It was run in the `ENME480_mrc`
   container [4]; `enpm662_mrc` [10] uses the identical UR3e description
   (only package and world names changed), so the results carry over.

| Test | Samples | Position error | Orientation error |
|---|---|---|---|
| DH vs URDF, random q within limits | 2000 | mean 6.0e-8 mm, max 1.4e-7 mm | mean 3.8e-7°, max 2.4e-6° |
| DH vs URDF, named poses (incl. q5 = 0 singular) | 6 | ≤ 1.1e-7 mm | ≤ 1.2e-6° |
| `fk(q_measured)` vs Gazebo physics pose | 8 poses | max 0.0013 mm (1.3 µm) | max 1.4e-4° |
| `fk(q_measured)` vs tf2 `base→tool0` in Gazebo | 8 poses | < 1e-4 mm | < 1e-4° |

![FK validation](figures/fk_validation_errors.png)
![Gazebo validation](figures/gazebo_validation.png)

**Discussion.** Offline errors are at floating-point level (1e-7 mm), so the DH model and
the URDF are the same kinematics. In Gazebo a residual of about 1 µm remains. The likely
cause is the physics engine, which simulates each link as a separate body held together by
joint constraints that are solved only approximately. The residual does not come from the
kinematic model, and it is far below anything the pick-and-place task needs (millimetres).

## 7. IK validation

### 7.1 Own Jacobian IK along a trajectory

**Required trajectory.** The Hand-E TCP draws a horizontal circle of radius 5 cm around its
HOME position, $p_d(t) = c + r[\cos\omega t,\ \sin\omega t,\ 0]$, one turn in 8 s
($\omega = 2\pi/8$ rad/s), with the gripper pointing straight down ($R_d$ constant).
**Tool velocity:** $v_d = r\omega[-\sin\omega t,\ \cos\omega t,\ 0]$ (39.3 mm/s),
$\omega_d = 0$. The start configuration comes from the single-pose IK. Every commanded
configuration is checked with the independent URDF FK.

| Run | Position error max / final | Orientation error max | max joint speed | cond(J) |
|---|---|---|---|---|
| open loop, $\dot q = J^{-1}\dot x_d$ | 0.38 / 0.19 mm | 6.2e-5° | 10.2 °/s | 14.3 to 17.3 |
| closed loop, $\dot q = J^{-1}(\dot x_d + 5e)$ | **0.038 / 0.037 mm** | 6.7e-6° | 10.2 °/s | 14.3 to 17.3 |

![Own Jacobian IK on a circle](figures/velocity_ik_circle.png)

**Discussion.** Pure integration (open loop) drifts because each Euler step follows the
tangent of a curved path; the error reaches 0.4 mm within one turn and nothing pulls it back.
The feedback term removes the drift: the error settles at about 0.04 mm. That residual is
the Euler step error on a curved path balanced by the feedback,
$e \approx \frac{v^2 \Delta t}{2 r K} = \frac{0.0393^2 \cdot 0.01}{2 \cdot 0.05 \cdot 5} \approx 0.03$ mm. Joint motion is smooth, below 11 °/s,
and the Jacobian stays well conditioned, so the path is far from singularities. A smaller
step or a larger K reduces the error further if needed.

### 7.2 Single-pose IK

Each IK solution is checked with the **independent URDF FK**, not with the `fk()` the solver
itself uses. "Converged" means a position error below 0.01 mm and an orientation error
below 0.01°. Random targets avoid exact singularities, which are tested separately in Test 4.

| Test | Result |
|---|---|
| 1. Round trip, warm start (seed = q_true + U(±17°)), 500 targets | **99.4 %** converged, median **4** iterations; mean error 3.5e-4 mm / 2.1e-6°, max 9.5e-3 mm |
| 2. Round trip, cold start (seed = HOME), 500 targets | **84.8 %** converged, median 17 iterations; only 78/500 on the same branch as q_true (the others are valid alternative branches) |
| 3. Infinity-sign path (curve tracer), 200 points | max error 2.4e-4 mm / 2.4e-6°, 2 iterations per point, largest joint step 0.76° (no branch flips) |
| 4a. Unreachable target (0.75 m away) | not converged after 100 iterations; returned q is **1.32 m** from the target, with **no error raised** |
| 4b. Near wrist (q5 = 1°), elbow (q3 = 2°), folded elbow (q3 = 178°) singularities | converged, but slowly: 59 / 46 / 72 iterations; cond(J) ≈ 600–730 |
| 5. **In Gazebo**: 7 targets (tool down, pick/place approach and grasp poses, far reach, 30° tilt) solved with `ik_checked`, executed, measured by Gazebo physics | all valid; error vs target **max 1.2 µm, 1.5e-4°**; controller error code 0 |

![IK round trip](figures/ik_round_trip.png)
![IK along a trajectory](figures/ik_trajectory.png)

**Discussion.**

* Near the seed, the method is accurate and fast. That is the trajectory-following case
  used for pick-and-place.
* From a distant seed it fails 15 % of the time (local minima) or lands on another branch.
  The fix is a sensible seed: `azimuth_seed`, the previous waypoint, or an analytic IK.
* When it fails, it **fails silently**, and angles can leave the joint limits. Without
  `ik_checked`, a bad solution would be sent straight to the controller.
* Close to a singularity, convergence slows down by 10–20×. The damping keeps it stable.
* The Gazebo controller tracked the commanded joint angles exactly (0.0000°). The simulation's
  position interface sets the joints kinematically, so **real-robot tracking error is not
  represented here.** It belongs to the hardware phase.

## 8. Workspace study

Monte-Carlo sampling of the joints within their limits. FK of every sample gives the
reachable positions of `tool0` (400 000 samples). Because q1 rotates a full turn, the
workspace is a **solid of revolution about z0**, so its volume follows from the r-z
section by Pappus' theorem.

| Quantity | Value |
|---|---|
| Max horizontal reach of tool0 from base axis | **0.600 m** |
| Max horizontal reach of the wrist point (frame 5 origin) | 0.557 m |
| Datasheet reach | 0.500 m (UR's recommended working radius, smaller than the kinematic limit) |
| Height range of tool0 | -0.430 m … +0.733 m relative to `base` |
| Reachable volume | **0.92 m³** |
| Workspace with the tool pointing straight down (top-down grasp) | r = 0.131 … 0.558 m, z = -0.397 … +0.517 m, 0.62 m³ (67 % of the reachable volume) |
| Inner void | r < 0.131 m cannot be reached with the tool pointing down (wrist offset d4) |

![Workspace 3D](figures/workspace_3d.png)
![Workspace sections](figures/workspace_sections.png)
![Manipulability](figures/workspace_manipulability.png)

**Implications for pick-and-place.** Trays should lie inside the orange top-down region,
preferably at r ≈ 0.30–0.50 m from the base axis, where manipulability is highest
(darkest band in the last figure). Avoid r < 0.2 m (near the shoulder singularity, low
manipulability) and the outer boundary (stretched arm). The gripper adds its length
(flange to TCP, **156.5 mm** for the Hand-E, see section 4) along the tool z-axis, which
shifts the top-down region downwards by that amount: with the tool pointing down the
**Hand-E TCP** reaches r = 0.131 … 0.558 m (unchanged) and z = -0.554 … +0.360 m relative to `base`.

## 9. Assumptions

* Rigid links and the nominal DH/URDF geometry. No per-robot calibration; a real UR3e has
  its own calibration file.
* `tool0` (flange) is the reference point of all validation results. The Hand-E TCP is
  the fixed transform `T_TOOL0_TCP` = pure translation of 156.5 mm along tool z (nominal
  values from the public Hand-E ROS description; fingertip geometry and pad compliance
  are not modelled). If another gripper model uses a different value, only this constant
  changes.
* The workspace is kinematic only: no self-collision, table or stand collision.
* The Gazebo position controller sets joints exactly, so dynamics and tracking errors are
  not modelled.

## 10. Problems faced and lessons learned

* **`base` vs `base_link`.** These two ROS frames differ by 180° about z. Using the wrong
  one flips x and y. Fix: all targets in `base`, documented in code and here.
* **The simulation container uses Ignition Gazebo 6 (Fortress), not Gazebo Classic 11.** This
  changed how ground-truth poses are read (`ign topic`, not `gazebo_msgs`).
* **Numerical IK edge cases.** The reused IK returned q3 = 428° and silently returned
  bad solutions for unreachable targets. Lesson: always verify an IK result with FK, and
  check the joint limits, before commanding the robot.
* **Own IK vs reused IK.** The reused solver only answers "which q reaches this pose".
  The Jacobian method also answers "how fast must each joint move" for a given tool speed,
  which is what trajectory following needs. Open-loop integration drifts; a small feedback
  term (CLIK) fixes it.
* **Validation must be independent.** Checking IK with the same `fk()` it uses proves
  little. Using the URDF tree and the Gazebo physics pose as references makes the result
  meaningful.

## How to reproduce

```bash
# build (any ROS 2 Humble workspace that contains this repository in src/)
colcon build --packages-select ur3e_kinematics && source install/setup.bash
colcon test --packages-select ur3e_kinematics       # 8 unit tests

# offline results -> docs/kinematics/{data,figures}   (run from the repository root)
ros2 run ur3e_kinematics frames      --out docs/kinematics
ros2 run ur3e_kinematics validate_fk --out docs/kinematics
ros2 run ur3e_kinematics validate_ik --out docs/kinematics
ros2 run ur3e_kinematics velocity_ik --out docs/kinematics
ros2 run ur3e_kinematics workspace   --out docs/kinematics

# in-simulation validation: start a Gazebo world first, e.g.
#   ros2 launch enpm662_gazebo enpm662_ur3e_cubes.launch.py
#   (older ENME480_mrc container: enme480_gazebo enme480_ur3e_cubes.launch.py, and add --world enme480_gazebo_cubes)
ros2 run ur3e_kinematics gazebo_validation --out docs/kinematics          # moves the robot
ros2 run ur3e_kinematics gazebo_validation --plot --out docs/kinematics   # figure
```

## References

1. R. Mehta, *Project 2 Example: UR3e curve tracer*, GitHub, https://github.com/rishimehta17/Project_2_Example_ur3e_curve_tracer
2. Universal Robots, *DH parameters for calculations of kinematics and dynamics*, https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/
3. Universal Robots ROS 2 description package (`ur_description`), https://github.com/UniversalRobots/Universal_Robots_ROS2_Description
4. Maryland Robotics Center, *ENME480_mrc* (UR3e Docker and Gazebo environment), https://github.com/MarylandRoboticsCenter/ENME480_mrc
5. M. W. Spong, S. Hutchinson, M. Vidyasagar, *Robot Modeling and Control*, 2nd ed., Wiley, 2020 (DH convention, Jacobian, singularities).
6. T. Yoshikawa, "Manipulability of robotic mechanisms," *Int. J. Robotics Research*, 4(2), 1985.
7. C. W. Wampler, "Manipulator inverse kinematic solutions based on vector formulations and damped least-squares methods," *IEEE Trans. SMC*, 16(1), 1986.
8. AGH-CEAI, *robotiq_hande_description* (Robotiq Hand-E ROS 2 description), `urdf/robotiq_hande_gripper.xacro`, https://github.com/AGH-CEAI/robotiq_hande_description
9. Robotiq, *Hand-E Instruction Manual*, section 6 "Specifications", https://robotiq.com/support
10. R. Mehta, *enpm662_mrc* (UR3e Docker, Gazebo and curve tracer environment), https://github.com/rishimehta17/enpm662_mrc
