<div align="center">

<img src="https://cdn.jsdelivr.net/gh/devicons/devicon@latest/icons/matlab/matlab-original.svg" alt="MATLAB logo" width="76"/>

# 🤖 Dual-Arm Grasping and Closed-Chain Transport Simulation

### Dual Elfin E03 · MATLAB / Simulink · MuJoCo

[![MATLAB](https://img.shields.io/badge/MATLAB-R2023a%2B-EF7C00?style=for-the-badge)](https://www.mathworks.com/products/matlab.html)
[![Simulink](https://img.shields.io/badge/Simulink-Control%20System-0076A8?style=for-the-badge)](https://www.mathworks.com/products/simulink.html)
[![Robotics System Toolbox](https://img.shields.io/badge/Robotics%20System%20Toolbox-Kinematics%20%26%20Dynamics-EF7C00?style=for-the-badge)](https://www.mathworks.com/products/robotics.html)
[![MuJoCo](https://img.shields.io/badge/MuJoCo-Contact%20Dynamics-005A9C?style=for-the-badge)](https://mujoco.org/)

[![Elfin03](https://img.shields.io/badge/Robot-2%20%C3%97%20Elfin%20E03-D32F2F?style=flat-square)](#robot-and-simulation-platform)
[![DOF](https://img.shields.io/badge/Manipulator-12%20DOF-6D597A?style=flat-square)](#robot-and-simulation-platform)
[![Planning](https://img.shields.io/badge/Planning-Dual--Arm%20RRT--Connect-2E8B57?style=flat-square)](#stage-1--collision-aware-pregrasp-planning)
[![Grasping](https://img.shields.io/badge/Grasping-Adaptive%20Admittance-E67E22?style=flat-square)](#stage-3--adaptive-compliant-grasping)
[![Cooperation](https://img.shields.io/badge/Transport-Closed--Chain%20Control-007ACC?style=flat-square)](#stage-4--closed-chain-cooperative-transport)
[![Control](https://img.shields.io/badge/Control-Computed%20Torque-8E44AD?style=flat-square)](#joint-space-motion-control)

**Bimanual Robotics · Contact-Rich Manipulation · Hybrid Force/Position Control · Model-Based Control**

</div>

---

## 🌍 Project Background

Dual-arm robotic manipulation provides a promising solution for handling objects that are difficult to manipulate with a single robot because of their dimensions, geometry, payload distribution, or stability requirements. Unlike independent single-arm motions, cooperative grasping and transport require both manipulators to coordinate their end-effector poses, maintain compatible contact forces, and preserve the kinematic relationships imposed by a commonly grasped object.

This project investigates **dual-arm motion planning, adaptive compliant grasping, and closed-chain cooperative transport** using two six-degree-of-freedom Elfin E03 manipulators. The aim is to build a simulation framework that connects collision-aware motion planning in free space to contact-aware grasping and coordinated object transport.

MATLAB provides the numerical environment for robot modeling, kinematics, dynamics, trajectory generation, and analysis. Simulink implements the control architecture and the interaction between motion, force feedback, and robot dynamics. MuJoCo provides the physics simulation environment for investigating contact, friction, rigid-body interaction, and cooperative object motion.

The research focuses on the following challenges:

- Planning coordinated motions of two manipulators within a shared workspace.
- Achieving compatible pre-grasp configurations and smooth bilateral contact.
- Regulating grasping force through adaptive compliant control under uncertain contact conditions.
- Preserving relative end-effector geometry during closed-chain transport.
- Combining object motion and internal grasp-force regulation.
- Evaluating joint tracking, task-space coordination, and contact-force behavior in simulation.

The repository is intended for **simulation-based research and algorithm development**, rather than direct hardware deployment.

## 📚 Table of Contents

- [Robot and Simulation Platform](#robot-and-simulation-platform)
- [System Architecture](#system-architecture)
- [Planning and Control Methodology](#planning-and-control-methodology)
- [Environment and Dependencies](#environment-and-dependencies)
- [Repository Structure](#repository-structure)
- [Getting Started](#getting-started)
- [Simulation Configuration](#simulation-configuration)
- [Experimental Evaluation](#experimental-evaluation)
- [Troubleshooting](#troubleshooting)
- [Technical Resources](#technical-resources)

<a name="robot-and-simulation-platform"></a>

## 🦾 Robot and Simulation Platform

| Component | Description |
|---|---|
| Robotic platform | Two Elfin E03 (Elfin3) serial manipulators |
| Degrees of freedom | 6 per arm, 12 in total |
| Numerical computation | MATLAB |
| Control system design | Simulink |
| Robot modeling | Robotics System Toolbox |
| Physics simulation | MuJoCo |
| Manipulation task | Pre-grasp, cooperative grasp, and closed-chain transport |
| Control research | Joint tracking, adaptive compliance, and cooperative force/position control |

The two arms operate in a shared world frame. Each arm has its own six-dimensional joint configuration, while the combined state describes the complete dual-arm system.

```math
\mathbf q =
\begin{bmatrix}
\mathbf q_L\\
\mathbf q_R
\end{bmatrix}
\in\mathbb R^{12},
\qquad
\mathbf q_L,\mathbf q_R\in\mathbb R^6.
```

<a name="system-architecture"></a>

## 🧩 System Architecture

```mermaid
flowchart TD
    A["MATLAB: Robot models and task parameters"] --> B["Stage 1: Dual-arm motion planning"]
    B --> C["Joint reference: q / dq / ddq"]
    C --> D["Stage 2: PreGrasp to Grasp"]
    D --> E["Stage 3: Contact search and grasp-force regulation"]
    E --> F["Adaptive compliant control"]
    F --> G["Stage 4: Closed-chain cooperative transport"]
    H["Object transport trajectory"] --> G
    G --> I["Simulink: Joint-space tracking and computed torque"]
    I --> J["MuJoCo: Dual Elfin E03 + object + contact dynamics"]
    J --> K["Joint position and velocity feedback"]
    J --> L["Contact force / torque feedback"]
    K --> I
    K --> G
    L --> F
    L --> G
    K --> M["MATLAB: Analysis and visualization"]
    L --> M
```

The workflow separates planning, reference generation, feedback control, and physical simulation. MATLAB generates the task and motion references; Simulink executes the control logic; MuJoCo simulates the response of the manipulators and the grasped object.

<a name="planning-and-control-methodology"></a>

## 🧠 Planning and Control Methodology

The following describes the research workflow. Numerical parameters and execution entry points should be taken from the corresponding files in the repository.

### Stage 1 — Collision-aware PreGrasp planning

The dual-arm configuration-space planning problem is formulated in a 12-dimensional joint space. The planner searches for collision-free coordinated configurations between the initial state and a target pre-grasp configuration.

A typical planning pipeline is:

```text
Initial joint configuration
→ Left/right task-space targets
→ Inverse kinematics
→ Dual-arm RRT-Connect
→ Collision checking and path post-processing
→ Time-parameterized joint reference
```

The resulting reference contains joint position, velocity, and acceleration trajectories:

```math
\mathbf q_d(t),\quad \dot{\mathbf q}_d(t),\quad \ddot{\mathbf q}_d(t).
```

Collision checking must consider both the robot links and the interaction between manipulators, rather than treating the two arms as isolated planning problems.

### Stage 2 — Coordinated PreGrasp-to-Grasp motion

After reaching PreGrasp, both end effectors are aligned for bilateral contact and follow coordinated approach motions. This stage bridges free-space planning and contact-rich manipulation. The objective is to reduce abrupt impact and achieve compatible contact geometry before regulating the grasping force.

### Stage 3 — Adaptive compliant grasping

The grasp-force controller uses contact feedback to adjust the commanded motion along the grasping directions. Adaptive admittance provides a mechanism for responding to uncertainty in the contact environment.

A representative second-order environment model is

```math
F-F_0=M_e\ddot\delta+B_e\dot\delta+K_e\delta,
```

where $\delta$ is the compliant displacement, $F_0$ is the baseline force, and $M_e$, $B_e$, and $K_e$ describe equivalent contact inertia, damping, and stiffness.

The admittance mechanism relates the force error to a corrective displacement. Under a consistent closing-positive sign convention, a representative form is

```math
M_d\ddot\delta+B_d\dot\delta+K_d\delta=F_d-F_g.
```

Here $F_d$ is the desired grasping force, $F_g$ is the measured grasping-force feedback, and $M_d,B_d,K_d$ are admittance parameters. The implemented sign conventions, limits, identification law, and gains are defined by the Simulink model and its initialization scripts.

The research objectives are to reach the desired grip force, reduce left/right force imbalance, and maintain sufficient contact during motion.

### Stage 4 — Closed-chain cooperative transport

Once both arms establish a grasp, the object and end effectors form a closed kinematic chain. The two arms must therefore move compatibly with the object motion.

For a rigid grasp, using compatible velocity coordinates,

```math
\mathbf J_L(\mathbf q_L)\dot{\mathbf q}_L
=\mathbf G_L\mathbf V_O,
\qquad
\mathbf J_R(\mathbf q_R)\dot{\mathbf q}_R
=\mathbf G_R\mathbf V_O,
```

where $\mathbf J_L,\mathbf J_R$ are the arm Jacobians, $\mathbf V_O$ is the object twist, and $\mathbf G_L,\mathbf G_R$ map object motion to the respective TCP motion coordinates.

The corresponding stacked velocity relationship is

```math
\begin{bmatrix}
\mathbf J_L & \mathbf 0\\
\mathbf 0 & \mathbf J_R
\end{bmatrix}
\begin{bmatrix}
\dot{\mathbf q}_L\\
\dot{\mathbf q}_R
\end{bmatrix}
=
\begin{bmatrix}
\mathbf G_L\\
\mathbf G_R
\end{bmatrix}\mathbf V_O.
```

These equations describe the nominal rigid-grasp relationship; compliant grasp-force corrections modify the TCP references along the contact directions. The control objective is to coordinate relative TCP motion and object transport while maintaining the desired contact force.

The prioritized transport formulation separates relative closed-chain coordination, absolute object motion, and joint-limit-related secondary tasks.

```mermaid
flowchart TD
    A["Object position trajectory"] --> C["Cooperative TCP references"]
    B["Grasp-force error / compliant displacement"] --> C
    C --> D["Primary: relative closed-chain coordination"]
    D --> E["Secondary: absolute transport motion"]
    E --> F["Null-space joint-limit task"]
    F --> G["Joint motion reference"]
    G --> H["Joint-space controller"]
    H --> I["MuJoCo dual-arm dynamics"]
    I --> J["Joint and contact feedback"]
    J --> C
```

The object trajectory is a reference for cooperative motion; these kinematic relationships do not imply that a separate real-time object pose measurement is required by the controller.

### Joint-space motion control

The simulation uses model-based joint tracking. In standard notation, the robot dynamics can be written as

```math
\mathbf M(\mathbf q)\ddot{\mathbf q}
+\mathbf C(\mathbf q,\dot{\mathbf q})\dot{\mathbf q}
+\mathbf g(\mathbf q)
=\boldsymbol\tau+\boldsymbol\tau_{\mathrm{ext}}.
```

A conventional computed-torque formulation is

```math
\boldsymbol\tau=
\widehat{\mathbf M}(\mathbf q)
\left(\ddot{\mathbf q}_d+
\mathbf K_d(\dot{\mathbf q}_d-\dot{\mathbf q})+
\mathbf K_p(\mathbf q_d-\mathbf q)\right)
+\widehat{\mathbf C}(\mathbf q,\dot{\mathbf q})\dot{\mathbf q}
+\widehat{\mathbf g}(\mathbf q).
```

This illustrates the model-based tracking principle, not a substitute for the exact implementation in the repository.

<a name="environment-and-dependencies"></a>

## 💻 Environment and Dependencies

| Dependency | Requirement |
|---|---|
| MATLAB | R2023a or later, as specified in the original README |
| Simulink | Required |
| Robotics System Toolbox | Required |
| MuJoCo | Required physics simulator |
| MATLAB/Simulink–MuJoCo interface | Interface compatible with the installed project models |

Use the MuJoCo version and integration interface expected by the project. The exact MuJoCo version, interface package, and any additional Toolbox requirements are not specified in the original README; avoid replacing a working integration with an arbitrary newer version.

In MATLAB, inspect installed products before running:

```matlab
ver
```

<a name="repository-structure"></a>

## 📁 Repository Structure

The repository root contains the following files and directory:

```text
.
├── dual_arm_e03/        # MATLAB/Simulink dual-arm simulation project
├── .gitignore
└── README.md
```

The project includes a planning component referred to as `planning` in the original README. MATLAB scripts and Simulink models are accessed from `dual_arm_e03`. Exact nested filenames and model entry points should be resolved from the actual repository rather than guessed.

<a name="getting-started"></a>

## 🚀 Getting Started

### 1. Open the project in MATLAB

Download or clone the repository, launch MATLAB, and navigate to the repository root using the Current Folder panel.

Add the project directory to the MATLAB path:

```matlab
projectRoot = pwd;  % Run from the repository root
projectDir = fullfile(projectRoot, 'dual_arm_e03');

assert(isfolder(projectDir), ...
    'Open the repository root before running this setup.');

addpath(genpath(projectDir));
```

If multiple historical model versions are present, prioritize the active model and its dependencies; avoid path shadowing by outdated or generated code.

### 2. Run the planning component

Locate the `planning` file or directory in the MATLAB project, as indicated in the original execution instructions.

To locate planning-related MATLAB and Simulink files:

```matlab
planningScripts = dir(fullfile(projectDir, '**', '*planning*.m'));
planningModels = dir(fullfile(projectDir, '**', '*planning*.slx'));

disp({planningScripts.name}');
disp({planningModels.name}');
```

Open the appropriate planning script, check the initial configurations, goal poses and trajectory parameters, then run the project's planning entry point. Confirm both arm trajectories have been generated successfully before starting the control simulation.

Do not execute every script in the folder indiscriminately: initialization scripts, planning experiments and archived models may use different parameters.

### 3. Initialize the grasping and transport model

Load the matching initialization parameters for the selected Simulink model. The relevant settings typically include:

- Left and right robot models and initial configurations.
- Base-frame and TCP definitions.
- PreGrasp and Grasp targets.
- Object geometry and physical parameters.
- Joint-space tracking gains.
- Grasp-force target, compliant-control and contact parameters.
- Closed-chain transport reference and constraints.

If the model defines initialization callbacks, use its intended initialization process rather than loading unrelated parameter sets.

### 4. Open the Simulink model

List available models:

```matlab
models = dir(fullfile(projectDir, '**', '*.slx'));

for i = 1:numel(models)
    fprintf('%d: %s\n', i, ...
        fullfile(models(i).folder, models(i).name));
end
```

Select the intended closed-chain grasping and transport model using MATLAB's file dialog:

```matlab
[file, folder] = uigetfile( ...
    fullfile(projectDir, '*.slx'), ...
    'Select the dual-arm simulation model');

if isequal(file, 0)
    disp('Model selection cancelled.');
else
    open_system(fullfile(folder, file));
end
```

The file dialog allows navigating subdirectories within the project.

### 5. Check the MuJoCo interface and start simulation

Before clicking **Run** in Simulink:

- Confirm the MuJoCo integration is installed and its model resources are accessible.
- Verify both arms and the object appear in the simulation environment.
- Ensure joint and actuator ordering match the control model.
- Confirm initial configurations and coordinate frames match the reference trajectory.
- Check that force/torque signals, contact directions, and units are consistent.

Select the intended simulation stop time and run the model. Observe the simultaneous manipulator motion, grasping process, and cooperative transport in the MuJoCo viewer, together with available Simulink signals.

### ▶️ Recommended execution order

```text
MATLAB project path
→ Robot and task initialization
→ Dual-arm planning
→ PreGrasp / Grasp reference generation
→ Open the matching Simulink model
→ Run MuJoCo simulation
→ Inspect joint, contact-force and transport signals
```

<a name="simulation-configuration"></a>

## ⚙️ Simulation Configuration

Set numerical values using the project's actual parameter files and model workspace.

| Parameter group | Purpose |
|---|---|
| Robot geometry | Base pose, link geometry, tool and TCP transforms |
| Initial and target configurations | Initial joints, pre-grasp and grasp positions/orientations |
| Trajectory planning | Joint limits, collision clearance, trajectory duration, velocity and acceleration limits |
| Contact simulation | Object size, mass, inertia, friction and simulation contact properties |
| Joint tracking | Feedback gains and nominal dynamic compensation |
| Adaptive admittance | Target force, equivalent mass/damping/stiffness, identification and displacement limits |
| Closed-chain transport | Relative task, object motion reference, task gains and joint constraints |
| Numerical settings | Solver, physics timestep, controller sample time and stop time |

The physics timestep, controller sample time, and planning reference interval need not be identical. Keep their values consistent with the Simulink model and MuJoCo interface rather than forcing all components to a single frequency.

<a name="experimental-evaluation"></a>

## 📈 Experimental Evaluation

The simulation can be used to investigate the following performance indicators. These are evaluation metrics rather than claimed numerical results.

| Metric | Description |
|---|---|
| Joint position error | Difference between desired and simulated joint positions |
| Joint velocity error | Difference between reference and simulated joint velocities |
| TCP tracking error | Cartesian position and orientation tracking |
| Mean grasp-force error | Deviation of measured mean grasping force from the desired force |
| Force imbalance | Difference between left and right normal contact forces |
| Force overshoot | Peak grasp force during contact and force buildup |
| Closed-chain coordination error | Deviation from the intended relative TCP relationship |
| Transport tracking | Object or TCP motion relative to the desired transport reference, using available simulation signals |
| Joint/actuator effort | Joint velocity and torque requirements |

For a grasping-force experiment, the force error can be evaluated using

```math
e_F(t)=F_d(t)-F_g(t),
\qquad
\mathrm{RMSE}_F=\sqrt{\frac{1}{N}\sum_{k=1}^{N}e_F^2(k)}.
```

Consistent simulation settings and initial states should be used when comparing alternative motion or grasp-force controllers.

<a name="troubleshooting"></a>

## 🔧 Troubleshooting

| Symptom | Recommended checks |
|---|---|
| MATLAB cannot find a script or function | Confirm the Current Folder and project search path; check for duplicate versions with `which -all`. |
| Simulink model cannot initialize | Load the associated parameter scripts and inspect the model's initialization callbacks. |
| MuJoCo model fails to load | Check integration compatibility, XML/MJCF resources, meshes and relative paths. |
| Planning fails | Verify initial and target configurations, joint limits, IK reachability, and collision geometry. |
| Unexpected contact or force jumps | Check TCP alignment, contact geometry, force signs, approach speed, solver settings and admittance parameters. |
| Closed-chain motion becomes inconsistent | Verify both base/TCP frames, relative grasp reference, Jacobian conventions, and joint limits. |
| Tracking diverges | Check initial reference consistency, actuator ordering, model dynamics, control gains and sampling. |

<a name="technical-resources"></a>

## 🔗 Technical Resources

- [MATLAB — MathWorks](https://www.mathworks.com/products/matlab.html)
- [Simulink — MathWorks](https://www.mathworks.com/products/simulink.html)
- [Robotics System Toolbox — MathWorks](https://www.mathworks.com/products/robotics.html)
- [MuJoCo documentation](https://mujoco.readthedocs.io/)
- [MuJoCo source repository](https://github.com/google-deepmind/mujoco)

The MATLAB icon is provided by [Devicon](https://github.com/devicons/devicon). Other tools use branded text badges; their names and logos belong to their respective owners.

---

<div align="center">

**🤖 Dual-Arm Robotics | 🧮 MATLAB / Simulink | 🧲 Adaptive Compliance | 🔗 Closed-Chain Manipulation**

From coordinated motion planning to contact-rich cooperative object transport in simulation.

</div>
