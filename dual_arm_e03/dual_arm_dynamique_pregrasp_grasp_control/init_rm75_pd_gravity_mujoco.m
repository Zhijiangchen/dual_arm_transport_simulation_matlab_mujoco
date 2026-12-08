clc; close all; clear;

% 兼容旧的Simulink初始化入口。预抓取到抓取阶段必须与前一段
% Home-to-PreGrasp轨迹在同一次MuJoCo仿真中连续执行，统一转到新的
% 组合初始化脚本，避免旧副本继续按“第二段必须从零位开始”检查。
% scriptDirectory = fileparts(mfilename("fullpath"));
% run(fullfile( ...
%     scriptDirectory, ...
%     "init_rm75_pd_gravity_mujoco_pregrasp_grasp.m"));
% return;

%% =========================================================
% RM75 dual-arm + MuJoCo Plant + Simulink PD+gravity init
% State/control contract everywhere in controller:
%   arm14 = [l_joint_1..l_joint_7, r_joint_1..r_joint_7]^T
% Full MATLAB rigidBodyTree remains 28 DOF.
% ==========================================================

%% 1. Files -- edit these two paths if your MATLAB project layout differs
urdfFile = fullfile(pwd,"urdf","dual_arm_description.urdf");
trajectoryFile = fullfile(pwd,"rm75_dual_pregrasp_grasp_control_reference.mat");

assert(isfile(urdfFile),"URDF not found: %s",urdfFile);
assert(isfile(trajectoryFile),"Trajectory MAT not found: %s",trajectoryFile);

%% 2. Sample times
Ts_ctrl  = 0.001;    % Simulink controller: 250 Hz
Ts_plant = 0.001;    % MuJoCo XML timestep: 1000 Hz

%% 3. Full 28-DOF nominal model used only by controller-side dynamics
robotNom = importrobot(urdfFile);
robotNom.DataFormat = "column";
robotNom.Gravity = [0 0 -9.81];

qFullRef = homeConfiguration(robotNom);
qFullRef = qFullRef(:);
qHeadRef  = qFullRef(1:2);      % 2×1
qWheelRef = qFullRef(17:28);    % 12×1

assert(isequal(size(qHeadRef),[2 1]));
assert(isequal(size(qWheelRef),[12 1]));
nFull = numel(qFullRef);
assert(nFull==28,"Expected 28 active joints in full RM75 URDF, got %d.",nFull);

% Project-specific mapping confirmed by rm75_config.m
armIdx = 3:16;
nArm = 14;

%% 4. Load planned 14-DOF trajectory
D = load(trajectoryFile);
qTS   = D.qDesiredRef;
dqTS  = D.dqDesiredRef;
ddqTS = D.ddqDesiredRef;

assert(isa(qTS,"timeseries"),"qDesiredRef must be timeseries");
assert(isa(dqTS,"timeseries"),"dqDesiredRef must be timeseries");
assert(isa(ddqTS,"timeseries"),"ddqDesiredRef must be timeseries");

t = double(qTS.Time(:));
q_ref   = double(squeeze(qTS.Data));
dq_ref  = double(squeeze(dqTS.Data));
ddq_ref = double(squeeze(ddqTS.Data));

assert(numel(dqTS.Time)==numel(t));
assert(numel(ddqTS.Time)==numel(t));
assert(max(abs(double(dqTS.Time(:))-t))<1e-10,"q/dq time vectors differ");
assert(max(abs(double(ddqTS.Time(:))-t))<1e-10,"q/ddq time vectors differ");
assert(size(q_ref,1)==numel(t) && size(q_ref,2)==14,"q_ref must be N-by-14");
assert(isequal(size(q_ref),size(dq_ref),size(ddq_ref)),"q,dq,ddq sizes differ");
assert(all(diff(t)>0),"trajectory time must be strictly increasing");
assert(all(isfinite(q_ref),"all") && all(isfinite(dq_ref),"all") && all(isfinite(ddq_ref),"all"));

q_ref_ts   = timeseries(q_ref,t);   q_ref_ts.Name   = "q_ref";
dq_ref_ts  = timeseries(dq_ref,t);  dq_ref_ts.Name  = "dq_ref";
ddq_ref_ts = timeseries(ddq_ref,t); ddq_ref_ts.Name = "ddq_ref";

q_initial   = q_ref(1,:).';
dq_initial  = dq_ref(1,:).';
ddq_initial = ddq_ref(1,:).';

Ts_traj = median(diff(t));
fprintf("Trajectory points       = %d\n",numel(t));
fprintf("Trajectory sample time = %.6f s (%.2f Hz)\n",Ts_traj,1/Ts_traj);
fprintf("max |q|   = %.4f rad\n",max(abs(q_ref),[],"all"));
fprintf("max |dq|  = %.4f rad/s\n",max(abs(dq_ref),[],"all"));
fprintf("max |ddq| = %.4f rad/s^2\n",max(abs(ddq_ref),[],"all"));

% MuJoCo robot joints start at zero in this XML. Your planner normally starts
% at qHome=zeros. Stop here if the supplied trajectory violates that contract.
% if max(abs(q_initial)) > deg2rad(0.5)
%     warning(["Trajectory does not start near MuJoCo zero configuration. " ...
%              "Do NOT apply it directly. First align the MuJoCo initial state " ...
%              "or create a collision-checked transition to q_initial."]);
% end

%% 5. Embed initial arm state in 28-DOF model and compute arm inertia block
qFull0 = arm14ToFull28(q_initial,qFullRef);
MFull0 = massMatrix(robotNom,qFull0);
M0 = MFull0(armIdx,armIdx);
Jeq = diag(M0);

fprintf("Full mass matrix = %dx%d\n",size(MFull0,1),size(MFull0,2));
fprintf("Arm mass matrix  = %dx%d\n",size(M0,1),size(M0,2));

%% =========================================================
% Computed Torque gains
% 注意：这里不再乘 Jeq
% ==========================================================

wnCTLeft = [
    200.0
    200
    200
    200
    200
    200
    200
];

wnCTRight = [
    200.0
    200
    200
    200
    200
    200
    200
];

zetaCTLeft = [
    1.0
    1.0
    1.0
    1.0
    1.0
    1.0
    1.0
];

zetaCTRight = zetaCTLeft;

wnCT = [
    wnCTLeft
    wnCTRight
];

zetaCT = [
    zetaCTLeft
    zetaCTRight
];

Ksp = diag(wnCT.^2);

Ksd = diag(2 .* zetaCT .* wnCT);

%% 8. 速度内环PI初始参数
wnVelArm = [
    8
    8
    8
    10
    10
    10
    8
];

wnVel = [
    wnVelArm
    wnVelArm
];

zetaVel = 0.7;

Kvp = diag( ...
    2*zetaVel .* Jeq .* wnVel);

Kvi = diag( ...
    Jeq .* wnVel.^2);
%% 9. 速度模式外层位置修正
KqOuterArm = [
    2
    2
    2
    3
    3
    3
    2
];

KqOuter = diag([
    KqOuterArm
    KqOuterArm
]);

%% 10. RM75 limits
qdMaxArm = deg2rad([180;180;225;225;225;225;225]);
qdMax = 0.60 * [qdMaxArm; qdMaxArm];

tauMaxArm = [60;60;30;30;10;10;10];
tauMax = [tauMaxArm; tauMaxArm];
tauMin = -tauMax;

%% 11. Simulation settings
simulationStopTime = t(end) + 2.0;

% First closed-loop commissioning test should use a constant zero reference
% for ~5 s before running the RRT trajectory. These variables are convenient
% for a separate Hold-Test From Workspace source.
T_hold = 5.0;
t_hold = (0:Ts_ctrl:T_hold).';
q_hold_ts  = timeseries(zeros(numel(t_hold),14),t_hold);
dq_hold_ts = timeseries(zeros(numel(t_hold),14),t_hold);

fprintf("\nController contract: [left7; right7]\n");
fprintf("Ts_ctrl  = %.4f s\n",Ts_ctrl);
fprintf("Ts_plant = %.4f s\n",Ts_plant);
fprintf("PD+G init complete.\n");
