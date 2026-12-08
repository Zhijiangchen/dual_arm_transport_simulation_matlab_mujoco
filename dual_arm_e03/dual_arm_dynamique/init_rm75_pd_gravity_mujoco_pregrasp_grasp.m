clc; close all; clear;
scriptDirectory = fileparts(mfilename("fullpath"));

%% =========================================================
% RM75 dual-arm + MuJoCo Plant + Simulink PD+gravity init
% State/control contract everywhere in controller:
%   arm14 = [l_joint_1..l_joint_7, r_joint_1..r_joint_7]^T
% Full MATLAB rigidBodyTree remains 28 DOF.
% ==========================================================

%% 1. 文件

% MuJoCo Plant当前没有外部初始qpos端口，XML中的双臂关节从零位启动。
% 因此一次仿真内顺序执行：Home -> PreGrasp -> joint_7调平 -> Grasp。
% 两段轨迹在PreGrasp处必须满足q/dq/ddq连续，不能把第二段单独施加给
% 一个刚从XML零位启动的MuJoCo模型。
urdfFile = fullfile( ...
    scriptDirectory,"urdf","dual_arm_description.urdf");
homeToPregraspFile = fullfile( ...
    scriptDirectory,"rm75_dual_rrt_control_reference.mat");
pregraspToGraspFile = fullfile( ...
    scriptDirectory,"rm75_dual_pregrasp_grasp_control_reference.mat");

assert(isfile(urdfFile),"URDF not found: %s",urdfFile);
assert(isfile(homeToPregraspFile), ...
    "Home-to-PreGrasp trajectory MAT not found: %s", ...
    homeToPregraspFile);
assert(isfile(pregraspToGraspFile), ...
    "PreGrasp-to-Grasp trajectory MAT not found: %s", ...
    pregraspToGraspFile);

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

%% 4. 加载并连接两段14自由度控制轨迹

homeData = load(homeToPregraspFile);
graspData = load(pregraspToGraspFile);

[tHome,qHome,dqHome,ddqHome] = ...
    unpackControlReference(homeData,"Home-to-PreGrasp");
[tGrasp,qGrasp,dqGrasp,ddqGrasp] = ...
    unpackControlReference(graspData,"PreGrasp-to-Grasp");

TsHome = median(diff(tHome));
TsGrasp = median(diff(tGrasp));
assert(abs(TsHome-TsGrasp) <= 1e-12, ...
    "两段控制轨迹采样周期不一致：%.12g / %.12g s。", ...
    TsHome,TsGrasp);

qJoinError = max(abs(qHome(end,:)-qGrasp(1,:)));
dqJoinError = max(abs(dqHome(end,:)-dqGrasp(1,:)));
ddqJoinError = max(abs(ddqHome(end,:)-ddqGrasp(1,:)));

assert(qJoinError <= 1e-10, ...
    "两段轨迹在PreGrasp处位置不连续：最大误差=%.6e rad。", ...
    qJoinError);
assert(dqJoinError <= 1e-9, ...
    "两段轨迹在PreGrasp处速度不连续：最大误差=%.6e rad/s。", ...
    dqJoinError);
assert(ddqJoinError <= 1e-8, ...
    "两段轨迹在PreGrasp处加速度不连续：最大误差=%.6e rad/s^2。", ...
    ddqJoinError);

% 连接点在两段文件中各出现一次，只保留第一段末点，避免同一时刻
% 出现两个样本。第二段时间整体平移到第一段末时刻。
pregraspTransitionTime = tHome(end);
pregraspTransitionIndex = numel(tHome);
t = [tHome;pregraspTransitionTime+tGrasp(2:end)];
q_ref = [qHome;qGrasp(2:end,:)];
dq_ref = [dqHome;dqGrasp(2:end,:)];
ddq_ref = [ddqHome;ddqGrasp(2:end,:)];

assert(all(diff(t)>0), ...
    "组合轨迹时间必须严格递增。");
assert(isequal(size(q_ref),size(dq_ref),size(ddq_ref)), ...
    "组合轨迹q/dq/ddq尺寸不一致。");
assert(size(q_ref,1)==numel(t) && size(q_ref,2)==14, ...
    "组合轨迹必须为N×14。");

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
fprintf("PreGrasp transition    = %.6f s (sample %d)\n", ...
    pregraspTransitionTime,pregraspTransitionIndex);
fprintf("Join error q/dq/ddq    = %.3e / %.3e / %.3e\n", ...
    qJoinError,dqJoinError,ddqJoinError);

% XML没有keyframe，MuJoCo Plant也没有外部初态端口，所以只有组合轨迹
% 的首点必须与XML零位一致。PreGrasp-to-Grasp子轨迹首点非零是正确的。
xmlInitialArm = zeros(14,1);
xmlInitialTolerance = deg2rad(0.5);
xmlInitialError = max(abs(q_initial-xmlInitialArm));
assert(xmlInitialError <= xmlInitialTolerance, ...
    ["组合轨迹没有从MuJoCo XML零位开始：最大误差=%.6f deg。" + ...
     "请先重新生成Home-to-PreGrasp轨迹，不能直接施加第二段轨迹。"], ...
    rad2deg(xmlInitialError));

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
    60.0
    60.0
    60.0
    200.0
    100.0
    100.0
    100.0
];

wnCTRight = [
    60.0
    60.0
    60.0
    100.0
    100.0
    100.0
    100.0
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


function [time,q,dq,ddq] = ...
    unpackControlReference(data,stageName)
%UNPACKCONTROLREFERENCE 读取并严格检查一段14自由度控制参考。

requiredFields = ["qDesiredRef","dqDesiredRef","ddqDesiredRef"];
for fieldIndex = 1:numel(requiredFields)
    fieldName = requiredFields(fieldIndex);
    assert(isfield(data,fieldName), ...
        "%s文件缺少字段%s。",stageName,fieldName);
    assert(isa(data.(fieldName),"timeseries"), ...
        "%s.%s必须是timeseries。",stageName,fieldName);
end

qTS = data.qDesiredRef;
dqTS = data.dqDesiredRef;
ddqTS = data.ddqDesiredRef;

time = double(qTS.Time(:));
q = double(squeeze(qTS.Data));
dq = double(squeeze(dqTS.Data));
ddq = double(squeeze(ddqTS.Data));

assert(numel(time)>=2 && all(diff(time)>0), ...
    "%s时间必须严格递增且至少包含两个样本。",stageName);
assert(abs(time(1))<=1e-12, ...
    "%s时间必须从0 s开始。",stageName);
assert(numel(dqTS.Time)==numel(time) && ...
       numel(ddqTS.Time)==numel(time), ...
    "%s的q/dq/ddq时间长度不一致。",stageName);
assert(max(abs(double(dqTS.Time(:))-time))<1e-10 && ...
       max(abs(double(ddqTS.Time(:))-time))<1e-10, ...
    "%s的q/dq/ddq时间向量不一致。",stageName);
assert(size(q,1)==numel(time) && size(q,2)==14, ...
    "%s.q必须为N×14。",stageName);
assert(isequal(size(q),size(dq),size(ddq)), ...
    "%s的q/dq/ddq尺寸不一致。",stageName);
assert(all(isfinite(q),"all") && ...
       all(isfinite(dq),"all") && ...
       all(isfinite(ddq),"all"), ...
    "%s包含NaN或Inf。",stageName);

end
