clc;
close all;
clear;

scriptDirectory = ...
    fileparts(mfilename("fullpath"));


functionDirectory = ...
    fullfile( ...
        scriptDirectory,...
        "fonction");


assert( ...
    isfolder(functionDirectory),...
    "Grasp controller function folder not found: %s",...
    functionDirectory);


% Ensure that all MATLAB Function blocks use the functions belonging to
% this grasp controller, instead of same-name functions on another path.

addpath(functionDirectory);


%% =========================================================
% Elfin3 Dual-Arm Grasp Simulation Main Initialization
%
% Complete sequence:
%
%   Home
%      ↓
%   Home -> PreGrasp
%      ↓
%   PreGrasp static FT tare
%      ↓
%   PreGrasp -> nominal Grasp
%      ↓
%   early contact OR nominal trajectory end
%      ↓
%   online grasp controller takeover
%      ↓
%   single-side contact / online search
%      ↓
%   dual-side contact
%      ↓
%   force ramp
%      ↓
%   admittance grasp
%      ↓
%   Grasp Complete
%
%
% Controller joint ordering:
%
% Controller joint ordering:
%
% arm12 =
%
% 
%  ...
% 
%  .
%]
%
%
% Complete rigidBodyTree:
%
% 12 active joints
%
% 1:6    left arm
% 7:12  right arm
%
%% =========================================================



%% =========================================================
% 1. Files
%% =========================================================

urdfFile = fullfile( ...
    scriptDirectory,...
    "urdf",...
    "dual_arm_description.urdf");


homeToPregraspFile = fullfile( ...
    scriptDirectory,...
    "elfin3_dual_rrt_control_reference.mat");


pregraspToGraspFile = fullfile( ...
    scriptDirectory,...
    "elfin3_dual_pregrasp_grasp_control_reference.mat");


assert( ...
    isfile(urdfFile),...
    "URDF not found: %s",...
    urdfFile);


assert( ...
    isfile(homeToPregraspFile),...
    "Home-to-PreGrasp trajectory MAT not found: %s",...
    homeToPregraspFile);


assert( ...
    isfile(pregraspToGraspFile),...
    "PreGrasp-to-Grasp trajectory MAT not found: %s",...
    pregraspToGraspFile);


%% =========================================================
% 2. Sample times
%% =========================================================

% Simulink controller:
%
% 0.004 s = 250 Hz

Ts_ctrl = ...
    0.004;


% MuJoCo XML timestep

Ts_plant = ...
    0.001;



%% =========================================================
% 3. Robot models
%% =========================================================

% ---------------------------------------------------------
% Dynamics model
%
% Used by:
%
% massMatrix
% velocityProduct
% gravityTorque
% ---------------------------------------------------------

robotNom = ...
    importrobot(urdfFile);

robotNom.DataFormat = ...
    "column";

robotNom.Gravity = ...
    [0 0 -9.81];


% ---------------------------------------------------------
% Kinematics validation model
%
% Used by existing MATLAB functions:
%
% virtual_base_relative_pose
% dualRelativeKinematics
% getTransform
% ---------------------------------------------------------

robotKin = ...
    importrobot(urdfFile);

robotKin.DataFormat = ...
    "row";

robotKin.Gravity = ...
    [0 0 -9.81];



%% =========================================================
% 4. Complete Elfin3 dual-arm configuration
%% =========================================================

qFullRef = ...
    homeConfiguration(robotNom);

qFullRef = ...
    qFullRef(:);


nFull = ...
    numel(qFullRef);


assert( ...
    nFull == 12,...
    "Expected 12 active joints, got %d.",...
    nFull);



% Double-arm columns in full robot configuration

armIdx = ...
    1:12;


nArm = ...
    12;

leftEE = ...
    "gripper_tcp_l";

rightEE = ...
    "gripper_tcp_r";

%% =========================================================
% 5. Load two nominal reference trajectories
%% =========================================================

homeData = ...
    load(homeToPregraspFile);


graspData = ...
    load(pregraspToGraspFile);


[tHome,...
 qHome,...
 dqHome,...
 ddqHome] = ...
    unpackControlReference( ...
        homeData,...
        "Home-to-PreGrasp");


[tGrasp,...
 qGraspNominal,...
 dqGraspNominal,...
 ddqGraspNominal] = ...
    unpackControlReference( ...
        graspData,...
        "PreGrasp-to-Grasp");



%% =========================================================
% 6. Check trajectory sample times
%% =========================================================

TsHome = ...
    median(diff(tHome));


TsGrasp = ...
    median(diff(tGrasp));


assert( ...
    abs(TsHome-TsGrasp) <= 1e-12,...
    ...
    "两段控制轨迹采样周期不一致：%.12g / %.12g s。",...
    TsHome,...
    TsGrasp);


Ts_traj = ...
    TsHome;



%% =========================================================
% 7. Check PreGrasp connection
%% =========================================================

qJoinError = ...
    max( ...
    abs( ...
    qHome(end,:) ...
    - qGraspNominal(1,:)));


dqJoinError = ...
    max( ...
    abs( ...
    dqHome(end,:) ...
    - dqGraspNominal(1,:)));


ddqJoinError = ...
    max( ...
    abs( ...
    ddqHome(end,:) ...
    - ddqGraspNominal(1,:)));


assert( ...
    qJoinError <= 1e-10,...
    ...
    "PreGrasp位置不连续：%.6e rad。",...
    qJoinError);


assert( ...
    dqJoinError <= 1e-9,...
    ...
    "PreGrasp速度不连续：%.6e rad/s。",...
    dqJoinError);


assert( ...
    ddqJoinError <= 1e-8,...
    ...
    "PreGrasp加速度不连续：%.6e rad/s^2。",...
    ddqJoinError);



%% =========================================================
% 8. PreGrasp must be stationary
%
% Because the FT sensor will be tared here.
%% =========================================================

pregraspVelocityTolerance = ...
    1e-6;


pregraspAccelerationTolerance = ...
    1e-5;


maxPregraspVelocity = ...
    max(abs(dqHome(end,:)));


maxPregraspAcceleration = ...
    max(abs(ddqHome(end,:)));


assert( ...
    maxPregraspVelocity ...
    <= pregraspVelocityTolerance,...
    ...
    ["Home-to-PreGrasp轨迹末端速度不接近0，" ...
     "不能插入静止FT Tare段。" ...
     " max|dq| = %.6e rad/s"],...
    maxPregraspVelocity);


assert( ...
    maxPregraspAcceleration ...
    <= pregraspAccelerationTolerance,...
    ...
    ["Home-to-PreGrasp轨迹末端加速度不接近0，" ...
     "不能插入静止FT Tare段。" ...
     " max|ddq| = %.6e rad/s^2"],...
    maxPregraspAcceleration);



%% =========================================================
% 9. FT tare duration
%% =========================================================

T_grasp_tare = ...
    0.30;


numberOfTareSamples = ...
    round( ...
    T_grasp_tare/TsHome);


T_grasp_tare_actual = ...
    numberOfTareSamples ...
    * TsHome;


assert( ...
    abs( ...
    T_grasp_tare_actual ...
    - T_grasp_tare) ...
    <= 1e-10,...
    ...
    "T_grasp_tare必须是轨迹采样周期的整数倍。");



%% =========================================================
% 10. Three important grasp times
%% =========================================================

% ---------------------------------------------------------
% Arrival at PreGrasp
%
% Here:
%
% graspStageEnable : 0 -> 1
%
% Supervisor:
%
% mode = TARE
% ---------------------------------------------------------

T_pregrasp_arrival = ...
    tHome(end);


% Compatibility alias

T_pregrasp_start = ...
    T_pregrasp_arrival;


% ---------------------------------------------------------
% FT tare completed
%
% Nominal PreGrasp -> Grasp motion begins.
%
% Contact detection becomes active here.
% ---------------------------------------------------------

T_nominal_grasp_start = ...
    T_pregrasp_arrival ...
    + T_grasp_tare_actual;


% ---------------------------------------------------------
% Original nominal PreGrasp -> Grasp trajectory ends
% ---------------------------------------------------------

T_nominal_grasp_end = ...
    T_nominal_grasp_start ...
    + tGrasp(end);



%% =========================================================
% 11. Construct static PreGrasp tare segment
%% =========================================================

tTare = ...
    T_pregrasp_arrival ...
    + ...
    (1:numberOfTareSamples).' ...
    * TsHome;


numberOfTarePoints = ...
    numel(tTare);


qTare = ...
    repmat( ...
        qHome(end,:),...
        numberOfTarePoints,...
        1);


dqTare = ...
    zeros( ...
        numberOfTarePoints,...
        12);


ddqTare = ...
    zeros( ...
        numberOfTarePoints,...
        12);



%% =========================================================
% 12. Shift nominal PreGrasp -> Grasp to global time
%
% tGrasp(1)=0 is the repeated PreGrasp sample,
% therefore it is removed.
%% =========================================================

tGraspGlobal = ...
    T_nominal_grasp_start ...
    + tGrasp(2:end);



%% =========================================================
% 13. Assemble complete nominal reference
%% =========================================================

t = [
    tHome
    tTare
    tGraspGlobal
];


q_ref = [
    qHome
    qTare
    qGraspNominal(2:end,:)
];


dq_ref = [
    dqHome
    dqTare
    dqGraspNominal(2:end,:)
];


ddq_ref = [
    ddqHome
    ddqTare
    ddqGraspNominal(2:end,:)
];



%% =========================================================
% 14. Verify assembled trajectory
%% =========================================================


assert( ...
    all(diff(t)>0),...
    "组合轨迹时间必须严格递增。");


assert( ...
    isequal( ...
        size(q_ref),...
        size(dq_ref),...
        size(ddq_ref)),...
    ...
    "组合轨迹q/dq/ddq尺寸不一致。");


assert( ...
    size(q_ref,1)==numel(t) ...
    && ...
    size(q_ref,2)==12,...
    ...
    "组合轨迹必须为N×12。");


assert( ...
    abs( ...
    t(end) ...
    - T_nominal_grasp_end) ...
    <= 1e-10,...
    ...
    "组合轨迹最终时刻与T_nominal_grasp_end不一致。");


%% =========================================================
% 15. Important robot configurations
%% =========================================================

%% ---------------------------------------------------------
% Initial configuration
%% ---------------------------------------------------------

q_initial = ...
    q_ref(1,:).';


dq_initial = ...
    dq_ref(1,:).';


ddq_initial = ...
    ddq_ref(1,:).';



%% ---------------------------------------------------------
% PreGrasp configuration
%
% IMPORTANT:
%
% qPreArm is NOT q_ref(end).
%% ---------------------------------------------------------

qPreArm = ...
    qHome(end,:).';


dqPreArm = ...
    dqHome(end,:).';


ddqPreArm = ...
    ddqHome(end,:).';



%% ---------------------------------------------------------
% Nominal Grasp configuration
%% ---------------------------------------------------------

qNominalGraspArm = ...
    qGraspNominal(end,:).';


dqNominalGraspArm = ...
    dqGraspNominal(end,:).';


ddqNominalGraspArm = ...
    ddqGraspNominal(end,:).';



%% =========================================================
% 15.1 PreGrasp TCP poses
%% =========================================================

qFullPre = ...
    localArm12ToFull12( ...
        qPreArm,...
        qFullRef);


TLeftPre = ...
    getTransform( ...
        robotKin,...
        qFullPre.',...
        leftEE);


TRightPre = ...
    getTransform( ...
        robotKin,...
        qFullPre.',...
        rightEE);



%% =========================================================
% 15.2 Nominal Grasp TCP poses
%
% These two variables are MATLAB Function Parameters used by:
%
% GraspReferenceGenerator
%
%   TLeftNominalGrasp
%   TRightNominalGrasp
%% =========================================================

qFullNominalGrasp = ...
    localArm12ToFull12( ...
        qNominalGraspArm,...
        qFullRef);


TLeftNominalGrasp = ...
    getTransform( ...
        robotKin,...
        qFullNominalGrasp.',...
        leftEE);


TRightNominalGrasp = ...
    getTransform( ...
        robotKin,...
        qFullNominalGrasp.',...
        rightEE);



%% =========================================================
% 15.3 TCP pose dimension checks
%% =========================================================

assert( ...
    isequal(size(qPreArm),[12 1]),...
    "qPreArm must be 12x1.");


assert( ...
    isequal(size(qNominalGraspArm),[12 1]),...
    "qNominalGraspArm must be 12x1.");


assert( ...
    isequal(size(qFullPre),[12 1]),...
    "qFullPre must be 12x1.");


assert( ...
    isequal(size(qFullNominalGrasp),[12 1]),...
    "qFullNominalGrasp must be 12x1.");


assert( ...
    isequal(size(TLeftPre),[4 4]),...
    "TLeftPre must be 4x4.");


assert( ...
    isequal(size(TRightPre),[4 4]),...
    "TRightPre must be 4x4.");


assert( ...
    isequal(size(TLeftNominalGrasp),[4 4]),...
    "TLeftNominalGrasp must be 4x4.");


assert( ...
    isequal(size(TRightNominalGrasp),[4 4]),...
    "TRightNominalGrasp must be 4x4.");



%% =========================================================
% 15.4 Verify TCP rotations
%% =========================================================

RLPre = ...
    TLeftPre(1:3,1:3);

RRPre = ...
    TRightPre(1:3,1:3);

RLGrasp = ...
    TLeftNominalGrasp(1:3,1:3);

RRGrasp = ...
    TRightNominalGrasp(1:3,1:3);


assert( ...
    norm(RLPre.'*RLPre-eye(3),"fro") < 1e-8,...
    "Left PreGrasp rotation matrix invalid.");


assert( ...
    norm(RRPre.'*RRPre-eye(3),"fro") < 1e-8,...
    "Right PreGrasp rotation matrix invalid.");


assert( ...
    norm(RLGrasp.'*RLGrasp-eye(3),"fro") < 1e-8,...
    "Left nominal Grasp rotation matrix invalid.");


assert( ...
    norm(RRGrasp.'*RRGrasp-eye(3),"fro") < 1e-8,...
    "Right nominal Grasp rotation matrix invalid.");



%% =========================================================
% 15.5 Cartesian approach displacement diagnostics
%% =========================================================

dLeftNominal = ...
    norm( ...
    TLeftNominalGrasp(1:3,4) ...
    - TLeftPre(1:3,4));


dRightNominal = ...
    norm( ...
    TRightNominalGrasp(1:3,4) ...
    - TRightPre(1:3,4));



%% =========================================================
% 16. Create From Workspace timeseries
%% =========================================================

q_ref_ts = ...
    timeseries( ...
        q_ref,...
        t);

q_ref_ts.Name = ...
    "q_ref";


dq_ref_ts = ...
    timeseries( ...
        dq_ref,...
        t);

dq_ref_ts.Name = ...
    "dq_ref";


ddq_ref_ts = ...
    timeseries( ...
        ddq_ref,...
        t);

ddq_ref_ts.Name = ...
    "ddq_ref";



%% =========================================================
% 17. Verify MuJoCo initial arm configuration
%% =========================================================

xmlInitialArm = ...
    zeros(12,1);


xmlInitialTolerance = ...
    deg2rad(0.5);


xmlInitialError = ...
    max( ...
    abs( ...
        q_initial ...
        - xmlInitialArm));


assert( ...
    xmlInitialError ...
    <= xmlInitialTolerance,...
    ...
    ["组合轨迹没有从MuJoCo XML零位开始：" ...
     "最大误差=%.6f deg。"],...
    rad2deg(xmlInitialError));




%% =========================================================
% 18. Initial arm inertia matrix
%% =========================================================


qFull0 = ...
    localArm12ToFull12( ...
        q_initial,...
        qFullRef);


MFull0 = ...
    massMatrix( ...
        robotNom,...
        qFull0);


M0 = ...
    MFull0( ...
        armIdx,...
        armIdx);


Jeq = ...
    diag(M0);




%% =========================================================
% 19. Computed Torque gains
%
% Free-space joints J1-J3 keep the original bandwidth.
%
% Contact-sensitive joints J4-J6 use equal left/right gains.
%
% This avoids exciting the bilateral contact mode with the former
% asymmetric J4 bandwidth (left 200 rad/s, right 100 rad/s).
%% =========================================================

wnCTLeft = [
    20.0
    20.0
    20.5
    22.8
    22.2
    22.2
];


wnCTRight = [
    20.0
    20.0
    20.5
    22.8
    22.2
    22.2
];


zetaCTLeft = ...
    1.1*ones(6,1);


zetaCTRight = ...
    1.1*ones(6,1);


wnCT = [
    wnCTLeft
    wnCTRight
];


zetaCT = [
    zetaCTLeft
    zetaCTRight
];


Ksp = ...
    diag(wnCT.^2);


Ksd = ...
    diag( ...
        2 .* zetaCT .* wnCT);



%% =========================================================
% 20. Existing velocity-loop PI parameters
%% =========================================================

wnVelArm = [
    8
    8
    8
    10
    10
    10
];


wnVel = [
    wnVelArm
    wnVelArm
];


zetaVel = ...
    0.7;


Kvp = ...
    diag( ...
        2*zetaVel ...
        .* Jeq ...
        .* wnVel);


Kvi = ...
    diag( ...
        Jeq ...
        .* wnVel.^2);



%% =========================================================
% 21. Existing outer position correction
%% =========================================================

KqOuterArm = [
    2
    2
    2
    3
    3
    3
];


KqOuter = ...
    diag([
    KqOuterArm
    KqOuterArm
]);



%% =========================================================
% 22. Joint velocity and torque limits
%% =========================================================

qdMaxArm = [
    3.14
    3.14
    3.14
    3.49
    3.49
    3.49];


qdMax = ...
    0.95 * [
    qdMaxArm
    qdMaxArm
];


qdMaxGrasp = ...
    qdMax;


tauMaxArm = [104;104;69;69;34;34];

tauMax = [
    tauMaxArm
    tauMaxArm
];


tauMin = ...
    -tauMax;



%% =========================================================
% 23. Joint position limits
%% =========================================================

[qMinArm,qMaxArm] = ...
    localGetArmLimits(robotNom);


assert( ...
    all(isfinite(qMinArm)));


assert( ...
    all(isfinite(qMaxArm)));


assert( ...
    all(qMaxArm>qMinArm));



%% =========================================================
% 24. Contact detection
%% =========================================================

F_touch_on = ...
    1.0;          % N


F_touch_off = ...
    0.5;          % N


T_contact_confirm = ...
    0.05;         % s


T_contact_lost = ...
    0.10;         % s


T_both_settle = ...
    0.15;         % s
%
% 原来0.10 s。
%
% 25 N目标下稍微增加，
% 先确认双边接触稳定后再进入force ramp。



%% =========================================================
% 25. Six-axis FT processing
%% =========================================================

fc_force = ...
    15;


alpha_force = ...
    exp( ...
        -2*pi*fc_force*Ts_ctrl);


% Current assumption:
%
% force sensor local Z is aligned with TCP local Z.

normalAxisSensor = ...
    [0;0;1];


% Must be verified by individual compression test:
%
% compression toward object -> positive force.

forceSignL = ...
    1;


forceSignR = ...
    1;



%% =========================================================
% 26. Force-control parameters
%
% TARGET:
%
% 25 N grasp force
%% =========================================================

F_hold = ...
    25.0;         % N


% ---------------------------------------------------------
% For 25 N do NOT ramp as fast as the previous 5 N test.
%
% Use a smoother 3 s quintic ramp first.
% ---------------------------------------------------------

T_force_ramp = ...
    3.0;          % s


% ---------------------------------------------------------
% 25 N target force tolerance
%
% First commissioning:
%
% 24~26 N is accepted.
% ---------------------------------------------------------

F_tol = ...
    0.1;          % N


% ---------------------------------------------------------
% Left/right force difference
%
% For 25 N target:
%
% |FL-FR| <= 2 N
% ---------------------------------------------------------

F_balance_tol = ...
    2.0;          % N


% ---------------------------------------------------------
% Hard safety limit
%
% IMPORTANT:
%
% Must be greater than F_hold.
%
% Current choice:
%
% target = 25 N
% hard limit = 40 N
%
% gives 15 N safety headroom.
% ---------------------------------------------------------

F_hard_max = ...
    40.0;         % N


assert( ...
    F_hard_max > F_hold,...
    ...
    "F_hard_max must be greater than F_hold.");


assert( ...
    F_touch_on < F_hold,...
    ...
    "F_touch_on must be smaller than F_hold.");



%% =========================================================
% 27. Online search parameters
%
% IMPORTANT:
%
% This does NOT recreate the original 20 mm approach.
%
% Original PreGrasp -> Nominal Grasp is still executed by
% q_ref/dq_ref/ddq_ref.
%
% Online control only handles:
%
%   - remaining nominal distance after early takeover
%   - up to 25 mm additional search
%% =========================================================

dSearchMax = ...
    0.025;          % 25 mm


T_search = ...
    12.5;           % s


% Quintic:
%
% max(ds/dt) = 1.875/T
%
% therefore a 5 mm quintic completed in 2.5 s has:

vSearchMax = ...
    1.875 ...
    * dSearchMax ...
    / T_search;


T_nominal_approach = ...
    tGrasp(end);


% T_acquire_max has been REMOVED.
%
% Search termination is now determined by:
%
% GraspReferenceGenerator.searchFinished



%% =========================================================
% 28. Fixed admittance parameters
%
% 25 N initial commissioning values
%% =========================================================

% Virtual mass

Md0 = ...
    2.0;


% ---------------------------------------------------------
% Increase damping relative to the old 800 Ns/m.
%
% 25 N target has a larger force step, therefore use a more
% conservative first test.
% ---------------------------------------------------------

Bd0 = ...
    1200.0;       % N*s/m


% ---------------------------------------------------------
% Measured-force-rate damping
%
% The additional term is:
%
%   -KfDot*dFg/dt
%
% in the admittance force error.  It damps the contact-force
% transient directly.  Since dFg/dt = 0 at steady state, it
% does not alter the required static gain Fg/Fd = 1.
% ---------------------------------------------------------

KfDot = ...
    1.5;          % s; tested Elfin3 force-rate damping


fcForceDot = ...
    5.0;          % Hz


alphaForceDot = ...
    exp( ...
        -2*pi*fcForceDot*Ts_ctrl);


% First version:
%
% no virtual stiffness

KdAdm = ...
    0;


% ---------------------------------------------------------
% delta:
%
% total extra bilateral closing displacement.
%
% Each arm receives delta/2.
%
% Keep 5 mm total first.
%
% Do NOT enlarge this just because F_hold is 25 N.
% If 25 N cannot be reached before saturation,
% inspect actual contact stiffness first.
% ---------------------------------------------------------

deltaMax = ...
    0.005;        % m


% ---------------------------------------------------------
% Elfin3 tested correction-speed limit.  The former 0.3 mm/s limit
% prolonged recovery after the force ramp and during transport.
% ---------------------------------------------------------

deltaDotMax = ...
    0.00045;       % m/s


deltaDotTol = ...
    2e-4;         % m/s


% ---------------------------------------------------------
% Differential-force balance channel
%
% Fbalance = FL-FR.
%
% A positive value reduces left closure and increases right closure,
% while preserving the total closure delta.
%
% The per-arm closure is always constrained to be nonnegative, so the
% controller cannot open beyond the bilateral-contact reference pose.
% ---------------------------------------------------------

kForceBalance = ...
    2e-5;         % m/(N*s)


FBalanceDeadband = ...
    0.2;          % N


balanceDotMax = ...
    1e-4;         % m/s


balanceMax = ...
    1e-3;         % m



%% =========================================================
% 29. Cartesian feedback
%
% Error convention:
%
% error = current - desired
%
% Vcmd = Vdes - K*error
%% =========================================================

Ka = ...
    diag([
    3 3 3 ...
    2 2 2
]);


Kr = ...
    diag([
    4 4 4 ...
    3 3 3
]);



%% =========================================================
% 30. Damped least squares
%% =========================================================

lambdaA = ...
    0.03;


lambdaR = ...
    0.03;



%% =========================================================
% 31. Null-space
%
% First commissioning test:
%
% keep disabled.
%% =========================================================

kNull = ...
    0;



%% =========================================================
% 32. Grasp-complete criteria
%% =========================================================

eaTol = ...
    3e-3;


erTol = ...
    5e-3;


% 25 N force:
%
% require a slightly longer stable dwell.

T_grasp_confirm = ...
    2.0;          % s



%% =========================================================
% 33. q_grasp acceleration generation
%% =========================================================

fc_ddq = ...
    15;


alpha_ddq = ...
    exp( ...
        -2*pi*fc_ddq*Ts_ctrl);


ddqPeakOld = ...
    max( ...
        abs(ddq_ref),...
        [],...
        1).';


ddqMaxGrasp = ...
    max( ...
        1.5*ddqPeakOld,...
        ones(12,1));



%% =========================================================
% 34. Adaptive admittance identification
%% =========================================================

% First complete commissioning:
%
% keep adaptive control OFF.
%
% Verify fixed Md0/Bd0 first.

useAdaptiveAdmittance = ...
    true;


N_ident = ...
    100;


% Elfin3 controller: 250 Hz / 5 = 50 Hz QP update.
% Keeping the former decimation of 20 reduced adaptation to 12.5 Hz.

identDecimation = ...
    5;


rhoIdent = ...
    1e-3;


BeMin = ...
    0;


BeMax = ...
    3000;


KeMin = ...
    100;


KeMax = ...
    2e5;


% ---------------------------------------------------------
% Complete second-order environment model
%
%   Fg-Fcontact0
%       =
%   Me*deltaDDot + Be*deltaDot + Ke*delta
%
% The acceleration regressor is low-pass filtered before it
% enters the QP.  Me is held at its previous estimate whenever
% the acceleration data is not independently observable.
% ---------------------------------------------------------

MeMin = ...
    0;            % kg


MeMax = ...
    10;           % kg


fcIdentAcc = ...
    3.0;          % Hz


alphaIdentAcc = ...
    exp( ...
        -2*pi*fcIdentAcc*Ts_ctrl);


wnAdm = ...
    10;


zetaAdm = ...
    1.2;


MdMin = ...
    0.2;


MdMax = ...
    4000;


BdMin = ...
    50;


BdMax = ...
    80000;


betaAdm = ...
    0.03;



%% =========================================================
% 35. Simulation stop time
%
% t(end) already contains:
%
% Home -> PreGrasp
% FT tare
% PreGrasp -> Nominal Grasp
%
% Therefore do NOT add those phases again.
%% =========================================================

T_grasp_hold_max = ...
    5.0;


minimumSimulationStopTime = ...
    50.0;         % s


simulationStopTime = ...
    max( ...
        minimumSimulationStopTime, ...
        T_nominal_grasp_end ...
        + T_search ...
        + T_both_settle ...
        + T_force_ramp ...
        + T_grasp_confirm ...
        + T_grasp_hold_max ...
        + 1.0);



%% =========================================================
% 36. Optional hold-test reference
%% =========================================================

T_hold = ...
    5.0;


t_hold = ...
    (0:Ts_ctrl:T_hold).';


q_hold_ts = ...
    timeseries( ...
        zeros(numel(t_hold),12),...
        t_hold);


dq_hold_ts = ...
    timeseries( ...
        zeros(numel(t_hold),12),...
        t_hold);


ddq_hold_ts = ...
    timeseries( ...
        zeros(numel(t_hold),12),...
        t_hold);

%%
%3 part ---trasnport
[objectpose,pregrasppose,grasppose] = getpregrasp_grasp_pose([0.45,0.0,0.85],[0,0,0],0.065,0.065);
%% =========================================================
% 3rd stage:
% Closed-chain transport
%% =========================================================

% ---------------------------------------------------------
% First commissioning:
%
% lift object vertically by 5 cm
% ---------------------------------------------------------

% transportDeltaP = [
%     0
%     0
%     0.10
% ];
% 
% % 搬运时间
% T_transport = ...
%     8.0;
%% =========================================================
% Closed-chain continuous transport path
%
% Columns:
%   1. vertical lift
%   2. world +X translation
%   3. vertical descent
%% =========================================================

transportDeltaP = [
     0.00    0.00    0.0
     0.00    -0.20    0.0
     0.30   0.00   -0.30
];

% User-requested minimum duration of each segment.  Long Cartesian
% displacements are automatically stretched so that changing DeltaP does
% not silently increase the object speed/acceleration beyond the validated
% short-distance transport envelope.
transportRequestedSegmentTime = [
    8.0
    4.0
    8.0
];

% Quintic scaling has max(ds/dt)=1.875/T and
% max|d2s/dt2|=5.773503/T^2.  The speed value below preserves the
% previously validated 0.10 m / 8 s (and 0.05 m / 4 s) peak speed.
transportMaxCartesianSpeed = ...
    0.0234375;             % m/s

transportMaxCartesianAcceleration = ...
    0.018;                 % m/s^2

transportSegmentDistance = ...
    sqrt(sum(transportDeltaP.^2,1)).';

transportTimeFromSpeed = ...
    1.875 .* transportSegmentDistance ...
    ./ transportMaxCartesianSpeed;

transportTimeFromAcceleration = ...
    sqrt( ...
        5.773503 .* transportSegmentDistance ...
        ./ transportMaxCartesianAcceleration);

transportSegmentTime = ...
    max( ...
        transportRequestedSegmentTime,...
        max( ...
            transportTimeFromSpeed,...
            transportTimeFromAcceleration));

assert( ...
    all(isfinite(transportSegmentTime)) ...
    && all(transportSegmentTime>0),...
    "Transport segment times must be finite and positive.");

T_transport = ...
    sum(transportSegmentTime);
% ---------------------------------------------------------
% Object pose at the instant before transport
%
% 第一版如果MuJoCo暂时没有物体位姿输出，
% 使用仿真中已知的真实初始物体位姿。
%
% 请与你当前MuJoCo物体实际位姿保持一致。
% ---------------------------------------------------------

objectXYZWorld = [
    0.0
    0
    0.065
];

objectRPYWorld = [
    0
    0
    0
];

RWO0 = ...
    eul2rotm( ...
    [ ...
      objectRPYWorld(3),...
      objectRPYWorld(2),...
      objectRPYWorld(1) ...
    ],...
    "ZYX");

TWOGraspNominal = ...
    eye(4);

TWOGraspNominal(1:3,1:3) = ...
    RWO0;

TWOGraspNominal(1:3,4) = ...
    objectXYZWorld;
%% =========================================================
% Closed-chain relative-task gains
%% =========================================================

wnRelativeTransport = [
    10
    10
    10
    1
    1
    1
];

zetaRelativeTransport = [
    2
    2
    2
    1.5
    1.5
    1.5
];

KprTransport = ...
    diag(wnRelativeTransport.^2);

KvrTransport = ...
    diag( ...
    2 .* ...
    zetaRelativeTransport .* ...
    wnRelativeTransport);
%% =========================================================
% Absolute/master transport-task gains
%% =========================================================

wnAbsoluteTransport = [
    6
    6
    6
    1
    1
    1
];

zetaAbsoluteTransport = [
    2
    2
    2
    1.5
    1.5
    1.5
];

KpaTransport = ...
    diag(wnAbsoluteTransport.^2);

KvaTransport = ...
    diag( ...
    2 .* ...
    zetaAbsoluteTransport .* ...
    wnAbsoluteTransport);

%DLS
lambdaRTransport = ...
    0.02;

lambdaATransport = ...
    0.03;

%第三层关节限位先关闭
kNullTransport = ...
    0;

dNullTransport = ...
    0;
%Jdot滤波
fcJdotTransport = ...
    15;

alphaJdotTransport = ...
    exp( ...
    -2*pi*fcJdotTransport*Ts_ctrl);
%Desired relative acceleration滤波
fcArTransport = ...
    15;

alphaArTransport = ...
    exp( ...
    -2*pi*fcArTransport*Ts_ctrl);
%速度加速度限制
qdMaxTransport = ...
    qdMaxGrasp;

ddqMaxTransport = ...
    ddqMaxGrasp;
%simulationstoptime
simulationStopTime = ...
    max( ...
        minimumSimulationStopTime, ...
        T_nominal_grasp_end ...
        + T_search ...
        + T_both_settle ...
        + T_force_ramp ...
        + T_grasp_confirm ...
        + T_grasp_hold_max ...
        + T_transport ...
        + 1.0);

%% =========================================================
% 37. Print diagnostics
%% =========================================================

fprintf("\n");
fprintf("========================================\n");
fprintf("PreGrasp TCP positions\n");
fprintf("========================================\n");

fprintf("Left:\n");
disp(TLeftPre(1:3,4).');

fprintf("Right:\n");
disp(TRightPre(1:3,4).');


fprintf("\n");
fprintf("========================================\n");
fprintf("Nominal Grasp TCP positions\n");
fprintf("========================================\n");

fprintf("Left:\n");
disp(TLeftNominalGrasp(1:3,4).');

fprintf("Right:\n");
disp(TRightNominalGrasp(1:3,4).');


fprintf( ...
    "Left PreGrasp -> Nominal Grasp = %.3f mm\n",...
    1000*dLeftNominal);


fprintf( ...
    "Right PreGrasp -> Nominal Grasp = %.3f mm\n",...
    1000*dRightNominal);


fprintf("\n");

fprintf( ...
    "Full mass matrix = %dx%d\n",...
    size(MFull0,1),...
    size(MFull0,2));


fprintf( ...
    "Arm mass matrix  = %dx%d\n",...
    size(M0,1),...
    size(M0,2));


fprintf("\n");
fprintf("========================================\n");
fprintf("Elfin3 Dual-Arm Main Init Complete\n");
fprintf("========================================\n");


fprintf( ...
    "Ts_ctrl                = %.6f s (%.1f Hz)\n",...
    Ts_ctrl,...
    1/Ts_ctrl);


fprintf( ...
    "Ts_plant               = %.6f s\n",...
    Ts_plant);


fprintf( ...
    "Trajectory points      = %d\n",...
    numel(t));


fprintf( ...
    "Trajectory Ts          = %.6f s\n",...
    Ts_traj);


fprintf("\n--- Key grasp times ---\n");


fprintf( ...
    "PreGrasp arrival       = %.6f s\n",...
    T_pregrasp_arrival);


fprintf( ...
    "FT tare duration       = %.6f s\n",...
    T_grasp_tare_actual);


fprintf( ...
    "Nominal grasp start    = %.6f s\n",...
    T_nominal_grasp_start);


fprintf( ...
    "Nominal grasp end      = %.6f s\n",...
    T_nominal_grasp_end);


fprintf( ...
    "Combined t(end)        = %.6f s\n",...
    t(end));


fprintf("\n--- Join errors ---\n");


fprintf( ...
    "q    = %.3e\n",...
    qJoinError);


fprintf( ...
    "dq   = %.3e\n",...
    dqJoinError);


fprintf( ...
    "ddq  = %.3e\n",...
    ddqJoinError);


fprintf("\n--- Grasp parameters ---\n");


fprintf( ...
    "F_touch               = %.2f N\n",...
    F_touch_on);


fprintf( ...
    "F_hold                = %.2f N\n",...
    F_hold);


fprintf( ...
    "F_hard_max            = %.2f N\n",...
    F_hard_max);


fprintf( ...
    "Force tolerance       = %.2f N\n",...
    F_tol);


fprintf( ...
    "Balance tolerance     = %.2f N\n",...
    F_balance_tol);


fprintf( ...
    "Force ramp time       = %.2f s\n",...
    T_force_ramp);


fprintf( ...
    "Extra search          = %.1f mm\n",...
    1000*dSearchMax);


fprintf( ...
    "Search peak speed     = %.3f mm/s\n",...
    1000*vSearchMax);


fprintf( ...
    "Md0                   = %.3f kg\n",...
    Md0);


fprintf( ...
    "Bd0                   = %.3f N*s/m\n",...
    Bd0);


fprintf( ...
    "deltaMax              = %.3f mm\n",...
    1000*deltaMax);


fprintf( ...
    "deltaDotMax           = %.3f mm/s\n",...
    1000*deltaDotMax);


fprintf( ...
    "Adaptive admittance   = %d\n",...
    useAdaptiveAdmittance);


fprintf( ...
    "Transport requested T = [%.3f %.3f %.3f] s\n",...
    transportRequestedSegmentTime);


fprintf( ...
    "Transport applied T   = [%.3f %.3f %.3f] s\n",...
    transportSegmentTime);


fprintf( ...
    "Transport peak speed  = [%.4f %.4f %.4f] m/s\n",...
    1.875 .* transportSegmentDistance ./ transportSegmentTime);


fprintf( ...
    "simulationStopTime    = %.3f s\n",...
    simulationStopTime);


fprintf("\nController contract: [left6; right6]\n");



%% =========================================================
% Local helper:
% read N x 12 control reference
%% =========================================================

function [time,q,dq,ddq] = ...
    unpackControlReference( ...
        data,...
        stageName)


requiredFields = [
    "qDesiredRef"
    "dqDesiredRef"
    "ddqDesiredRef"
];


for fieldIndex = ...
        1:numel(requiredFields)


    fieldName = ...
        requiredFields(fieldIndex);


    assert( ...
        isfield(data,fieldName),...
        ...
        "%s文件缺少字段%s。",...
        stageName,...
        fieldName);


    assert( ...
        isa( ...
            data.(fieldName),...
            "timeseries"),...
        ...
        "%s.%s必须是timeseries。",...
        stageName,...
        fieldName);

end


qTS = ...
    data.qDesiredRef;


dqTS = ...
    data.dqDesiredRef;


ddqTS = ...
    data.ddqDesiredRef;


time = ...
    double(qTS.Time(:));


q = ...
    double( ...
        squeeze(qTS.Data));


dq = ...
    double( ...
        squeeze(dqTS.Data));


ddq = ...
    double( ...
        squeeze(ddqTS.Data));


assert( ...
    numel(time)>=2 ...
    && ...
    all(diff(time)>0),...
    ...
    "%s时间必须严格递增且至少包含两个样本。",...
    stageName);


assert( ...
    abs(time(1))<=1e-12,...
    ...
    "%s时间必须从0 s开始。",...
    stageName);


assert( ...
    numel(dqTS.Time)==numel(time) ...
    && ...
    numel(ddqTS.Time)==numel(time),...
    ...
    "%s的q/dq/ddq时间长度不一致。",...
    stageName);


assert( ...
    max( ...
        abs( ...
            double(dqTS.Time(:)) ...
            - time)) ...
    < 1e-10 ...
    && ...
    max( ...
        abs( ...
            double(ddqTS.Time(:)) ...
            - time)) ...
    < 1e-10,...
    ...
    "%s的q/dq/ddq时间向量不一致。",...
    stageName);


assert( ...
    size(q,1)==numel(time) ...
    && ...
    size(q,2)==12,...
    ...
    "%s.q必须为N×12。",...
    stageName);


assert( ...
    isequal( ...
        size(q),...
        size(dq),...
        size(ddq)),...
    ...
    "%s的q/dq/ddq尺寸不一致。",...
    stageName);


assert( ...
    all(isfinite(q),"all") ...
    && ...
    all(isfinite(dq),"all") ...
    && ...
    all(isfinite(ddq),"all"),...
    ...
    "%s包含NaN或Inf。",...
    stageName);

end



%% =========================================================
% Local helper:
% arm12 -> full12
%% =========================================================

function qFull = ...
    localArm12ToFull12( ...
        qArm,...
        qFullReference)


qArm = ...
    qArm(:);


qFullReference = ...
    qFullReference(:);


assert( ...
    numel(qArm)==12,...
    "qArm must contain 12 joints.");


assert( ...
    numel(qFullReference)==12,...
    "qFullReference must contain 12 joints.");


qFull = ...
    qFullReference;


qFull(1:12) = ...
    qArm;

end



%% =========================================================
% Local helper:
% arm joint position limits
%% =========================================================

function [qMinArm,qMaxArm] = ...
    localGetArmLimits(robot)


jointNames = [
    "l_elfin_joint1"
    "l_elfin_joint2"
    "l_elfin_joint3"
    "l_elfin_joint4"
    "l_elfin_joint5"
    "l_elfin_joint6"
    "r_elfin_joint1"
    "r_elfin_joint2"
    "r_elfin_joint3"
    "r_elfin_joint4"
    "r_elfin_joint5"
    "r_elfin_joint6"
];


qMinArm = ...
    zeros(12,1);


qMaxArm = ...
    zeros(12,1);


for i = ...
        1:12


    found = ...
        false;


    for k = ...
            1:numel(robot.Bodies)


        joint = ...
            robot.Bodies{k}.Joint;


        if string(joint.Name) ...
                == jointNames(i)


            limits = ...
                joint.PositionLimits;


            qMinArm(i) = ...
                limits(1);


            qMaxArm(i) = ...
                limits(2);


            found = ...
                true;


            break;

        end

    end


    if ~found

        error( ...
            "Joint %s not found.",...
            jointNames(i));

    end

end

end
