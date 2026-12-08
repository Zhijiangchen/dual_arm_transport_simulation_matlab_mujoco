function result = plan_pregrasp_to_grasp( ...
    cfg,obstacle,qPregrasp,options)
%PLAN_PREGRASP_TO_GRASP 生成Elfin3双臂预抓取到抓取的12关节控制参考。
%
% 规划顺序：
%   1. 仅转动左右joint_6，按指定世界参考轴完成工具滚转对准；
%   2. 姿态保持不变，双臂分别沿各自TCP局部+Z直线前进；
%   3. 以路径参数s积分主从零空间ODE，得到平滑的q(s)；
%   4. 用链式法则解析组合五次标度的sd/sdd，得到dq/ddq；
%   5. 严格检查关节限位、速度、加速度和整条路径碰撞。
%
% 这一阶段是接触前的几何接近规划，不使用RRT、Shortcut、B样条或
% TOPPRA，也不包含接触力建立、导纳控制和闭链搬运。
%
% 输入：
%   cfg         - dual_arm_efin3_config生成的配置。
%   obstacle    - obstacle_create生成的碰撞环境。
%   qPregrasp   - 上一轮RRT控制参考的最后一个1×14关节构型。
%   options     - 可选运行参数，见fillPlannerDefaults。
%
% 输出result：
%   success/reason
%   time/q/dq/ddq
%   qPregrasp/qAligned/qGrasp
%   alignmentReport/approachReport/pathValidation
%   desiredLeftTransforms/desiredRightTransforms

if nargin < 4 || isempty(options)
    options = struct();
end

options = fillPlannerDefaults(cfg,options);
qPregrasp = validateInputs(cfg,obstacle,qPregrasp);

result = initializeResult(qPregrasp,options);
planningTimer = tic;

%% 1. 仅转动左右joint_6完成工具滚转对准

alignmentOptions = struct( ...
    "worldXAxis",options.worldXAxis, ...
    "finiteDifferenceStep",options.finiteDifferenceStep, ...
    "angleTolerance",options.alignmentAngleTolerance);

[qAligned,alignmentReport] = ...
    align_dual_joint6_world_x( ...
        cfg,qPregrasp,alignmentOptions);

result.qAligned = qAligned;
result.alignmentReport = alignmentReport;

if ~alignmentReport.success
    result.reason = alignmentReport.reason;
    result.computationTime = toc(planningTimer);
    return;
end

[alignmentTime,alignmentQ,alignmentDQ,alignmentDDQ] = ...
    createJoint7AlignmentTrajectory( ...
        cfg,qPregrasp,qAligned,options);

%% 2. 沿左右TCP局部+Z生成五次时间标度直线接近轨迹

[approachTime,approachQ,approachDQ,approachDDQ,approachData] = ...
    createCartesianApproach( ...
        cfg,qAligned,options);

if ~approachData.success
    result.reason = approachData.reason;
    result.approachReport = approachData;
    result.computationTime = toc(planningTimer);
    return;
end

%% 3. 合并两个阶段的解析速度、加速度参考

if numel(alignmentTime) == 1
    time = approachTime;
    q = approachQ;
    dq = approachDQ;
    ddq = approachDDQ;
    alignmentEndIndex = 1;
else
    time = [ ...
        alignmentTime; ...
        alignmentTime(end)+approachTime(2:end)];
    q = [alignmentQ;approachQ(2:end,:)];
    dq = [alignmentDQ;approachDQ(2:end,:)];
    ddq = [alignmentDDQ;approachDDQ(2:end,:)];
    alignmentEndIndex = size(alignmentQ,1);
end

dq(1,:) = 0;
dq(end,:) = 0;
ddq(1,:) = 0;
ddq(end,:) = 0;

%% 4. 轨迹约束与碰撞复检

constraintReport = assessTrajectoryConstraints( ...
    cfg,q,dq,ddq,options);

validationObstacle = obstacle;
allowedContactPairs = strings(0,2);
if options.allowHarvestToolContact
    allowedContactPairs = [ ...
        options.allowedContactBodyNames(:), ...
        repmat(options.contactObjectName, ...
            numel(options.allowedContactBodyNames),1)];
    validationObstacle.allowedEnvironmentContactPairs = ...
        allowedContactPairs;
end

if options.validateCollision
    [collisionFree,pathValidation] = ...
        RRT_ValidatePath( ...
            q,validationObstacle,options.validationTimeBudget);
else
    collisionFree = true;
    pathValidation = struct( ...
        "reason","validation_disabled", ...
        "numberOfNodes",size(q,1));
end

result.time = time;
result.q = q;
result.dq = dq;
result.ddq = ddq;
result.qGrasp = q(end,:);
result.alignmentEndIndex = alignmentEndIndex;
result.approachStartIndex = alignmentEndIndex;
result.alignmentTime = alignmentTime;
result.approachTime = approachTime;
result.alignmentQ = alignmentQ;
result.approachQ = approachQ;
result.approachReport = approachData;
result.constraintReport = constraintReport;
result.pathValidation = pathValidation;
result.allowedContactPairs = allowedContactPairs;
result.desiredLeftTransforms = concatenateDesiredTransforms( ...
    alignmentQ,cfg,approachData.desiredLeftTransforms);
result.desiredRightTransforms = concatenateDesiredTransforms( ...
    alignmentQ,cfg,approachData.desiredRightTransforms,false);

allConstraintsSatisfied = ...
    constraintReport.positionFeasible && ...
    constraintReport.velocityFeasible && ...
    constraintReport.accelerationFeasible && ...
    constraintReport.boundaryConditionsSatisfied;

result.success = allConstraintsSatisfied && collisionFree;
if ~constraintReport.positionFeasible
    result.reason = "joint_position_limit_violation";
elseif ~constraintReport.velocityFeasible
    result.reason = "joint_velocity_limit_violation";
elseif ~constraintReport.accelerationFeasible
    result.reason = "joint_acceleration_limit_violation";
elseif ~constraintReport.boundaryConditionsSatisfied
    result.reason = "trajectory_boundary_condition_violation";
elseif ~collisionFree
    result.reason = "path_collision_validation_failed:" + ...
        string(pathValidation.reason);
else
    result.reason = "success";
end

result.computationTime = toc(planningTimer);

end


function options = fillPlannerDefaults(cfg,options)

defaults = struct();
defaults.sampleTime = cfg.controlPeriod;
defaults.approachDistance = 0.02;
defaults.approachDuration = 2.0;
defaults.minimumAlignmentDuration = 0.50;
defaults.alignmentDurationSafetyFactor = 1.10;
defaults.worldXAxis = [0,1,0];
defaults.finiteDifferenceStep = 1e-6;
defaults.alignmentAngleTolerance = deg2rad(0.05);
defaults.positionTolerance = 2e-5;
defaults.orientationTolerance = deg2rad(0.05);
defaults.dlsLambdaAbsolute = 2e-3;
defaults.dlsLambdaRelative = 2e-3;
defaults.nullSpaceGain = 1e-3;
defaults.absolutePathFeedbackGain = ...
    diag([10,10,10,8,8,8]);
defaults.relativePathFeedbackGain = ...
    diag([10,10,10,8,8,8]);
defaults.maximumPathIntegrationStep = 0.005;
defaults.pathSecondDerivativeStep = 1e-4;
defaults.validateCollision = true;
defaults.validationTimeBudget = 120.0;
defaults.allowHarvestToolContact = true;
defaults.contactObjectName = "harvest_object";
defaults.allowedContactBodyNames = [ ...
    string(cfg.leftToolBodyName); ...
    string(cfg.rightToolBodyName)];
defaults.velocityTolerance = 1e-7;
defaults.accelerationTolerance = 1e-6;
defaults.visualizationViewAngle = cfg.visualization.viewAngle;

fieldNames = string(fieldnames(defaults));
for k = 1:numel(fieldNames)
    fieldName = fieldNames(k);
    if ~isfield(options,fieldName)
        options.(fieldName) = defaults.(fieldName);
    end
end

positiveScalarFields = [ ...
    "sampleTime","approachDistance","approachDuration", ...
    "minimumAlignmentDuration","alignmentDurationSafetyFactor", ...
    "finiteDifferenceStep","alignmentAngleTolerance", ...
    "positionTolerance","orientationTolerance", ...
    "dlsLambdaAbsolute","dlsLambdaRelative", ...
    "maximumPathIntegrationStep", ...
    "pathSecondDerivativeStep", ...
    "validationTimeBudget"];

for k = 1:numel(positiveScalarFields)
    fieldName = positiveScalarFields(k);
    validateattributes(options.(fieldName), ...
        {'numeric'},{'scalar','real','finite','positive'}, ...
        mfilename,"options."+fieldName);
end

validateattributes(options.nullSpaceGain, ...
    {'numeric'},{'scalar','real','finite','nonnegative'}, ...
    mfilename,"options.nullSpaceGain");

if ~(islogical(options.allowHarvestToolContact) && ...
        isscalar(options.allowHarvestToolContact))
    error( ...
        "plan_pregrasp_to_grasp:AllowContactFlag", ...
        "allowHarvestToolContact必须是逻辑标量。");
end
options.contactObjectName = string(options.contactObjectName);
options.allowedContactBodyNames = ...
    string(options.allowedContactBodyNames(:));
if ~isscalar(options.contactObjectName) || ...
        strlength(options.contactObjectName) == 0 || ...
        any(strlength(options.allowedContactBodyNames) == 0)
    error( ...
        "plan_pregrasp_to_grasp:AllowedContactNames", ...
        "允许接触的环境对象和末端body名称不能为空。");
end

validatePathFeedbackGain( ...
    options.absolutePathFeedbackGain, ...
    "options.absolutePathFeedbackGain");
validatePathFeedbackGain( ...
    options.relativePathFeedbackGain, ...
    "options.relativePathFeedbackGain");

options.worldXAxis = options.worldXAxis(:).';
if numel(options.worldXAxis) ~= 3 || ...
        any(~isfinite(options.worldXAxis)) || ...
        norm(options.worldXAxis) <= eps
    error( ...
        "plan_pregrasp_to_grasp:WorldXAxis", ...
        "options.worldXAxis必须是有限非零三维向量。");
end


function validatePathFeedbackGain(gainMatrix,argumentName)

if ~isnumeric(gainMatrix) || ...
        ~isequal(size(gainMatrix),[6,6]) || ...
        any(~isfinite(gainMatrix),"all")
    error( ...
        "plan_pregrasp_to_grasp:PathFeedbackGain", ...
        "%s必须是有限的6×6矩阵。",argumentName);
end

end
options.worldXAxis = options.worldXAxis/norm(options.worldXAxis);

if numel(options.visualizationViewAngle) ~= 2 || ...
        any(~isfinite(options.visualizationViewAngle))
    error( ...
        "plan_pregrasp_to_grasp:VisualizationViewAngle", ...
        "options.visualizationViewAngle必须是有限的[azimuth,elevation]。");
end
options.visualizationViewAngle = ...
    options.visualizationViewAngle(:).';

end


function q = validateInputs(cfg,obstacle,q)

q = q(:).';
if numel(q) ~= cfg.nq || any(~isfinite(q))
    error( ...
        "plan_pregrasp_to_grasp:ConfigurationDimension", ...
        "qPregrasp必须是有限的1×%d关节向量。",cfg.nq);
end

if obstacle.nq ~= cfg.nq
    error( ...
        "plan_pregrasp_to_grasp:ObstacleDimension", ...
        "obstacle.nq与cfg.nq不一致。");
end

[stateValid,stateDetail] = RRT_StateValid(q,obstacle);
if ~stateValid
    error( ...
        "plan_pregrasp_to_grasp:InvalidPregrasp", ...
        "输入预抓取构型无效：%s。",string(stateDetail.reason));
end

end


function result = initializeResult(qPregrasp,options)

result = struct();
result.success = false;
result.reason = "not_started";
result.computationTime = NaN;
result.time = [];
result.q = [];
result.dq = [];
result.ddq = [];
result.qPregrasp = qPregrasp;
result.qAligned = [];
result.qGrasp = [];
result.alignmentReport = [];
result.approachReport = [];
result.constraintReport = [];
result.pathValidation = [];
result.allowedContactPairs = strings(0,2);
result.options = options;

end


function [time,q,dq,ddq] = createJoint7AlignmentTrajectory( ...
    cfg,qStart,qGoal,options)

deltaQ = qGoal-qStart;

if max(abs(deltaQ)) <= options.alignmentAngleTolerance
    time = 0;
    q = qStart;
    dq = zeros(1,cfg.nq);
    ddq = zeros(1,cfg.nq);
    return;
end

maximumVelocityFactor = 1.875;
maximumAccelerationFactor = 10*sqrt(3)/3;

velocityDuration = max( ...
    maximumVelocityFactor*abs(deltaQ)./cfg.qdPlanMax);
accelerationDuration = max(sqrt( ...
    maximumAccelerationFactor*abs(deltaQ)./cfg.qddSoftMax));

duration = max([ ...
    options.minimumAlignmentDuration, ...
    velocityDuration,accelerationDuration]);
duration = options.alignmentDurationSafetyFactor*duration;
duration = ceil(duration/options.sampleTime)*options.sampleTime;

time = (0:options.sampleTime:duration).';
numberOfSamples = numel(time);
q = zeros(numberOfSamples,cfg.nq);
dq = zeros(numberOfSamples,cfg.nq);
ddq = zeros(numberOfSamples,cfg.nq);

for k = 1:numberOfSamples
    [s,sd,sdd] = quinticScaling(time(k),duration);
    q(k,:) = qStart+s*deltaQ;
    dq(k,:) = sd*deltaQ;
    ddq(k,:) = sdd*deltaQ;
end

end


function [time,q,dq,ddq,data] = createCartesianApproach( ...
    cfg,qAligned,options)

duration = ceil( ...
    options.approachDuration/options.sampleTime)*options.sampleTime;
time = (0:options.sampleTime:duration).';
numberOfSamples = numel(time);

alignedFK = rm75_fk(cfg,qAligned);
TLeftStart = alignedFK.TWorldLeftTCP;
TRightStart = alignedFK.TWorldRightTCP;

q = zeros(numberOfSamples,cfg.nq);
q(1,:) = qAligned;
dq = zeros(numberOfSamples,cfg.nq);
ddq = zeros(numberOfSamples,cfg.nq);
pathPosition = zeros(numberOfSamples,1);
pathVelocity = zeros(numberOfSamples,1);
pathAcceleration = zeros(numberOfSamples,1);
qPathDerivative = zeros(numberOfSamples,cfg.nq);
qPathSecondDerivative = zeros(numberOfSamples,cfg.nq);
desiredLeftTransforms = repmat(eye(4),1,1,numberOfSamples);
desiredRightTransforms = repmat(eye(4),1,1,numberOfSamples);
positionErrors = nan(numberOfSamples,2);
orientationErrors = nan(numberOfSamples,2);

desiredLeftTransforms(:,:,1) = TLeftStart;
desiredRightTransforms(:,:,1) = TRightStart;
positionErrors(1,:) = 0;
orientationErrors(1,:) = 0;

data = struct();
data.success = false;
data.reason = "not_started";

% 左右TCP相对于路径参数s的绝对twist。姿态固定，因此角速度为0。
leftPathTwist = [ ...
    options.approachDistance*TLeftStart(1:3,3); ...
    zeros(3,1)];
rightPathTwist = [ ...
    options.approachDistance*TRightStart(1:3,3); ...
    zeros(3,1)];

for k = 1:numberOfSamples
    [pathPosition(k),pathVelocity(k),pathAcceleration(k)] = ...
        quinticScaling(time(k),duration);

    localAdvance = options.approachDistance*pathPosition(k);

    TLeftDesired = TLeftStart* ...
        trvec2tform([0,0,localAdvance]);
    TRightDesired = TRightStart* ...
        trvec2tform([0,0,localAdvance]);

    desiredLeftTransforms(:,:,k) = TLeftDesired;
    desiredRightTransforms(:,:,k) = TRightDesired;

    if k == 1
        continue;
    end

    [q(k,:),integrationReport] = integratePathIntervalRK4( ...
        cfg,q(k-1,:), ...
        pathPosition(k-1),pathPosition(k), ...
        TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options);

    if ~integrationReport.success
        data.reason = sprintf( ...
            "path_integration_failed_at_sample_%d:%s", ...
            k,integrationReport.reason);
        data.failedSample = k;
        data.desiredLeftTransforms = ...
            desiredLeftTransforms(:,:,1:k);
        data.desiredRightTransforms = ...
            desiredRightTransforms(:,:,1:k);
        return;
    end
end

% 在已积分的q(s)上计算一阶、二阶路径导数。二阶导数是主从ODE
% 向量场沿解轨迹的方向导数，不再对离散q执行1/Ts^2二阶时间差分。
for k = 1:numberOfSamples
    s = pathPosition(k);
    qPathDerivative(k,:) = evaluatePathDerivative( ...
        cfg,s,q(k,:),TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options).';

    qPathSecondDerivative(k,:) = ...
        evaluatePathSecondDerivative( ...
            cfg,s,q(k,:),qPathDerivative(k,:).', ...
            TLeftStart,TRightStart, ...
            leftPathTwist,rightPathTwist,options).';

    dq(k,:) = qPathDerivative(k,:)*pathVelocity(k);
    ddq(k,:) = ...
        qPathSecondDerivative(k,:)*pathVelocity(k)^2 + ...
        qPathDerivative(k,:)*pathAcceleration(k);

    [~,~,TLeftActual,TRightActual,~,~] = ...
        dualRelativeKinematics( ...
            cfg.robot,q(k,:), ...
            cfg.leftEEName,cfg.rightEEName);
    leftError = poseErrorCurrentDesired( ...
        TLeftActual,desiredLeftTransforms(:,:,k));
    rightError = poseErrorCurrentDesired( ...
        TRightActual,desiredRightTransforms(:,:,k));
    positionErrors(k,:) = [ ...
        norm(leftError(1:3)),norm(rightError(1:3))];
    orientationErrors(k,:) = [ ...
        norm(leftError(4:6)),norm(rightError(4:6))];
end

dq([1,end],:) = 0;
ddq([1,end],:) = 0;

finalFK = rm75_fk(cfg,q(end,:));
TLeftGoal = desiredLeftTransforms(:,:,end);
TRightGoal = desiredRightTransforms(:,:,end);

data.success = true;
data.reason = "success";
data.distance = options.approachDistance;
data.duration = duration;
data.TWorldLeftStart = TLeftStart;
data.TWorldRightStart = TRightStart;
data.TWorldLeftGoal = TLeftGoal;
data.TWorldRightGoal = TRightGoal;
data.TWorldLeftFinal = finalFK.TWorldLeftTCP;
data.TWorldRightFinal = finalFK.TWorldRightTCP;
data.desiredLeftTransforms = desiredLeftTransforms;
data.desiredRightTransforms = desiredRightTransforms;
data.positionErrors = positionErrors;
data.orientationErrors = orientationErrors;
data.pathPosition = pathPosition;
data.pathVelocity = pathVelocity;
data.pathAcceleration = pathAcceleration;
data.qPathDerivative = qPathDerivative;
data.qPathSecondDerivative = qPathSecondDerivative;
data.pathIntegrationMethod = "RK4_in_path_parameter_s";
data.derivativeMethod = ...
    "dq=q_s*sd; ddq=q_ss*sd^2+q_s*sdd";
data.maximumPositionError = max(positionErrors,[],1);
data.maximumOrientationError = max(orientationErrors,[],1);
data.finalPositionError = positionErrors(end,:);
data.finalOrientationError = orientationErrors(end,:);

if any(data.maximumPositionError > options.positionTolerance)
    data.success = false;
    data.reason = "cartesian_position_tracking_error_exceeds_tolerance";
elseif any(data.maximumOrientationError > options.orientationTolerance)
    data.success = false;
    data.reason = "cartesian_orientation_tracking_error_exceeds_tolerance";
end

end


function [qEnd,report] = integratePathIntervalRK4( ...
    cfg,qStart,sStart,sEnd, ...
    TLeftStart,TRightStart, ...
    leftPathTwist,rightPathTwist,options)

deltaS = sEnd-sStart;
numberOfSubsteps = max(1,ceil( ...
    abs(deltaS)/options.maximumPathIntegrationStep));
step = deltaS/numberOfSubsteps;

qCurrent = qStart(:);
sCurrent = sStart;
report = struct("success",true,"reason","success");

for substepIndex = 1:numberOfSubsteps
    k1 = evaluatePathDerivative( ...
        cfg,sCurrent,qCurrent,TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options);
    k2 = evaluatePathDerivative( ...
        cfg,sCurrent+0.5*step,qCurrent+0.5*step*k1, ...
        TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options);
    k3 = evaluatePathDerivative( ...
        cfg,sCurrent+0.5*step,qCurrent+0.5*step*k2, ...
        TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options);
    k4 = evaluatePathDerivative( ...
        cfg,sCurrent+step,qCurrent+step*k3, ...
        TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options);

    qCurrent = qCurrent + ...
        step*(k1+2*k2+2*k3+k4)/6;
    sCurrent = sCurrent+step;

    if any(~isfinite(qCurrent))
        report.success = false;
        report.reason = "nonfinite_configuration";
        qEnd = qCurrent.';
        return;
    end
    if any(qCurrent < cfg.qPlanMin(:)) || ...
            any(qCurrent > cfg.qPlanMax(:))
        report.success = false;
        report.reason = "joint_position_limit_violation";
        qEnd = qCurrent.';
        return;
    end
end

qEnd = qCurrent.';

end


function qPathDerivative = evaluatePathDerivative( ...
    cfg,s,q,TLeftStart,TRightStart, ...
    leftPathTwist,rightPathTwist,options)

TLeftDesired = TLeftStart*trvec2tform( ...
    [0,0,options.approachDistance*s]);
TRightDesired = TRightStart*trvec2tform( ...
    [0,0,options.approachDistance*s]);
TRelativeDesired = TLeftDesired\TRightDesired;

[TRelative,JRelative,TLeft,~,JLeft,~] = ...
    dualRelativeKinematics( ...
        cfg.robot,q,cfg.leftEEName,cfg.rightEEName);

leftError = poseErrorCurrentDesired( ...
    TLeft,TLeftDesired);
relativeError = relativePoseError( ...
    TRelative,TRelativeDesired);

relativePathTwist = relativeTwistFromAbsolute( ...
    TLeftDesired,TRightDesired, ...
    leftPathTwist,rightPathTwist);

leftPathCommand = leftPathTwist - ...
    options.absolutePathFeedbackGain*leftError;
relativePathCommand = relativePathTwist - ...
    options.relativePathFeedbackGain*relativeError;

qPathDerivative = masterSlaveCoordinator( ...
    JLeft,JRelative, ...
    leftPathCommand,relativePathCommand, ...
    q(:),cfg.qPlanMin(:),cfg.qPlanMax(:), ...
    options.dlsLambdaAbsolute, ...
    options.dlsLambdaRelative, ...
    options.nullSpaceGain);

end


function qPathSecondDerivative = evaluatePathSecondDerivative( ...
    cfg,s,q,qPathDerivative, ...
    TLeftStart,TRightStart, ...
    leftPathTwist,rightPathTwist,options)

step = options.pathSecondDerivativeStep;

if s >= step && s <= 1-step
    derivativePlus = evaluatePathDerivative( ...
        cfg,s+step,q(:)+step*qPathDerivative, ...
        TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options);
    derivativeMinus = evaluatePathDerivative( ...
        cfg,s-step,q(:)-step*qPathDerivative, ...
        TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options);
    qPathSecondDerivative = ...
        (derivativePlus-derivativeMinus)/(2*step);
elseif s < step
    derivativeOne = evaluatePathDerivative( ...
        cfg,s+step,q(:)+step*qPathDerivative, ...
        TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options);
    derivativeTwo = evaluatePathDerivative( ...
        cfg,s+2*step,q(:)+2*step*qPathDerivative, ...
        TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options);
    qPathSecondDerivative = ...
        (-3*qPathDerivative+4*derivativeOne-derivativeTwo)/(2*step);
else
    derivativeOne = evaluatePathDerivative( ...
        cfg,s-step,q(:)-step*qPathDerivative, ...
        TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options);
    derivativeTwo = evaluatePathDerivative( ...
        cfg,s-2*step,q(:)-2*step*qPathDerivative, ...
        TLeftStart,TRightStart, ...
        leftPathTwist,rightPathTwist,options);
    qPathSecondDerivative = ...
        (3*qPathDerivative-4*derivativeOne+derivativeTwo)/(2*step);
end

end


function report = assessTrajectoryConstraints(cfg,q,dq,ddq,options)

positionLowerViolation = max( ...
    cfg.qPlanMin-q,[],"all");
positionUpperViolation = max( ...
    q-cfg.qPlanMax,[],"all");
velocityRatio = max( ...
    abs(dq)./cfg.qdPlanMax,[],"all");
accelerationRatio = max( ...
    abs(ddq)./cfg.qddSoftMax,[],"all");

report = struct();
report.positionFeasible = ...
    positionLowerViolation <= 0 && positionUpperViolation <= 0;
report.velocityFeasible = ...
    velocityRatio <= 1+options.velocityTolerance;
report.accelerationFeasible = ...
    accelerationRatio <= 1+options.accelerationTolerance;
report.boundaryConditionsSatisfied = ...
    max(abs(dq([1,end],:)),[],"all") <= 1e-10 && ...
    max(abs(ddq([1,end],:)),[],"all") <= 1e-10;
report.maximumPositionLowerViolation = ...
    max(0,positionLowerViolation);
report.maximumPositionUpperViolation = ...
    max(0,positionUpperViolation);
report.maximumVelocityRatio = velocityRatio;
report.maximumAccelerationRatio = accelerationRatio;
report.maximumVelocity = max(abs(dq),[],1);
report.maximumAcceleration = max(abs(ddq),[],1);

end


function transforms = concatenateDesiredTransforms( ...
    alignmentQ,cfg,approachTransforms,isLeft)

if nargin < 4
    isLeft = true;
end

numberOfAlignmentSamples = size(alignmentQ,1);
alignmentTransforms = repmat(eye(4),1,1,numberOfAlignmentSamples);

for k = 1:numberOfAlignmentSamples
    fk = rm75_fk(cfg,alignmentQ(k,:));
    if isLeft
        alignmentTransforms(:,:,k) = fk.TWorldLeftTCP;
    else
        alignmentTransforms(:,:,k) = fk.TWorldRightTCP;
    end
end

if numberOfAlignmentSamples == 1
    transforms = approachTransforms;
else
    transforms = cat(3, ...
        alignmentTransforms,approachTransforms(:,:,2:end));
end

end
