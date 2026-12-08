function [qAligned,report] = ...
    align_dual_joint6_world_x(cfg,qPregrasp,options)
%ALIGN_DUAL_JOINT7_WORLD_X 仅转动双臂joint_6，使TCP局部x轴对准世界x轴。
%
% 输入：
%   cfg         - rm75_config生成的双臂配置。
%   qPregrasp   - 1×14预抓取关节角，排列为[left(1:6),right(1:6)]。
%   options     - 可选参数：
%       worldXAxis          世界坐标系中的参考x轴，默认[1,0,0]。
%       finiteDifferenceStep 数值辨识joint_6转向的步长，默认1e-6 rad。
%       angleTolerance      对准容差，默认deg2rad(0.05)。
%
% 输出：
%   qAligned    - 仅第6、12列允许变化的1×12关节角。
%   report      - 左右臂有符号工具转角、关节转角及对准残差。
%
% 数学说明：
%   joint_7只能绕TCP局部z轴改变工具滚转，不能改变局部z轴。因此先把
%   世界x轴投影到垂直于TCP局部z轴的平面，再计算从当前局部x轴转到
%   该投影方向的有符号角。这样既保留“只动joint_7”的约束，又避免
%   acos无符号角导致左右臂转向错误。

if nargin < 3 || isempty(options)
    options = struct();
end

options = fillAlignmentDefaults(options);
qPregrasp = validatePlanningConfiguration(cfg,qPregrasp);

qAligned = qPregrasp;
jointIndices = [6,12];
armNames = ["left","right"];

armReport = repmat(struct( ...
    "name","", ...
    "jointIndex",NaN, ...
    "signedToolRotation",NaN, ...
    "jointRotation",NaN, ...
    "jointSensitivity",NaN, ...
    "residualAngle",NaN, ...
    "localZChange",NaN, ...
    "alreadyAligned",false),1,2);

for armIndex = 1:2
    jointIndex = jointIndices(armIndex);
    TBefore = getArmTransform(cfg,qPregrasp,armIndex);
    RBefore = TBefore(1:3,1:3);

    localX = RBefore(:,1);
    localZ = RBefore(:,3);
    projectedWorldX = options.worldXAxis(:) - ...
        localZ*(localZ.'*options.worldXAxis(:));

    projectedNorm = norm(projectedWorldX);
    if projectedNorm <= options.minimumProjectionNorm
        error( ...
            "align_dual_joint7_world_x:DegenerateProjection", ...
            ["%s臂TCP局部z轴几乎平行于世界y轴，joint_6无法唯一确定" + ...
             "局部x轴的世界x对准方向。"],armNames(armIndex));
    end

    targetX = projectedWorldX/projectedNorm;
    signedToolRotation = signedAngleAboutAxis( ...
        localX,targetX,localZ);

    jointSensitivity = identifyJointSensitivity( ...
        cfg,qPregrasp,jointIndex,armIndex, ...
        localX,localZ,options.finiteDifferenceStep);

    if abs(jointSensitivity) < options.minimumJointSensitivity
        error( ...
            "align_dual_joint6_world_x:JointSensitivity", ...
            "%s臂joint_6没有产生可辨识的TCP工具滚转。", ...
            armNames(armIndex));
    end

    if abs(signedToolRotation) <= options.angleTolerance
        % 已经满足调平容差时保持joint_6数值完全不变，避免把数值FK
        % 误差写入下一轮控制参考。
        jointRotation = 0;
    else
        jointRotation = signedToolRotation/jointSensitivity;
    end
    qAligned(jointIndex) = chooseLimitedEquivalentAngle( ...
        qPregrasp(jointIndex),jointRotation, ...
        cfg.qPlanMin(jointIndex),cfg.qPlanMax(jointIndex));

    TAfter = getArmTransform(cfg,qAligned,armIndex);
    RAfter = TAfter(1:3,1:3);
    residualAngle = signedAngleAboutAxis( ...
        RAfter(:,1),targetX,RAfter(:,3));
    localZChange = acos(clampUnit(RAfter(:,3).'*localZ));

    armReport(armIndex).name = armNames(armIndex);
    armReport(armIndex).jointIndex = jointIndex;
    armReport(armIndex).signedToolRotation = signedToolRotation;
    armReport(armIndex).jointRotation = ...
        qAligned(jointIndex)-qPregrasp(jointIndex);
    armReport(armIndex).jointSensitivity = jointSensitivity;
    armReport(armIndex).residualAngle = residualAngle;
    armReport(armIndex).localZChange = localZChange;
    armReport(armIndex).alreadyAligned = jointRotation == 0;
end

unchangedIndices = setdiff(1:cfg.nq,jointIndices);
if any(qAligned(unchangedIndices) ~= qPregrasp(unchangedIndices))
    error( ...
        "align_dual_joint6_world_x:UnexpectedJointChange", ...
        "调平阶段除左右joint_6外存在其他关节变化。");
end

report = struct();
report.success = all(abs([armReport.residualAngle]) <= ...
    options.angleTolerance);
report.reason = "success";
if ~report.success
    report.reason = "joint7_alignment_residual_exceeds_tolerance";
end
report.qBefore = qPregrasp;
report.qAfter = qAligned;
report.changedJointIndices = jointIndices;
report.left = armReport(1);
report.right = armReport(2);
report.options = options;

end


function options = fillAlignmentDefaults(options)

defaults = struct();
defaults.worldYAxis = [0,1,0];
defaults.finiteDifferenceStep = 1e-6;
defaults.angleTolerance = deg2rad(0.05);
defaults.minimumProjectionNorm = 1e-8;
defaults.minimumJointSensitivity = 0.25;

fieldNames = string(fieldnames(defaults));
for k = 1:numel(fieldNames)
    fieldName = fieldNames(k);
    if ~isfield(options,fieldName)
        options.(fieldName) = defaults.(fieldName);
    end
end

validateattributes(options.worldXAxis, ...
    {'numeric'},{'vector','numel',3,'real','finite'}, ...
    mfilename,"options.worldXAxis");
if norm(options.worldXAxis) <= eps
    error( ...
        "align_dual_joint6_world_x:WorldXAxis", ...
        "options.worldXAxis必须是非零三维向量。");
end
options.worldXAxis = options.worldXAxis(:).'/norm(options.worldXAxis);

validateattributes(options.finiteDifferenceStep, ...
    {'numeric'},{'scalar','real','finite','positive'}, ...
    mfilename,"options.finiteDifferenceStep");
validateattributes(options.angleTolerance, ...
    {'numeric'},{'scalar','real','finite','positive'}, ...
    mfilename,"options.angleTolerance");

end


function q = validatePlanningConfiguration(cfg,q)

q = q(:).';
if numel(q) ~= cfg.nq || any(~isfinite(q))
    error( ...
        "align_dual_joint6_world_x:ConfigurationDimension", ...
        "qPregrasp必须是有限的1×%d关节向量。",cfg.nq);
end

if any(q < cfg.qPlanMin) || any(q > cfg.qPlanMax)
    error( ...
        "align_dual_joint6_world_x:JointLimit", ...
        "qPregrasp超出cfg.qPlanMin/cfg.qPlanMax安全规划限位。");
end

end


function T = getArmTransform(cfg,q,armIndex)

fk = rm75_fk(cfg,q);
if armIndex == 1
    T = fk.TWorldLeftTCP;
else
    T = fk.TWorldRightTCP;
end

end


function sensitivity = identifyJointSensitivity( ...
    cfg,q,jointIndex,armIndex,localX,localZ,step)

signedStep = step;
if q(jointIndex)+signedStep > cfg.qPlanMax(jointIndex)
    signedStep = -step;
end

qPerturbed = q;
qPerturbed(jointIndex) = qPerturbed(jointIndex)+signedStep;
TPerturbed = getArmTransform(cfg,qPerturbed,armIndex);
perturbedX = TPerturbed(1:3,1);

sensitivity = signedAngleAboutAxis( ...
    localX,perturbedX,localZ)/signedStep;

end


function angle = signedAngleAboutAxis(vectorFrom,vectorTo,axisVector)

vectorFrom = vectorFrom/norm(vectorFrom);
vectorTo = vectorTo/norm(vectorTo);
axisVector = axisVector/norm(axisVector);

angle = atan2( ...
    axisVector.'*cross(vectorFrom,vectorTo), ...
    clampUnit(vectorFrom.'*vectorTo));

end


function qSelected = chooseLimitedEquivalentAngle( ...
    qCurrent,jointRotation,qMinimum,qMaximum)

baseCandidate = qCurrent+jointRotation;
equivalentCandidates = baseCandidate + 2*pi*(-2:2);
validMask = equivalentCandidates >= qMinimum & ...
    equivalentCandidates <= qMaximum;

if ~any(validMask)
    error( ...
        "align_dual_joint7_world_x:NoLimitedEquivalent", ...
        "joint_6对准角不存在满足安全规划限位的等效解。");
end

validCandidates = equivalentCandidates(validMask);
[~,bestIndex] = min(abs(validCandidates-qCurrent));
qSelected = validCandidates(bestIndex);

end


function value = clampUnit(value)

value = min(1,max(-1,value));

end
