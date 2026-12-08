%% 预抓取到抓取：joint_6调平 + 双臂TCP局部+Z直线接近
%
% 输入是上一轮test_RRT_single_world_target生成的
% elfin3_dual_rrt_control_reference.mat。输出保持同样的100 Hz
% time/q/dq/ddq、timeseries、场景显示、GIF和MAT控制参考格式。
%
% 本阶段不再执行RRT、Shortcut、B样条或TOPPRA；以路径参数s积分
% 主从零空间ODE，再用五次时间标度链式求导，保证左右TCP直线接近
% 以及起止关节速度、加速度为0。

clear;
close all;
clc;

%% 1. 工程路径、机器人安装位姿与环境

thisFile = mfilename("fullpath");
thisFolder = fileparts(thisFile);
projectFolder = fileparts(thisFolder);
planningFolder = fullfile(projectFolder,"planning_rm75");

addpath(planningFolder);
addpath(thisFolder,"-begin");

cfg = dual_arm_efin3_config( ...
    "table", ...
    [0.0,0.0,0.0], ...
     deg2rad([0,0,0]));

obstacle = obstacle_create(cfg);

fprintf("配置版本：%s\n",cfg.version);
fprintf("world坐标系：%s\n",string(cfg.worldName));
fprintf("左/右TCP：%s / %s\n", ...
    string(cfg.leftEEName),string(cfg.rightEEName));
fprintf("控制周期：%.6f s\n",cfg.controlPeriod);

%% 2. 读取上一轮RRT预抓取控制参考

inputFile = fullfile( ...
    planningFolder,"elfin3_dual_rrt_control_reference.mat");

if ~isfile(inputFile)
    error( ...
        "test_pregrasp_to_grasp:MissingInput", ...
        "没有找到上一轮控制参考：%s",inputFile);
end

sourceReference = load(inputFile,"time","q","dq","ddq");

requiredInputFields = ["time","q","dq","ddq"];
for k = 1:numel(requiredInputFields)
    fieldName = requiredInputFields(k);
    if ~isfield(sourceReference,fieldName)
        error( ...
            "test_pregrasp_to_grasp:MissingInputField", ...
            "输入MAT缺少字段：%s。",fieldName);
    end
end

if size(sourceReference.q,2) ~= cfg.nq || ...
        size(sourceReference.q,1) ~= numel(sourceReference.time)
    error( ...
        "test_pregrasp_to_grasp:InvalidInputTrajectory", ...
        "上一轮q必须是N×%d，并与time长度一致。",cfg.nq);
end

% 只取上一轮已经规划并控制到达的最后一个双臂构型。
qPregrasp = sourceReference.q(end,:);
qPregrasp = qPregrasp(:).';
qStart = qPregrasp;

[pregraspValid,pregraspDetail] = ...
    RRT_StateValid(qPregrasp,obstacle);

if ~pregraspValid
    disp(pregraspDetail);
    error( ...
        "读取的预抓取构型无效：%s。", ...
        string(pregraspDetail.reason));
end

validate_world_frame_contract( ...
    cfg,obstacle,qPregrasp);

pregraspFK = rm75_fk(cfg,qPregrasp);

fprintf("\n========== 上一轮预抓取输入 ==========\n");
fprintf("输入文件：%s\n",inputFile);
fprintf("上一轮终止时间：%.3f s\n",sourceReference.time(end));
fprintf("预抓取关节角：%s deg\n", ...
    mat2str(rad2deg(qPregrasp),6));
fprintf("左臂预抓取TCP：%s m\n", ...
    mat2str(pregraspFK.leftPositionWorld,7));
fprintf("右臂预抓取TCP：%s m\n", ...
    mat2str(pregraspFK.rightPositionWorld,7));

%% 3. 本轮规划参数

planningOptions = struct();

% 调平参考：世界坐标系+y轴。调平期间仅允许q6和q12变化。
planningOptions.worldXAxis = [0,1,0];

% 从调平后的预抓取位姿出发，左右TCP分别沿自身局部+Z前进。
% 预抓取TCP位于x=+/-0.125 m，13 cm物体表面位于x=+/-0.065 m，
% 因而名义规划前进60 mm；实机余量由抓取控制器的额外接触搜索承担。
planningOptions.approachDistance = 0.060;
planningOptions.approachDuration = 2.0;
planningOptions.sampleTime = cfg.controlPeriod;

% 轨迹输出前执行与RRT阶段相同的完整路径碰撞复检。
planningOptions.validateCollision = true;
planningOptions.validationTimeBudget = 120.0;
% Home->PreGrasp阶段仍把harvest_object作为严格障碍物；仅在本阶段
% 精确允许左右接触板body与物体接触，FT和其他连杆仍不得接触。
planningOptions.allowHarvestToolContact = true;
planningOptions.contactObjectName = "harvest_object";
planningOptions.allowedContactBodyNames = [ ...
    string(cfg.leftToolBodyName); ...
    string(cfg.rightToolBodyName)];

%% 4. joint_6调平与双臂笛卡尔直线接近

planResult = plan_pregrasp_to_grasp( ...
    cfg,obstacle,qPregrasp,planningOptions);

fprintf("\n========== PreGrasp -> Grasp规划 ==========\n");
fprintf("结果：%s\n",string(planResult.reason));
fprintf("规划与碰撞复检时间：%.3f s\n", ...
    planResult.computationTime);

if ~planResult.success
    if ~isempty(planResult.alignmentReport)
        disp(planResult.alignmentReport);
    end
    if ~isempty(planResult.approachReport)
        disp(planResult.approachReport);
    end
    if ~isempty(planResult.pathValidation)
        disp(planResult.pathValidation);
    end
    error( ...
        "预抓取到抓取规划失败：%s", ...
        string(planResult.reason));
end

leftAlignment = planResult.alignmentReport.left;
rightAlignment = planResult.alignmentReport.right;

fprintf("左joint_6转角：%+.6f deg，对准残差：%.3e deg\n", ...
    rad2deg(leftAlignment.jointRotation), ...
    abs(rad2deg(leftAlignment.residualAngle)));
fprintf("右joint_6转角：%+.6f deg，对准残差：%.3e deg\n", ...
    rad2deg(rightAlignment.jointRotation), ...
    abs(rad2deg(rightAlignment.residualAngle)));

unchangedIndices = setdiff(1:cfg.nq,[6,12]);
maximumUnexpectedAlignmentChange = max(abs( ...
    planResult.qAligned(unchangedIndices)- ...
    qPregrasp(unchangedIndices)));

fprintf("调平阶段其他10轴最大变化：%.3e rad\n", ...
    maximumUnexpectedAlignmentChange);
assert(maximumUnexpectedAlignmentChange == 0, ...
    "调平阶段存在joint_6以外的关节变化。");

approachReport = planResult.approachReport;
fprintf("局部+Z接近距离：%.3f m\n",approachReport.distance);
fprintf("左/右最终位置误差：%s m\n", ...
    mat2str(approachReport.finalPositionError,5));
fprintf("左/右最终姿态误差：%s deg\n", ...
    mat2str(rad2deg( ...
        approachReport.finalOrientationError),5));
fprintf("路径积分方法：%s\n", ...
    string(approachReport.pathIntegrationMethod));
fprintf("速度/加速度生成：%s\n", ...
    string(approachReport.derivativeMethod));
fprintf("碰撞复检：%s，检查边数=%d，耗时=%.3f s\n", ...
    string(planResult.pathValidation.reason), ...
    planResult.pathValidation.checkedEdges, ...
    planResult.pathValidation.elapsedTime);

%% 5. 检查并保存time/q/dq/ddq

time = planResult.time;
q = planResult.q;
dq = planResult.dq;
ddq = planResult.ddq;

timeStepError = max(abs(diff(time)-cfg.controlPeriod));

assert(timeStepError <= 1e-9, ...
    "输出时间不是严格固定控制周期。");
assert(size(q,1) == numel(time), ...
    "q行数必须等于time长度。");
assert(isequal(size(q),size(dq),size(ddq)), ...
    "q、dq、ddq尺寸必须完全一致。");

constraintReport = planResult.constraintReport;
fprintf("\n========== 控制参考检查 ==========\n");
fprintf("轨迹执行时长：%.3f s\n",time(end));
fprintf("轨迹点数：%d\n",numel(time));
fprintf("最大时间网格误差：%.3e s\n",timeStepError);
fprintf("最大速度限位利用率：%.2f%%\n", ...
    100*constraintReport.maximumVelocityRatio);
fprintf("最大加速度限位利用率：%.2f%%\n", ...
    100*constraintReport.maximumAccelerationRatio);
fprintf("最终关节角：%s deg\n", ...
    mat2str(rad2deg(planResult.qGrasp),6));

qDesiredRef = timeseries(q,time);
qDesiredRef.Name = "qDesiredRef";

dqDesiredRef = timeseries(dq,time);
dqDesiredRef.Name = "dqDesiredRef";

ddqDesiredRef = timeseries(ddq,time);
ddqDesiredRef.Name = "ddqDesiredRef";

TWorldLeftPregrasp = pregraspFK.TWorldLeftTCP;
TWorldRightPregrasp = pregraspFK.TWorldRightTCP;
TWorldLeftGrasp = approachReport.TWorldLeftGoal;
TWorldRightGrasp = approachReport.TWorldRightGoal;
TWorldDualGrasp = cat(3,TWorldLeftGrasp,TWorldRightGrasp);

leftTargetXYZWorld = TWorldLeftGrasp(1:3,4).';
rightTargetXYZWorld = TWorldRightGrasp(1:3,4).';
leftTargetRPYWorld = rotationToRPY( ...
    TWorldLeftGrasp(1:3,1:3));
rightTargetRPYWorld = rotationToRPY( ...
    TWorldRightGrasp(1:3,1:3));

outputFile = fullfile( ...
    thisFolder, ...
    "rm75_dual_pregrasp_grasp_control_reference.mat");

save( ...
    outputFile, ...
    "time","q","dq","ddq", ...
    "qDesiredRef","dqDesiredRef","ddqDesiredRef", ...
    "qStart","qPregrasp", ...
    "leftTargetXYZWorld","leftTargetRPYWorld", ...
    "rightTargetXYZWorld","rightTargetRPYWorld", ...
    "TWorldLeftPregrasp","TWorldRightPregrasp", ...
    "TWorldLeftGrasp","TWorldRightGrasp", ...
    "TWorldDualGrasp","planResult","inputFile");

fprintf("控制参考已保存：%s\n",outputFile);

%% 6. 场景与time/q/dq/ddq图像显示

createFigures = true;

if createFigures
    show_pregrasp_grasp_result( ...
        cfg,obstacle,planResult);
    showControlReference( ...
        time,q,dq,ddq,planResult.alignmentEndIndex);
end

%% 7. GIF：保持单目标RRT测试的机器人、障碍物和工作空间显示风格

createGif = cfg.visualization.createGif;

if createGif
    leftDesiredTCP = squeeze( ...
        planResult.desiredLeftTransforms(1:3,4,:)).';
    rightDesiredTCP = squeeze( ...
        planResult.desiredRightTransforms(1:3,4,:)).';

    gifOptions = struct();
    gifOptions.frameRate = cfg.visualization.frameRate;
    gifOptions.maxAnimationJointStep = ...
        cfg.visualization.maxAnimationJointStep;
    gifOptions.viewAngle = cfg.visualization.viewAngle;
    gifOptions.livePause = cfg.visualization.livePause;
    gifOptions.gifFile = fullfile( ...
        thisFolder,"pregrasp_to_grasp.gif");
    gifOptions.rawLeftTCP = leftDesiredTCP;
    gifOptions.rawRightTCP = rightDesiredTCP;
    gifOptions.figureName = ...
        "RM75双臂预抓取到抓取动态运动并保存GIF";
    gifOptions.rawLeftLabel = "左臂期望局部+Z直线";
    gifOptions.rawRightLabel = "右臂期望局部+Z直线";
    gifOptions.finalLeftLabel = "左臂最终TCP轨迹";
    gifOptions.finalRightLabel = "右臂最终TCP轨迹";
    gifOptions.startLabel = "预抓取TCP";
    gifOptions.goalLabel = "抓取TCP";
    gifOptions.animationTitleFormat = ...
        "RM75双臂预抓取到抓取动态回放  %d / %d";
    gifOptions.finalTitle = ...
        "RM75双臂到达抓取位置：GIF保存完成";

    gif_create( ...
        cfg,obstacle, ...
        planResult.q,planResult.q, ...
        gifOptions);
end


function rpy = rotationToRPY(rotationMatrix)
% 返回项目统一的[roll,pitch,yaw]，单位rad。

yawPitchRoll = rotm2eul(rotationMatrix,"ZYX");
rpy = [ ...
    yawPitchRoll(3), ...
    yawPitchRoll(2), ...
    yawPitchRoll(1)];

end


function showControlReference(time,q,dq,ddq,alignmentEndIndex)

figureHandle = figure( ...
    "Name","elfin3双臂预抓取到抓取控制参考", ...
    "Color","w", ...
    "Position",[140,80,1080,820]);

layout = tiledlayout(figureHandle,3,1, ...
    "TileSpacing","compact","Padding","compact");

dataSet = {rad2deg(q),rad2deg(dq),rad2deg(ddq)};
yLabels = [ ...
    "q / deg", ...
    "dq / (deg/s)", ...
    "ddq / (deg/s^2)"];

for plotIndex = 1:3
    ax = nexttile(layout,plotIndex);
    plot(ax,time,dataSet{plotIndex},"LineWidth",1.0);
    hold(ax,"on");
    xline(ax,time(alignmentEndIndex), ...
        "--","joint\_6调平结束", ...
        "LabelVerticalAlignment","bottom");
    grid(ax,"on");
    ylabel(ax,yLabels(plotIndex));
    if plotIndex == 1
        title(ax,"12关节固定周期控制参考");
    end
end

xlabel(nexttile(layout,3),"time / s");

end
