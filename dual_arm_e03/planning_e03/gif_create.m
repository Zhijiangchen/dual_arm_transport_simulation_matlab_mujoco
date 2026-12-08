function [gifFile,figureRobot] = gif_create( ...
    cfg,obstacle,PRaw,PShort,options)
%GIF_CREATE 显示RM75双臂最终路径动画并保存为循环播放的GIF。
%
% 基本调用：
%   gifFile = gif_create(cfg,obstacle,PRaw,PShort);
%
% 带参数调用：
%   options = struct();
%   options.frameRate = 20;
%   options.maxAnimationJointStep = deg2rad(2);
%   options.viewAngle = [135,25];
%   options.gifFile = "RRT_Connect_Animation.gif";
%   gifFile = gif_create(cfg,obstacle,PRaw,PShort,options);
%
% 输入：
%   cfg       - rm75_config生成的配置结构体
%   obstacle  - obstacle_create生成的障碍物结构体
%   PRaw      - RRT原始路径，N×14
%   PShort    - 捷径化后的最终路径，M×14
%   options   - 可选参数结构体
%
% 输出：
%   gifFile     - GIF的绝对保存路径
%   figureRobot - 动画窗口句柄

if nargin < 5 || isempty(options)
    options = struct();
end

options = fillGifDefaults(options);

if isempty(PShort)
    error( ...
        "gif_create:EmptyPath", ...
        "PShort为空，无法创建机械臂路径动画。");
end

numberOfJoints = cfg.nq;

if size(PShort,2) ~= numberOfJoints
    error( ...
        "gif_create:InvalidPathSize", ...
        "PShort应为N×%d矩阵，当前列数为%d。", ...
        numberOfJoints,size(PShort,2));
end

if isempty(PRaw)
    PRaw = PShort;
end

animationPath = densifyJointPath( ...
    PShort,options.maxAnimationJointStep);

rawTCP = calculateTCPPositions( ...
    cfg,PRaw,cfg.leftEEName);

shortTCP = calculateTCPPositions( ...
    cfg,PShort,cfg.leftEEName);

animationTCP = calculateTCPPositions( ...
    cfg,animationPath,cfg.leftEEName);

rawRightTCP = calculateTCPPositions( ...
    cfg,PRaw,cfg.rightEEName);
shortRightTCP = calculateTCPPositions( ...
    cfg,PShort,cfg.rightEEName);
animationRightTCP = calculateTCPPositions( ...
    cfg,animationPath,cfg.rightEEName);

% 非RRT阶段可以直接传入笛卡尔期望轨迹，同时继续复用本函数已经
% 验证过的机器人、障碍物、工作空间和关节角动画显示。
if ~isempty(options.rawLeftTCP)
    rawTCP = validateTCPPath( ...
        options.rawLeftTCP,"options.rawLeftTCP");
end
if ~isempty(options.rawRightTCP)
    rawRightTCP = validateTCPPath( ...
        options.rawRightTCP,"options.rawRightTCP");
end

allTCPPositions = [ ...
    rawTCP;shortTCP;animationTCP; ...
    rawRightTCP;shortRightTCP;animationRightTCP];

if isempty(options.plotLimits) && options.showWorkspaceEnvelope
    plotLimits = calculateWorkspacePlotLimits( ...
        cfg,obstacle,allTCPPositions);
elseif isempty(options.plotLimits) && options.showEnvironment
    plotLimits = calculatePlotLimits( ...
        obstacle,allTCPPositions);
elseif isempty(options.plotLimits)
    plotLimits = calculatePathPlotLimits( ...
        allTCPPositions);
else
    plotLimits = options.plotLimits;
end

validatePlotLimits(plotLimits);

gifFile = char(options.gifFile);
gifFolder = fileparts(gifFile);

if ~isempty(gifFolder) && ~isfolder(gifFolder)
    mkdir(gifFolder);
end

gifFile = char(string(whichAbsolutePath(gifFile)));

% 删除同名旧GIF，避免imwrite错误地追加到旧文件。
if isfile(gifFile)
    delete(gifFile);
end

figureRobot = figure( ...
    "Name",options.figureName, ...
    "Color","w", ...
    "Position",options.figurePosition);

axRobot = axes( ...
    "Parent",figureRobot, ...
    "Position",[0.07 0.13 0.73 0.81]);

show( ...
    cfg.robot, ...
    expandRobotConfiguration(cfg,animationPath(1,:)), ...
    "Parent",axRobot, ...
    "PreservePlot",false, ...
    "FastUpdate",false, ...
    "Frames","off", ...
    "Visuals","on", ...
    "Collisions","off");

hold(axRobot,"on");
grid(axRobot,"on");
box(axRobot,"on");
axis(axRobot,"equal");

if options.showEnvironment
    showFixedEnvironment(axRobot,obstacle,true);
end
if options.showWorkspaceEnvelope
    show_goal_workspace_volume(axRobot,cfg,obstacle);
end
if options.showHarvestWorkspace
    show_harvest_workspace(axRobot,cfg);
end

% 机械臂和障碍物已经创建完成。关闭它们的图例可见性，
% 避免legend自动生成data1、data2、...。
fixedSceneHandles = axRobot.Children;
set(fixedSceneHandles,"HandleVisibility","off");

rawTCPLine = plot3(axRobot,rawTCP(:,1),rawTCP(:,2),rawTCP(:,3), ...
    "--", ...
    "Color",[0.20 0.20 0.20], ...
    "LineWidth",1.5, ...
    "DisplayName",options.rawLeftLabel);

finalTCPLine = plot3(axRobot,shortTCP(:,1),shortTCP(:,2),shortTCP(:,3), ...
    "-", ...
    "Color",[0.10 0.80 0.20], ...
    "LineWidth",2.5, ...
    "DisplayName",options.finalLeftLabel);

startTCPMarker = scatter3(axRobot, ...
    shortTCP(1,1),shortTCP(1,2),shortTCP(1,3), ...
    90,[0.10 0.80 0.20],"filled", ...
    "MarkerEdgeColor","k", ...
    "DisplayName",options.startLabel);

goalTCPMarker = scatter3(axRobot, ...
    shortTCP(end,1),shortTCP(end,2),shortTCP(end,3), ...
    90,[0.95 0.10 0.10],"filled", ...
    "MarkerEdgeColor","k", ...
    "DisplayName",options.goalLabel);

currentTCPMarker = scatter3(axRobot, ...
    animationTCP(1,1),animationTCP(1,2),animationTCP(1,3), ...
    100,[0.10 0.40 1.00],"filled", ...
    "MarkerEdgeColor","k", ...
    "DisplayName",options.currentLeftLabel);

executedTCPLine = animatedline(axRobot, ...
    "Color",[0.10 0.40 1.00], ...
    "LineWidth",2.0, ...
    "DisplayName",options.executedLeftLabel);

rawRightTCPLine = plot3( ...
    axRobot,rawRightTCP(:,1),rawRightTCP(:,2),rawRightTCP(:,3), ...
    "--","Color",[0.45,0.20,0.65], ...
    "LineWidth",1.5,"DisplayName",options.rawRightLabel);

finalRightTCPLine = plot3( ...
    axRobot,shortRightTCP(:,1), ...
    shortRightTCP(:,2),shortRightTCP(:,3), ...
    "-","Color",[0.75,0.20,0.90], ...
    "LineWidth",2.5,"DisplayName",options.finalRightLabel);

currentRightTCPMarker = scatter3( ...
    axRobot,animationRightTCP(1,1), ...
    animationRightTCP(1,2),animationRightTCP(1,3), ...
    100,[0.85,0.20,0.95],"filled", ...
    "MarkerEdgeColor","k", ...
    "DisplayName",options.currentRightLabel);

executedRightTCPLine = animatedline( ...
    axRobot,"Color",[0.85,0.20,0.95], ...
    "LineWidth",2.0,"DisplayName",options.executedRightLabel);

xlabel(axRobot,"X / m");
ylabel(axRobot,"Y / m");
zlabel(axRobot,"Z / m");
xlim(axRobot,plotLimits(1,:));
ylim(axRobot,plotLimits(2,:));
zlim(axRobot,plotLimits(3,:));

view(axRobot,options.viewAngle(1),options.viewAngle(2));
camproj(axRobot,"orthographic");
axis(axRobot,"vis3d");

axRobot.XLimMode = "manual";
axRobot.YLimMode = "manual";
axRobot.ZLimMode = "manual";
axRobot.DataAspectRatioMode = "manual";

% 此时只有上面创建的左右臂轨迹/TCP对象允许进入图例。
% 使用"show"可避免因复制代码不完整而在这里引用未定义句柄。
legendHandle = legend(axRobot,"show");
legendHandle.Location = "best";
legendHandle.AutoUpdate = "off";

jointTextHandle = annotation( ...
    figureRobot, ...
    "textbox",[0.03 0.015 0.94 0.070], ...
    "String",formatJointAngleText(animationPath(1,:)), ...
    "HorizontalAlignment","center", ...
    "VerticalAlignment","middle", ...
    "FontSize",11, ...
    "FontWeight","bold", ...
    "FontName","Consolas", ...
    "Color",[0.10 0.10 0.10], ...
    "BackgroundColor",[0.95 0.95 0.95], ...
    "EdgeColor",[0.70 0.70 0.70], ...
    "LineWidth",1, ...
    "FitBoxToText","off");

numberOfFrames = size(animationPath,1);
delayTime = 1/options.frameRate;

fprintf("\n开始创建GIF，共%d帧：\n%s\n", ...
    numberOfFrames,gifFile);

for k = 1:numberOfFrames

    if ~isvalid(figureRobot)
        error( ...
            "gif_create:FigureClosed", ...
            "GIF尚未保存完成，但机械臂动画窗口已被关闭。");
    end

    show( ...
        cfg.robot, ...
        expandRobotConfiguration(cfg,animationPath(k,:)), ...
        "Parent",axRobot, ...
        "PreservePlot",false, ...
        "FastUpdate",true, ...
        "Frames","off", ...
        "Visuals","on", ...
        "Collisions","off");

    currentTCPMarker.XData = animationTCP(k,1);
    currentTCPMarker.YData = animationTCP(k,2);
    currentTCPMarker.ZData = animationTCP(k,3);

    currentRightTCPMarker.XData = animationRightTCP(k,1);
    currentRightTCPMarker.YData = animationRightTCP(k,2);
    currentRightTCPMarker.ZData = animationRightTCP(k,3);

    addpoints(executedTCPLine, ...
        animationTCP(k,1), ...
        animationTCP(k,2), ...
        animationTCP(k,3));

    addpoints(executedRightTCPLine, ...
        animationRightTCP(k,1), ...
        animationRightTCP(k,2), ...
        animationRightTCP(k,3));

    jointTextHandle.String = ...
        formatJointAngleText(animationPath(k,:));

    title(axRobot,sprintf( ...
        char(options.animationTitleFormat),k,numberOfFrames));

    drawnow;

    currentFrame = getframe(figureRobot);
    rgbImage = frame2im(currentFrame);
    [indexedImage,colorMap] = rgb2ind(rgbImage,256);

    if k == 1
        imwrite( ...
            indexedImage,colorMap,gifFile,"gif", ...
            "LoopCount",inf, ...
            "DelayTime",delayTime);
    else
        imwrite( ...
            indexedImage,colorMap,gifFile,"gif", ...
            "WriteMode","append", ...
            "DelayTime",delayTime);
    end

    if options.livePause
        pause(delayTime);
    end
end

title(axRobot,options.finalTitle);
drawnow;

fprintf("GIF动画保存完成：\n%s\n\n",gifFile);

end


function options = fillGifDefaults(options)

if ~isfield(options,"frameRate")
    options.frameRate = 20;
end

if ~isfield(options,"maxAnimationJointStep")
    options.maxAnimationJointStep = deg2rad(2);
end

if ~isfield(options,"viewAngle")
    options.viewAngle = [135,25];
end

if ~isfield(options,"plotLimits")
    options.plotLimits = [];
end

if ~isfield(options,"figurePosition")
    options.figurePosition = [120 70 1050 800];
end

if ~isfield(options,"livePause")
    options.livePause = true;
end

if ~isfield(options,"showEnvironment")
    options.showEnvironment = true;
end

if ~isfield(options,"showWorkspaceEnvelope")
    options.showWorkspaceEnvelope = true;
end

if ~isfield(options,"showHarvestWorkspace")
    options.showHarvestWorkspace = true;
end

if ~isfield(options,"rawLeftTCP")
    options.rawLeftTCP = [];
end

if ~isfield(options,"rawRightTCP")
    options.rawRightTCP = [];
end

stringDefaults = struct( ...
    "figureName","RM75双臂沿RRT路径动态运动并保存GIF", ...
    "rawLeftLabel","RRT原始TCP轨迹", ...
    "finalLeftLabel","最终TCP轨迹", ...
    "startLabel","起点TCP", ...
    "goalLabel","目标TCP", ...
    "currentLeftLabel","当前TCP", ...
    "executedLeftLabel","已执行TCP轨迹", ...
    "rawRightLabel","右臂RRT原始TCP轨迹", ...
    "finalRightLabel","右臂最终TCP轨迹", ...
    "currentRightLabel","右臂当前TCP", ...
    "executedRightLabel","右臂已执行TCP轨迹", ...
    "animationTitleFormat","RM75双臂无碰撞路径动态回放  %d / %d", ...
    "finalTitle","RM75双臂到达目标点：GIF保存完成");

stringFields = string(fieldnames(stringDefaults));
for k = 1:numel(stringFields)
    fieldName = stringFields(k);
    if ~isfield(options,fieldName) || ...
            strlength(string(options.(fieldName))) == 0
        options.(fieldName) = stringDefaults.(fieldName);
    else
        options.(fieldName) = string(options.(fieldName));
    end
end

if ~isfield(options,"gifFile") || ...
        strlength(string(options.gifFile)) == 0

    timeStamp = string( ...
        datetime("now","Format","yyyyMMdd_HHmmss"));

    options.gifFile = fullfile( ...
        pwd,"RRT_Connect_Animation_"+timeStamp+".gif");
end

if ~isscalar(options.frameRate) || ...
        ~isfinite(options.frameRate) || ...
        options.frameRate <= 0

    error( ...
        "gif_create:InvalidFrameRate", ...
        "options.frameRate必须是有限正数。");
end

if ~isscalar(options.maxAnimationJointStep) || ...
        ~isfinite(options.maxAnimationJointStep) || ...
        options.maxAnimationJointStep <= 0

    error( ...
        "gif_create:InvalidAnimationStep", ...
        "options.maxAnimationJointStep必须是有限正数。");
end

if numel(options.viewAngle) ~= 2 || ...
        any(~isfinite(options.viewAngle))

    error( ...
        "gif_create:InvalidViewAngle", ...
        "options.viewAngle必须为有限的1×2向量[azimuth,elevation]。");
end

if ~(islogical(options.showEnvironment) && ...
        isscalar(options.showEnvironment))
    error( ...
        "gif_create:InvalidShowEnvironment", ...
        "options.showEnvironment must be a logical scalar.");
end

if ~(islogical(options.showWorkspaceEnvelope) && ...
        isscalar(options.showWorkspaceEnvelope))
    error( ...
        "gif_create:InvalidShowWorkspaceEnvelope", ...
        "options.showWorkspaceEnvelope must be a logical scalar.");
end

if ~(islogical(options.showHarvestWorkspace) && ...
        isscalar(options.showHarvestWorkspace))
    error( ...
        "gif_create:InvalidShowHarvestWorkspace", ...
        "options.showHarvestWorkspace must be a logical scalar.");
end

options.gifFile = string(options.gifFile);
options.viewAngle = options.viewAngle(:).';

end


function tcpPath = validateTCPPath(tcpPath,argumentName)

if ~isnumeric(tcpPath) || size(tcpPath,2) ~= 3 || ...
        isempty(tcpPath) || any(~isfinite(tcpPath),"all")
    error( ...
        "gif_create:InvalidTCPPath", ...
        "%s必须是有限的N×3世界坐标轨迹。",argumentName);
end

end


function absolutePath = whichAbsolutePath(filePath)

filePath = char(filePath);

if isAbsolutePath(filePath)
    absolutePath = string(filePath);
else
    absolutePath = string(fullfile(pwd,filePath));
end

end


function result = isAbsolutePath(filePath)

if ispc
    result = ~isempty(regexp( ...
        filePath,"^[A-Za-z]:[\\/]|^\\\\","once"));
else
    result = startsWith(filePath,filesep);
end

end


function positions = calculateTCPPositions( ...
    cfg,path,eeName)

positions = zeros(size(path,1),3);

for k = 1:size(path,1)
    % 不指定target body：返回TCP相对于rigidBodyTree根world的位姿。
    % 只有这样才能与world坐标中的obstacle.env叠加显示。
    T = getTransform( ...
        cfg.robot, ...
        expandRobotConfiguration(cfg,path(k,:)), ...
        eeName);
    positions(k,:) = tform2trvec(T);
end

end


function densePath = densifyJointPath(path,maxJointStep)

densePath = path(1,:);

for k = 1:size(path,1)-1

    qFrom = path(k,:);
    qTo = path(k+1,:);

    numberOfSegments = max( ...
        1,ceil(max(abs(qTo-qFrom))/maxJointStep));

    alpha = (0:numberOfSegments).'/numberOfSegments;
    segment = qFrom + alpha.*(qTo-qFrom);

    densePath = [densePath;segment(2:end,:)]; %#ok<AGROW>
end

end


function showFixedEnvironment(ax,obstacle,showNames)

for k = 1:numel(obstacle.env)

    objectType = "box";

    if isfield(obstacle,"fixed") && ...
            isfield(obstacle.fixed,"metadata") && ...
            k <= numel(obstacle.fixed.metadata)

        objectType = ...
            string(obstacle.fixed.metadata(k).type);
    end

    if objectType == "forbidden_box"
        drawTransparentCollisionBox( ...
            ax,obstacle.env{k},[1.00 0.10 0.10],0.22);
    else
        show(obstacle.env{k},"Parent",ax);
    end

    if showNames && ...
            isfield(obstacle,"fixed") && ...
            isfield(obstacle.fixed,"metadata") && ...
            k <= numel(obstacle.fixed.metadata)

        center = tform2trvec(obstacle.env{k}.Pose);

        text(ax,center(1),center(2),center(3), ...
            "  "+string(obstacle.fixed.metadata(k).name), ...
            "FontWeight","bold", ...
            "Color",[0.00 0.35 0.90], ...
            "HandleVisibility","off");
    end
end

end


function patchHandle = drawTransparentCollisionBox( ...
    ax,collisionObject,faceColor,faceAlpha)

if ~isa(collisionObject,"collisionBox")
    error( ...
        "gif_create:UnsupportedForbiddenRegion", ...
        "透明禁入区域当前只支持collisionBox对象。");
end

halfSize = [ ...
    collisionObject.X, ...
    collisionObject.Y, ...
    collisionObject.Z]/2;

localVertices = [ ...
    -1 -1 -1
     1 -1 -1
     1  1 -1
    -1  1 -1
    -1 -1  1
     1 -1  1
     1  1  1
    -1  1  1] .* halfSize;

homogeneousVertices = [ ...
    localVertices,ones(8,1)].';

worldVertices = ...
    (collisionObject.Pose*homogeneousVertices).';

faces = [ ...
    1 2 3 4
    5 8 7 6
    1 5 6 2
    2 6 7 3
    3 7 8 4
    4 8 5 1];

patchHandle = patch( ...
    ax, ...
    "Vertices",worldVertices(:,1:3), ...
    "Faces",faces, ...
    "FaceColor",faceColor, ...
    "FaceAlpha",faceAlpha, ...
    "EdgeColor",0.65*faceColor, ...
    "EdgeAlpha",0.90, ...
    "LineWidth",1.5, ...
    "DisplayName","禁入区域");

end


function limits = calculatePlotLimits(obstacle,tcpPositions)

minimumPoint = min(tcpPositions,[],1);
maximumPoint = max(tcpPositions,[],1);

if isfield(obstacle,"fixed") && ...
        isfield(obstacle.fixed,"metadata")

    for k = 1:min( ...
            numel(obstacle.env), ...
            numel(obstacle.fixed.metadata))

        center = tform2trvec(obstacle.env{k}.Pose);
        sizeVector = ...
            obstacle.fixed.metadata(k).planningSize;

        radius = 0.5*norm(sizeVector);

        minimumPoint = min( ...
            minimumPoint,center-radius);

        maximumPoint = max( ...
            maximumPoint,center+radius);
    end
end

rangeValue = maximumPoint-minimumPoint;
margin = max(0.08,0.08*max(rangeValue));

limits = [ ...
    minimumPoint(1)-margin,maximumPoint(1)+margin
    minimumPoint(2)-margin,maximumPoint(2)+margin
    minimumPoint(3)-margin,maximumPoint(3)+margin
];

end


function limits = calculatePathPlotLimits(tcpPositions)

minimumPoint = min(tcpPositions,[],1);
maximumPoint = max(tcpPositions,[],1);
rangeValue = maximumPoint-minimumPoint;
margin = max(0.12,0.15*max(rangeValue));
limits = [ ...
    minimumPoint(1)-margin,maximumPoint(1)+margin
    minimumPoint(2)-margin,maximumPoint(2)+margin
    max(0,minimumPoint(3)-margin),maximumPoint(3)+margin
];

end


function limits = calculateWorkspacePlotLimits( ...
    cfg,obstacle,tcpPositions)

qRobot = expandRobotConfiguration(cfg,cfg.qHome);

workspaceBodies = [ ...
    string(cfg.manufacturer.leftWorkspaceCenterBody), ...
    string(cfg.manufacturer.rightWorkspaceCenterBody)];
centers = zeros(2,3);
for armIndex = 1:2
    TWorldCenter = getTransform( ...
        cfg.robot,qRobot,workspaceBodies(armIndex));
    centers(armIndex,:) = TWorldCenter(1:3,4).';
end

TLeftFlangeTCP = getTransform( ...
    cfg.robot,qRobot,cfg.leftEEName,cfg.leftFlangeName);
TRightFlangeTCP = getTransform( ...
    cfg.robot,qRobot,cfg.rightEEName,cfg.rightFlangeName);
radius = cfg.manufacturer.maximumReach + max( ...
    norm(tform2trvec(TLeftFlangeTCP)), ...
    norm(tform2trvec(TRightFlangeTCP)));
minimumPoint = min([tcpPositions;centers-radius],[],1);
maximumPoint = max([tcpPositions;centers+radius],[],1);

% 工作空间显示模式下仍必须包含桌面、底座和所有环境障碍物，不能因
% 锁定610 mm球体范围而把位于安装平面下方的桌面裁掉。
for objectIndex = 1:numel(obstacle.env)
    [objectMinimum,objectMaximum] = ...
        collisionObjectWorldBounds(obstacle.env{objectIndex});
    minimumPoint = min(minimumPoint,objectMinimum);
    maximumPoint = max(maximumPoint,objectMaximum);
end

margin = 0.05;
limits = [ ...
    minimumPoint(1)-margin,maximumPoint(1)+margin
    minimumPoint(2)-margin,maximumPoint(2)+margin
    minimumPoint(3)-margin,maximumPoint(3)+margin
];

end


function [minimumPoint,maximumPoint] = ...
    collisionObjectWorldBounds(collisionObject)

if isa(collisionObject,"collisionBox")
    halfSize = 0.5*[ ...
        collisionObject.X, ...
        collisionObject.Y, ...
        collisionObject.Z];
    verticesLocal = [ ...
        -1,-1,-1
         1,-1,-1
         1, 1,-1
        -1, 1,-1
        -1,-1, 1
         1,-1, 1
         1, 1, 1
        -1, 1, 1] .* halfSize;
    verticesWorld = (collisionObject.Pose* ...
        [verticesLocal,ones(8,1)].').';
    minimumPoint = min(verticesWorld(:,1:3),[],1);
    maximumPoint = max(verticesWorld(:,1:3),[],1);
else
    center = tform2trvec(collisionObject.Pose);
    minimumPoint = center;
    maximumPoint = center;
end

end


function qRobot = expandRobotConfiguration(cfg,qPlanning)
%EXPANDROBOTCONFIGURATION 将14维双臂规划构型写回完整URDF构型。

qRobot = cfg.robotReferenceConfiguration(:).';
qRobot(cfg.planningToRobotIndices) = qPlanning(:).';

end


function validatePlotLimits(plotLimits)

if ~isequal(size(plotLimits),[3,2]) || ...
        any(~isfinite(plotLimits),"all") || ...
        any(plotLimits(:,2) <= plotLimits(:,1))

    error( ...
        "gif_create:InvalidPlotLimits", ...
        "options.plotLimits必须是有效的3×2矩阵[x;y;z]。");
end

end


function textValue = formatJointAngleText(q)

qDegree = rad2deg(q(:).');
textValue = "joint angle:";

for k = 1:numel(qDegree)
    textValue = textValue + sprintf( ...
        "   q%d = %7.2f°",k,qDegree(k));
end

end
