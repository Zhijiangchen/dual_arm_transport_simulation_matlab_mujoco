function fig = show_RRT_test_scene(cfg,obstacle,q)
%SHOW_RRT_TEST_SCENE 显示可旋转的RM75双臂三维RRT测试场景。
%
% 直接运行：
%   show_RRT_test_scene
%
% 或使用已经创建的配置和障碍物：
%   fig = show_RRT_test_scene(cfg,obstacle,q);
%
% 显示规则：
%   1. 机器人显示URDF中的Visual mesh；
%   2. 不显示绿色简化碰撞外形；
%   3. 工作台、底座、实体障碍物和禁入区域显示为三维碰撞盒；
%   4. 鼠标左键拖动可旋转三维视角。

%% 1. 默认输入

if nargin < 1 || isempty(cfg)
    cfg = rm75_config();
end

if nargin < 2 || isempty(obstacle)
    obstacle = obstacle_create(cfg);
end

if nargin < 3 || isempty(q)
    q = cfg.qHome;
end

q = q(:).';
numberOfJoints = cfg.nq;

if numel(q) ~= numberOfJoints
    error("q必须包含%d个关节角，当前为%d个。", ...
        numberOfJoints,numel(q));
end

% 规划器只使用左右臂7+7维；显示完整URDF前恢复其余活动关节。
qRobot = cfg.robotReferenceConfiguration(:).';
qRobot(cfg.planningToRobotIndices) = q;

%% 2. 创建普通三维Figure和Axes

fig = figure( ...
    "Name","RM75双臂可旋转RRT测试环境", ...
    "Color","w", ...
    "Position",[100 70 1000 800]);

ax = axes( ...
    "Parent",fig, ...
    "Position",[0.07 0.12 0.78 0.82]);

%% 3. 首先显示机器人实体Visual mesh

show( ...
    cfg.robot,qRobot, ...
    "Parent",ax, ...
    "PreservePlot",false, ...
    "FastUpdate",false, ...
    "Frames","on", ...
    "Visuals","on", ...
    "Collisions","off");

hold(ax,"on");

%% 4. 在同一个三维Axes中显示环境障碍物

for k = 1:numel(obstacle.env)

    % 默认认为是普通实体障碍物
    objectType = "box";
    objectName = "obstacle_" + string(k);

    % 从metadata读取类型和名称
    if isfield(obstacle,"fixed") && ...
            isfield(obstacle.fixed,"metadata") && ...
            k <= numel(obstacle.fixed.metadata)

        objectType = ...
            string(obstacle.fixed.metadata(k).type);

        objectName = ...
            string(obstacle.fixed.metadata(k).name);
    end

    if objectType == "forbidden_box"

        % 禁入区域：绘制成红色半透明三维盒
        drawTransparentCollisionBox( ...
            ax, ...
            obstacle.env{k}, ...
            [1.00,0.10,0.10], ... % 红色
            0.25);                % 透明度

    else

        % 工作台、底座、实体方块
        show( ...
            obstacle.env{k}, ...
            "Parent",ax);
    end

    % 在障碍物中心显示名称
    objectCenter = ...
        tform2trvec(obstacle.env{k}.Pose);

    text( ...
        ax, ...
        objectCenter(1), ...
        objectCenter(2), ...
        objectCenter(3), ...
        "  " + objectName, ...
        "FontSize",10, ...
        "FontWeight","bold", ...
        "Color",[0.30,0.05,0.05], ...
        "HandleVisibility","off");
end

%% 5. 标记TCP

% Use the exact same geometry as the pre-IK workspace check and GIF:
% translucent blue candidate TCP volume and yellow excluded cylinder.
show_goal_workspace_volume(ax,cfg,obstacle);
show_harvest_workspace(ax,cfg);

TLeftTCP = getTransform( ...
    cfg.robot,qRobot,cfg.leftEEName);
TRightTCP = getTransform( ...
    cfg.robot,qRobot,cfg.rightEEName);

leftTCPPosition = tform2trvec(TLeftTCP);
rightTCPPosition = tform2trvec(TRightTCP);

plot3( ...
    ax, ...
    leftTCPPosition(1), ...
    leftTCPPosition(2), ...
    leftTCPPosition(3), ...
    "ro", ...
    "MarkerSize",12, ...
    "LineWidth",2, ...
    "DisplayName","左臂TCP");

plot3( ...
    ax, ...
    rightTCPPosition(1), ...
    rightTCPPosition(2), ...
    rightTCPPosition(3), ...
    "bo", ...
    "MarkerSize",12, ...
    "LineWidth",2, ...
    "DisplayName","右臂TCP");

%% 6. 设置可旋转三维显示

grid(ax,"on");
box(ax,"on");
xlabel(ax,"X / m");
ylabel(ax,"Y / m");
zlabel(ax,"Z / m");

% 根据机器人mesh和环境几何自动取显示范围，再保留少量边界。
axis(ax,"equal");
axis(ax,"tight");
addAxisMargin(ax,0.08);

% rigidBodyTree坐标架可能使axis tight得到过大的范围。显示范围取左右
% 610 mm球体与各自法兰到TCP固定偏置的并集。
workspaceBodies = [ ...
    string(cfg.manufacturer.leftWorkspaceCenterBody), ...
    string(cfg.manufacturer.rightWorkspaceCenterBody)];
workspaceCenters = zeros(2,3);

for armIndex = 1:2
    TWorldWorkspaceCenter = getTransform( ...
        cfg.robot,qRobot,workspaceBodies(armIndex));
    workspaceCenters(armIndex,:) = ...
        TWorldWorkspaceCenter(1:3,4).';
end

TLeftFlangeTCP = getTransform( ...
    cfg.robot,qRobot,cfg.leftEEName,cfg.leftFlangeName);
TRightFlangeTCP = getTransform( ...
    cfg.robot,qRobot,cfg.rightEEName,cfg.rightFlangeName);
workspaceRadius = cfg.manufacturer.maximumReach + max( ...
    norm(tform2trvec(TLeftFlangeTCP)), ...
    norm(tform2trvec(TRightFlangeTCP))) + 0.08;
workspaceMinimum = min(workspaceCenters,[],1)-workspaceRadius;
workspaceMaximum = max(workspaceCenters,[],1)+workspaceRadius;

% 显示范围必须同时包含真实参与规划的环境碰撞体。零安装位姿时桌面
% 顶面为z=0、主体位于z<0；若只按机械臂球形工作空间锁定坐标轴，
% 桌面会被裁掉而只剩下位于边界附近的文字标签。
for objectIndex = 1:numel(obstacle.env)
    [objectMinimum,objectMaximum] = ...
        collisionObjectWorldBounds(obstacle.env{objectIndex});
    workspaceMinimum = min(workspaceMinimum,objectMinimum);
    workspaceMaximum = max(workspaceMaximum,objectMaximum);
end

displayMargin = 0.05;
workspaceMinimum = workspaceMinimum-displayMargin;
workspaceMaximum = workspaceMaximum+displayMargin;
xlim(ax,[workspaceMinimum(1),workspaceMaximum(1)]);
ylim(ax,[workspaceMinimum(2),workspaceMaximum(2)]);
zlim(ax,[workspaceMinimum(3),workspaceMaximum(3)]);

view(ax,135,25);
camproj(ax,"orthographic");
axis(ax,"vis3d");

ax.XLimMode = "manual";
ax.YLimMode = "manual";
ax.ZLimMode = "manual";
ax.DataAspectRatioMode = "manual";

title( ...
    ax, ...
    sprintf( ...
        "RM75双臂 + RRT测试场景  |  左TCP: (%.3f, %.3f, %.3f) m  右TCP: (%.3f, %.3f, %.3f) m", ...
        leftTCPPosition,rightTCPPosition));


% 开启后，鼠标左键拖动即可旋转；滚轮或工具栏可缩放。
rotate3d(ax,"on");

%% 7. 底部显示当前关节角

annotation( ...
    fig, ...
    "textbox",[0.03 0.015 0.94 0.070], ...
    "String",formatJointAngleText(q), ...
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

drawnow;

end


function [minimumPoint,maximumPoint] = ...
    collisionObjectWorldBounds(collisionObject)
%COLLISIONOBJECTWORLDBOUNDS 返回环境碰撞体的世界轴对齐包围盒。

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


function addAxisMargin(ax,marginRatio)
%ADDAXISMARGIN 在自动显示范围外增加边界。

xLimits = xlim(ax);
yLimits = ylim(ax);
zLimits = zlim(ax);

xMargin = max(0.05,marginRatio*diff(xLimits));
yMargin = max(0.05,marginRatio*diff(yLimits));
zMargin = max(0.05,marginRatio*diff(zLimits));

xlim(ax,xLimits+[-xMargin,xMargin]);
ylim(ax,yLimits+[-yMargin,yMargin]);
zlim(ax,zLimits+[-zMargin,zMargin]);

end


function textValue = formatJointAngleText(q)
%FORMATJOINTANGLETEXT 将关节角转换成底部显示字符串。

qDegree = rad2deg(q(:).');
textValue = "joint angle:";

for k = 1:numel(qDegree)
    textValue = textValue + sprintf( ...
        "   q%d = %7.2f°",k,qDegree(k));
end

end

function patchHandle = drawTransparentCollisionBox( ...
    ax,collisionObject,faceColor,faceAlpha)
%DRAWTRANSPARENTCOLLISIONBOX 绘制带有位姿的半透明碰撞盒

if ~isa(collisionObject,"collisionBox")
    error("透明禁入区域当前只支持collisionBox对象。");
end

% collisionBox三个方向的半尺寸
halfSize = [ ...
    collisionObject.X, ...
    collisionObject.Y, ...
    collisionObject.Z]/2;

% 盒子局部坐标系中的8个顶点
localVertices = [ ...
    -1 -1 -1
     1 -1 -1
     1  1 -1
    -1  1 -1
    -1 -1  1
     1 -1  1
     1  1  1
    -1  1  1] .* halfSize;

% 转成齐次坐标
homogeneousVertices = [ ...
    localVertices,ones(8,1)].';

% 使用collisionBox的Pose变换到base_link坐标系
worldVertices = ...
    (collisionObject.Pose*homogeneousVertices).';

% 六个表面，每行对应一个四边形面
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
    "EdgeColor",[0.70,0.00,0.00], ...
    "EdgeAlpha",0.90, ...
    "LineWidth",1.5, ...
    "DisplayName","禁入区域");

end
