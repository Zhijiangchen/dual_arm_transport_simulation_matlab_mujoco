function report = check_goal_workspace( ...
    cfg,obstacle,TWorldTCPGoal,armName)
%CHECK_GOAL_WORKSPACE Fast necessary geometric test before IK/RRT.
%
% The manufacturer envelope is represented by a sphere with the coaxial
% central cylinder removed.  The supplied goal is a TCP pose, so the
% fixed flange-to-TCP transform is removed before testing the manufacturer
% flange envelope.  The complete flange-to-TCP tool segment, expanded by
% the configured tool radius, is then tested against every environment box.
%
% Passing this test means "geometrically possible", not guaranteed IK.
% Orientation, joint limits, self collision and whole-arm/environment
% collision remain the responsibility of the downstream exact checks.
%
% 双臂输入为4×4×2：第1页左臂，第2页右臂。每个工作空间分别以
% l_base_link/r_base_link原点和局部+Z轴定义，不能以整机车体中心代替。

if nargin < 4 || strlength(string(armName)) == 0
    if isequal(size(TWorldTCPGoal),[4,4,2])
        leftReport = check_goal_workspace( ...
            cfg,obstacle,TWorldTCPGoal(:,:,1),"left");
        rightReport = check_goal_workspace( ...
            cfg,obstacle,TWorldTCPGoal(:,:,2),"right");

        report = struct();
        report.accepted = ...
            leftReport.accepted && rightReport.accepted;
        report.reason = composeDualReason( ...
            leftReport,rightReport);
        report.classification = ...
            "dual_geometric_candidate_workspace";
        report.left = leftReport;
        report.right = rightReport;
        report.armReports = [leftReport,rightReport];
        report.toolObstacleName = strjoin( ...
            unique([leftReport.toolObstacleName; ...
                    rightReport.toolObstacleName]),", ");
        return;
    end
    armName = "left";
end

armName = lower(string(armName));
if ~isscalar(armName) || ~any(armName == ["left","right"])
    error( ...
        "check_goal_workspace:InvalidArmName", ...
        "armName只能是left或right。");
end

validateattributes(TWorldTCPGoal,{'numeric'}, ...
    {"real","finite","size",[4,4]},mfilename,"TWorldTCPGoal");

if armName == "left"
    eeName = cfg.leftEEName;
    flangeName = cfg.leftFlangeName;
    workspaceCenterBody = ...
        cfg.manufacturer.leftWorkspaceCenterBody;
    workspaceAxisBody = ...
        cfg.manufacturer.leftWorkspaceAxisBody;
else
    eeName = cfg.rightEEName;
    flangeName = cfg.rightFlangeName;
    workspaceCenterBody = ...
        cfg.manufacturer.rightWorkspaceCenterBody;
    workspaceAxisBody = ...
        cfg.manufacturer.rightWorkspaceAxisBody;
end

qRobot = cfg.robotReferenceConfiguration(:).';
qRobot(cfg.planningToRobotIndices) = cfg.qHome;

TFlangeTCP = getTransform( ...
    cfg.robot,qRobot,eeName,flangeName);
TWorldFlangeGoal = TWorldTCPGoal/TFlangeTCP;

TWorldCenter = getTransform( ...
    cfg.robot,qRobot,workspaceCenterBody);
TWorldAxis = getTransform( ...
    cfg.robot,qRobot,workspaceAxisBody);
TWorldWorkspace = TWorldAxis;
TWorldWorkspace(1:3,4) = TWorldCenter(1:3,4);
TWorkspaceFlange = TWorldWorkspace\TWorldFlangeGoal;

flangeWorkspace = tform2trvec(TWorkspaceFlange);
sphericalRadius = norm(flangeWorkspace);
cylindricalRadius = norm(flangeWorkspace(1:2));
outerRadius = cfg.manufacturer.maximumReach;
innerRadius = ...
    cfg.manufacturer.workspaceInnerCylinderRadius;
tolerance = 1e-9;

report = struct();
report.armName = armName;
report.eeName = string(eeName);
report.flangeName = string(flangeName);
report.workspaceCenterBody = string(workspaceCenterBody);
report.workspaceAxisBody = string(workspaceAxisBody);
report.accepted = false;
report.reason = "";
report.classification = "geometrically_unreachable";
report.TWorldFlangeGoal = TWorldFlangeGoal;
report.TFlangeTCP = TFlangeTCP;
report.workspaceCenterWorld = TWorldCenter(1:3,4).';
report.workspaceAxisWorld = TWorldAxis(1:3,3).';
report.flangePositionWorkspace = flangeWorkspace;
report.sphericalRadius = sphericalRadius;
report.cylindricalRadius = cylindricalRadius;
report.outerRadius = outerRadius;
report.innerCylinderRadius = innerRadius;
report.toolObstacleName = "";

if sphericalRadius > outerRadius+tolerance
    report.reason = "outside_manufacturer_outer_sphere";
    return;
end

if cylindricalRadius < innerRadius-tolerance
    report.reason = "inside_manufacturer_excluded_cylinder";
    return;
end

flangeWorld = tform2trvec(TWorldFlangeGoal);
tcpWorld = tform2trvec(TWorldTCPGoal);
toolRadius = cfg.toolCollision.radius;

if isfield(obstacle,"checkEnvironment") && ...
        obstacle.checkEnvironment && ...
        isfield(obstacle,"env")
    for objectIndex = 1:numel(obstacle.env)
        object = obstacle.env{objectIndex};
        if ~isa(object,"collisionBox")
            continue;
        end

        segmentObject = transformSegmentToObject( ...
            flangeWorld,tcpWorld,object.Pose);
        halfSize = 0.5*[object.X,object.Y,object.Z] + ...
            toolRadius;

        if segmentIntersectsBox( ...
                segmentObject(1,:),segmentObject(2,:),halfSize)
            report.reason = "goal_tool_inside_environment_obstacle";
            if isfield(obstacle,"fixed") && ...
                    isfield(obstacle.fixed,"metadata") && ...
                    objectIndex <= numel(obstacle.fixed.metadata)
                report.toolObstacleName = string( ...
                    obstacle.fixed.metadata(objectIndex).name);
            else
                report.toolObstacleName = ...
                    "environment_object_"+objectIndex;
            end
            return;
        end
    end
end

report.accepted = true;
report.reason = "inside_geometric_candidate_workspace";
report.classification = "geometrically_possible_requires_exact_ik";

end


function reason = composeDualReason(leftReport,rightReport)

if leftReport.accepted && rightReport.accepted
    reason = "both_arms_inside_geometric_candidate_workspace";
elseif ~leftReport.accepted && ~rightReport.accepted
    reason = "left:"+leftReport.reason+ ...
        "; right:"+rightReport.reason;
elseif ~leftReport.accepted
    reason = "left:"+leftReport.reason;
else
    reason = "right:"+rightReport.reason;
end

end


function segmentObject = transformSegmentToObject(p0,p1,TWorldObject)

TObjectWorld = inv(TWorldObject);
segmentObject = zeros(2,3);
segmentObject(1,:) = tform2trvec( ...
    TObjectWorld*trvec2tform(p0));
segmentObject(2,:) = tform2trvec( ...
    TObjectWorld*trvec2tform(p1));

end


function intersects = segmentIntersectsBox(p0,p1,halfSize)

direction = p1-p0;
tMinimum = 0;
tMaximum = 1;

for axisIndex = 1:3
    if abs(direction(axisIndex)) < 1e-12
        if abs(p0(axisIndex)) > halfSize(axisIndex)
            intersects = false;
            return;
        end
        continue;
    end

    t1 = (-halfSize(axisIndex)-p0(axisIndex))/ ...
        direction(axisIndex);
    t2 = ( halfSize(axisIndex)-p0(axisIndex))/ ...
        direction(axisIndex);
    tNear = min(t1,t2);
    tFar = max(t1,t2);
    tMinimum = max(tMinimum,tNear);
    tMaximum = min(tMaximum,tFar);

    if tMinimum > tMaximum
        intersects = false;
        return;
    end
end

intersects = true;

end
