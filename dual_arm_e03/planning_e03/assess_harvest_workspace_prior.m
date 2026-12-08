function report = assess_harvest_workspace_prior(cfg,obstacle)
%ASSESS_HARVEST_WORKSPACE_PRIOR Sampled whole-region reachability audit.
%
% Geometry is checked at a regular grid including all box corners, faces
% and centre.  Points passing geometry are then tested for at least one
% exact-pose IK solution inside planning joint limits.  Environment
% collision is deliberately excluded from the IK stage: this is a
% kinematic placement prior, not a replacement for online collision
% planning.

region = cfg.environment.harvestRegion;
settings = region.priorCheck;
gridSize = settings.gridSize(:).';

axesLocal = cell(1,3);
for axisIndex = 1:3
    axesLocal{axisIndex} = linspace( ...
        -0.5*region.size(axisIndex), ...
         0.5*region.size(axisIndex), ...
         gridSize(axisIndex));
end
[x,y,z] = ndgrid(axesLocal{:});
pointsLocal = [x(:),y(:),z(:)];

TWorldRegion = trvec2tform(region.xyz)* ...
    eul2tform([ ...
        region.rpy(3),region.rpy(2),region.rpy(1)],"ZYX");
pointsWorldH = TWorldRegion* ...
    [pointsLocal,ones(size(pointsLocal,1),1)].';
pointsWorld = pointsWorldH(1:3,:).';
numberOfPoints = size(pointsWorld,1);

geometryAccepted = false(numberOfPoints,1);
boundedIK = false(numberOfPoints,1);
reasons = strings(numberOfPoints,1);
ikReasons = strings(numberOfPoints,1);
leftGeometryAccepted = false(numberOfPoints,1);
rightGeometryAccepted = false(numberOfPoints,1);
leftBoundedIK = false(numberOfPoints,1);
rightBoundedIK = false(numberOfPoints,1);

startFK = rm75_fk(cfg,cfg.qPlanningStart);

for pointIndex = 1:numberOfPoints
    TGoal = trvec2tform(pointsWorld(pointIndex,:))* ...
        eul2tform([ ...
            settings.targetRPYWorld(3), ...
            settings.targetRPYWorld(2), ...
            settings.targetRPYWorld(1)],"ZYX");
    leftGeometry = check_goal_workspace( ...
        cfg,obstacle,TGoal,"left");
    rightGeometry = check_goal_workspace( ...
        cfg,obstacle,TGoal,"right");
    leftGeometryAccepted(pointIndex) = leftGeometry.accepted;
    rightGeometryAccepted(pointIndex) = rightGeometry.accepted;
    geometryAccepted(pointIndex) = ...
        leftGeometry.accepted || rightGeometry.accepted;
    reasons(pointIndex) = "left:"+leftGeometry.reason+ ...
        "; right:"+rightGeometry.reason;

    if ~geometryAccepted(pointIndex)
        continue;
    end

    ikOptions = cfg.ik;
    ikOptions.initialGuess = cfg.qPlanningStart;
    ikOptions.obstacle = [];
    ikOptions.maxSolveTime = settings.ikTimePerPoint;
    ikOptions.maxSeedConfigurations = settings.ikSeedCount;
    ikOptions.maxAttempts = settings.ikSeedCount;
    ikOptions.returnFirstValid = true;
    ikOptions.maxGoalCandidates = 1;
    ikOptions.allowAdaptiveApproach = false;
    ikOptions.allowEquivalentToolRoll = false;
    ikOptions.allowPositionOnlyFallback = false;
    ikOptions.positionOnlyReserveTime = min( ...
        0.10,0.25*settings.ikTimePerPoint);
    ikOptions.numericReserveTime = min( ...
        0.10,0.25*settings.ikTimePerPoint);
    ikOptions.useAnalyticalIK = false;
    if leftGeometry.accepted
        leftDualGoal = cat( ...
            3,TGoal,startFK.TWorldRightTCP);
        [~,leftIKResult] = rm75_ik( ...
            cfg,leftDualGoal,ikOptions);
        leftBoundedIK(pointIndex) = leftIKResult.success;
        leftIKReason = string(leftIKResult.reason);
    else
        leftIKReason = "geometry_rejected";
    end

    if rightGeometry.accepted
        rightDualGoal = cat( ...
            3,startFK.TWorldLeftTCP,TGoal);
        [~,rightIKResult] = rm75_ik( ...
            cfg,rightDualGoal,ikOptions);
        rightBoundedIK(pointIndex) = rightIKResult.success;
        rightIKReason = string(rightIKResult.reason);
    else
        rightIKReason = "geometry_rejected";
    end

    boundedIK(pointIndex) = ...
        leftBoundedIK(pointIndex) || ...
        rightBoundedIK(pointIndex);
    ikReasons(pointIndex) = ...
        "left:"+leftIKReason+"; right:"+rightIKReason;
end

report = struct();
report.samplePointsWorld = pointsWorld;
report.geometryAccepted = geometryAccepted;
report.boundedIK = boundedIK;
report.leftGeometryAccepted = leftGeometryAccepted;
report.rightGeometryAccepted = rightGeometryAccepted;
report.leftBoundedIK = leftBoundedIK;
report.rightBoundedIK = rightBoundedIK;
report.geometryReasons = reasons;
report.ikReasons = ikReasons;
report.numberOfSamples = numberOfPoints;
report.geometryCoverage = mean(geometryAccepted);
report.boundedIKCoverage = mean(boundedIK);
report.leftGeometryCoverage = mean(leftGeometryAccepted);
report.rightGeometryCoverage = mean(rightGeometryAccepted);
report.leftBoundedIKCoverage = mean(leftBoundedIK);
report.rightBoundedIKCoverage = mean(rightBoundedIK);
report.allGeometryReachable = all(geometryAccepted);
report.allBoundedIKReachable = all(boundedIK);
report.allRegionPriorReachable = ...
    report.allGeometryReachable && ...
    report.allBoundedIKReachable;
report.failedGeometryPoints = ...
    pointsWorld(~geometryAccepted,:);
report.failedIKPoints = ...
    pointsWorld(geometryAccepted & ~boundedIK,:);
report.environmentBlockedMask = ...
    contains(reasons,"goal_tool_inside_environment_obstacle");
report.environmentBlockedCount = ...
    nnz(report.environmentBlockedMask);
report.baseAdjustmentApplicable = ...
    report.environmentBlockedCount == 0;
if report.baseAdjustmentApplicable
    report.suggestedBaseXYZWorld = ...
        suggestBasePlacement(cfg,region,settings);
else
    report.suggestedBaseXYZWorld = [NaN,NaN,NaN];
end

end


function suggested = suggestBasePlacement(cfg,region,settings)

qRobot = cfg.robotReferenceConfiguration(:).';
qRobot(cfg.planningToRobotIndices) = cfg.qHome;
workspaceBodies = [ ...
    string(cfg.manufacturer.leftWorkspaceCenterBody), ...
    string(cfg.manufacturer.rightWorkspaceCenterBody)];
workspaceCenters = zeros(2,3);
for armIndex = 1:2
    TWorldCenter = getTransform( ...
        cfg.robot,qRobot,workspaceBodies(armIndex));
    workspaceCenters(armIndex,:) = ...
        TWorldCenter(1:3,4).';
end
regionCenter = region.xyz(:).';
centerDistance = vecnorm( ...
    workspaceCenters-regionCenter,2,2);
[~,nearestArmIndex] = min(centerDistance);
currentCenter = workspaceCenters(nearestArmIndex,:);
direction = regionCenter-currentCenter;

if norm(direction) < 1e-9
    direction = cfg.frames.TWorldBase(1:3,1).';
end
unitDirection = direction/norm(direction);

halfDiagonal = 0.5*norm(region.size);
halfRadialDiagonal = 0.5*norm(region.size(1:2));
minimumDistance = ...
    cfg.manufacturer.workspaceInnerCylinderRadius + ...
    halfRadialDiagonal + settings.placementMargin;
maximumDistance = ...
    cfg.manufacturer.maximumReach - ...
    halfDiagonal - settings.placementMargin;

if maximumDistance <= 0
    suggested = [NaN,NaN,NaN];
    return;
end

desiredDistance = min(max( ...
    norm(direction),minimumDistance),maximumDistance);
suggestedCenter = ...
    regionCenter-unitDirection*desiredDistance;
baseShift = suggestedCenter-currentCenter;
suggested = cfg.frames.baseXYZWorld+baseShift;

end
