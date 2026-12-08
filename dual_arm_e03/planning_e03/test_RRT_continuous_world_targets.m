%% Five continuous dual-arm world targets and one obstacle-visible GIF
%
% Every segment executes the required chain:
% IK -> RRT-Connect -> Shortcut -> cubic C2 B-spline -> TOPP-RA
% -> 100 Hz uniform resampling.
%
% Obstacles remain active for planning, strict collision validation, and
% are displayed in the final GIF.
clear;
close all;
clc;

%% 1. Final installation pose and start configuration

cfg = rm75_config( ...
    "table", ...
    [0.0,0.0,0.0], ...
     deg2rad([0,0,0]));

obstacle = obstacle_create(cfg);
qStart = cfg.qPlanningStart;

[startValid,startDetail] = RRT_StateValid(qStart,obstacle);
assert(startValid, ...
    "The configured planning start is invalid: %s", ...
    string(startDetail.reason));

validate_world_frame_contract(cfg,obstacle,qStart);

%% 2. Five explicitly specified left/right world TCP targets

leftTargetsWorld = [
     0.45,0.06,0.85
     0.45,0.06,1.15
     0.45,0.12,1.15
     0.45,0.0,1.15
];

rightTargetsWorld = [
     0.45,-0.06,0.85
     0.45,-0.06,1.15
     0.45,0.0,1.15
     0.45,-0.12,1.15
];

leftTargetRPYWorld = deg2rad([
     90,0,0
     90,0,0
     90,0,0
     90,0,0
]);

rightTargetRPYWorld = deg2rad([
       -90,0,0
       -90,0,0
       -90,0,0
       -90,0,0
]);

numberOfTargets = size(leftTargetsWorld,1);

disp("Five continuous left-arm world target positions / m:");
disp(array2table(leftTargetsWorld, ...
    "VariableNames",["x","y","z"]));

disp("Five continuous right-arm world target positions / m:");
disp(array2table(rightTargetsWorld, ...
    "VariableNames",["x","y","z"]));

%% 3. Continuous segment planning

planningOptions = struct();
planningOptions.randomSeed = cfg.ik.randomSeed;

segmentResults = cell(numberOfTargets,1);
combinedRawPath = qStart;
combinedFinalPath = qStart;
combinedUniformTrajectory = qStart;
combinedGifPath = qStart;
combinedTime = 0;
combinedQ = qStart;
combinedDQ = zeros(1,cfg.nq);
combinedDDQ = zeros(1,cfg.nq);
qCurrent = qStart;

for segmentIndex = 1:numberOfTargets
    TWorldLeftGoal = xyzrpyToTform( ...
        leftTargetsWorld(segmentIndex,:), ...
        leftTargetRPYWorld(segmentIndex,:));

    TWorldRightGoal = xyzrpyToTform( ...
        rightTargetsWorld(segmentIndex,:), ...
        rightTargetRPYWorld(segmentIndex,:));

    TWorldDualGoal = cat( ...
        3,TWorldLeftGoal,TWorldRightGoal);

    fprintf( ...
        "\nPlanning segment %d/%d\n", ...
        segmentIndex,numberOfTargets);
    fprintf( ...
        "  Left target:  [%.4f %.4f %.4f] m\n", ...
        leftTargetsWorld(segmentIndex,:));
    fprintf( ...
        "  Right target: [%.4f %.4f %.4f] m\n", ...
        rightTargetsWorld(segmentIndex,:));

    segmentResult = plan_world_target_rrt( ...
        cfg,obstacle,qCurrent,TWorldDualGoal,planningOptions);
    segmentResults{segmentIndex} = segmentResult;

    if ~segmentResult.success
        save(fullfile(pwd, ...
            "continuous_world_targets_failed.mat"), ...
            "cfg","obstacle","qStart", ...
            "leftTargetsWorld","leftTargetRPYWorld", ...
            "rightTargetsWorld","rightTargetRPYWorld", ...
            "segmentResults","segmentIndex","segmentResult");
        error( ...
            "test_RRT_continuous_world_targets:SegmentFailed", ...
            "Segment %d failed: %s", ...
            segmentIndex,string(segmentResult.reason));
    end

    combinedRawPath = appendWithoutDuplicate( ...
        combinedRawPath,segmentResult.rawPath);
    combinedFinalPath = appendWithoutDuplicate( ...
        combinedFinalPath,segmentResult.finalPath);
    combinedUniformTrajectory = appendWithoutDuplicate( ...
        combinedUniformTrajectory,segmentResult.q);
    segmentTime = segmentResult.time(:)+combinedTime(end);
    if max(abs(combinedQ(end,:)-segmentResult.q(1,:))) <= 1e-10
        segmentTime = segmentTime(2:end);
        segmentQ = segmentResult.q(2:end,:);
        segmentDQ = segmentResult.dq(2:end,:);
        segmentDDQ = segmentResult.ddq(2:end,:);
    else
        segmentQ = segmentResult.q;
        segmentDQ = segmentResult.dq;
        segmentDDQ = segmentResult.ddq;
    end
    combinedTime = [combinedTime;segmentTime];
    combinedQ = [combinedQ;segmentQ];
    combinedDQ = [combinedDQ;segmentDQ];
    combinedDDQ = [combinedDDQ;segmentDDQ];

    % The controller data remain at 100 Hz.  The GIF is rendered at 20 Hz.
    segmentGifPath = segmentResult.q(1:5:end,:);
    if any(segmentGifPath(end,:) ~= segmentResult.q(end,:))
        segmentGifPath(end+1,:) = segmentResult.q(end,:);
    end
    combinedGifPath = appendWithoutDuplicate( ...
        combinedGifPath,segmentGifPath);

    qCurrent = segmentResult.q(end,:);

    fprintf( ...
        "Segment %d success: computation %.3f s, execution %.3f s\n", ...
        segmentIndex,segmentResult.computationTime, ...
        segmentResult.time(end));
end

%% 4. Strict validation of the concatenated continuous trajectory

[combinedPathValid,combinedValidation] = ...
    RRT_ValidatePath(combinedUniformTrajectory,obstacle);
assert(combinedPathValid, ...
    "Combined trajectory validation failed: %s", ...
    string(combinedValidation.reason));

leftWaypointPositionErrors = zeros(numberOfTargets,1);
rightWaypointPositionErrors = zeros(numberOfTargets,1);
for segmentIndex = 1:numberOfTargets
    finalFK = rm75_fk( ...
        cfg,segmentResults{segmentIndex}.q(end,:));
    leftWaypointPositionErrors(segmentIndex) = norm( ...
        finalFK.leftPositionWorld- ...
        leftTargetsWorld(segmentIndex,:));
    rightWaypointPositionErrors(segmentIndex) = norm( ...
        finalFK.rightPositionWorld- ...
        rightTargetsWorld(segmentIndex,:));
end

%% 5. Create one GIF with the planning obstacles displayed

gifOptions = struct();
gifOptions.frameRate = 20;
gifOptions.maxAnimationJointStep = deg2rad(2);
gifOptions.livePause = false;
gifOptions.showEnvironment = true;
gifOptions.gifFile = fullfile( ...
    pwd,"continuous_world_targets.gif");

gifFile = gif_create( ...
    cfg,obstacle,combinedRawPath,combinedGifPath,gifOptions);

%% 6. Save reproducible results

save(fullfile(pwd, ...
    "continuous_world_targets_result.mat"), ...
    "cfg","obstacle","qStart", ...
    "leftTargetsWorld","leftTargetRPYWorld", ...
    "rightTargetsWorld","rightTargetRPYWorld", ...
    "segmentResults","combinedRawPath","combinedFinalPath", ...
    "combinedUniformTrajectory","combinedGifPath", ...
    "combinedTime","combinedQ","combinedDQ","combinedDDQ", ...
    "combinedValidation", ...
    "leftWaypointPositionErrors", ...
    "rightWaypointPositionErrors","gifFile");

fprintf( ...
    "\nContinuous planning succeeded for all %d targets.\n", ...
    numberOfTargets);
fprintf("Maximum left waypoint position error: %.6e m\n", ...
    max(leftWaypointPositionErrors));
fprintf("Maximum right waypoint position error: %.6e m\n", ...
    max(rightWaypointPositionErrors));
fprintf("GIF: %s\n",gifFile);


function T = xyzrpyToTform(xyz,rpy)

T = trvec2tform(xyz(:).')* ...
    eul2tform([rpy(3),rpy(2),rpy(1)],"ZYX");

end


function combined = appendWithoutDuplicate(combined,segment)

if isempty(segment)
    return;
end

if max(abs(combined(end,:)-segment(1,:))) <= 1e-10
    segment = segment(2:end,:);
end

combined = [combined;segment];

end
