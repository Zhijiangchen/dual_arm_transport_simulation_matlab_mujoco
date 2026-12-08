function result = rm75_fk(cfg,q)
%RM75_FK RM75双臂正运动学统一接口。
%
% 输入：
%   cfg  - rm75_config生成的配置
%   q    - 1×12或12×1关节角，排列为[left(1:6),right(1:6)]
%
% 输出result：
%   TWorldBase
%   TWorldLeftTCP,  TWorldRightTCP
%   TBaseLeftTCP,   TBaseRightTCP
%   left/rightPositionWorld, left/rightRPYWorld
%   left/rightCompositionError
%
% 坐标约定：
%   TWorldTCP = TWorldBase*TBaseTCP
%   这里的world是rigidBodyTree真正的BaseName。

q = q(:).';

if numel(q) ~= cfg.nq
    error( ...
        "rm75_fk:ConfigurationDimension", ...
        "q必须包含%d个关节角，当前为%d个。", ...
        cfg.nq,numel(q));
end

if any(~isfinite(q))
    error( ...
        "rm75_fk:NonFiniteConfiguration", ...
        "q包含NaN或Inf。");
end

robotRootName = string(cfg.robot.BaseName);

if robotRootName ~= string(cfg.worldName)
    error( ...
        "elfin3_fk:WorldNameMismatch", ...
        "cfg.worldName=%s，但rigidBodyTree.BaseName=%s。", ...
        string(cfg.worldName),robotRootName);
end

% rigidBodyTree包含头部和轮组共28个活动关节；规划向量只覆盖3:16。
qRobot = cfg.robotReferenceConfiguration(:).';
qRobot(cfg.planningToRobotIndices) = q;

% 不指定参考坐标系时，getTransform返回TCP相对于树根world的位姿。
TWorldLeftTCP = getTransform( ...
    cfg.robot,qRobot,cfg.leftEEName);
TWorldRightTCP = getTransform( ...
    cfg.robot,qRobot,cfg.rightEEName);

TWorldBase = getTransform( ...
    cfg.robot,qRobot,cfg.baseName);

TBaseLeftTCP = getTransform( ...
    cfg.robot,qRobot,cfg.leftEEName,cfg.baseName);
TBaseRightTCP = getTransform( ...
    cfg.robot,qRobot,cfg.rightEEName,cfg.baseName);

leftCompositionError = norm( ...
    TWorldLeftTCP-TWorldBase*TBaseLeftTCP, ...
    "fro");
rightCompositionError = norm( ...
    TWorldRightTCP-TWorldBase*TBaseRightTCP, ...
    "fro");

if max(leftCompositionError,rightCompositionError) > 1e-9
    error( ...
        "rm75_fk:TransformCompositionFailure", ...
        "双臂世界位姿与基座位姿合成不一致，最大误差为%.3e。", ...
        max(leftCompositionError,rightCompositionError));
end

result = struct();
result.q = q;
result.worldName = string(cfg.worldName);
result.baseName = string(cfg.baseName);
result.leftEEName = string(cfg.leftEEName);
result.rightEEName = string(cfg.rightEEName);
result.qRobot = qRobot;

result.TWorldBase = TWorldBase;
result.TBaseLeftTCP = TBaseLeftTCP;
result.TBaseRightTCP = TBaseRightTCP;
result.TWorldLeftTCP = TWorldLeftTCP;
result.TWorldRightTCP = TWorldRightTCP;

result.leftPositionWorld = tform2trvec(TWorldLeftTCP);
result.rightPositionWorld = tform2trvec(TWorldRightTCP);
result.leftRPYWorld = rotationToRPY(TWorldLeftTCP(1:3,1:3));
result.rightRPYWorld = rotationToRPY(TWorldRightTCP(1:3,1:3));

result.leftPositionBase = tform2trvec(TBaseLeftTCP);
result.rightPositionBase = tform2trvec(TBaseRightTCP);
result.leftRPYBase = rotationToRPY(TBaseLeftTCP(1:3,1:3));
result.rightRPYBase = rotationToRPY(TBaseRightTCP(1:3,1:3));

result.leftCompositionError = leftCompositionError;
result.rightCompositionError = rightCompositionError;

% 兼容只读取单臂字段的旧显示代码；这些别名明确对应左臂。
result.TBaseTCP = TBaseLeftTCP;
result.TWorldTCP = TWorldLeftTCP;
result.positionWorld = result.leftPositionWorld;
result.rpyWorld = result.leftRPYWorld;
result.positionBase = result.leftPositionBase;
result.rpyBase = result.leftRPYBase;
result.compositionError = leftCompositionError;

end


function rpy = rotationToRPY(rotationMatrix)
% MATLAB rotm2eul(...,"ZYX")返回[yaw,pitch,roll]。

yawPitchRoll = rotm2eul( ...
    rotationMatrix,"ZYX");

rpy = [ ...
    yawPitchRoll(3), ...
    yawPitchRoll(2), ...
    yawPitchRoll(1)];

end
