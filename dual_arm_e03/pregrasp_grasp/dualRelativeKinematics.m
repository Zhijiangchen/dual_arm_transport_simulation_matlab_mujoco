function [Tab,Jr,TWa,TWb,Ja,Jb] = ...
    dualRelativeKinematics(robot,q,leftEE,rightEE)
%DUALRELATIVEKINEMATICS 计算双臂绝对与相对运动学。
%
% 输入q可以是项目14维规划构型，也可以是rigidBodyTree完整构型。
% 输出Ja、Jb、Jr统一采用[线速度;角速度]排列；Tab=TWa\TWb表示
% 站在左臂TCP坐标系观察右臂TCP。

q = expandArmConfiguration(robot,q);

TWa = getTransform(robot,q,leftEE);
TWb = getTransform(robot,q,rightEE);

Ra = TWa(1:3,1:3);
pa = TWa(1:3,4);
pb = TWb(1:3,4);

Ja = getJacobianVW(robot,q,leftEE);
Jb = getJacobianVW(robot,q,rightEE);

r = pb-pa;

Gamma = [ ...
    zeros(3),skew3(r); ...
    zeros(3),zeros(3)];

Omega = blkdiag(Ra',Ra');

Jr = Omega*((Gamma-eye(6))*Ja + Jb);

Tab = TWa\TWb;
end


function qFull = expandArmConfiguration(robot,q)

q = q(:).';
home = homeConfiguration(robot);
numberOfRobotJoints = numel(home);

if numel(q) == numberOfRobotJoints
    qFull = q;
elseif numel(q) == 12 && numberOfRobotJoints >= 16
    qFull = home(:).';
    qFull(1:12) = q;
else
    error("dualRelativeKinematics:ConfigurationDimension", ...
        "q必须是12维规划构型或%d维完整构型。", ...
        numberOfRobotJoints);
end
end
