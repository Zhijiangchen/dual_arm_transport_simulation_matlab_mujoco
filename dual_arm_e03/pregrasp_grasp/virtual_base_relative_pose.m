function [T_b_to_a,Rab,Pab] = virtual_base_relative_pose(robot,q,eename_l,eename_r)
%VIRTUAL_BASE_RELATIVE_POSE 计算以左TCP为虚拟基座的右TCP相对位姿。
%
% T_b_to_a = inv(T_world_left)*T_world_right。输入q可以是项目14维
% 双臂规划构型，也可以是rigidBodyTree完整构型。

q = q(:).';
home = homeConfiguration(robot);

if numel(q) == 12 && numel(home) >= 16
    qFull = home(:).';
    qFull(1:12) = q;
    q = qFull;
end

TWorldLeft = getTransform(robot,q,eename_l);
TWorldRight = getTransform(robot,q,eename_r);
T_b_to_a = TWorldLeft\TWorldRight;
Rab = T_b_to_a(1:3,1:3);
Pab = T_b_to_a(1:3,4);
end
