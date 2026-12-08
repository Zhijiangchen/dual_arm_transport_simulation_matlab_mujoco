function [T_b_to_a,Rab,Pab] = virtual_base_relative_pose(robot,q,eename_l,eename_r)
% 这个函数是针对双机械臂的虚拟基座相对位姿计算函数，这里我们以a(左臂)，作为
%我们的虚拟基座
q=q(:).';
home=homeConfiguration(robot);
if numel(q)==14 && numel(home)>=16
    qFull=home(:).';
    qFull(3:16)=q;
    q=qFull;
end
Twa=getTransform(robot,q,eename_l);
Twb=getTransform(robot,q,eename_r);
T_b_to_a=Twa\Twb;
Rab=T_b_to_a(1:3,1:3);
Pab=T_b_to_a(1:3,4);
end
