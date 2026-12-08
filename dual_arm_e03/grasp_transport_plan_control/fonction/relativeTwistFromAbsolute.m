function Vr = relativeTwistFromAbsolute( ...
    Ta,Tb,Va,Vb)
%RELATIVETWISTFROMABSOLUTE 将左右绝对twist转换为左TCP系相对twist。
%
% 输入Va、Vb和输出Vr统一采用[线速度;角速度]排列。Ta、Tb分别是
% 左右TCP相对于world的齐次变换；输出Vr在左TCP坐标系中表达。

Ra = Ta(1:3,1:3);

pa = Ta(1:3,4);
pb = Tb(1:3,4);

r = pb-pa;

Gamma = [zeros(3), skew3(r);
         zeros(3), zeros(3)];

Omega = blkdiag(Ra',Ra');

Vr = Omega*((Gamma-eye(6))*Va + Vb);

end
