function Jsharp = dlsPinv(J,lambda)
%DLSPINV 计算阻尼最小二乘广义逆。
%
% 输入：
%   J       - m×n任务Jacobian。
%   lambda  - 非负阻尼系数。
%
% 输出：
%   Jsharp  - n×m阻尼广义逆：
%             J'*(J*J'+lambda^2*I)^(-1)。

validateattributes(J, ...
    {'numeric'},{'2d','real','finite'},mfilename,"J");
validateattributes(lambda, ...
    {'numeric'},{'scalar','real','finite','nonnegative'}, ...
    mfilename,"lambda");

m = size(J,1);
Jsharp = J.'*((J*J.'+lambda^2*eye(m))\eye(m));

end
