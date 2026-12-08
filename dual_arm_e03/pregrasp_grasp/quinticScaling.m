function [s,sd,sdd] = quinticScaling(t,T)
%QUINTICSCALING 返回起止速度、加速度均为0的五次时间标度。
%
%   tau = t/T
%   s   = 10*tau^3-15*tau^4+6*tau^5
%
% 输出sd和sdd分别是对真实时间t的一阶、二阶导数。

validateattributes(t, ...
    {'numeric'},{'scalar','real','finite'},mfilename,"t");
validateattributes(T, ...
    {'numeric'},{'scalar','real','finite','positive'},mfilename,"T");

if t <= 0
    s = 0;
    sd = 0;
    sdd = 0;
    return
end

if t >= T
    s = 1;
    sd = 0;
    sdd = 0;
    return
end

tau = t/T;

s = 10*tau^3-15*tau^4+6*tau^5;

sd = (30*tau^2-60*tau^3+30*tau^4)/T;

sdd = (60*tau-180*tau^2+120*tau^3)/T^2;

end
