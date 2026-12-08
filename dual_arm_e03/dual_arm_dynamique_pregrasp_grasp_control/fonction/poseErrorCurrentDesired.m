function e = poseErrorCurrentDesired(T,Tdes)
%POSEERRORCURRENTDESIRED 计算绝对位姿误差[current-desired]。
%
% 输出排列遵守项目统一约定：[位置误差;姿态误差]。因此负反馈必须写为
% Vcmd = Vdes-K*e，不能写成Vdes+K*e。

p = T(1:3,4);
pd = Tdes(1:3,4);

R = T(1:3,1:3);
Rd = Tdes(1:3,1:3);

ep = p-pd;

eR = so3Log(R*Rd');

e = [ep;eR];

end
