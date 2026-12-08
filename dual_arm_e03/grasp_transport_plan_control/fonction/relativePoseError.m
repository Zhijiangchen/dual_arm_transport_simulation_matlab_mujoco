function e = relativePoseError(Tab,TabDes)
%RELATIVEPOSEERROR 计算相对位姿误差[current-desired]。
%
% Tab和TabDes都表示站在左臂TCP坐标系观察右臂TCP的相对位姿。
% 输出排列为[位置误差;姿态误差]，反馈使用VrCmd=VrDes-Kr*e。

p    = Tab(1:3,4);
pDes = TabDes(1:3,4);

R    = Tab(1:3,1:3);
RDes = TabDes(1:3,1:3);

ep = p-pDes;
eR = so3Log(R*RDes');

e = [ep;eR];
end
