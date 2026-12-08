function [Objectpose,pregrasppose,grasppose] = ...
    getpregrasp_grasp_pose( ...
    XYZobject,RPYobject, ...
    dLeft,dRight)

% =========================================================
% 功能：
%
% 根据物体位姿，计算双臂：
%
%   1. 预抓取位姿
%   2. 最终抓取位姿
%
%
% 当前版本暂时不考虑末端腕关节 alpha 旋转。
%
% 从预抓取到抓取：
%
%   姿态保持完全不变；
%   只沿左右 TCP 各自局部 +Z 方向直线接近 dPre。
%
%
% 坐标系：
%
%   {W}  : 世界坐标系
%   {O}  : 物体坐标系
%   {EL} : 左臂 TCP 坐标系
%   {ER} : 右臂 TCP 坐标系
%
%
% 输入：
%
% XYZobject
%   物体在世界坐标系中的位置
%
%   [x y z]
%
%
% RPYobject
%   物体在世界坐标系中的姿态
%
%   [rx ry rz]
%
%   使用 XYZ Euler，单位 rad
%
%
% dLeft
%   最终抓取时：
%   物体中心到左 TCP 的距离，单位 m
%
%
% dRight
%   最终抓取时：
%   物体中心到右 TCP 的距离，单位 m
%
%
% 输出：
%
% Objectpose
%
%   ^W T_O
%
%
% pregrasppose.left
%
%   ^W T_EL_pre
%
%
% pregrasppose.right
%
%   ^W T_ER_pre
%
%
% grasppose.left
%
%   ^W T_EL_grasp
%
%
% grasppose.right
%
%   ^W T_ER_grasp
%
% =========================================================


%% ========================================================
% 1. 构造物体在世界坐标系中的位姿
%
% ^W T_O
% =========================================================

Objectpose = eul2tform(RPYobject,"XYZ");

Objectpose(1:3,4) = XYZobject(:);



%% ========================================================
% 2. 定义左右 TCP 的基础抓取姿态
%
% 暂时不考虑 alpha。
%
%
% 左臂：
%
%   RPY = [0, -90, 0] deg
%
%
% 右臂：
%
%   RPY = [0, 90, 0] deg
%
%
% 这里的姿态是相对于物体坐标系 {O} 定义。
%
% 当：
%
%   RPYobject = [0 0 0]
%
% 即物体坐标系与世界坐标系方向完全一致时，
%
% 这两个姿态也就是世界坐标系下：
%
%   Left  = [0 -90 0] deg
%
%   Right = [0 90 0] deg
%
% =========================================================


% 左 TCP 基础抓取姿态

ROLeft = eul2rotm( ...
    deg2rad([0 -90 0]), ...
    "XYZ");


% 右 TCP 基础抓取姿态

RORight = eul2rotm( ...
    deg2rad([0 90 0]), ...
    "XYZ");



%% ========================================================
% 3. 检查左右 TCP 的局部 Z 方向
%
% 对于基础姿态：
%
% 左 TCP：
%
%   +Z_EL = -X_O
%
%
% 右 TCP：
%
%   +Z_ER = +X_O
%
%
% 左臂基座位于物体 +X 一侧，左TCP也位于物体 +X 一侧，
% 所以局部 -X 正好朝向物体。
%
% 右臂基座位于物体 -X 一侧，右TCP也位于物体 -X 一侧，
% 所以局部 +X 正好朝向物体。
%
% =========================================================


zLeft_O = ROLeft(:,3);

zRight_O = RORight(:,3);



%% ========================================================
% 4. 定义最终抓取位置
%
% 左 TCP 位于物体 +X 一侧
%
% 右 TCP 位于物体 -X 一侧
%
%
% 例如：
%
% dLeft  = 0.06
% dRight = 0.06
%
%
% 则相对于物体中心：
%
% Left:
%
%   [+0.06, 0, 0]
%
%
% Right:
%
%   [-0.06, 0, 0]
%
% =========================================================


pLeftGrasp_O = [ ...
    dLeft;
    0;
    0];


pRightGrasp_O = [ ...
    -dRight;
     0;
     0];



%% ========================================================
% 5. 构造最终抓取位姿
%
%
% Gleft =
%
%   ^O T_EL_grasp
%
%
% Gright =
%
%   ^O T_ER_grasp
%
% =========================================================


Gleft = eye(4);

Gleft(1:3,1:3) = ROLeft;

Gleft(1:3,4) = pLeftGrasp_O;



Gright = eye(4);

Gright(1:3,1:3) = RORight;

Gright(1:3,4) = pRightGrasp_O;



%% ========================================================
% 6. 将最终抓取位姿转换到世界坐标系
%
%
% ^W T_EL_grasp =
%
%   ^W T_O * ^O T_EL_grasp
%
%
% ^W T_ER_grasp =
%
%   ^W T_O * ^O T_ER_grasp
%
% =========================================================


TWLeftGrasp = ...
    Objectpose * Gleft;


TWRightGrasp = ...
    Objectpose * Gright;



%% ========================================================
% 7. 保存最终抓取位姿
% =========================================================


grasppose.left = ...
    TWLeftGrasp;


grasppose.right = ...
    TWRightGrasp;



% 同时保存抓取时：
%
% 物体 -> TCP
%
% 的固定变换。
%
% 后续做闭链抓取时会直接用到。

grasppose.Gleft = ...
    Gleft;


grasppose.Gright = ...
    Gright;



%% ========================================================
% 8. 定义预抓取距离
%
% dPre = 0.06 m
%
% 表示：
%
% 从最终抓取位置沿 TCP 局部 -Z 方向
% 向外退 6 cm。
%
%
% 因此：
%
% 预抓取 -> 抓取
%
% 就是沿 TCP 局部 +Z 前进 2 cm。
%
% =========================================================


dPre = 0.06;



%% ========================================================
% 9. 构造局部 -Z 后退变换
% =========================================================


Tback = trvec2tform([ ...
    0, ...
    0, ...
   -dPre]);



%% ========================================================
% 10. 从最终抓取位姿得到预抓取位姿
%
%
% ^W T_pre =
%
%   ^W T_grasp * Trans(0,0,-dPre)
%
%
% 因为是右乘：
%
% 平移是在 TCP 自己的局部坐标系中定义。
%
% =========================================================


TWLeftPregrasp = ...
    TWLeftGrasp * Tback;


TWRightPregrasp = ...
    TWRightGrasp * Tback;



%% ========================================================
% 11. 保存预抓取位姿
% =========================================================


pregrasppose.left = ...
    TWLeftPregrasp;


pregrasppose.right = ...
    TWRightPregrasp;



%% ========================================================
% 12. 旋转矩阵合法性检查
% =========================================================


fprintf("\n========================================\n");
fprintf("左臂旋转矩阵检查\n");
fprintf("========================================\n");


disp(ROLeft);


fprintf("R''R error = %.3e\n", ...
    norm(ROLeft' * ROLeft - eye(3)));


fprintf("det(R) = %.6f\n", ...
    det(ROLeft));



fprintf("\n========================================\n");
fprintf("右臂旋转矩阵检查\n");
fprintf("========================================\n");


disp(RORight);


fprintf("R''R error = %.3e\n", ...
    norm(RORight' * RORight - eye(3)));


fprintf("det(R) = %.6f\n", ...
    det(RORight));



%% ========================================================
% 13. TCP 局部 Z 轴检查
% =========================================================


fprintf("\n========================================\n");
fprintf("TCP 局部 Z 轴（物体坐标系）\n");
fprintf("========================================\n");


fprintf("Left TCP +Z:\n");

disp(zLeft_O);


fprintf("Right TCP +Z:\n");

disp(zRight_O);



%% ========================================================
% 14. 输出 World 下预抓取/抓取位置
% =========================================================


fprintf("\n========================================\n");
fprintf("World 下目标位置\n");
fprintf("========================================\n");


fprintf("Left pregrasp position:\n");

disp(TWLeftPregrasp(1:3,4).');


fprintf("Left grasp position:\n");

disp(TWLeftGrasp(1:3,4).');


fprintf("Right pregrasp position:\n");

disp(TWRightPregrasp(1:3,4).');


fprintf("Right grasp position:\n");

disp(TWRightGrasp(1:3,4).');



%% ========================================================
% 15. 输出 World 下姿态
% =========================================================


leftPreRPY = ...
    rotm2eul( ...
    TWLeftPregrasp(1:3,1:3), ...
    "XYZ");


leftGraspRPY = ...
    rotm2eul( ...
    TWLeftGrasp(1:3,1:3), ...
    "XYZ");


rightPreRPY = ...
    rotm2eul( ...
    TWRightPregrasp(1:3,1:3), ...
    "XYZ");


rightGraspRPY = ...
    rotm2eul( ...
    TWRightGrasp(1:3,1:3), ...
    "XYZ");



fprintf("\n========================================\n");
fprintf("World 下目标姿态 XYZ Euler [deg]\n");
fprintf("========================================\n");


fprintf("Left pregrasp:\n");

disp(rad2deg(leftPreRPY));


fprintf("Left grasp:\n");

disp(rad2deg(leftGraspRPY));


fprintf("Right pregrasp:\n");

disp(rad2deg(rightPreRPY));


fprintf("Right grasp:\n");

disp(rad2deg(rightGraspRPY));



%% ========================================================
% 16. 检查预抓取 -> 抓取姿态是否完全一致
% =========================================================


leftOrientationError = ...
    norm( ...
    TWLeftPregrasp(1:3,1:3) - ...
    TWLeftGrasp(1:3,1:3));


rightOrientationError = ...
    norm( ...
    TWRightPregrasp(1:3,1:3) - ...
    TWRightGrasp(1:3,1:3));


fprintf("\n========================================\n");
fprintf("预抓取 -> 抓取姿态保持检查\n");
fprintf("========================================\n");


fprintf("Left orientation difference = %.3e\n", ...
    leftOrientationError);


fprintf("Right orientation difference = %.3e\n", ...
    rightOrientationError);


end
