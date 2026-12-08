function [robot, tcpName_l, tcpName_r] = loadefin3robot()
%LOADAUBOROBOT Load complete dual-Elfin3 robot from URDF.
%
% 当前 URDF 中已经包含完整双臂：
%
% Left:
%
%   world
%     -> l_elfin_base_link
%     -> ...
%     -> l_elfin_link6
%     -> l_elfin_end_link
%     -> l_ft_body
%     -> gripper_body_l
%     -> gripper_tcp_l
%
% Right:
%
%   world
%     -> r_elfin_base_link
%     -> ...
%     -> r_elfin_link6
%     -> r_elfin_end_link
%     -> r_ft_body
%     -> gripper_body_r
%     -> gripper_tcp_r
%
% 注意：
%
% 1. URDF 中已经包含 FT sensor、contact plate 和 TCP。
%
% 2. 因此 MATLAB 中不要再使用 addBody() 手动添加夹爪/TCP。
%
% 3. 本函数返回：
%
%       robot
%       tcpName_l
%       tcpName_r
%
% 方便后续 inverseKinematics、getTransform、geometricJacobian 等使用。


%% =========================================================
% 1. 找到当前函数所在目录
%% =========================================================

thisFolder = fileparts(mfilename("fullpath"));


%% =========================================================
% 2. URDF 路径
%% =========================================================

urdfFile = fullfile( ...
    thisFolder, ...
    "..", ...
    "urdf_e03", ...
    "dual_elfin_description", ...
    "urdf", ...
    "dual_arm_elfin3.urdf");


fprintf("\n");
fprintf("============================================\n");
fprintf(" Loading dual Elfin3 robot\n");
fprintf("============================================\n");

fprintf( ...
    "URDF file:\n%s\n\n", ...
    urdfFile);


%% =========================================================
% 3. 检查 URDF 文件是否存在
%% =========================================================

assert( ...
    isfile(urdfFile), ...
    "找不到 URDF 文件：\n%s", ...
    urdfFile);


%% =========================================================
% 4. 导入完整机器人
%% =========================================================

robot = importrobot(urdfFile);


%% =========================================================
% 5. rigidBodyTree 设置
%% =========================================================

robot.DataFormat = "row";

robot.Gravity = [0 0 -9.81];


%% =========================================================
% 6. TCP 名称
%
% 注意：
%
% 这里没有创建任何新的 body。
%
% 这里只是记录 URDF 中已经存在的 TCP body 名称。
%% =========================================================

tcpName_l = "gripper_tcp_l";

tcpName_r = "gripper_tcp_r";


%% =========================================================
% 7. 获得所有 body 名称
%% =========================================================

bodyNames = string(robot.BodyNames);


%% =========================================================
% 8. 检查关键 body
%% =========================================================

requiredBodies = [ ...
    "l_elfin_base_link"
    "l_elfin_base"
    "l_elfin_link1"
    "l_elfin_link2"
    "l_elfin_link3"
    "l_elfin_link4"
    "l_elfin_link5"
    "l_elfin_link6"
    "l_elfin_end_link"
    "l_ft_body"
    "gripper_body_l"
    "gripper_tcp_l"

    "r_elfin_base_link"
    "r_elfin_base"
    "r_elfin_link1"
    "r_elfin_link2"
    "r_elfin_link3"
    "r_elfin_link4"
    "r_elfin_link5"
    "r_elfin_link6"
    "r_elfin_end_link"
    "r_ft_body"
    "gripper_body_r"
    "gripper_tcp_r"
];


fprintf( ...
    "Checking required bodies...\n");


for k = 1:numel(requiredBodies)

    bodyName = requiredBodies(k);

    assert( ...
        any(bodyNames == bodyName), ...
        "URDF中没有找到刚体：%s", ...
        bodyName);

end


fprintf( ...
    "All required bodies found.\n\n");


%% =========================================================
% 9. 检查 TCP 是否存在
%% =========================================================

assert( ...
    any(bodyNames == tcpName_l), ...
    "找不到左臂 TCP：%s", ...
    tcpName_l);


assert( ...
    any(bodyNames == tcpName_r), ...
    "找不到右臂 TCP：%s", ...
    tcpName_r);


%% =========================================================
% 10. Home configuration
%% =========================================================

qHome = homeConfiguration(robot);


%% =========================================================
% 11. 输出模型信息
%% =========================================================

fprintf( ...
    "============================================\n");

fprintf( ...
    " Robot model loaded successfully\n");

fprintf( ...
    "============================================\n");


fprintf( ...
    "Left TCP  : %s\n", ...
    tcpName_l);


fprintf( ...
    "Right TCP : %s\n", ...
    tcpName_r);


fprintf( ...
    "NumBodies : %d\n", ...
    robot.NumBodies);


fprintf( ...
    "Active joints : %d\n", ...
    numel(qHome));


fprintf( ...
    "DataFormat : %s\n", ...
    robot.DataFormat);


fprintf( ...
    "Gravity : [%.2f %.2f %.2f]\n", ...
    robot.Gravity(1), ...
    robot.Gravity(2), ...
    robot.Gravity(3));


fprintf( ...
    "============================================\n\n");


%% =========================================================
% 12. 打印左右 TCP 在 home configuration 下的位姿
%% =========================================================

T_tcp_l = getTransform( ...
    robot, ...
    qHome, ...
    tcpName_l, ...
    "world");


T_tcp_r = getTransform( ...
    robot, ...
    qHome, ...
    tcpName_r, ...
    "world");


disp( ...
    "Left TCP pose in world:");

disp( ...
    T_tcp_l);


disp( ...
    "Right TCP pose in world:");

disp( ...
    T_tcp_r);


end