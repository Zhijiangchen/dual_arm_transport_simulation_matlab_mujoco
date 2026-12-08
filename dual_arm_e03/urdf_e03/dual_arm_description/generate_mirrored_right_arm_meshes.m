%% generate_mirrored_right_arm_meshes.m
% 作用：
%   将左臂 STL 沿其局部 Y=0 平面做真正的几何镜像，生成右臂镜像 STL。
%   生成后的 STL 不依赖 URDF 的负 scale，因此 MATLAB importrobot 可正常导入。
%
% 生成文件：
%   r_base_link_mirror.STL
%   r_link_1_mirror.STL ... r_link_7_mirror.STL
%
% 使用方法：
%   1) 将本脚本放到 dual_arm_description 包内（放 urdf 文件夹或包根目录均可）
%   2) 运行本脚本
%   3) 如果脚本未自动找到 meshes 文件夹，会弹窗让你选择 dual_arm_description 包根目录
%   4) 生成完成后，再 importrobot("dual_arm_description_final_mirrored_mesh.urdf")

clear; clc;

%% 1. 自动寻找 dual_arm_description/meshes
scriptPath = mfilename('fullpath');
scriptDir  = fileparts(scriptPath);

candidates = { ...
    scriptDir, ...
    fileparts(scriptDir), ...
    fileparts(fileparts(scriptDir)) ...
    };

packageRoot = "";
for k = 1:numel(candidates)
    cand = string(candidates{k});
    if isfolder(fullfile(cand,"meshes")) && ...
       isfile(fullfile(cand,"meshes","l_link_1.STL"))
        packageRoot = cand;
        break;
    end
end

if strlength(packageRoot)==0
    chosen = uigetdir(pwd, ...
        '请选择 dual_arm_description 包根目录（里面应有 meshes 文件夹）');
    if isequal(chosen,0)
        error('没有选择 dual_arm_description 包目录，已取消。');
    end
    packageRoot = string(chosen);
end

meshDir = fullfile(packageRoot,"meshes");

fprintf('\n找到 meshes 目录：\n%s\n\n',meshDir);

%% 2. 左臂源 STL -> 右臂镜像 STL
srcNames = [ ...
    "l_base_link.STL", ...
    "l_link_1.STL", ...
    "l_link_2.STL", ...
    "l_link_3.STL", ...
    "l_link_4.STL", ...
    "l_link_5.STL", ...
    "l_link_6.STL", ...
    "l_link_7.STL" ...
    ];

dstNames = [ ...
    "r_base_link_mirror.STL", ...
    "r_link_1_mirror.STL", ...
    "r_link_2_mirror.STL", ...
    "r_link_3_mirror.STL", ...
    "r_link_4_mirror.STL", ...
    "r_link_5_mirror.STL", ...
    "r_link_6_mirror.STL", ...
    "r_link_7_mirror.STL" ...
    ];

%% 3. 真正镜像 STL 顶点
% 镜像：
%       [x y z] -> [x -y z]
%
% 镜像会改变三角形手性，所以必须把每个三角形的顶点顺序反过来：
%       [1 2 3] -> [1 3 2]
% 否则表面法向会反向。

for k = 1:numel(srcNames)

    src = fullfile(meshDir,srcNames(k));
    dst = fullfile(meshDir,dstNames(k));

    if ~isfile(src)
        error('找不到源 STL：%s',src);
    end

    fprintf('[%d/%d] 镜像 %s -> %s\n', ...
        k,numel(srcNames),srcNames(k),dstNames(k));

    TR = stlread(src);

    V = TR.Points;
    F = TR.ConnectivityList;

    % 关于局部 Y=0 平面镜像
    V(:,2) = -V(:,2);

    % 镜像改变手性，反转三角形顶点顺序以保持外法向
    F = F(:,[1 3 2]);

    TRmirror = triangulation(F,V);

    % MATLAB 版本间 stlwrite 参数顺序可能不同，做兼容处理
    try
        stlwrite(TRmirror,dst);
    catch ME1
        try
            stlwrite(dst,TRmirror);
        catch
            rethrow(ME1);
        end
    end
end

%% 4. 检查输出是否全部存在
fprintf('\n========== 输出检查 ==========\n');
allOK = true;
for k = 1:numel(dstNames)
    dst = fullfile(meshDir,dstNames(k));
    ok = isfile(dst);
    fprintf('%-28s : %s\n',dstNames(k),string(ok));
    allOK = allOK && ok;
end

if ~allOK
    error('有镜像 STL 未成功生成，请检查上面的报错。');
end

fprintf('\n全部镜像 STL 已生成。\n');
fprintf('下一步请使用：dual_arm_description_final_mirrored_mesh.urdf\n\n');

%% 5. 可选：自动尝试找到最终 URDF 并导入查看
urdfCandidates = { ...
    fullfile(scriptDir,"dual_arm_description_final_mirrored_mesh.urdf"), ...
    fullfile(packageRoot,"urdf","dual_arm_description_final_mirrored_mesh.urdf"), ...
    fullfile(packageRoot,"dual_arm_description_final_mirrored_mesh.urdf") ...
    };

urdfFile = "";
for k = 1:numel(urdfCandidates)
    if isfile(urdfCandidates{k})
        urdfFile = string(urdfCandidates{k});
        break;
    end
end

if strlength(urdfFile)>0
    fprintf('找到最终 URDF：\n%s\n',urdfFile);
    fprintf('正在尝试 importrobot...\n');

    robot = importrobot(urdfFile);
    robot.DataFormat = "row";
    robot.Gravity = [0 0 -9.81];

    q = homeConfiguration(robot);

    figure('Name','Mirrored dual-arm URDF verification');
    show(robot,q, ...
        'Frames','on', ...
        'Visuals','on', ...
        'PreservePlot',false);
    axis equal;
    view(0,0);
    title('Final dual-arm URDF: mirrored right-arm STL');
else
    fprintf(['\n没有自动找到最终 URDF。\n' ...
        '请把 dual_arm_description_final_mirrored_mesh.urdf 放到工程中，' ...
        '然后手动 importrobot。\n']);
end
