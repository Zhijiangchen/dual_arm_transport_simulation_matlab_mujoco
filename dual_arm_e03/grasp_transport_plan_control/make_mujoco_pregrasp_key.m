function qposKey = make_mujoco_pregrasp_key( ...
    qPreGrasp14, objectXYZ, objectQuat)
%MAKE_MUJOCO_PREGRASP_KEY
%
% MATLAB / Simulink控制顺序:
%
% qPreGrasp14 =
% [L1 L2 L3 L4 L5 L6 L7 ...
%  R1 R2 R3 R4 R5 R6 R7]^T
%
%
% 当前MuJoCo qpos顺序已经验证为:
%
% [ object xyz
%   object quaternion(wxyz)
%   R1...R7
%   L1...L7 ]
%
% 输出:
% qposKey : 21x1

qPreGrasp14 = qPreGrasp14(:);

assert(numel(qPreGrasp14) == 14, ...
    "qPreGrasp14必须是14×1");


objectXYZ = objectXYZ(:);

assert(numel(objectXYZ) == 3, ...
    "objectXYZ必须是3×1");


objectQuat = objectQuat(:);

assert(numel(objectQuat) == 4, ...
    "objectQuat必须是4×1，顺序为[w x y z]");


%% MATLAB顺序
qL = qPreGrasp14(1:7);
qR = qPreGrasp14(8:14);


%% MuJoCo顺序
qposKey = [
    objectXYZ
    objectQuat
    qR
    qL
];

assert(numel(qposKey)==21);


fprintf("\n========================================\n");
fprintf("MuJoCo PreGrasp qpos\n");
fprintf("========================================\n");

for i = 1:numel(qposKey)
    fprintf("%.10f ",qposKey(i));
end

fprintf("\n\n");

end