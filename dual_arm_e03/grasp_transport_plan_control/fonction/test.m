clc;

qTest = qPreArm;

[Tab,Jr,TWa,TWb,Ja,Jb] = ...
    dualRelativeKinematics( ...
        robotKin,...
        qTest,...
        leftEE,...
        rightEE);

fprintf("size Ja = %dx%d\n",size(Ja));
fprintf("size Jr = %dx%d\n",size(Jr));

fprintf("rank JaL = %d\n", ...
    rank(Ja(:,1:7)));

fprintf("rank Jr = %d\n", ...
    rank(Jr));

%% =========================================================
% Null-space checks
%% =========================================================

JaL = Ja(:,1:7);

Na = ...
    eye(7)-pinv(JaL)*JaL;

fprintf("||JaL*Na|| = %.3e\n", ...
    norm(JaL*Na,"fro"));

JM = [
    JaL zeros(6,7)
];

J12 = [
    JM;
    Jr
];

N12 = ...
    eye(14)-pinv(J12)*J12;

fprintf("||J12*N12|| = %.3e\n", ...
    norm(J12*N12,"fro"));

fprintf("null dimension = %d\n", ...
    14-rank(J12));

%% =========================================================
% Relative Jacobian finite difference
%% =========================================================

rng(1);

dqTest = randn(14,1);

dqTest = ...
    0.05*dqTest/norm(dqTest);

Vjac = Jr*dqTest;

h = 1e-6;

qPlus = ...
    qTest + h*dqTest;

qMinus = ...
    qTest - h*dqTest;

[TP,~,~,~,~,~] = ...
    dualRelativeKinematics( ...
        robotKin,...
        qPlus,...
        leftEE,...
        rightEE);

[TM,~,~,~,~,~] = ...
    dualRelativeKinematics( ...
        robotKin,...
        qMinus,...
        leftEE,...
        rightEE);

vNum = ...
    (TP(1:3,4)-TM(1:3,4)) ...
    /(2*h);

RP = TP(1:3,1:3);
RM = TM(1:3,1:3);

wNum = ...
    so3Log(RP*RM') ...
    /(2*h);

Vnum = [
    vNum;
    wNum
];

disp("Jr*dq:");
disp(Vjac);

disp("finite difference:");
disp(Vnum);

fprintf("Relative Jacobian error = %.3e\n", ...
    norm(Vjac-Vnum));