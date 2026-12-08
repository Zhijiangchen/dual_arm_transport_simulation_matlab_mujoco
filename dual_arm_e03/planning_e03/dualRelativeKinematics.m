function [Tab,Jr,TWa,TWb,Ja,Jb] = ...
    dualRelativeKinematics(robot,q,leftEE,rightEE)

q = expandArmConfiguration(robot,q);

P = [zeros(3), eye(3);
     eye(3),   zeros(3)];

TWa = getTransform(robot,q,leftEE);
TWb = getTransform(robot,q,rightEE);

Ra = TWa(1:3,1:3);
pa = TWa(1:3,4);
pb = TWb(1:3,4);

Ja = getJacobianVW(robot,q,leftEE);
Jb = getJacobianVW(robot,q,rightEE);

r = pb-pa;

Gamma = [zeros(3), skew3(r);
         zeros(3), zeros(3)];

Omega = blkdiag(Ra',Ra');

Jr = Omega*((Gamma-eye(6))*Ja + Jb);

Tab = TWa \ TWb;
end

function qFull = expandArmConfiguration(robot,q)
q=q(:).';
home=homeConfiguration(robot);
n=numel(home);
if numel(q)==n
    qFull=q;
elseif numel(q)==14 && n>=16
    qFull=home(:).';
    qFull(3:16)=q;
else
    error("dualRelativeKinematics:ConfigurationDimension", ...
        "q必须是14维规划构型或%d维完整构型。",n);
end
end
