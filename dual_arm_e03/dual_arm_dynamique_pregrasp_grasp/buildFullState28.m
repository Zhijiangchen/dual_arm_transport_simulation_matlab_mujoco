function [qFull,dqFull,ddqFull] = buildFullState28(qArm,dqArm,ddqArm,qFullRef)
%BUILDFULLSTATE28 Build full RM75 state for Simulink/MATLAB dynamics blocks.
% Controller ordering: [left7; right7].
% Full rigidBodyTree ordering used by this project: head(1:2), arms(3:16), wheels(17:28).

armIdx = 3:16;
qArm = qArm(:);
dqArm = dqArm(:);
ddqArm = ddqArm(:);
qFullRef = qFullRef(:);

qFull = qFullRef;
qFull(armIdx) = qArm;

dqFull = zeros(28,1);
dqFull(armIdx) = dqArm;

ddqFull = zeros(28,1);
ddqFull(armIdx) = ddqArm;
end
