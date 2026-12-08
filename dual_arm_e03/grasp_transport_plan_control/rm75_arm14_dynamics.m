function [M,c,g] = rm75_arm14_dynamics(robotNom,qArm,dqArm,qFullRef)
%RM75_ARM14_DYNAMICS Return 14-DOF dual-arm dynamics from the full 28-DOF RM75 tree.
%
% Inputs are always ordered [left7; right7]. Head and wheel joints are held
% at qFullRef with zero velocity/acceleration.
%
% Outputs:
%   M : 14x14 arm-arm block of full mass matrix
%   c : 14x1 velocity-product torque
%   g : 14x1 gravity compensation torque

armIdx = 3:16;
qFull  = arm14ToFull28(qArm,qFullRef);
dqFull = armVel14ToFull28(dqArm);

MFull = massMatrix(robotNom,qFull);
cFull = velocityProduct(robotNom,qFull,dqFull);
gFull = gravityTorque(robotNom,qFull);

M = MFull(armIdx,armIdx);
c = cFull(armIdx);
g = gFull(armIdx);
end
