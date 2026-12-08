function dqFull = armVel14ToFull28(dqArm)
%ARMVEL14TOFULL28 Embed arm velocities in full RM75 28-DOF velocity vector.
%
% dqArm  : 14x1, order [left7; right7]
% dqFull : 28x1; head/wheels fixed at zero velocity

armIdx = 3:16;
dqArm = dqArm(:);
assert(numel(dqArm)==14,"dqArm must be 14x1.");

dqFull = zeros(28,1);
dqFull(armIdx) = dqArm;
end
