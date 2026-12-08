function ddqFull = armAcc14ToFull28(ddqArm)
%ARMACC14TOFULL28 Embed arm accelerations in full RM75 28-DOF acceleration vector.
%
% ddqArm  : 14x1, order [left7; right7]
% ddqFull : 28x1; head/wheels fixed at zero acceleration

armIdx = 3:16;
ddqArm = ddqArm(:);
assert(numel(ddqArm)==14,"ddqArm must be 14x1.");

ddqFull = zeros(28,1);
ddqFull(armIdx) = ddqArm;
end
