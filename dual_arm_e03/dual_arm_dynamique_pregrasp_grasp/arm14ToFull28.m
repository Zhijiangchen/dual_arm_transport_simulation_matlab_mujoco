function qFull = arm14ToFull28(qArm,qFullRef)
%ARM14TOFULL28 Embed [left7;right7] arm positions in full RM75 28-DOF state.
%
% qArm     : 14x1, order [l_joint_1..7; r_joint_1..7]
% qFullRef : 28x1 reference configuration for head/wheels
% qFull    : 28x1 full rigidBodyTree configuration
%
% Project mapping from rm75_config:
%   full indices 1:2   = head
%   full indices 3:16  = left7 + right7
%   full indices 17:28 = wheels

armIdx = 3:16;
qArm = qArm(:);
qFullRef = qFullRef(:);

assert(numel(qArm)==14,"qArm must be 14x1.");
assert(numel(qFullRef)==28,"qFullRef must be 28x1.");

qFull = qFullRef;
qFull(armIdx) = qArm;
end
