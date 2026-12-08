function J = getJacobianVW(robot,q,eeName)
%GETJACOBIANVW 返回[线速度;角速度]排列的几何雅可比
%
% 输出：
%   J(1:3,:)  线速度雅可比
%   J(4:6,:)  角速度雅可比

    q = reshape(q,1,[]);

    Jmatlab = geometricJacobian(robot,q,eeName);

    % MATLAB通常返回[angular; linear]
    Jw = Jmatlab(1:3,[1:12]);
    Jv = Jmatlab(4:6,[1:12]);

    % 项目统一排列：[linear; angular]
    J = [
        Jv
        Jw
    ];
end