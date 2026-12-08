function w = so3Log(R)

c = (trace(R)-1)/2;
c = min(1,max(-1,c));

theta = acos(c);

if theta < 1e-8
    S = 0.5*(R-R');
    w = [S(3,2); S(1,3); S(2,1)];
else
    S = theta/(2*sin(theta))*(R-R');
    w = [S(3,2); S(1,3); S(2,1)];
end
end