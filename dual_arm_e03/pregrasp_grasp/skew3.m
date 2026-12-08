function S = skew3(r)
%SKEW3 返回满足skew3(r)*v=cross(r,v)的3×3反对称矩阵。

S = [  0    -r(3)  r(2);
      r(3)   0    -r(1);
     -r(2)  r(1)   0   ];
end
