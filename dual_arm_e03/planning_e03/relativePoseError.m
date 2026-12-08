function e = relativePoseError(Tab,TabDes)

p    = Tab(1:3,4);
pDes = TabDes(1:3,4);

R    = Tab(1:3,1:3);
RDes = TabDes(1:3,1:3);

ep = p-pDes;
eR = so3Log(R*RDes');

e = [ep;eR];
end