function [Xeq,Ueq] = solve_trim(L,lw,lb,ml,mb,xc,g)
% 两侧量均为 [左;右]，单位 m、kg、N·m。腿质心在腿轴后方。
% 水平机体、共同腿角、零轮矩，采用 equation.m 中的等轮腿支持力。
assert(all(L>0 & abs(lw-lb)<L & L<=lw+lb),'无效的腿质心三角形');
u = (L.^2+lw.^2-lb.^2)./(2*L);
d = sqrt(max(0,lw.^2-u.^2));
a = ((mb+sum(ml))/2-ml).*L + ml.*u;
b = ml.*d;
radius = hypot(sum(a),sum(b));
assert(radius>0 && abs(mb*xc)<=radius,'不存在水平机体静态配平解');
theta = atan2(sum(b),sum(a)) + asin(-mb*xc/radius);
assert(abs(theta)<pi/2,'配平解超出直立分支');
Xeq = zeros(10,1);
Xeq([5 7]) = theta;
Ueq = [0;0;-g*(a*sin(theta)-b*cos(theta))];
end
