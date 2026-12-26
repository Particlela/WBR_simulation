% 单工况复核，使用与二维扫描一致的几何拟合及配平点。
run('param_fit.m');
run('lqr.m');
h_l = l_l_val;
h_r = l_r_val;
run('lqr_point.m');
A_L_num = A_k;
B_L_num = B_k;
A_d_num = A_d_k;
B_d_num = B_d_k;
K_num = K_k;
X_eq_num = X_eq_k;
U_eq_num = U_eq_k;
U_d_num = U_d_k;
disp('平衡状态、平衡力矩、固件偏置');
disp(X_eq_num.');
disp(U_eq_num.');
disp(U_d_num.');
