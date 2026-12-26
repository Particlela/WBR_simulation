% 配平点处的隐式雅可比。符号推导一次，整张表复用数值函数。
run('equation.m');
model_vars = [g,R_w,R_l,l_l,l_r,l_w_l,l_w_r,l_b_l,l_b_r,l_c,phi_c, ...
              m_w,m_l_l,m_l_r,m_b,I_w,I_l_l,I_l_r,I_b,I_zz,beta];
model_at = matlabFunction(A_orig,B_u,B_x,B_offset,T_acc,'Vars',{model_vars});
