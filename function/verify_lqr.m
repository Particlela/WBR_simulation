function verify_lqr()
% 从导出的头文件按固件顺序回读 float 系数，不复用生成端的网格展开。
root = fileparts(fileparts(mfilename('fullpath')));
S = load(fullfile(root,'data','AB_scan_leglength.mat'));
txt = fileread(fullfile(root,'output','wholebody.hpp'));
Kc = read_coeff(txt,'kMatureLqrPoly_whole',4,10);
Ac = read_coeff(txt,'kA_LPoly_whole',10,10);
Bc = read_coeff(txt,'kB_LPoly_whole',10,4);
Uc = read_coeff(txt,'kU_dPoly_whole',4,1);
h = S.h_ls;
peak = zeros(1,4);
rho = 0;
maxTorque = 0;
maxPosition = 0;
assert(max(abs(S.residual_grid),[],'all') < 1e-8,'静态配平残差过大');
for i=1:numel(h)
    for j=1:numel(h)
        x = single(h(i));
        y = single(h(j));
        basis = [single(1);x;y;x*x;x*y;y*y;x*x*x;x*x*y;x*y*y;y*y*y];
        K = double(reshape(Kc*basis,10,4).');
        A = double(reshape(Ac*basis,10,10).');
        B = double(reshape(Bc*basis,4,10).');
        U = double(Uc*basis);
        A0 = S.A_L_grid(:,:,i,j);
        B0 = S.B_L_grid(:,:,i,j);
        rel = @(f,z) norm(f-z,'fro')/max(1,norm(z,'fro'));
        peak = max(peak,[rel(K,S.K_grid(:,:,i,j)),rel(A,A0),rel(B,B0),rel(U,S.U_d_grid(:,i,j))]);
        poles = eig(S.A_d_grid(:,:,i,j)-S.B_d_grid(:,:,i,j)*K);
        assert(all(abs(poles)<1),'闭环不稳定，左腿 %.3f m，右腿 %.3f m',x,y);
        rho = max(rho,max(abs(poles)));
        e = U-K*S.X_eq_grid(:,i,j)-S.U_eq_grid(:,i,j);
        dx = (B0*K-A0)\(B0*e);
        maxTorque = max(maxTorque,norm(e,inf));
        maxPosition = max(maxPosition,abs(dx(1)));
    end
end
fprintf('%d points, max relative errors K/A/B/Ud: %.6g %.6g %.6g %.6g\n',numel(h)^2,peak);
fprintf('max rho %.9f, trim residual %.3g, fitted torque error %.6g Nm, static position offset %.6g m\n', ...
        rho,max(abs(S.residual_grid),[],'all'),maxTorque,maxPosition);
% 示例参数回归阈值。换车后应按实际容许误差重新评估拟合精度。
assert(all(peak < [0.01 0.02 0.01 0.05]),'拟合误差过大，请检查左右轴序和拟合阶次');
end

function C = read_coeff(txt,name,rows,cols)
block = extractBefore(extractAfter(txt,name),'};');
numbers = sscanf(regexprep(extractAfter(block,'{'),'[{},]',' '),'%f');
assert(numel(numbers)==rows*cols*10 && all(isfinite(numbers)),'系数表缺失或损坏：%s',name);
C = reshape(single(numbers),10,[]).';
end
