function plant = ffd_plant(varargin)
%FFD_PLANT 载入腿摆角前馈仿真所需的连续被控对象与 LQR 增益表
%
%   plant = ffd_plant('KSource', src, 'HppFile', f)
%
%   'KSource' 决定 K/U_d 的来源，这是本仿真最关键的开关：
%     'truth'      直接用 data/AB_scan_leglength.mat 里 dlqr 的原始网格插值。
%                  = 设计意图，也是重新建表后板子上会跑的东西。
%     'hpp_norm'   读 output/wholebody.hpp 的 poly33 系数，按 (h-mu)/sd 归一化
%                  后求值。= lqr_fit.m 用 'Normalize','on' 拟合时的正确求值方式。
%     'hpp_raw'    读同样的系数，直接代入原始腿长求值。
%                  = 固件 multiPoly33Val 现在真正做的事。
%
%   注意：本工程的 lqr_fit.m 用 'Normalize','off' 拟合，故 'hpp_raw' 与
%   'truth' 基本一致(相差只是 poly33 拟合残差 ~1e-3 量级)；'hpp_norm' 反而是
%   错的求值方式(归一化系数没写进固件)，这里保留三种口径只是方便对照。
%
%   A_L/B_L 始终取自 data/AB_scan_leglength.mat 的网格(被控对象与增益表来源无关)。
%
%   返回字段:
%     plant.getAB(h_l, h_r) -> [A(10x10), B(10x4)]  连续时间
%     plant.getK(h_l, h_r)  -> K(4x10)              固件符号约定: u = K*(ref-curr)
%     plant.getUd(h_l, h_r) -> U_d(4x1)
%     plant.h_ls, plant.mu, plant.sd, plant.k_source

ip = inputParser;
ip.addParameter('KSource', 'hpp_raw', @(s) ismember(s, {'truth','hpp_norm','hpp_raw'}));
ip.addParameter('HppFile', '', @ischar);
ip.parse(varargin{:});
opt = ip.Results;

here = fileparts(mfilename('fullpath'));
proj = fileparts(here);
mat_file = fullfile(proj, 'data', 'AB_scan_leglength.mat');
if ~isfile(mat_file)
    error('ffd_plant:missingScan', ...
        '缺少 %s，先运行 lqr_fit.m 生成腿长扫描结果。', mat_file);
end
S = load(mat_file, 'h_ls', 'A_L_grid', 'B_L_grid', 'U_d_grid', 'K_grid');

h_ls = S.h_ls(:)';
N = numel(h_ls);

% 归一化常数：与 MATLAB fit(...,'Normalize','on') 的定义一致
% (对 xdata/ydata 各自去均值除标准差，网格对称故两轴相同)
[X, Y] = meshgrid(h_ls, h_ls);
mu = mean(X(:));
sd = std(X(:));

%% 被控对象：对 (h_l, h_r) 双线性插值
A_grid = S.A_L_grid;   % 10x10xNxN
B_grid = S.B_L_grid;   % 10x4 xNxN

getAB = @(hl, hr) local_interp_ab(A_grid, B_grid, h_ls, hl, hr);

%% 增益表
switch opt.KSource
    case 'truth'
        K_grid = S.K_grid;      % 4x10xNxN
        Ud_grid = S.U_d_grid;   % 4xNxN
        getK  = @(hl, hr) local_interp_nd(K_grid, h_ls, hl, hr, [4 10]);
        getUd = @(hl, hr) reshape( ...
            local_interp_nd(reshape(Ud_grid, [4 1 N N]), h_ls, hl, hr, [4 1]), [4 1]);
        coeff_src = mat_file;
    otherwise
        hpp = opt.HppFile;
        if isempty(hpp)
            % 默认读本工程 output/wholebody.hpp(由 function/lqr_fit.m 生成的那份)
            hpp = fullfile(proj, 'output', 'wholebody.hpp');
        end
        C = ffd_read_wholebody(hpp);
        normalize = strcmp(opt.KSource, 'hpp_norm');
        getK  = @(hl, hr) local_poly_K(C.K, hl, hr, normalize, mu, sd);
        getUd = @(hl, hr) local_poly_Ud(C.Ud, hl, hr, normalize, mu, sd);
        coeff_src = hpp;
end

plant = struct();
plant.getAB    = getAB;
plant.getK     = getK;
plant.getUd    = getUd;
plant.h_ls     = h_ls;
plant.mu       = mu;
plant.sd       = sd;
plant.k_source = opt.KSource;
plant.coeff_src = coeff_src;
end

% ---------------------------------------------------------------- helpers

function [A, B] = local_interp_ab(A_grid, B_grid, h_ls, hl, hr)
A = local_interp_nd(A_grid, h_ls, hl, hr, [10 10]);
B = local_interp_nd(B_grid, h_ls, hl, hr, [10 4]);
end

function M = local_interp_nd(G, h_ls, hl, hr, sz)
% G: sz(1) x sz(2) x N x N，对后两维做双线性插值(超出范围时钳到边界)
N = numel(h_ls);
[i0, i1, wi] = local_idx(h_ls, hl, N);
[j0, j1, wj] = local_idx(h_ls, hr, N);
M = (1-wi)*(1-wj) * G(:,:,i0,j0) + wi*(1-wj) * G(:,:,i1,j0) + ...
    (1-wi)*   wj  * G(:,:,i0,j1) + wi*   wj  * G(:,:,i1,j1);
M = reshape(M, sz);
end

function [i0, i1, w] = local_idx(h_ls, h, N)
h = min(max(h, h_ls(1)), h_ls(end));
t = (h - h_ls(1)) / (h_ls(2) - h_ls(1));
i0 = min(max(floor(t) + 1, 1), N);
i1 = min(i0 + 1, N);
w = t - (i0 - 1);
end

function K = local_poly_K(Kc, hl, hr, normalize, mu, sd)
% Kc: 4x10x10 (行, 列, poly33 系数)
[x, y] = local_scale(hl, hr, normalize, mu, sd);
K = zeros(4, 10);
for i = 1:4
    for j = 1:10
        K(i,j) = local_poly33(squeeze(Kc(i,j,:)), x, y);
    end
end
end

function Ud = local_poly_Ud(Uc, hl, hr, normalize, mu, sd)
[x, y] = local_scale(hl, hr, normalize, mu, sd);
Ud = zeros(4, 1);
for i = 1:4
    Ud(i) = local_poly33(Uc(i,:), x, y);
end
end

function [x, y] = local_scale(hl, hr, normalize, mu, sd)
if normalize
    x = (hl - mu) / sd;
    y = (hr - mu) / sd;
else
    x = hl;
    y = hr;
end
end

function v = local_poly33(p, x, y)
% 与 lqrcontrol.cpp:64 multiPoly33Val 的系数顺序严格一致
% p = [p00 p10 p01 p20 p11 p02 p30 p21 p12 p03]
v = p(1) + p(2)*x + p(3)*y + p(4)*x*x + p(5)*x*y + p(6)*y*y + ...
    p(7)*x*x*x + p(8)*x*x*y + p(9)*x*y*y + p(10)*y*y*y;
end
