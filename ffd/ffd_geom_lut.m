function T = ffd_geom_lut(p, varargin)
%FFD_GEOM_LUT 把 ffd_geom 的精确解预先算成插值表，供 1 kHz 主循环用
%
%   ffd_geom 的 theta_req 里有 fzero，每 tick 求根在 3 秒工况里要调 3000 次，
%   太慢。这里在 (h, a) 网格上预算一次，之后用双线性插值取值。
%
%   T.theta_req(h, a)   -> 达到加速度 a 所需摆角(rad)
%   T.theta_static(h)   -> a=0 的平衡摆角
%   T.k_lin(h)          -> 线性化系数
%   T.a_of_theta(h, th) -> 解析式，无需插值
%
%   表按 persistent 缓存，同一次 MATLAB 会话里只建一次(扫描时反复调 ffd_sim
%   不会重复建表)。

persistent CACHE
if isempty(CACHE)
    CACHE = containers.Map('KeyType', 'char', 'ValueType', 'any');
end

ip = inputParser;
ip.addParameter('HGrid', 0.11:0.005:0.35, @isvector);
ip.addParameter('AGrid', -8:0.1:8, @isvector);
ip.parse(varargin{:});
opt = ip.Results;

key = sprintf('%g_%g_%g_%g_%g_%g', opt.HGrid(1), opt.HGrid(end), numel(opt.HGrid), ...
    opt.AGrid(1), opt.AGrid(end), p.kCmdHeightMax);
if isKey(CACHE, key)
    T = CACHE(key);
    return;
end

G = ffd_geom('HeightMax', p.kCmdHeightMax);

hs = opt.HGrid(:);
as = opt.AGrid(:);
TH = zeros(numel(hs), numel(as));
for i = 1:numel(hs)
    for j = 1:numel(as)
        TH(i,j) = G.theta_req(hs(i), as(j));
    end
end
TH_st = zeros(numel(hs), 1);
K_lin = zeros(numel(hs), 1);
for i = 1:numel(hs)
    TH_st(i) = G.theta_req(hs(i), 0);
    K_lin(i) = G.k_lin(hs(i));
end

T = struct();
T.G = G;
T.hs = hs;
T.as = as;
T.TH = TH;
T.theta_req    = @(h, a) local_interp2(hs, as, TH, h, a);
T.theta_static = @(h) interp1(hs, TH_st, min(max(h, hs(1)), hs(end)), 'linear');
T.k_lin        = @(h) interp1(hs, K_lin, min(max(h, hs(1)), hs(end)), 'linear');
T.a_of_theta   = G.a_of_theta;
T.th_geom_max  = G.th_geom_max;

CACHE(key) = T;
end

function v = local_interp2(hs, as, TH, h, a)
% 双线性插值，超范围钳到边界
h = min(max(h, hs(1)), hs(end));
a = min(max(a, as(1)), as(end));
ih = local_idx(hs, h);
ia = local_idx(as, a);
i0 = ih(1); i1 = ih(2); wh = ih(3);
j0 = ia(1); j1 = ia(2); wa = ia(3);
v = (1-wh)*(1-wa)*TH(i0,j0) + wh*(1-wa)*TH(i1,j0) + ...
    (1-wh)*   wa *TH(i0,j1) + wh*   wa *TH(i1,j1);
end

function r = local_idx(g, x)
n = numel(g);
t = (x - g(1)) / (g(2) - g(1));
i0 = min(max(floor(t) + 1, 1), n);
i1 = min(i0 + 1, n);
r = [i0, i1, t - (i0 - 1)];
end
