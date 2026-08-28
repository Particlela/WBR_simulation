function S = ffd_scenarios(p, names)
%FFD_SCENARIOS 对应 HANDLING_TUNING.md 第三/八节的标准工况
%
%   S = ffd_scenarios(p)              返回全部工况
%   S = ffd_scenarios(p, {'brake'})   只返回指定工况
%
%   工况名:
%     tapW    短按 W 0.3s 后松手      —— 文档"短按 W → 加速斜坡后回中"
%     holdW   长按 W 到速后维持       —— 文档"长按 W → 摆到 k*a_max 维持巡航"
%     brake   2.5 m/s 松手刹停        —— 文档第八节 3，刹停振荡的核心工况
%     reverse 前进 2.0 m/s 中途反打 S —— 闸门表最后一行，差值 4.8 m/s
%     cruise  巡航到速后小幅推拉      —— 闸门应≈0，腿不应多余晃动
%     backBrake 倒车 2.0 m/s 刹停     —— 文档要求前进/后退各测

vmax = p.kMaxMovingSpeed;
all = struct('name', {}, 'T', {}, 'height', {}, 'v_cmd', {}, 'x0', {});

all(end+1) = local_s('tapW',  3.0, p.kCmdHeightMin, ...
    @(t) vmax * (t >= 0.2 && t < 0.5), []);

all(end+1) = local_s('holdW', 4.0, p.kCmdHeightMin, ...
    @(t) vmax * (t >= 0.2), []);

% 刹停：从 2.5 m/s 稳态起步，0.3s 后松手。初始状态设成稳态巡航，
% 避免把加速段的瞬态混进刹停指标里。
x0_brake = zeros(10,1);  x0_brake(2) = 2.5;
all(end+1) = local_s('brake', 3.0, p.kCmdHeightMin, ...
    @(t) 2.5 * (t < 0.3), x0_brake);

x0_rev = zeros(10,1);  x0_rev(2) = 2.0;
all(end+1) = local_s('reverse', 4.0, p.kCmdHeightMin, ...
    @(t) local_rev(t, vmax), x0_rev);

x0_cruise = zeros(10,1);  x0_cruise(2) = 2.6;
all(end+1) = local_s('cruise', 4.0, p.kCmdHeightMin, ...
    @(t) 2.6 + 0.15 * sin(2*pi*0.5*t), x0_cruise);

x0_back = zeros(10,1);  x0_back(2) = -2.0;
all(end+1) = local_s('backBrake', 3.0, p.kCmdHeightMin, ...
    @(t) -2.0 * (t < 0.3), x0_back);

if nargin < 2 || isempty(names)
    S = all;
    return;
end
keep = false(1, numel(all));
for i = 1:numel(all)
    keep(i) = any(strcmp(all(i).name, names));
end
S = all(keep);
end

function s = local_s(name, T, h, v, x0)
s = struct('name', name, 'T', T, 'height', h, 'v_cmd', v, 'x0', x0);
end

function v = local_rev(t, vmax)
if t < 0.3
    v = 2.0;
else
    v = -vmax;
end
end
