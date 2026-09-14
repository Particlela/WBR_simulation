# 串联腿机器人建模与控制 — MATLAB 仿真

该 README.md 含人量接近零，仅对 MATLAB 仿真部分做一个快速概览，详细内容见开源文件。

浙江大学 HelloWorld 战队 RM2026 串联腿机器人开源项目的 **MATLAB 仿真部分**，
对应 RM 社区开源帖：

- 开源文档：<https://bbs.robomaster.com/article/1946523?source=4>
- GitHub 仓库（MATLAB 仿真代码）：<https://github.com/Particlela/WBR_simulation.git>

整个开源文档覆盖两大部分，本目录只对应第一部分**模型与控制器生成**，
用于**在车上板之前**离线生成 LQR 增益表和摆腿前馈参数表，
最终产物是给 C 端固件 `output/wholebody.hpp` 离线查表用的 `poly33` 系数。

## 目录结构

```
Matlab/
├── README.md                 # 本文件
├── LICENSE 
│
├── function/                 # 离线建模与控制生成（脚本入口）
│   ├── param.m               # 整车参数：几何 / 质量 / 转动惯量 / 腿质心随腿长的拟合
│   ├── equation.m            # 串联腿完整动力学符号方程（拉格朗日法）
│   ├── param_fit.m           # 腿质心位置沿腿长的三次拟合
│   ├── lqr.m                 # 单腿长 dlqr 求 K / place 求 Ud（带注释的算法层）
│   ├── lqr_numeric.m         # lqr.m 的纯数值版本，无符号
│   ├── lqr_fit.m             # 在腿长维度上扫表 + poly33 拟合，输出 wholebody.hpp
│   └── clear_all.m           # 一键 clear workspace
│
├── data/                     # 离线产物（mat 文件，git 里就有）
│   ├── static_params.mat     # param.m 的 workspace 快照
│   ├── fit_coeff_poly3.mat   # 腿质心位置 poly3 系数（param_fit.m 产物）
│   ├── AB_scan_leglength.mat # 腿长扫描得到的 A / B / K / Ud 全表（lqr_fit.m 产物）
│   ├── T.mat / P.mat / x_out.mat / x_ref_out.mat  # 闭环仿真的输入/状态参考/实际
│   └── ffd_sim_results.mat   # ffd/ 批处理扫描的全部结果（一次性存盘）
│
├── output/                   # 给固件的产物
│   ├── wholebody.hpp         # ★ 最终产物：poly33 系数表，固件直接 include
│   ├── ffd_baseline_*.png    # ffd/ 跑出来的基线对比图（hpp_raw vs truth）
│   └── ffd_sweep_*.csv       # ffd/ 单参数扫描结果
│
├── sim/
│   └── balance.slx           # Simulink 模型：状态空间 + LQR + 前馈闭环验证
│
├── ffd/                      # 腿摆角（摆腿）加减速前馈仿真（独立的调参台）
│   ├── README.md             #   ↳ 详细说明：跑法 / 指标 / 概念 / 与固件差异
│   ├── sim_leg_swing_ffd.m   #   ↳ 批处理：基线 + 10 组单参数 + 联合 + 腿长扫描
│   ├── ffd_tune.m            #   ↳ 分节调参台（手调从这里开始）
│   ├── ffd_params.m          #   ↳ 参数集（镜像固件 chassis_params.hpp）
│   ├── ffd_plant.m           #   ↳ 被控对象 + K/Ud 加载（KSource 切换）
│   ├── ffd_sim.m             #   ↳ 单次闭环，固件 tick 逐行复刻
│   ├── ffd_run.m / ffd_apply.m / ffd_fw.m / ffd_geom.m / ...
│   └── (其他见 ffd/README.md)
│
└── slprj/                    # Simulink 自动生成的编译缓存，可删
```

## 快速上手

```matlab
% 1) 打开 MATLAB，把当前目录切到本目录
cd Matlab

% 2) 一次性生成给固件用的 wholebody.hpp
%    内部按顺序调用 param.m / equation.m / param_fit.m / lqr.m / lqr_numeric.m
edit function/lqr_fit.m
%    在编辑器里跑，产物：
%      data/AB_scan_leglength.mat
%      output/wholebody.hpp        ★ 给固件

% 3) 打开 Simulink 模型做闭环验证
open sim/balance.slx

% 4) （可选）摆腿前馈离线调参
cd ffd
run('sim_leg_swing_ffd.m')        % 批处理：基线 + 扫描，约 2 分钟
edit ffd_tune.m                   % 手动调参入口
```

跑 `lqr_fit.m` 之前确认：

- `param.m` 里的几何 / 质量 / 转动惯量已经按**当前载弹量**改好
  （注释里写了 `% 需根据载弹量调整` 的几项：`z_c_val`、`x_c_val`、`m_b_val`、`I_b_val`、`I_zz_val`）。
- MATLAB 版本建议 R2024a 及以上（用到了 `dlqr` 数值接口、符号工具箱）。


## 引用

如果本开源项目对你的工作有帮助，欢迎引用 RM 社区原文：

> 浙江大学 HelloWorld 战队.
> 【RM2026-串联腿机器人建模与控制开源】.
> RoboMaster 社区, 2026-08-28.
> <https://bbs.robomaster.com/article/1946523?source=4>

