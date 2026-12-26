# 串联腿机器人建模与控制 — MATLAB 仿真

浙江大学 HelloWorld 战队 RM2026 串联腿机器人开源项目，配套 [RM 社区原文](https://bbs.robomaster.com/article/1946523?source=4)。

本仓库用牛顿–欧拉方程建立固定腿长下的十状态、四输入模型，离线生成 STM32H7 使用的四套三次多项式系数。示例质量、惯量、几何参数与权重仅用于跑通流程。换车时请先核对坐标、装载和力矩正方向。

## 生成与验证

在 MATLAB 中把当前目录切到本仓库根目录。已用 R2024a 验证。生成需要 Symbolic Math Toolbox、Control System Toolbox 和 Curve Fitting Toolbox，闭环示例另需 Simulink。

```matlab
run('function/lqr_numeric.m')   % 可选，检查 param.m 中指定的单个工况
run('function/lqr_fit.m')       % 生成数据和头文件，最后自动回读验证
open_system('sim/balance.slx')  % 可选，打开闭环示例
```

若只想检查现有导出结果，可执行以下命令。

```matlab
addpath('function')
verify_lqr()
```

| 文件 | 作用 |
|---|---|
| `param.m`、`param_fit.m` | 设置参数与 Q、R，每次生成都刷新几何和惯量拟合 |
| `equation.m`、`lqr.m` | 消元、求雅可比，构造可重复调用的数值函数 |
| `solve_trim.m`、`lqr_point.m` | 求静态平衡角与力矩，在配平点线性化、零阶保持离散化并求 DLQR |
| `lqr_fit.m` | 扫描左右腿长，生成 `data/AB_scan_leglength.mat` 和 `output/wholebody.hpp` |
| `verify_lqr.m` | 以单精度回读四套系数，检查轴序、误差、离散极点和静态偏差 |
| `sim/balance.slx` | 从 MAT 读取配平与拟合表，按绝对状态和绝对力矩仿真 |

## 模型与固件接口

- 状态顺序为 `[s, ds, yaw, dyaw, thetaL, dthetaL, thetaR, dthetaR, pitch, dpitch]`。输入顺序为左右轮矩、左右虚拟腿矩。
- 只用沿腿方向的长度，单位 m。第 1 维 i 对应左腿 x，第 2 维 j 对应右腿 y。采用 `ndgrid` 和未归一化的 `poly33`。旧表的自变量顺序有误，替换四套表后应按左、右顺序求值，取消调用端可能已有的换轴补偿。
- `I_zz` 表示锁定构型下整机偏航惯量。轮和腿的横向力臂近似取轮半距，另计差动摆腿带来的相对角动量。该项在两侧同构同摆时抵消。
- 冻结两侧腿长，取机体水平、等轮腿支持力、两腿共同摆角和零轮矩，求解 `X_eq_grid`、`U_eq_grid`。先对独立的左右腿角求偏导，再代入平衡姿态。零姿态一般有重力偏置。
- `U_d_grid` 和头文件的 `kU_dPoly_whole` 存放控制偏置，满足 $U_d=U_*+KX_*$。在全状态反馈下，H7 继续使用 $U=K(X_{ref}-X)+U_d$。$X$ 为绝对状态，$X_{ref}$ 为相对平衡点的指令，静止时腿角指令为零，勿重复添加平衡角。$U_d$ 与物理静态力矩 $U_*$ 不同。
- 如果缩放或关闭腿角反馈列，必须按实际有效增益重算偏置。若对腿角误差限幅，应在相对配平的坐标中限幅。绝对状态预测应使用 $\dot X=A(X-X_*)+B(U-U_*)$，不能将控制偏置当作被控对象的物理输入零点。
- Simulink 的 `InitFcn` 默认左右腿均为 0.15 m。`x_ref_out.mat` 记录增量指令，绘图时加回平衡状态再与绝对状态比较。`T.mat` 和 `P.mat` 记录力矩和功率。

## 示例回归结果

在 1 ms 周期、0.11–0.33 m、步长 0.01 m 的 529 个冻结点，示例头文件 K 的最大相对 Frobenius 误差约 0.445%，最大闭环谱半径约 0.999206。用拟合的 K 和控制偏置代入各点的精确线性模型，最大静态力矩误差约 0.102 N·m，对应全网格最大稳态位置偏差约 7.1 mm。检查不包含时延、饱和或快速变腿长。左右腿不等长需有与姿态相容的支撑面，网格角点主要用于数值检查。

## 引用

如果本开源项目对你的工作有帮助，欢迎引用 RM 社区原文：

> 浙江大学 HelloWorld 战队.
> 【RM2026-串联腿机器人建模与控制开源】.
> RoboMaster 社区, 2026-08-28.
> <https://bbs.robomaster.com/article/1946523?source=4>

