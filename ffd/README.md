# 腿摆角（摆腿）加减速前馈仿真

逐 tick 复刻固件 `Mature/Ctrl` 分支的摆腿前馈整条链路，用于在**上车之前**找
加减速相关参数：

```
updateLongitudinalTrajectory -> acc_cmd -> calcLegSwingFfd
-> theta 参考钳位 -> pos hold / pos_authority_ -> applyLegSwingRefLimit -> calcLQROut
```

被控对象（A/B 矩阵）与 LQR 增益表取自本工程 `../data/AB_scan_leglength.mat`
（由 `../function/lqr_fit.m` 用 `../function/param.m` 的整车参数生成），
与板子上查表用的 `../output/wholebody.hpp` 同一套数据，所以扫出来的参数可直接
搬到固件。

## 跑法

```matlab
cd Matlab\ffd

% 一次性跑完全部基线 + 扫描（约 2 分钟，出全套 csv 与图）
run('sim_leg_swing_ffd.m')

% 日常手动调参（分节脚本，编辑器里 Ctrl+Enter 逐节跑）
edit ffd_tune.m
```

`ffd_tune.m` 各节：0 初始化 / 1 基线 / 2 候选参数（改 `CAND`）对比 /
3 单参数扫描 / 4 联合扫描 / 5 腿长扫描 / 6 单工况逐 tick 细看 /
7 增益来源复核 / 8 精确几何标尺 / 9 打印固件写法。

- 手调唯一入口是 `ffd_tune.m` 第 2 节的 `CAND`。
- 结果图与 csv 写到 `../output/`，全部结果存到 `../data/ffd_sim_results.mat`。
- 改默认参数改 `ffd_params.m`，改工况改 `ffd_scenarios.m`。

## 文件清单

| 文件 | 作用 |
|---|---|
| `sim_leg_swing_ffd.m` | 批处理：基线 + 10 组单参数扫描 + 联合扫描 + 腿长扫描 |
| `ffd_tune.m` | 分节调参台（手动调参从这里开始） |
| `ffd_params.m` | 参数集，镜像固件 `chassis_params.hpp` / `chassis_ctrl_params.hpp` |
| `ffd_plant.m` | 被控对象 + 增益表加载，`KSource` 开关 |
| `ffd_sim.m` | 单次闭环仿真，固件 tick 逐行复刻 |
| `ffd_run.m` | 一行跑一组参数：`outs = ffd_run(struct('kThetaFfdTau',0.05))` |
| `ffd_apply.m` | 参数覆盖（字段名拼错会报错而不是静默无效） |
| `ffd_fw.m` | 固件口径小公式整合：`k(l)` / `tau` / `theta_max` / `cog_height` / `theta_geom` |
| `ffd_scenarios.m` | 标准工况（短按 W / 长按 W / 刹停 / 反打 / 巡航 / 倒车刹停） |
| `ffd_metrics.m` | 指标折算（过零 / 滑行距离 / 摆角峰值 / 实际加减速 …） |
| `ffd_report.m` | 验收表 + OK / WARN / BAD 判定，支持与基线对比 |
| `ffd_sweep.m` / `ffd_sweep2d.m` | 单参数 / 双参数联合扫描 |
| `ffd_plot.m` / `ffd_plot2.m` | 批处理作图 / 两组参数对比作图 |
| `ffd_emit.m` | 把调好的参数打印成固件写法（只打印与基线的差异） |
| `ffd_geom.m` | 精确整车质心模型：`theta_req(h,a)` 精确静力平衡解（标尺） |
| `ffd_geom_lut.m` | `theta_req` 的预计算查表（带 persistent 缓存） |
| `ffd_read_wholebody.m` | 解析 `wholebody.hpp` 的 poly33 系数 |

字段名带 `_deg` 后缀时按度给（如 `kThetaFfdMaxLowLeg_deg`），内部自动转弧度。

## 指标怎么读

`ffd_report` 的表列：`th_pk ffd_pk zc settle dist vrmse tb_pk sat trk`，与基线
对比时多 `d_dist d_th` 两列：

| 列 | 含义 | 想要 |
|---|---|---|
| `zc` | 刹停摆角到达极值**之后**的过零次数 | 0（极值前那次换向是指令要求的，不计入） |
| `dist` | 松手到停稳的滑行距离 (m) | 越小越好，但与 `th_pk` 是死对头 |
| `th_pk` | 峰值实测摆角 (°)，含前馈与 LQR 自己摆的 | < 30° 降权门限，留翻倒余量 |
| `ffd_pk` | 峰值前馈摆角 (°) | 接近 `kThetaFfdMaxLowLeg` 说明上限吃满了 |
| `settle` | 刹停到 \|dpos\|<0.05 且 \|theta\|<1° 的时间 (s) | 越小越好 |
| `tb_pk` | 峰值机体俯仰 (°) | < 2°，大了磕地 |
| `trk` | `leg_swing_track_scale_` 是否被触发 | 0 |
| `vrmse` | 速度跟踪误差 RMS（不含刹停段，那段位置权限已放开） | 越小越好 |

指标结构体 `o.m` 里还有两组表外指标：`acc_achieved` / `dec_achieved`
（**实测**做出来的加/减速度）与 `theta_b_rms`（加减速全程机体俯仰 RMS）。
`acc_achieved` 取的是该段 `dpos-t` 的**最小二乘斜率**（等价于 Δv/Δt），
不是瞬时斜率峰值或中位数——起摆瞬间车速先冲一下再回落，峰值/中位数会把超调
算成"做到了很高加速度"。段长不足 0.4 s 判 NaN（短按 W 只有 0.3 s 斜坡，
量不出加速度，加速侧必须看 `holdW`）。

## 两个关键概念

### 指令高度 h 与真实腿长 l

固件里这两个量都叫 "height"，混用会引入 15% 量级的误差：

- `cmd_.height_f` = **垂直**髋高 `h`，是你下的指令
- 真实的沿腿长度 `l = h / cos(theta)`，`theta` 是摆角

固件按 `leg_ref_state_.height = (cmd_.height_f + ...) / cos(theta)` 下发，
正是这个 `/cos` 让髋关节的垂直高度在摆腿时保持 `R_w + h` 不变——**摆腿时车身
不下坐、保持平**靠的就是它。于是：

| 用途 | 该用哪个 | 固件位置 |
|---|---|---|
| LQR 增益查表 | `l`（`leg_curr_state_.height`） | `lqrcontrol.cpp:94` |
| 前馈的 `k(l)` 与 `theta_max` | `h`（`cmd_.height_f`） | `CalcThetaPerAcc` / `CalcThetaFfdMax` |

前馈只用 `h`，这样前馈只依赖指令，不会形成 `theta → l → k(l) → theta` 的闭环。

### 摆角上限的形状（`kThetaFfdMaxMode`）

| 值 | 含义 | 用途 |
|---|---|---|
| `cutoff` | 旧固件：`kThetaFfdMaxLowLeg` 在 `kFlightHeight=0.23` 处线性衰减到 0 | 只用于复现基线，别拿它调参 |
| `flat` | 上限与腿长无关，只被几何上限压 | 逐腿长搜索用：变量值 == 生效上限 |
| `lerp` | 两端插值 `LowLeg -> HighLeg` + 几何上限 | 写进板子的形状 |

旧固件 `cutoff` 的问题：产生同一加速度所需的摆角随腿长只是**缓降**，而上限
**陡降到 0**，长腿时前馈发不出来，减速只能靠 LQR 事后补，实测摆角峰值反而
更大。几何上限才是真正的硬上限：摆腿时 `l = h/cos(theta) <= kCmdHeightMax`，
即 `theta <= acos(h/kCmdHeightMax)`，在 h≈0.30 以上才开始起作用。

## KSource 开关

`ffd_plant('KSource', src)` 决定 K/U_d 的来源：

| KSource | 含义 |
|---|---|
| `hpp_raw` | 读 `../output/wholebody.hpp` 的 poly33 系数，按**原始腿长**求值 = 板子上的增益 |
| `hpp_norm` | 同系数按 `(h-mu)/sd` 求值（`fit(...,'Normalize','on')` 口径） |
| `truth` | `AB_scan_leglength.mat` 里 `dlqr` 的原始网格 = 设计意图 |

**注意**：本工程的 `lqr_fit.m` 用 `'Normalize','off'` 拟合，因此 `hpp_raw` 与
`truth` 基本一致（只差 poly33 拟合残差 ~1e-3），`hpp_norm` 反而是错的求值方式。
两种来源都跑一遍只是交叉验证，不像源工程那样必须分清给哪一版调参。

## 本工程适配说明

1. **机械参数已同步**：`ffd_params.m` 的 `kGravAcc=9.8`、`m_b=20`、`m_w=0.3`、
   `m_l=2.0` 与本工程 `../function/param.m` 一致，与被控对象数据自洽。
2. **标定表是起点不是终点**：`kThetaFfdCalibScale` 表 / `kThetaFfdTau` 表 /
   加减速上限等是源工程（不同质量分布）调出来的结果。首次使用请用
   `ffd_tune.m` 第 2 节 `CAND` 重扫：源值在改质量后已偏（基线工况 tapW 机体
   俯仰 4.0° 超标，`kMaxCmdMovingAcc` 扫到 2.6 就触发了降权门限）。
3. **扫 tau / calib 会清空值表**：`ffd_sweep` / `ffd_sweep2d` 在扫
   `kThetaFfdTau` / `kThetaFfdCalibScale` 标量时与 `ffd_apply` 同规则清空对应
   值表，否则默认参数下的扫描会静默无效果（值表按腿长插值把标量覆盖吃掉了）。
4. `ffd_geom` 读 `../data/static_params.mat`（由 `../function/param.m` 写入），
   精确几何标尺自动用本工程参数。

## 与固件的已知差异（本仿真能回答什么）

仿真只含 10 阶整机模型，**不含**以下环节，所以它能回答"参考规划得对不对、
摆角会到多大、刹停会不会振荡"，但不能回答"腿长环会不会打架、五连杆会不会
到限位"：

- 腿长环与五连杆正逆解：腿长按 `cmd_.height_f` 的斜坡取值
- 防劈叉 `dtq_`（左右腿对称工况下本来就为 0）
- KF / EKF：直接用真实状态，无观测噪声与滞后
- 重力前馈、离心补偿、弹簧补偿
- 支撑力估计与 LTR、`phi` 误差钳位（纵向工况里 `phi` 恒为 0）

## 与源工程的取舍（为什么只有这些文件）

本目录是 `BalanceRobot2026/simulation/26/LQR` 中腿摆角前馈部分的**精简整合版**，
去掉的内容及其理由：

- **自动寻参优化器**（`ffd_spec` / `ffd_cost` / `ffd_vars` / `ffd_opt` /
  `ffd_opt_sweep*` / `ffd_emit_sched`）：约 1 秒一次代价求值、跑一轮要几分钟，
  且搜索结果已固化在参数表里；手调用 `CAND` + 扫描即可达到同样效果。
- **一次性验证脚本**（`ffd_verify`）与旧固件回归基线之外的零散脚本。
- 五个小公式文件（`ffd_cog_height` / `ffd_k_ffd` / `ffd_tau_at` /
  `ffd_theta_max` / `ffd_theta_geom`）**整合为 `ffd_fw.m`**，仿真只用一处实现，
  不会再出现"改了一个文件、另一个忘了改"的漂移；`ffd_sim` 里重复的
  `local_cog_height` 一并删除。
- `ffd_tune.m` 删去了依赖优化器的第 9/10 节，保留手调-扫描-几何标尺全流程。
