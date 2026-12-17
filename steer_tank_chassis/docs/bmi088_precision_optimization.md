# BMI088 姿态解算精度优化与修复总结

本文档总结了以提交 `021ddfa`（`bmi088修复前`）为基线所做的全部 **BMI088 精度优化改动**，并附上同日前置的 **UART7 HI12 接收修复** 与 **USB VOFA 34 通道观测扩展** 说明，便于后续维护与参数迁移。

---

## 1. 概述与问题背景

通过烧录对比板载 BMI088 与参考传感器 HI12 的实采数据（[bmi数据18.csv](file:///E:/bmi数据18.csv) 含剧烈三维晃动与 `12.8 g` 冲击；[bmi数据19.csv](file:///E:/bmi数据19.csv) 含水平桌面 `±100°` 往复旋转），确认 BMI088 硬件、SPI2 通信与采样（陀螺仪 `1999 Hz`、加速度计 `1607 Hz`、`0` 错包）完全正常，失准由以下 4 个算法/标定原因导致：

1. **四元数 EKF 发生不可观 Yaw 协方差泄漏（最致命）**
   - `Initialize_Tilt` 以 `P = I₄` 初始化协方差，加速度重力观测使 Pitch/Roll 方差很快收敛至 `~10⁻⁴`，但全局 Yaw 不可观导致该方向方差维持 `≥ 1.0`（相差上万倍）。每次加速度更新改变四元数后，旧的巨大 Yaw 特征向量在新的 `q_post` 切空间上不再正交，卡尔曼增益将加速度残差直接放大成虚假的全局 Yaw 跳变（`CSV18` 剧烈运动半秒内跑偏 `160°+`、全程累计 `+287.3°`；`CSV19` 水平轻微加减速也偷漂 `+1.37°`）。
2. **加速度更新缺少模长硬门限、角速度与方向自适应加权**
   - 原 `Push_Accel` / `Correct_Accel` 对高过载冲击（`125 m/s²`）不判模长直接归一化；单位球面距离最大为 `4.0`，配合 `EKF_R ≈ 0.5` 与 `ChiSquare ≤ 5.0` 使剧烈外力把 Pitch/Roll 拉偏高达 `3.6°～7.2°`。高速甩动时向心加速度模长穿过 `1g` 也会偷拉动态倾角。
3. **本板陀螺仪 Z 轴比例因子偏快 `+1.40%`**
   - `CSV19` 水平旋转回归表明 `Int_BMI_Gz = 1.01404 × ΔHI12_Yaw + 0.01541·t`，每转 `100°` 多转约 `1.40°`。
4. **跨上电 Z 轴残余零偏漂移（`+0.92 °/min`）与 `Normalize_Posterior` 耗时开销**
   - 固化零偏与本次 50 ℃ 实际零偏间存在 `+0.0154 °/s` 残余，缺少静止自动跟踪；此外，初步修复在 `Normalize_Posterior` 引入的四次 `4×4` 矩阵乘法使 `calc_us` 从 `38.3 µs` 升至 `100.4 µs`。

---

## 2. 文件改动清单

| 文件路径 | 改动类型 | 核心作用 |
|---|---|---|
| [bmi088_calibration.h](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/user/core/BSP/BMI088/bmi088_calibration.h) | 修改 | 更新 50 ℃ 静止零偏初值，新增三轴比例系数 `Gyro_Scale[3]` 与 `BMI088_USE_ONLINE_ZUPT` 开关 |
| [bsp_bmi088.h](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/user/core/BSP/BMI088/bsp_bmi088.h) | 修改 | 新增 `Vector_Raw_Gyro`、`Vector_Gyro_Scale`、`Set_Gyro_Scale`、`Get_Gyro_Scale` 及待融合加速度模长 `Norm` 字段 |
| [bsp_bmi088.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/user/core/BSP/BMI088/bsp_bmi088.cpp) | 修改 | 统一 `(raw - bias) * scale`；严格全局 Yaw 解耦与 `O(16)` 对称秩-1 协方差投影；加速度硬门限与三级自适应 `Matrix_R` 膨胀 |
| [bmi088_online_zupt.h](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/user/core/BSP/BMI088/bmi088_online_zupt.h) | 新增（纯头文件） | 实现热稳定门控在线静止零偏跟踪器 `Class_BMI088_OnlineZupt` |
| [imu_task.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/RtosTask/imu_task.cpp) | 修改 | 在 `imu_task` 采集与发布链路接入 `online_zupt`，受 `thermal_ok && data_ok && !calibration.Is_Busy()` 保护 |
| [bmi088_ekf_test.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/tests/bmi088_ekf_test.cpp) | 修改 | 新增 `YawDecoupledAndImpactGate` 用例（高过载冲击拒绝、单轴/二维倾角扰动、高速旋转抗拉偏） |
| [bmi088_calibration_test.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/tests/bmi088_calibration_test.cpp) | 修改 | 更新新零偏基线与 Z 轴比例测试，新增 `Class_BMI088_OnlineZupt` 收敛/防误触发/限幅单元测试 |

---

## 3. 逐项改动详解

### 3.1 本板零偏初值与 Z 轴比例系数标定

在 [bmi088_calibration.h](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/user/core/BSP/BMI088/bmi088_calibration.h) 与 [bsp_bmi088.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/user/core/BSP/BMI088/bsp_bmi088.cpp) 中，角速度校正模型为（全流程仅执行一次）：

$$\omega_{\text{corrected}}[i] = (\omega_{\text{raw}}[i] - \text{Gyro\_Bias}[i]) \times \text{Gyro\_Scale}[i]$$

- **50 ℃ 静止零偏初值 `Gyro_Bias`（rad/s）**：`{-0.0054275f, -0.0053781f, -0.0000414f}`（来自 `CSV18 + CSV19` 静止观测）。
- **三轴比例系数 `Gyro_Scale`**：`{1.0f, 1.0f, 0.98615f}`（`X/Y` 保持 `1.0f`，`Z` 轴按 `CSV19` 水平旋转拟合 `1 / 1.01404` 修正 `+1.40%` 偏快）。
- **编译期开关**：`BMI088_USE_BOARD_GYRO_CALIBRATION`（默认 `1`）；`BMI088_USE_ONLINE_ZUPT` 默认跟随 `BMI088_USE_BOARD_GYRO_CALIBRATION`，在纯解析单测（置 `0`）下自动旁路。
- 新增 `Set_Gyro_Scale(const float scale[3])`（限制有效区间 `[0.5f, 1.5f]`）与 `Get_Gyro_Scale()`；无论是新样本到达还是运行时 ZUPT/手动校准修改零偏或比例，都会基于保存的 `Vector_Raw_Gyro` 重新精确计算 `Vector_Original_Gyro`。

### 3.2 四元数 EKF 严格 Yaw 解耦与 `O(16)` 对称协方差投影

1. **状态更新零 Yaw 投影**（[bsp_bmi088.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/user/core/BSP/BMI088/bsp_bmi088.cpp#L276-L287)）
   - 在 `Correct_Accel` 执行 `TIM_Update_PeriodElapsedCallback()` 后、归一化前，沿先验四元数 $q_p$ 的全局 Yaw 切向量 $v_{\text{yaw}} = [-q_{p,3},\ -q_{p,2},\ q_{p,1},\ q_{p,0}]^T$ 剔除状态增量投影：
     $$\Delta q_{\perp} = \Delta q - (v_{\text{yaw}}^T \Delta q) v_{\text{yaw}}, \qquad q \leftarrow q_p + \Delta q_{\perp}$$
   - 从几何上保证加速度观测绝不推动不可观的全局 Yaw。

2. **`O(16)` 对称秩-1 向量更新替代四次 `4×4` 矩阵乘法**（[bsp_bmi088.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/user/core/BSP/BMI088/bsp_bmi088.cpp#L298-L364)）
   - 原实现先计算 $J = \frac{1}{\|q\|}(I_4 - qq^T)$ 做 $J P J^T$，再沿 $v_{\text{yaw}}$ 做 $(I_4 - v v^T) C (I_4 - v v^T) + \sigma_{\text{yaw}}^2 v v^T$，产生大量临时矩阵运算。
   - 现改为完全数学等价的两步对称秩-1 向量外积（无临时矩阵，保持对称性、$P q = 0$ 及半正定）：
     - 第一步（径向切空间投影，$w_q = P_{\text{sym}} q$）：
       $$C_{ij} = \frac{P_{\text{sym},ij} - q_i w_{q,j} - w_{q,i} q_j + (q^T w_q) q_i q_j}{\|q\|^2}$$
     - 第二步（全局 Yaw 切空间解耦与方差钳位，$w_y = C v_{\text{yaw}}$，$\sigma_{\text{yaw}}^2 = \mathrm{clamp}(v_{\text{yaw}}^T w_y,\ 0,\ 10^{-3})$）：
       $$P_{\text{post},ij} = C_{ij} - v_i w_{y,j} - w_{y,i} v_j + (v_{\text{yaw}}^T w_y + \sigma_{\text{yaw}}^2) v_i v_j$$
   - 实机平均解算耗时 `calc_us`（`I26`）从 `100.4 µs` 降至 **`54.3 µs`**（降幅约 46%）。

### 3.3 加速度观测门限与三级自适应 `Matrix_R` 膨胀

在 [bsp_bmi088.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/user/core/BSP/BMI088/bsp_bmi088.cpp#L234-L296) 的 `Correct_Accel` 中：

1. **硬门限过滤冲击与奇异值**：计算模长偏差 $\text{dev} = |\|a\| - 9.80665|$，若非有限或 $\text{dev} > 1.0\ \text{m/s}^2$ 直接放弃修正并置 `Accel_Chi_Square_Loss = FLT_MAX`。
2. **先验卡方检验顺序**：保持先使用基准 `Matrix_R` 调用 `Accel_Chi_Square_Calculate()`（确保 `180°` 反向异常值与奇异 `Matrix_R = 0` 一定被 `≤ 5.0` 门限拒绝），检验通过后再施加膨胀系数 `r_scale` 进行更新并在完成后恢复原始 `Matrix_R`。
3. **三级自适应 `r_scale` 膨胀**：
   - **模长偏差膨胀**（$\text{dev} > 0.25\ \text{m/s}^2$）：$r_{\text{scale}} \mathrel{+}= 16 \left(\frac{\text{dev} - 0.25}{0.25}\right)^2$。
   - **高速角速度膨胀**（$\|\omega\| > 0.7\ \text{rad/s} \approx 40^\circ/\text{s}$）：$r_{\text{scale}} \mathrel{+}= 12 (\|\omega\| - 0.7)^2$，抑制高速甩动时向心/切向加速度穿过 `1g` 窗口造成的倾角偷拉。
   - **稳态方向新息膨胀**（$\operatorname{tr}(P) < 0.05$ 且 $\|z - h(x)\|^2 > 0.04$，对应倾角偏差 $> 11.5^\circ$）：$r_{\text{scale}} \times= \bigl(1 + 40(\|e\|^2 - 0.04)\bigr)$，防止瞬态横向加速度持续拉偏稳态倾角。

### 3.4 恒温静止在线零偏跟踪 `Class_BMI088_OnlineZupt`

在 [bmi088_online_zupt.h](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/user/core/BSP/BMI088/bmi088_online_zupt.h) 实现并通过 [imu_task.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/RtosTask/imu_task.cpp) 接入：

- **判定周期与连续窗口**：每 `250 ms` 统计一块原始陀螺仪（`≥ 200` 样本）和加速度计（`≥ 100` 样本）数据，需**连续 2 个窗口（`≥ 0.5 s`）**同时满足静止条件才触发一次平滑更新。
- **严格静止判据**（三轴同时检查）：
  - $|\bar{\omega}_{\text{raw},i} - \text{bias}_i| < 0.012\ \text{rad/s}$（`0.69 °/s`）
  - 陀螺方差 $< 0.0004\ \text{rad}^2/\text{s}^2$（标准差 $< 1.15\ ^\circ/\text{s}$）、峰值偏差 $< 0.07\ \text{rad/s}$（`4.0 °/s`）
  - $|\overline{\|a\|} - 9.80665| < 0.35\ \text{m/s}^2$ 且各轴极差 $< 0.8\ \text{m/s}^2$
- **热稳定性与安全边界**：
  - 仅在 `thermal_ok && data_ok && !calibration.Is_Busy()`（50 ± 0.5 ℃ 恒温正常、无溢出/超时且未在进行手动全量校准）时允许更新；否则立即复位状态。
  - 更新率 $\alpha = 0.08$，并将结果钳位在**基线零偏 `±0.008 rad/s`（`±0.46 °/s`）** 安全窗内；若用户发送 `C` 完成手动静态校准，自动同步更新 `online_zupt` 基线。

### 3.5 明确保持不变的内容

- BMI088 输出坐标系保持原有 **FLU (`Z-Y-X`)** 欧拉角与四元数约定不变。
- HI12 原有串口控制、滤波与读取来源不变（实机对比时注意：HI12 为 ENU `Z-X-Y` 且与 BMI088 平面安装差 `180°`，小倾角下 `BMI_Pitch ≈ -HI12_Roll`、`BMI_Roll ≈ -HI12_Pitch`）。
- 2000 Hz / 1600 Hz 事件驱动 SPI2 DMA 采样、50 ℃ 温控逻辑、手动 `C`/`X` 静态校准流程及 34 通道 USB VOFA 接口全部保持兼容。

---

## 4. 验证与实机数据对比

### 4.1 宿主机回归与 Keil 编译

- **宿主机全部测试通过（退出码 0）**：
  - `python tests/run_bmi088_tests.py`：包含 EKF（新增解耦、冲击拒绝与高速扰动测试）、本板零偏/Z 轴比例/ZUPT 测试、静态校准、ADC 电压、驱动与平台队列回归，全部 `PASS`。
  - `python tests/run_bmi088_usb_test.py`、`python tests/hi12_uart7_test.py`：全部 `PASS`。
- **Keil MDK-ARM 编译验证**：
  - 构建日志：[bmi088_precision_build.log](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/MDK-ARM/bmi088_precision_build.log)
  - 结果：`"tank_chassis\tank_chassis.axf" - 0 Error(s), 4 Warning(s).`（`Code=241304 RO-data=3964 RW-data=612 ZI-data=253444`，已生成 `.axf` 与 `.hex`；4 条警告均为原有的 [remote_task.hpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/RtosTask/remote_task.hpp#L17) `RemoteData_t` 警告，本次无新增警告）。

### 4.2 实测数据对比汇总（对比 HI12 真值，对齐 10～11 ms 传输延时）

| 数据集与场景 | 版本状态 | Yaw RMSE / 终点误差 | 静止 Yaw 漂移 | Pitch / Roll RMSE | 三维姿态 RMSE | 平均耗时 `calc_us` |
|---|---|---:|---:|---:|---:|---:|
| [bmi数据18.csv](file:///E:/bmi数据18.csv)（128.2 s 三维晃动 + `12.8 g` 冲击） | 修复前实机 | 终点 **`+287.33°`** | — | 动态偏 `3.6° / 7.2°` | 发散 | `38.3 µs` |
| 同上 `CSV18` | 修复后 C++ 回放 | **`0.292°`** / `-0.358°` | — | `0.566° / 0.980°` | `1.175°` | — |
| [bmi数据19.csv](file:///E:/bmi数据19.csv)（63.2 s 水平 `±100°` 旋转） | 修复前实机 | 终点 `+2.41°`（比例 `+1.40%`） | `+0.92 °/min` | — | — | `38.3 µs` |
| 同上 `CSV19` | 修复后 C++ 回放 | **`0.199°`** / `+0.124°` | — | `0.372° / 0.544°` | `0.689°` | — |
| [bmi数据20.csv](file:///E:/bmi数据20.csv)（后段 105.6 s 重启实机，含 `13.2 g`） | 第一版实机 | `0.712°` / `-0.484°` | 升温期未静置 | `0.506° / 0.626°` | `0.777°` | `79.2 µs` |
| [bmi数据21.csv](file:///E:/bmi数据21.csv)（38.7 s `525 °/s` 猛甩 + `12.6 g`） | 第一版实机 | `0.869°` / `+1.180°` | 无静置段 | `1.489° / 1.297°` | `2.118°` | `100.4 µs` |
| **[bmi数据22.csv](file:///E:/bmi数据22.csv)（70.6 s 静置 + 旋转 + `250 °/s` + `11.9 g`）** | **最终版实机** | **`0.249°` / `+0.485°`**（最大 `0.837°`） | **`+0.080 ~ +0.083 °/min`** | **`0.479°` / `1.077°`** | **`1.144°`**（冲击瞬间 `0.24°~0.32°`） | **`54.3 µs`** |

---

## 5. 附录：同日前置基础改动（已包含在基线提交 `021ddfa`）

在开展上述 BMI088 精度优化前，同日已完成两项配套基础修复以便通过 HI12 联合对比验证：

1. **修复 UART7 HI12 解析失败问题**：
   - 将 [remote_task.hpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/RtosTask/remote_task.hpp#L41) / [remote_task.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/RtosTask/remote_task.cpp#L31) 的 `imu_rx_buffer` 由 `64` 字节扩至 `256` 字节（大于单帧 82 字节），并在回调中改为先 `memcpy` 到 `imu_rx_parse_buffer` 后立刻重启 DMA 再解析；
   - 在 [usart.c](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/Core/Src/usart.c#L126-L131) `MX_UART7_Init` 的 `USER CODE BEGIN UART7_Init 2` 中开启硬件 16 字节 RX FIFO（`HAL_UARTEx_EnableFifoMode(&huart7)`），消除 921600 波特率下的 ORE 丢帧。
2. **扩展 USB VOFA 至 34 通道同步观测 HI12**：
   - 在 `bmi088_usb.h/.c`（现已合并入 [imu_task.hpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/RtosTask/imu_task.hpp) 与 [imu_task.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/RtosTask/imu_task.cpp)）、[remote_task.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/RtosTask/remote_task.cpp#L265-L274) 与 [can_send_task.cpp](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/RtosTask/can_send_task.cpp#L769-L777) 中保留原有 `I0～I30`，追加只读快照通道 `I31`（HI12 Pitch，`°`）、`I32`（HI12 Roll，`°`）、`I33`（HI12 Z 轴角速度，`°/s`），并将 `vofa_sendN` 上限由 `31` 扩至 `34`（详见 [docs/bmi088_usb.md](file:///C:/Users/hp/Desktop/2027_steer_tank/steer_tank_chassis/docs/bmi088_usb.md)）。
