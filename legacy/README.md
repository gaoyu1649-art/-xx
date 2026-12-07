# legacy —— 历史版本存档

这个目录存放**不参与当前构建**的历史版本，用于回退、对比、或给队友做移植参考。

> ⚠️ 这里的代码**和主目录的代码互相独立**。改主目录不会影响这里，改这里也不会影响主目录。

---

## 目录一览

| 目录 | 版本 | 状态 | 说明 |
|---|---|---|---|
| `v1.0.0-good-follow-20261206/` | **v1.0.0** | 🟢 可回退基准 | **旧板（CarrotCup 原板）**，用户评价"效果很理想"。单边 PWM 电机、`turn_on` 转向执行器、6 图样分支 |

---

## 一、这版为什么值得留

**v1.0.0（`v1.0.0-good-follow-20261206/`）是旧板上实测循迹效果最好的一版**，用户原话："现在的效果很理想"。

它的价值不在于"代码更漂亮"，而在于**它在一套具体的硬件上跑通了整套转弯/路口/环岛逻辑**。如果新板上怎么调都调不好，可以：

1. 把硬件层退回旧板配置，用这版代码验证 → 确认是不是新板硬件/接线的问题
2. 把这版的**控制策略**（下面的 §三）移植到新板的硬件层上

它和陈旧的是**硬件完全不同**，所以**不能直接把源码覆盖回去**（见 §五）。

---

## 二、两版的核心差异（先看这张表）

### 2.1 硬件层（差异最大，几乎全换了）

| 功能 | **v1.0.0 旧板** | **v2.0.0 新板（当前）** |
|---|---|---|
| **电机驱动** | 单边 PWM：`IN1=GPIO 方向脚`，`IN2=TIM2 PWM` | **双路 PWM**：`IN1/IN2` 都是 PWM 通道 |
| **电机引脚** | M1: DIR=PB15/PWM=TIM2_CH2(PB3)<br>M2: PB14 / TIM2_CH1(PA15)<br>M3: PB13 / TIM2_CH3(PB10)<br>M4: PB12 / TIM2_CH4(PB11) | M1: **PC8/PC9**(TIM8_CH3/CH4)<br>M2: **PC6/PC7**(TIM8_CH1/CH2)<br>M3: **PB10/PB11**(TIM2_CH3/CH4)<br>M4: **PA15/PB3**(TIM2_CH1/CH2) |
| **编码器** | 1=TIM1(PA8/PA9) 2=**TIM5**(PA0/PA1)<br>3=**TIM3**(PB4/PB5) 4=**TIM8**(PC6/PC7) | 1=TIM1(PA8/PA9) 2=**TIM3**(PB4/PB5)<br>3=**TIM5**(PA0/PA1) 4=**TIM4**(PB6/PB7) |
| **HAL 时基** | **TIM4** | **SysTick**（TIM4 让给编码器 M4）|
| **舵机** | USART1 (**PB6**) 半双工 | USART2 (**PA2**) 半双工 |
| **遥控** | USART2 (**PA2/PA3**) 自定义帧 | UART5 (**PC12/PD2**) 同一套帧协议 |
| **视觉模块** | 无 | **UART4(PC10/PC11) + DMA2_Channel3** |
| **灰度 5 路** | S1=**PB1** S2=**PB0** S3=**PC5** S4=**PC4** S5=**PA4** | S1=**PB2** S2=**PB1** S3=**PB0** S4=**PC5** S5=**PC4** |
| **BMI088 CS** | acc=**PC1**，gyr=**PC0** | acc=**PA4**(CSB1)，gyr=**PA3**(CSB2)，PA3 从 USART2 释放 |
| **底盘几何** | `L_X 0.10` / `L_Y 0.122` | `L_X 0.14` / `L_Y 0.082` |

> **底盘几何变了**是因为车体不一样，`comp_chassis.c` 里的 `Chassis_decode` 公式本身没变（`vx±vy±k`），只有 `L_X`/`L_Y` 两个常数不同，**而且 `k = (L_X+L_Y) * omega` 的和刚好都是 0.222** —— 所以如果只改硬件不改车体，这一项其实不用动。

### 2.2 控制逻辑（这才是"效果差异"的主体）

| 项 | **v1.0.0（良好）** | **v2.0.0（当前）** |
|---|---|---|
| **`Gray_Omega` 结构** | **纯 PD**（`GRAY_KP 0.75` / `GRAY_KD 0.1`）| **P + D + I**（`GRAY_KP 0.9` / `GRAY_KD 0.1` + 两侧权重积分）|
| **6 种支路图样** | ✅ **启用**<br>`0x12/0x16/0x17` → `−(KP×3)` = −2.25<br>`0x09/0x0D/0x1D` → `+(KP×3)` = +2.25 | ❌ **注释掉了**（不生效）|
| **路口转向执行器 `turn_on`** | ✅ **有**<br>`omega = 2.0 × turn_dir`<br>`TURN_MIN_TICKS 20` / `TURN_MAX_TICKS 600` | ❌ **整个删了** |
| **全黑后回 `yaw_raw`** | 靠 `turn_on` 旋转 | 靠 `search` + `search_hint` |
| **积分项** | 无 | **有**：`BIAS_KI 0.020 / BIAS_DECAY 0.980 / BIAS_MAX 1.5 / BIAS_DEAD 0.15 / BIAS_K 0.5`，`state==Middle` 时 `Gray_BiasReset()` 清零 |
| **`SEARCH_OMEGA_MIN`** | **1.2**（丢线立刻大幅转）| **0.5**（起转温和，靠 0.2/拍 加速）|
| **视觉确认门** | 无 | `vision_confirm`（UART4 收到 `'n'/'w'/'h'` 置 1）|
| **环岛 IMU 判定** | 无（靠 6 图样 + `junction_hold`）| 有残留变量但**函数已删**（死代码，见主目录 `开发记录.md` §5.3）|

### 2.3 相同的部分（可以放心复用）

| 项 | 说明 |
|---|---|
| `k_dir_sign` | **两版完全一样**：`{ 0, -1, +1, -1, +1 }` |
| `k_enc_sign` | **两版完全一样**：`{ 0, +1, -1, -1, -1 }` |
| PID 参数 | `kp 0.7 / ki 0.1 / kd 0.0 / max 100`，积分限幅 ±1000 |
| 编码器换算 | `ENC_CPR 1061.0` / `ENC_SAMPLE_S 0.005` |
| 底盘解算公式 | `v_l1=vx+vy+k` / `v_l2=vx−vy−k` / `v_r1=vx−vy+k` / `v_r2=vx+vy−k` |
| 灰度加权 | 权重 `+3/+1/0/−1/−3`，`error = sum / active_count` |
| 状态机 | `Normal` / `Middle` / `All_White` / `All_Black` 四态 + `CONFIRM 2` 防抖 |
| 脱轨 `search` | `SEARCH_OMEGA_K 0.2` / `SEARCH_OMEGA_MAX 2.5` / `SEARCH_MAX_TICKS 400` / `FIND_CONFIRM 4` |
| 遥控协议 | `0xAA 0x55 LEN CMD DATA CRC8`，`CMD=0x01` 摇杆帧，CRC8 多项式 `0x07` |
| 任务结构 | `GrayState_Detect` / `PID_control` / `IMU_read` / `Receive_data` / `Servo_Control` |

> ⚠️ **注意**：`版本说明_原始.md` 里写的符号表 `{0,+1,+1,-1,-1}` / `{0,-1,-1,-1,+1}` **和快照里的实际代码不一致** —— 以代码为准，两版都是 `{-1,+1,-1,+1}` / `{+1,-1,-1,-1}`。

---

## 三、v1.0.0 里那些"效果很好"的逻辑，具体是什么

如果想把这套策略搬到新板，下面是**可以直接照抄的算法部分**（硬件无关）。

### 3.1 6 种支路图样（v1.0.0 启用，当前注释掉了）

`comp_grayscale.c` 的 `Gray_Omega()` 开头：

```c
/* 10010 (0x12) ┐
   10110 (0x16) ├── 左支路 → 左转
   10111 (0x17) ┘
   01001 (0x09) ┐
   01101 (0x0D) ├── 右支路 → 右转
   11101 (0x1D) ┘ */
if (Gray == 0x12 || Gray == 0x16 || Gray == 0x17) {
    last_error = 0.0f;              /* 不参与 D 项，避免下一拍假脉冲 */
    return -(GRAY_KP * 3.0f);       /* = -2.25 */
}
if (Gray == 0x09 || Gray == 0x0D || Gray == 0x1D) {
    last_error = 0.0f;
    return +(GRAY_KP * 3.0f);       /* = +2.25 */
}
```

**这 6 个图样是"一侧 3 个探头全亮、另一侧全灭"** —— 典型的分支路口/环岛入口。直接给 ±2.25 的强转，比加权平均（最大 ±3 但会被 `active_count` 摊薄）干脆得多。

**当前版本为什么注释掉**：实测旧板数据里 `0x14`（10100）出现 0 次、`0x1C` 从没出现，怀疑这几个图样在实车上不成立 —— 但**新板赛道可能不一样**，值得重新验证。

### 3.2 `turn_on` 转向执行器（当前已删）

```c
if ((turn_cnt > TURN_MIN_TICKS && state == Middle) || turn_cnt >= TURN_MAX_TICKS) {
    turn_on = 0;
    omega   = 0.0f;
    vx      = 0.1f;
} else {
    omega = 2.0f * turn_dir;    /* 强转 */
    vx    = -0.5f;              /* 倒着退，配合转向 */
    vy    = omega * K_Y;
}
```

- `turn_dir` 由 `yaw_raw - yaw_angle` 的符号决定（要转回全黑前记录的方向）
- `TURN_MIN_TICKS 20`（100 ms 最短），`TURN_MAX_TICKS 600`（3 s 兜底）
- **关键**：`omega = 2.0` 比 `search` 起步的 1.2 还猛，所以 3 s 内能转 340°

**当前版本为什么删掉**：改成 `search_hint` / `search_force` 把方向交给 `search`，逻辑更少。但代价是**转向力度变弱**（`SEARCH_OMEGA_MIN` 从 1.2 降到 0.5）。

### 3.3 路口保持（`junction_hold`）

```c
if (Gray == 0x14 || Gray == 0x05) {   /* 最外路 */
    junction_hold = 1;                /* 保持上一拍输出 */
}
if (Gray == 0x04 || Gray == 0x15) {   /* 回到中线 */
    junction_hold = 0;
}
```

**当前版本用 IMU 环岛判定替代了这条路**（现在那段是死代码）。

---

## 四、怎么用这个目录

### 场景 A：只想参照算法（最常见）

直接看 `v1.0.0-good-follow-20261206/Core/Src/` 里的这几个文件：

| 文件 | 看什么 |
|---|---|
| `comp_grayscale.c` | `Gray_Omega()` 的 6 图样、加权平均 |
| `freertos.c` | `GrayState_Detect()` 的状态机、`turn_on` 执行器、`search` |
| `bsp_motor.c` | 单边 PWM 的死区补偿（`MIN_DUTY_SLOW/FAST` 为什么不对称）|
| `comp_chassis.c` | 底盘解算（公式和新板一样，只是 `L_X/L_Y` 不同）|

### 场景 B：想整体回退到旧板跑

**注意：不能只覆盖源码。** 新板代码里有 SysTick 时基、双路 PWM、UART4/5 等旧板没有的东西，而旧版 `CMakeLists.txt` 依赖 `stm32f1xx_hal_timebase_tim.c`（新板已从构建里移除）。

正确做法：

```powershell
# 1. 先备份当前
Copy-Item D:\STM32_project\CarrotCup\Core -Recurse D:\STM32_project\_backup_新板_$(Get-Date -f yyyyMMdd_HHmm)

# 2. 覆盖 Core + ioc + CMakeLists
Copy-Item legacy\v1.0.0-good-follow-20261206\Core\* D:\STM32_project\CarrotCup\Core\ -Recurse -Force
Copy-Item legacy\v1.0.0-good-follow-20261206\CarrotCup.ioc D:\STM32_project\CarrotCup\ -Force
Copy-Item legacy\v1.0.0-good-follow-20261206\CMakeLists.txt D:\STM32_project\CarrotCup\ -Force

# 3. 重新配置 CMake（因为构建文件列表变了：要加回 stm32f1xx_hal_timebase_tim.c）
cmake -S D:\STM32_project\CarrotCup -B D:\STM32_project\CarrotCup\build\Debug
D:/CLion 2026.2.1/bin/ninja/win/x64/ninja.exe -C D:\STM32_project\CarrotCup\build\Debug
```

**第 3 步容易被忘**：旧版构建需要 `stm32f1xx_hal_timebase_tim.c`，而主目录的 `cmake/stm32cubemx/CMakeLists.txt` 里那行**已经被注释掉了**（换 SysTick 时改的）。要么恢复那行，要么用旧版自带的 `CMakeLists.txt` 覆盖。

### 场景 C：让 AI 帮你移植到新板

把下面这段直接丢给 AI：

```
这是同一个循迹小车的两个版本：
- legacy/v1.0.0-good-follow-20261206/  旧板，循迹效果实测很好
- Core/ （主目录）                      新板，硬件已适配但循迹效果待验证

任务：把旧版里"效果好"的控制策略移植到新版，但【不要动新版已经适配好的硬件层】。

必须保留新版的（硬件相关，不要回退）：
- bsp_motor.c 的双路 PWM 实现（Motor_Out / Motor_PwmWrite）
- bsp_encoder.c 的定时器映射（TIM1/TIM3/TIM5/TIM4）
- tim.c / usart.c / gpio.c / spi.c 的全部引脚配置
- main.c 的初始化顺序（PA3/PA4 片选必须最前）
- SysTick 时基（stm32f1xx_it.c 的 SysTick_Handler）

要移植的（控制算法，硬件无关）：
1. comp_grayscale.c 里那 6 个支路图样分支（0x12/0x16/0x17 → -2.25，0x09/0x0D/0x1D → +2.25）
2. freertos.c 里的 turn_on 执行器（omega = 2.0 * turn_dir，TURN_MIN_TICKS 20 / TURN_MAX_TICKS 600）
3. SEARCH_OMEGA_MIN 从 0.5 改回 1.2
4. 路口保持 junction_hold（0x14/0x05 → 保持上一拍输出）

注意：新版有一个旧版没有的"两侧权重积分"（gray_bias），移植时要考虑它和上面 1/2 会不会打架。
先给出差异分析，再给具体的 diff，不要直接改文件。
```

---

## 五、不能直接覆盖的原因（给 AI 的硬约束）

| # | 原因 | 后果 |
|---|---|---|
| 1 | 旧版 `motor` 用 `HAL_GPIO_WritePin(...DIR...)` 写 DIR 引脚，新版这些引脚**已经不存在**（PA15/PB3 现在是 TIM2 PWM 通道）| 编译过，但电机不转 |
| 2 | 旧版 `Encoder_Init` 里 `HAL_TIM_Encoder_Start(&htim8)`，新版 TIM8 是 **PWM** | `HAL_TIM_Encoder_Start` 会改 `SMCR.SMS`，**直接破坏 M1/M2 的 PWM** |
| 3 | 旧版构建需要 `stm32f1xx_hal_timebase_tim.c`，新版已从 CMake 移除 | 链接期 `HAL_InitTick` 冲突或重复定义 |
| 4 | 旧版灰度引脚 `PB1/PB0/PC5/PC4/PA4`，新版 `PB2/PB1/PB0/PC5/PC4` | 全部读错，`Gray` 值整体偏移，状态机乱跳 |
| 5 | 旧版 BMI088 CS 在 `PC0/PC1`，新版在 `PA4/PA3` | IMU 读不到 ID，`yaw` 恒为 0 |
| 6 | 旧版遥控在 USART2，新版在 UART5 | 遥控失效 |

---

## 六、版本对照速查

| | v1.0.0 旧板 | v2.0.0 新板（当前） |
|---|---|---|
| 快照目录 | `_GOOD_20261206_1602_循迹简化版` | 主目录 |
| FLASH / RAM | 45928 B / 15624 B | 47260 B / 15760 B |
| 用户评价 | **"效果很理想"** | 待验证 |
| 电机 | 单边 PWM | 双路 PWM |
| 循迹控制 | PD + 6图样 + turn_on | P+I（权重积分）+ search |
| 环岛 | 6图样 + junction_hold | IMU 判定（已成死代码）+ 权重积分 |
| 编译 | 需要 `timebase_tim.c`（TIM4 时基）| SysTick 时基 |

---

## 七、其他历史备份（不在仓库里）

这些在 `D:\STM32_project\` 下，**没有入库**（只是本地快照）：

| 目录 | 说明 |
|---|---|
| `_backup_90deg_20261206_1459` | 90° 旋转版（另一套符号表），含 `实测结论.md` |
| `_backup_allflip_20261206_1513` | 全翻转版 |
| `_probe_early_20261207_1136` | 试探逻辑早期版本（FLASH 46480），含 ELF/HEX |
| `_before_systick_timebase_20261207_1712` | 换 SysTick 时基前的快照 |

需要入库的话单独说，不要一股脑塞进来。
