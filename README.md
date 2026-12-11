# 萝卜杯电控

这是萝卜杯的电控组的代码同步（憨酱）

---

# ⚠️⚠️ 拉取前必读：这一版几乎是重构 ⚠️⚠️

**这一版不是增量修改，是几乎整体重构。请谨慎拉取。**

统计：**19 个文件大改、7 个删除、6 个全新文件**。函数名、文件名、数据流向全都动过，
**无法和旧分支按行合并**，冲突会多到没法逐个解决。

## 不要做的事

- ❌ 不要直接 `git merge main`
- ❌ 不要试图逐个解冲突（改动的粒度是"整个模块重写"）
- ❌ 不要 `git pull` 后直接在自己分支上跑（大概率编译不过）

## 建议的做法

1. 先把你在自己分支上的改动**提交或打 tag**（别丢东西）
2. 拉这一版到一个**新分支**上单独看
3. 需要你原来的功能，就**手动移植**到新的分层结构里
4. 有疑问先看 [开发记录.md](开发记录.md)，里面按时间记录了每次改动的动机和踩的坑

---

## 这一版做了什么

### 分层

按 **bsp（裸驱动） / comp（元件逻辑） / 应用** 三层重新组织，**去掉了中间那一堆"保护层"**：

```
Core/Src/
├── bsp_*.c        裸驱动：直接摸寄存器/HAL，不掺业务逻辑
│   ├── bsp_motor.c      电机 PWM（TIM2/TIM8）
│   ├── bsp_encoder.c    编码器（TIM1/3/4/5）
│   ├── bsp_grayscale.c  灰度传感器读 IO
│   ├── bsp_imu.c        BMI088 SPI 读写
│   └── bsp_servo.c      总线舵机 UART2 半双工收发 + 协议帧
│
├── comp_*.c       元件逻辑：用 bsp 拼出"一个功能部件"
│   ├── comp_state.c     状态机
│   ├── comp_PID.c       增量式 PID
│   ├── comp_chassis.c   麦轮解算
│   ├── comp_imu.c       陀螺零偏校准 + yaw 积分 + 环岛判定
│   ├── comp_grayscale.c 灰度巡线判定
│   └── comp_servo.c     机械臂三轴动作（龙门/升降/夹爪）
│
├── Remote_Control.c     遥控协议解析（UART5）+ 摇杆曲线
└── freertos.c           5 个任务
```

### 文件对照表

| 旧文件 | 现在 |
|---|---|
| `car_radio.c/h` | **删除** → `Remote_Control.c/h`（重写） |
| `rc_rx.c/h` | **删除** → 并入 `Remote_Control.c`；公开类型移到 `car_control.h` |
| `car_servo.c/h` | **删除** → 拆成 `bsp_servo.c/h`（总线协议）+ `comp_servo.c/h`（动作） |
| `car_control.c` | **删除** → 内容并入 `freertos.c` 的任务 |
| `car_control.h` | **保留**，改为只放 `RcStick` / `CarMode` / `CarControl` / `RC_KEY_*` |

### 遥控协议

UART5 @ 115200，单字节中断 → 环形缓冲 → 组帧：

```
AA 55 LEN CMD DATA[0..LEN-1] CRC8
                     poly 0x07，覆盖 LEN + CMD + DATA
```

`CMD = 0x01`、`LEN = 9`：4 个 int16 LE 轴值（±1000）+ 1 个按键字节。

### 摇杆曲线：三段式

`Remote_Control_AxisNorm()` 把 −1000~+1000 映射到 −1.0~+1.0：

| 段 | 原始值 | 特性 |
|---|---|---|
| 死区 | ≤ 110 | 严格 0 |
| 慢速段 | 110 ~ 300 | 斜率 = 中速段 ÷ `RC_SLOW_ATTEN`（1.5）→ 细调 |
| 中速段 | 300 ~ 600 | 斜率 = 原线性斜率 |
| 高速段 | 600 ~ 1000 | 大斜率，满杆正好 1.0 |

**底盘和机械臂共用这条曲线**，但机械臂额外乘一个独立增益 `ARM_NORM_GAIN`（当前 2.0），
所以调机械臂速度不会影响底盘手感。

### 任务

| 任务 | 栈 | 优先级 | 周期 |
|---|---|---|---|
| `Chassis_control` | 1024 B | Realtime6 | 5 ms |
| `PID_control` | 1024 B | Realtime7 | 5 ms |
| `Receive_data` | 1024 B | High7 | 2 ms |
| `IMU_read` | 1024 B | Normal | 5 ms |
| `Servo_Control` | 2048 B | Normal | 15 ms |

`Servo_Control` 上电先 `osDelay(350)` 再跑一次 `Arm_Init()`（约 2.5 秒：
设三轴工作模式 + 下发初始位置 + 读回校准）。

### 总线舵机

协议 `#NNNPppppTtttt!`（ID 3 位 / P 4 位 / T 4 位）。

| 轴 | ID | 模式 | 说明 |
|---|---|---|---|
| 龙门 | 000 | 3 = 180° | P1500 放开 ~ P2500 收起 |
| 升降 | 001 | 7 = 定时 | P1500 = 停，P1000~P2000 = 反转~正转（速度） |
| 夹爪 | 002 | 3 = 180° | P1000 放松 ~ P2200 加紧 |

**模式别名**：1/2 = 270°，3/4 = 180°，5/6 = 定圈，7/8 = 定时。
**T 的单位随模式变**：角度模式是 ms，定时模式是秒。
**`#NNNPMODx!`** 设模式，**`#NNNPRAD!`** 读位置（定时模式读不到绝对位置）。

> ⚠️ **软件限位已全部取消**（原来钳在 P500~2500）。目标由摇杆自由累加，
> 实际行程完全交给舵机模式和机械止档。固件只保证 P/T 是合法的 4 位数字。

---

## 已知问题

| 项 | 状态 |
|---|---|
| **按键位映射** | ⚠️ **未对上**。实测遥控器发的是 bit5/bit6，代码里判断的是 bit0/1/3/4，所以按键切模式大概率不响应。固件里有 `g_rc_status.keys_seen` 和 `key_hist[16]` 供排查 |
| **`Servo_ReadMode()`** | ⚠️ 龙门/升降经常返回 −1（夹爪能读到 3）。舵机可能不回 `PMOD` 查询，只回 `#OK!`。目前不阻塞动作，但无法确认模式是否设成功 |
| **无线环路** | 没装 IWDG（故意的）。**任何死循环都不会自动恢复** |
| **硬件实测** | 三轴方向、`Arm_Init` 的三个模式、P2500 会不会堵转，都还没在实车上完整验证 |

## 排查用的调试变量

```c
g_rc_status.frames      /* 累计好帧数（在涨 = 帧解析正常）*/
g_rc_status.errors      /* 累计错误数 */
g_rc_status.rx_bytes    /* 累计原始字节（0 = 一字节没收到）*/
g_rc_status.last_len    /* 上一个 CRC 通过帧的 LEN（应为 9）*/
g_rc_status.last_cmd    /* 上一个 CRC 通过帧的 CMD（应为 1）*/
g_rc_status.stick.keys  /* 当前按键字节 */
g_rc_status.keys_seen   /* 开机以来按过的所有位（按位或累积，永不丢）*/
g_rc_status.key_hist    /* keys 的变化序列，用来反推每个物理键对应哪一位 */
imu_ready               /* 1 = IMU 零偏校准完成 */
system                  /* 0=循迹 1=Inactive 2=遥控 3=机械臂 */
g_arm_state[3]          /* 三轴 {id,status,mode,pos_now,pos_target,pos_done,pos_prev,torque} */
```

## 踩过的坑（别再踩）

- **`MX_FREERTOS_Init()` 里绝对不能调 `Arm_Init()` 之类会 `osDelay` 的函数。**
  这个版本的 CMSIS `osDelay()` **没有调度器状态检查**，会直接调 `vTaskDelay()`；
  此时 `pxCurrentTCB == NULL` → `uxListRemove(NULL+4)` → HardFault，整个 MCU 在上电 20 ms 后就死。
  舵机初始化必须放在任务里。
- `DelayMs()` 已经加了保护：调度器没跑就用 `HAL_Delay()` 忙等。
- `Copy-Item` 会保留文件时间戳，ninja 会复用旧 `.obj` → 恢复文件后必须 `ninja -t clean`。
- 链接器会把没人调用的函数当死代码丢掉（`-ffunction-sections` + `--gc-sections`），
  所以"函数写好了但没调用"等价于"不存在"。

---

## 编译

```bash
cmake -S . -B build/Debug -G Ninja \
      -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
ninja -C build/Debug
```

| 配置 | RAM | FLASH |
|---|---|---|
| Debug | 20696 B (42.11%) | 50604 B (19.30%) |
| Release | 20680 B (42.07%) | 30856 B (11.77%) |
