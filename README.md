> 遥控部分（Remote_Control.c/h、UART5 收帧、rc_diag）的变量名已改成拼音；对照表见 [docs/分工说明.md](docs/分工说明.md)。

# 萝卜杯电控（CarrotCup）

> 分支：`q1hang-vision-simple`（2026-12-21）· 主控 STM32F103RCT6 · FreeRTOS(CMSIS-RTOS2) · HAL · CMake+Ninja · arm-none-eabi-gcc

## 一、现在这版是什么

- **自动流程 = 原来的 phase0 → phase1 → phase2**（`model` / `system` / `phase` / `motion`）。
  `comp_mission.*` 已删除，**没有 mission 状态机、没有看门狗**；只保留了“视觉握手”这一层门控。
- **视觉全部在 `usart_user.c`**：UART4 收帧 → 5 槽数字窗 → 选路线 → S/N 握手 → 灯色。
  联调细节见 [docs/视觉联调.md](docs/视觉联调.md)。
- 放物：`final_check → arm_place_request → motion=None, system=Inactive` 车停；
  **不等舵机回执**。按循迹键退出（会发 N 让相机回到数字识别）。
- 环岛：净转角 ≥240° 且净航向 ≥352°（同号）+ 直道 0.3 s 清零；`rb_done` 全程只一次；
  出环 `rb_flip` 150 拍直行 → 之后 |Δyaw| 90°±15° 连续 4 拍在线 → 才开灯色。
- 灯色：红/黄 'e' 单帧停（一轮只停一次 `red_stop_consumed`）→ 满 7 s 兜底；
  绿灯 'r' 两帧（间隔 ≤1500 ms）提前放行。
- LED：`led_show.c`（任务 `LED`，PB15 灯带，K2/VR2 开/关）。

## 二、源码地图（Core/Src）

| 文件 | 干什么 |
|---|---|
| `freertos.c` | 5 个任务 + 自动状态机（Chassis_control / PID_control / Receive_data / IMU_read / Servo_Control），LED 任务也在这起 |
| `usart_user.c/.h` | **视觉**：UART4 RX DMA、组帧、数字窗、握手、灯色、绿灯确认（顶部有函数地图注释）；**遥控收帧** UART5 也在这 |
| `Remote_Control.c/.h` | 遥控协议解析、按键、摇杆曲线、K3/K8 进循迹（调视觉握手） |
| `comp_servo.c/.h` | 机械臂三轴动作（龙门 / 升降 / 夹爪） |
| `bsp_servo.c/.h` | 总线舵机 USART2 半双工协议 |
| `comp_imu.c` / `bsp_imu.c` | 陀螺零偏校准 + yaw 积分；BMI088 SPI 读写 |
| `comp_grayscale.c` / `bsp_grayscale.c` | 灰度循迹判定 / 读 IO |
| `comp_chassis.c` | 麦轮解算 |
| `comp_PID.c/.h` | PID |
| `comp_state.c/.h` | 全局状态（model / system / phase / motion / finish_locked …） |
| `led_show.c/.h` | 灯带 |
| `main.c gpio.c tim.c usart.c adc.c spi.c dma.c stm32f1xx_it.c` | CubeMX 生成（**USART1 的初始化和 MSP 已手工删掉，新板不用 USART1**） |

## 三、任务

| 任务 | 函数 | 栈 | 优先级 | 周期 |
|---|---|---|---|---|
| Chassis | `Chassis_control` | 1024 B | Realtime6 | 5 ms |
| PID | `PID_control` | 1024 B | Realtime7 | 5 ms |
| USART_RX | `Receive_data` | 1024 B | High7 | 2 ms（RC_Judge + USART_Vision_Service + StartDMA）|
| IMU | `IMU_read` | 1024 B | Normal | 5 ms |
| Servo | `Servo_Control` | 2048 B | Normal | 15 ms |
| LED | `LedShow_Task` | 1024 B（静态栈）| Low | — |

## 四、硬件映射

| 外设 | 引脚 | 说明 |
|---|---|---|
| TIM1 | PA8 / PA9 | 编码器 M1 |
| TIM2 | PA15 / PB3 / PB10 / PB11 | PWM M4 / M3（全重映射）|
| TIM3 | PB4 / PB5 | 编码器 M2（部分重映射）|
| TIM4 | PB6 / PB7 | 编码器 M4 |
| TIM5 | PA0 / PA1 | 编码器 M3 |
| TIM8 | PC6..PC9 | PWM M2 / M1 |
| UART4 | PC10 / PC11 | 视觉 + DMA2_Ch3 |
| UART5 | PC12 / PD2 | 遥控接收 |
| USART2 | PA2（PA3 释放）| 舵机半双工总线 |
| SPI1 | PA5 / PA6 / PA7 | BMI088 |
| IMU CS | PA4 / PA3 | CSB1 / CSB2 |
| 灰度 | PB2 / PB1 / PB0 / PC5 / PC4 | S1..S5 → bit4..bit0 |

## 五、编译 / 烧写

```powershell
# 编译
D:/CLion 2026.2.1/bin/ninja/win/x64/ninja.exe -C D:\STM32_project\CarrotCup\build\Debug

# 烧写（先确认没有别的 openocd 占着 ST-Link）
D:\stm32CubeMX\openocd-20260302\OpenOCD-20260302-0.12.0\bin\openocd.exe `
  -f interface/stlink.cfg -c "transport select swd" -c "adapter speed 480" `
  -f target/stm32f1x.cfg `
  -c "init; reset halt; sleep 200; flash write_image erase D:/STM32_project/CarrotCup/build/Debug/CarrotCup.elf; verify_image D:/STM32_project/CarrotCup/build/Debug/CarrotCup.elf; reset run; shutdown"
```

| 配置 | RAM | FLASH |
|---|---|---|
| Debug | 28896 B (58.79%) | 65932 B (25.15%) |
| Release | 28880 B (58.76%) | 40304 B (15.37%) |

## 六、调试变量（ST-Link 可看）

- 视觉：`vision_stage`（0 IDLE / 1 STARTING / 2 RUNNING）、`vision_route`（n/w/h）、`vision_light`（e/r/0）、`vision_light_enabled`
- `vision_start.key_ms`（本次按键时刻，Service 的 1s 超时起点）
- `vision_stats`：只剩 3 个控制计数 —— `ready_last_ms` / `ack_count` / `green`
- `rc_diag`：只剩 `led_max_gap_ms` / `led_dma_errors` / `led_skips`
- `phase` / `model` / `system` / `motion` / `finish_locked`（`comp_state.h`）

> 其余视觉/遥控诊断计数已删（2026-12-21），排查失败原因主要靠以上状态量。

## 七、别再踩的坑

- **`MX_FREERTOS_Init()` 里不能调 `osDelay()` 类函数**（此时调度器没跑，会 HardFault）。舵机初始化放在任务里。
- `HAL_IncTick()` 必须在 `SysTick_Handler` 里无条件调用；`xPortSysTickHandler()` 要先判断调度器已启动。
- PB3 / PB4 / PA15 默认 JTAG → `__HAL_AFIO_REMAP_SWJ_NOJTAG()` 在 `stm32f1xx_hal_msp.c`，别删。
- TIM1 / TIM8 是高级定时器，必须 `HAL_TIM_PWM_Start()` 才会开 MOE（只 Base_Start 没波形）。
- 灰度是开漏 → GPIO 必须 `GPIO_PULLUP`。
- PB2 = BOOT1：进 ISP 烧录（BOOT0=1）前先拔灰度。
- PB6 = TIM4 编码器 M4 输入；**不要再启用 USART1**（它的初始化和 MSP 已经删了）。
- `Copy-Item` 会保留时间戳 → ninja 会复用旧 .obj，恢复文件后要 `ninja -t clean`。
- 链接器有 `-ffunction-sections --gc-sections`：没人调的函数等于不存在。

更多：见 [开发记录.md](开发记录.md)。