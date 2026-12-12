# CarrotCup 电控整合重构 · 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use `subagent-driven-development` (recommended) or `executing-plans` to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把 STM32 电控工程收敛到「一个事实只有一处、死代码清零、命名统一、每层职责清晰」的状态，全过程中任何时候都能编译、能烧录。

**Architecture:** 保持现有三层（`bsp_*` 裸驱动 / `comp_*` 元件逻辑 / `Remote_Control` 通信），只做减法与合并：删死代码 → 拆掉多余的包装层 → 合并重复状态 → 统一命名。**不新增模块，不重写已能工作的逻辑。**

**Tech Stack:** STM32F103RCT6 / HAL / FreeRTOS(CMSIS-RTOS2) / CMake+Ninja / arm-none-eabi-gcc / OpenOCD + ST-Link

**Spec:** `开发记录.md`（本项目无独立设计文档，需求与决策历史都在里面）+ `README.md`（当前架构与已知问题）

---

## 推进原则

1. **一次只动一件事。** 一个 commit 只解决一个表里的问题，出问题能立刻二分定位。
2. **每一步结束必须能编译。** Debug + Release 都要零错误零警告，否则不许进下一步。
3. **动行为的那一步必须实车验证。** 本项目没有自动化测试，"测试"就是：编译通过 → 烧录 → Live Watch 读指定变量 → 手动操作观察。
4. **先删只读的，再动有行为的。** 死代码、死字段、死参数排在前面，包装层、状态合并排在后面。
5. **验证失败的改动直接回滚，不要在现场调。** 先回到上一个能编译的 commit 再说。

## 本项目的「测试」怎么写

没有测试框架，每个任务的验证步骤统一成三种：

| 类型 | 命令 / 动作 | 通过标准 |
|---|---|---|
| **编译** | `D:/CLion 2026.2.1/bin/ninja/win/x64/ninja.exe -C build/Debug`（Release 同理） | `error:` 0 条、`warning:` 0 条 |
| **烧录** | `openocd -f interface/stlink.cfg -c "transport select swd" -c "adapter speed 480" -f target/stm32f1x.cfg -c "init" -c "reset halt" -c "flash write_image erase build/Debug/CarrotCup.elf" -c "reset run" -c "shutdown"` | `wrote NNNNN bytes` |
| **运行时** | OpenOCD `halt` + `mdw`/`mdb` 读变量 | 见各任务列出的期望值 |

---

## Global Constraints

- 目标板：STM32F103RCT6，48 KB RAM / 256 KB FLASH。当前 Debug 占用 **20696 B / 50576 B**，任何任务不许让 RAM 涨超过 512 B。
- 构建必须同时通过 **Debug 和 Release**，且 **零警告**（现有基线就是零警告，不许退化）。
- 不允许新增第三方依赖。
- 编译产物 `build/`、`cmake-build-*` 已在 `.gitignore`，不许提交。
- 所有用户可调参数留在 `comp_servo.c` / `Remote_Control.h` 的常量区，不许散进函数体。
- 注释用中文，保留现有的「⚠️ 陷阱说明」风格 —— 那些是踩坑记录，是这份代码最有价值的部分。

## Review Focus

以下几类问题在重构中最容易被漏掉，且一旦漏掉就是实车故障：

1. **删掉「只定义未使用」的枚举值，但那个值其实是某个 switch 的 case 标签** —— 编译器不会报错（`case` 引用算使用），但用「只出现 1 次」的规则筛会有误报，删之前必须确认它没在 `switch` 里当过标签。
2. **`g_rc_status.stick` 的读取丢掉临界区** —— 摇杆是 10 字节非原子数据，跨任务读会撕裂，表现是机械臂偶发跳一帧，很难复现。
3. **`Arm_RefreshStick()` 被挪进 `if (system == Arm_Control)` 里面** —— 切模式的第一拍会用到上一拍的旧值，表现是刚切过去舵机抖一下。
4. **删 `Radio_Read()` 后把 `g_rc_status.connected` 的判定也一起删了** —— 丢线时升降（定时模式）会一直转，而这块板子没有急停键。
5. **`MX_FREERTOS_Init()` 里又出现任何会 `osDelay` 的调用** —— 这个 CMSIS 版本的 `osDelay` 没有调度器状态检查，`pxCurrentTCB` 为 NULL 时直接 HardFault，整个 MCU 上电 20 ms 就死。

---

## Task 0: 恢复可编译基线（阻塞项）

当前工作区有半成品改名：`.h` 已把 `RcStick`→`RC_Stick`、`ServoJg`→`Servo_t`，`.c` 没跟上，**编译不过**。这一步不完成，后面什么都做不了。

**Files:**
- Modify: `Core/Src/comp_servo.c:89`（`ServoJg` → `Servo_t`）
- Modify: `Core/Src/comp_servo.c:139`（`(ServoJg){` → `(Servo_t){`）
- Modify: `Core/Src/comp_servo.c:101`（`RcStick arm_stick;` → `RC_Stick arm_stick;`）
- Modify: `Core/Src/Remote_Control.c:135`（`RcStick s;` → `RC_Stick s;`）
- Modify: `Core/Inc/Remote_Control.h:7`（注释里的 `RcStick` → `RC_Stick`）
- Modify: `Core/Inc/comp_state.h:37-40`（匿名枚举，见 Step 3）

**Interfaces:**
- Produces: 一个 Debug/Release 都能零警告编译通过的工作树。后续所有任务都假设从这个状态开始。

- [ ] **Step 1: 完成 4 处类型名替换**

```c
/* comp_servo.c:89 */
- volatile ServoJg g_arm_state[SERVO_AXIS_COUNT];
+ volatile Servo_t g_arm_state[SERVO_AXIS_COUNT];

/* comp_servo.c:139 */
- g_arm_state[i] = (ServoJg){
+ g_arm_state[i] = (Servo_t){

/* comp_servo.c:101 */
- static RcStick arm_stick;
+ static RC_Stick arm_stick;

/* Remote_Control.c:135 */
- RcStick s;
+ RC_Stick s;
```

- [ ] **Step 2: 编译验证**

Run: `ninja -C build/Debug` 和 `ninja -C build/Release`
Expected: 两边都是 `error:` 0 条、`warning:` 0 条

- [ ] **Step 3: 处理 `comp_state.h` 的匿名枚举**

```c
/* comp_state.h:37 —— typedef 没有给类型名，永远无法声明变量；且 connected == 0 进了全局命名空间 */
typedef enum {
    connected,
    disconnected,
};
```

决定：**整段删除**。理由：全工程搜 `disconnected` 只有它自己那一行，功能上零引用；`connected` 作为枚举常量值为 0，任何人写 `if (connected)` 都会静默恒假。

```c
- typedef enum {
-     connected,
-     disconnected,
- };
```

- [ ] **Step 4: 编译 + 烧录验证**

Run: `ninja -C build/Debug`，然后烧录
Expected: 编译零警告；烧录后 `halt` 读 `0xE000ED28`（CFSR）== `0x00000000`

- [ ] **Step 5: 提交**

```bash
git add Core/Src/comp_servo.c Core/Src/Remote_Control.c Core/Inc/Remote_Control.h Core/Inc/comp_state.h
git commit -m "refactor: 完成 RC_Stick / Servo_t 改名，删除 comp_state.h 的匿名枚举"
```

---

## Task 1: 删死代码（零行为风险）

全工程扫描结果：**12 个状态码只有定义没有使用**，**`g_servo_params` 5 个字段有 4 个零访问**，**`Servo_t.torque` 零访问**。

**Files:**
- Modify: `Core/Inc/comp_servo.h:39-55`（状态码 enum）
- Modify: `Core/Inc/comp_servo.h:27-36`（`Servo_t` 去掉 `torque`）
- Modify: `Core/Src/comp_servo.c:48-54`（`g_servo_params` 结构体与初始化表）
- Modify: `Core/Src/Remote_Control.c:4`（删无用 include）

**Interfaces:**
- Produces: `comp_servo.h` 里状态码只剩 `SERVO_ERR_INIT / SERVO_ERR_POSITION / SERVO_OK`；`g_servo_params` 只剩 `servo_id` 一个字段。

- [ ] **Step 1: 确认 12 个死状态码没在 `switch` 里当过标签**

Run: `grep -n "case SERVO_" Core/Src/*.c`
Expected: 无输出（本项目没有用 `SERVO_*` 做 switch 标签）

- [ ] **Step 2: 删 12 个死状态码**

保留 `SERVO_ERR_INIT`(3 次)、`SERVO_ERR_POSITION`(3 次)、`SERVO_OK`(4 次)，删除其余：

```c
enum {
    SERVO_ERR_INIT,
    /* SERVO_ERR_ID_DUP 删 */
    /* SERVO_ERR_MODE 删 */
    SERVO_ERR_POSITION,
    /* SERVO_ERR_PARAM / OUT_OF_RANGE / NOT_READY / STATE_MOVING 删 */
    /* SERVO_ERR_SEND / FEEDBACK / ABORT 删 */
    SERVO_OK,
    /* SERVO_ERR_TORQUE / STOP_FAIL / LOW_VOLTAGE 删 */
};
```

- [ ] **Step 3: 删 `Servo_t.torque` 和 `g_servo_params` 的 4 个死字段**

```c
/* comp_servo.h */
 typedef struct {
     int servo_id;
     int status;
     int mode;
     int pos_now;
     int pos_target;
     int pos_done;
     int pos_prev;
-    int torque;      /* 扭矩相关（预留）*/
 } Servo_t;
```

```c
/* ServoPz 定义在 bsp_servo.h，这里只改初始化表 */
 typedef struct {
     int servo_id;
-    int mode;
-    int pos_min;
-    int pos_max;
-    int step_deg;
 } ServoPz;

/* 初始化表同步缩减 */
- [SERVO_CLAMP]  = { 2, 0, 1000, 2200, 10 },
+ [SERVO_CLAMP]  = { 2 },
```

> ⚠️ `Servo_t.mode` **不是**死字段（3 + 1 次访问），保留。`g_servo_params.mode` 才是死的（那是初始化用的那个 mode，已由 `Arm_Init` 里的 `boot[]` 表接管）。

- [ ] **Step 4: 删 `Remote_Control.c` 的无用 include**

```c
- #include "usart_user.h"          /* 无（仅保留头依赖，实际未用）*/
```

- [ ] **Step 5: 编译 + 体积对比**

Run: `ninja -C build/Debug`、`ninja -C build/Release`
Expected: 零警告；Debug FLASH 应从 50576 B 降到 **≤ 50300 B**（状态码和参数表都是常量数据）

- [ ] **Step 6: 烧录验证行为未变**

烧录后 `halt`，读 `g_arm_state` 三轴：
```
mdw <g_arm_state> 24
```
Expected: CLAMP `id=2 status=11 pos_now≈1000~2200`、GANTRY `id=0 status=11 pos_now≈1500`、LIFT `id=1 pos_target=1600`

- [ ] **Step 7: 提交**

```bash
git add Core/Inc/comp_servo.h Core/Src/comp_servo.c Core/Src/Remote_Control.c
git commit -m "refactor: 删除 12 个未使用状态码、Servo_t.torque、g_servo_params 的 4 个死字段"
```

---

## Task 2: 拆掉 `CarControl` 包装层

`CarControl` 的 8 个字段里只有 3 个被读（`mode`/`stick`/`connected`），其余 5 个是死的或硬编码。`CarMode` 枚举 4 个值只有 `CAR_ARM` 真正参与比较。这层包装除了提供临界区快照，没有别的价值。

**Files:**
- Modify: `Core/Src/freertos.c:678-680`
- Modify: `Core/Src/comp_servo.c:214-219`（`Arm_RefreshStick`）
- Delete: `Core/Src/Remote_Control.c:10-19`（`rc_system_to_car_mode`）、`390-404`（`Radio_Read`）
- Modify: `Core/Inc/Remote_Control.h:126-132`（删 `Radio_Read` 声明）
- Modify: `Core/Inc/car_control.h`（删 `CarMode`、`CarControl`）

**Interfaces:**
- Consumes: `extern volatile System_t system;`（`comp_state.h`）、`extern volatile Remote_Status g_rc_status;`（`Remote_Control.h`）
- Produces: `Arm_RefreshStick()` 内部自带临界区；`car_control.h` 只剩 `RC_Stick` + `RC_KEY_*`。

- [ ] **Step 1: 改 `freertos.c` 的门禁**

```c
     /* ---- ⑥ 摇杆手动控制 ---- */
     Arm_RefreshStick();                /* 本拍摇杆快照（只读一次）*/
-    CarControl c = Radio_Read();
-    if (c.mode == CAR_ARM && c.connected) {
+    if (system == Arm_Control && g_rc_status.connected) {
       Arm_Gantry();
       Arm_Clamp();
       Arm_Lift();
     }
```

- [ ] **Step 2: 给 `Arm_RefreshStick()` 加临界区**

```c
 void Arm_RefreshStick(void)
 {
-    arm_stick = Radio_Read().stick;
+    /* g_rc_status.stick 由 Receive_data 任务写、本任务读，10 字节不是原子操作，
+       拷进本任务的副本时进一次临界区，防止拿到"半新半旧"的摇杆值。 */
+    taskENTER_CRITICAL();
+    arm_stick = g_rc_status.stick;
+    taskEXIT_CRITICAL();
 }
```

`comp_servo.c` 已经 include 了 `cmsis_os.h`（和 `Remote_Control.c` 用的是同一个头），**不需要新增 include**。

- [ ] **Step 3: 删 `Remote_Control.c` 的两个函数**

删 `rc_system_to_car_mode()`（第 10-19 行）和 `Radio_Read()`（第 390-404 行）。`previous_keys` 保留 —— `rc_handle_keys` 内部还在用它做按键消抖。

- [ ] **Step 4: 删 `car_control.h` 里的 `CarMode` 和 `CarControl`**

```c
 /* car_control.h 改完只剩这些 */
 typedef struct { int16_t x, y, w, s; uint8_t keys; } RC_Stick;

 #define RC_KEY_MODE    (1u << 0)
 #define RC_KEY_CLAMP   (1u << 1)
 #define RC_KEY_GANTRY  (1u << 2)
 #define RC_KEY_ARM     (1u << 3)
```

- [ ] **Step 5: 编译**

Run: `ninja -C build/Debug`、`ninja -C build/Release`
Expected: 零警告。若报 `CAR_ARM` 未定义，说明还有地方在用 → `grep -rn "CAR_" Core/` 找出来一并改

- [ ] **Step 6: 烧录 + 实车验证三件事**

| 操作 | 期望 |
|---|---|
| 按 bit3 进机械臂模式（`system` 读到 `3`）| 推左摇杆前后 → 龙门动；推左右 → 夹爪动；推右摇杆前后 → 升降转 |
| 按 bit3 回遥控模式（`system` 读到 `2`）| 推左摇杆 → 底盘动，机械臂不动 |
| **断电重连遥控器** | 升降立刻停（`Lift_Stop` 被调到），不会继续转 |

- [ ] **Step 7: 确认没把 `osDelay` 类调用带进 `MX_FREERTOS_Init()`**

Run: `grep -n "Arm_Init\|DelayMs\|osDelay" Core/Src/freertos.c | head -20`
Expected: `MX_FREERTOS_Init()` 函数体内（约 160~180 行）**只有** `Gray_Init / PID_Init / Motor_Init / Encoder_Init / Motor_Brake / osThreadNew`，没有任何 `Arm_Init` / `DelayMs` / `osDelay`。

> ⚠️ 这是本项目最致命的一个坑：CMSIS 的 `osDelay()` 不检查调度器状态，直接调 `vTaskDelay()`；调度器没启动时 `pxCurrentTCB == NULL` → `uxListRemove(NULL+4)` → HardFault，整个 MCU 上电 20 ms 后死。表现是"所有遥控功能都不起作用"。

- [ ] **Step 8: 提交**

```bash
git add Core/Src/freertos.c Core/Src/comp_servo.c Core/Src/Remote_Control.c Core/Inc/Remote_Control.h Core/Inc/car_control.h
git commit -m "refactor: 删除 CarControl/Radio_Read/CarMode 包装层，门禁直接用 system + g_rc_status"
```

---

## Task 3: 合并重复的目标位置状态

`comp_servo.c` 里同一个「目标位置」存了两份：`axis_cmd[]`（11 次访问）和 `g_arm_state[].pos_target`。两者在 `AngleAxisStep` 里每拍同步写一遍，没有理由分开。

**Files:**
- Modify: `Core/Src/comp_servo.c`（删 `axis_cmd[]`，全部改用 `g_arm_state[axis].pos_target`）

**Interfaces:**
- Produces: 目标位置的唯一事实源 = `g_arm_state[axis].pos_target`。

- [ ] **Step 1: 找出 `axis_cmd` 的 10 处访问**

已知分布（`Core/Src/comp_servo.c`）：

| 行 | 位置 | 处理 |
|---|---|---|
| 104 | 定义 `static int axis_cmd[...]` | 删 |
| 148 | `Arm_Init` 初始目标 | 改 `g_arm_state[i].pos_target` |
| 174 | `Arm_Init` 读回校准 | 改 `g_arm_state[i].pos_target` |
| 198, 202 | `Arm_MoveTo` 动作完成 | 改 `g_arm_state[axis].pos_target` |
| 242 | `AngleAxisStep` 累加 | 改 `g_arm_state[axis].pos_target += delta` |
| 247 | `Servo_RawMove` 实参 | 改 `g_arm_state[axis].pos_target` |
| 250~252 | 三处同步赋值 | 只剩 `pos_now` / `pos_done` 两处（`pos_target` 已经是它自己）|

- [ ] **Step 2: 逐处替换并按需删掉 `static int axis_cmd[...]`**

```c
- static int axis_cmd[SERVO_AXIS_COUNT] = { 1500, 1600, 1600 };
+ /* 目标位置统一存在 g_arm_state[].pos_target，不再单独维护一份 */
```

`Arm_Init()` 里原来的 `axis_cmd[i] = boot[i].pulse;` 改成 `g_arm_state[i].pos_target = boot[i].pulse;`。
注意 `g_arm_state[i]` 在那个位置已经被整体赋值过（`(Servo_t){...}`），要保持**赋值顺序** —— 先整体初始化，再写 `pos_target`。

- [ ] **Step 3: 编译**

Run: `ninja -C build/Debug`、`ninja -C build/Release`
Expected: 零警告

- [ ] **Step 4: 烧录 + 验证摇杆增量仍然正确**

进机械臂模式，推住左摇杆前后 1 秒，然后 `halt` 读 `g_arm_state`：
```
mdw <g_arm_state+32> 8      /* GANTRY 块 */
```
Expected: `pos_target` 与 `pos_now` 相等，且相对 1500 有明显变化（约 ±1500）

- [ ] **Step 5: 提交**

```bash
git add Core/Src/comp_servo.c
git commit -m "refactor: 合并 axis_cmd[] 与 g_arm_state[].pos_target，目标位置只留一处"
```

---

## Task 4: 定稿按键位映射（需硬件实测，可与 1~3 并行）

当前 `RC_KEY_*` 是 `bit0/1/2/3`，但实测 `keys_seen = 0x60`（bit5+bit6）—— 对不上，所以按键没反应。固件里已有 `g_rc_status.key_hist[16]` 记录 keys 的变化序列。

**Files:**
- Modify: `Core/Inc/car_control.h:24-27`

**Interfaces:**
- Consumes: `g_rc_status.key_hist[16]` 和 `g_rc_status.key_hist_n`
- Produces: 与实体遥控器一致的 `RC_KEY_*` 宏。

- [ ] **Step 1: 烧当前固件，按顺序按 4 个键**

按 遥控⇄循迹 → 夹爪 → 龙门 → 机械臂⇄遥控，每个按一下停 2 秒。

- [ ] **Step 2: 读 key_hist**

`halt` 后 `mdb <g_rc_status + 19> 16`（`key_hist` 起始偏移 19）
Expected: 形如 `00 A0 00 20 00 40 00 80 00 ...`，非零值就是真实键码

- [ ] **Step 3: 按实测结果改 `RC_KEY_*`**

- [ ] **Step 4: 编译 + 烧录 + 逐个按键验证**

Expected: 4 个键各自切换正确的模式/动作

- [ ] **Step 5: 提交**

```bash
git add Core/Inc/car_control.h
git commit -m "fix: 按实测 key_hist 修正 RC_KEY_* 按键位映射"
```

---

## Task 5: 修 `Servo_ReadMode()` 读回不稳定

实测：夹爪能读到 `mode=3`，龙门和升降恒为 `-1`。说明 `#NNNPMOD!` 查询有时收不到合法回复。它不影响动作（`Arm_MoveTo` 不检查 mode），但没法确认模式是否真的设成功。

**Files:**
- Modify: `Core/Src/bsp_servo.c`（`ServoBus_Query` / `bao_ok` / `du_m`）
- Modify: `Core/Src/comp_servo.c:Arm_Init`

**Interfaces:**
- Produces: `Servo_ReadMode()` 对三个轴都能返回 1~8；失败时返回 `-1` 并且 `g_arm_state[].status` 置 `SERVO_ERR_INIT`。

- [ ] **Step 1: 先确认舵机到底回什么**

在 `Servo_ReadMode()` 里临时把收到的原始字节存进一个全局数组（或用 `ck_hf` 已有缓冲），烧录后读出来看回复帧的**真实长度和内容**。

- [ ] **Step 2: 按真实回复改 `bao_ok()` 的解析**

如果是 `#000!`（4 字节）或 `#OK!`，`bao_ok` 现在的 `if(n<6) return false;` 会直接拒掉 —— 需要针对 `PMOD` 查询放行这种短回复并判定为「舵机不支持读模式」。

- [ ] **Step 3: `Arm_Init` 里对读不到的轴降级处理**

读不到 mode 时不要静默当 `-1`，把 `g_arm_state[i].status = SERVO_ERR_INIT`，让上层能看见。

- [ ] **Step 4: 编译 + 烧录 + 读三轴 mode**

Expected: `mdw <g_arm_state> 24` 三个块的 mode 字段为 `3 / 3 / 7`（或读到真实值）

- [ ] **Step 5: 提交**

```bash
git add Core/Src/bsp_servo.c Core/Src/comp_servo.c
git commit -m "fix: 兼容舵机对 PMOD 查询的短回复，Arm_Init 对读取失败降级标记"
```

---

## Task 6: 命名与文件收尾

**Files:**
- Rename: `Core/Src/comp_PID.c` → `comp_pid.c`、`Core/Inc/comp_PID.h` → `comp_pid.h`
- Modify: `CMakeLists.txt`（源文件列表）

**Interfaces:**
- Produces: 文件名全小写，与 `comp_servo` / `comp_state` 一致。

- [ ] **Step 1: 确认没有外部引用到大写文件名**

Run: `grep -rn 'comp_PID' Core/ CMakeLists.txt`
Expected: 只出现在 `#include` 和 CMake 列表里

- [ ] **Step 2: 改名 + 改 include + 改 CMakeLists**

> ⚠️ Windows 上 `git mv` 对只改大小写的文件名可能不生效，用两步：先 `git mv comp_PID.c comp_pid_tmp.c`，再 `git mv comp_pid_tmp.c comp_pid.c`。

- [ ] **Step 3: 清理构建缓存后全量重编**

```bash
ninja -C build/Debug -t clean && ninja -C build/Debug
```

> ⚠️ 必须 `-t clean` —— 上层的 CMake 会缓存旧文件名，不 clean 会链接到不存在的目标。

- [ ] **Step 4: 提交**

```bash
git add -A Core/ Compiler/ CMakeLists.txt
git commit -m "chore: comp_PID 改名 comp_pid，统一文件命名风格"
```

---

## Task 7: 全项实车验证 + 文档同步

**Files:**
- Modify: `README.md`（更新架构说明、已知问题、体积数字）
- Modify: `开发记录.md`（追加本次整合的记录）

- [ ] **Step 1: 按清单逐项实车验证**

| # | 项目 | 通过标准 |
|---|---|---|
| 1 | 上电 3 秒内三轴初始化 | 龙门到 1500、升降转 2 秒、夹爪到 1600 |
| 2 | 遥控在线 | `g_rc_status.frames` 持续增长 |
| 3 | 遥控模式推杆 | 底盘四轮按麦轮方向动 |
| 4 | 机械臂模式推杆 | 龙门/夹爪/升降各自响应，互不串轴 |
| 5 | 4 个按键 | 各自功能正确 |
| 6 | 遥控器断电 | 底盘停、升降停，30 秒内不失控 |
| 7 | 切循迹 | 龙门自动收起，灰度循迹启动 |
| 8 | 视觉发一帧 | `motion`/`phase` 按预期变化 |

- [ ] **Step 2: 更新 README 的体积数字和已知问题表**

- [ ] **Step 3: 在 `开发记录.md` 追加一节，记录本次整合的取舍**

- [ ] **Step 4: 提交 + 推送**

```bash
git add README.md 开发记录.md
git commit -m "docs: 同步重构后的架构说明与实车验证结果"
git push origin main
```

---

## 完成标准

全部任务打勾后，工程应满足：

- [ ] Debug + Release 零错误零警告
- [ ] `grep -c "SERVO_ERR_\|SERVO_STATE_"` 只剩 3 个状态码
- [ ] `grep -rn "CarControl\|Radio_Read\|CarMode\|axis_cmd\|torque"` 无输出
- [ ] 8 项实车验证全过
- [ ] README 的体积数字与最新构建一致
