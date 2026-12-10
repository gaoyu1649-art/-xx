# 萝卜杯电控
这是萝卜杯的电控组的代码同步（憨酱）

## 构建和验证

用 CLion 打开仓库根目录，选择 Debug 配置。在 ARM GCC、CMake 和 OpenOCD 可用时，构建目标为 `CarrotCup`，通过 `flash-stlink` 烧录。Debug 固件位于 `build/Debug`。

遥控 K3 切换行驶，K4 切换机械臂，K8 切换循迹，K6 停车。在机械臂模式按 K5，升降停止在当前高度，夹爪回到上电读取的位置（上电查询失败时用 P1500），龙门架放倒。回位结束后，仍被拨住的轴需要回中一次。K6 或失联会中止回位。K1 在停车模式扫描舵机。

行驶时的数据记录只写板载 RAM。停车冻结后保持供电，用 `tools/read_drive_log.ps1 -Output drive-log.csv` 通过 ST-Link 导出。
