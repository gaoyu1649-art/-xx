#ifndef SERVO_SWEEP_H
#define SERVO_SWEEP_H

/* ==================== 舵机开环发送测试（只发不收）====================
   用途：验证"MCU 能不能把指令送到舵机总线上、舵机会不会动"。
   不依赖任何回读、不依赖 FreeRTOS 任务，在调度器启动前同步执行。

   SERVO_SWEEP_TEST
     1 = 上电先跑扫描，扫完停在中位并死循环（不会继续启动整车固件）
     0 = 正常启动整车固件（测完改回 0 再烧）

   SERVO_SWEEP_ROUNDS
     扫描轮数；0 = 无限循环（只能复位或改宏重烧退出）

   SERVO_SWEEP_IDS
     逐只扫描的 ID。按交接包是 000/001/002；若实际是旧编号 4/3/2，改这里。
     注意：第一步的广播 #255P1500T1000! 对所有 ID 都生效，
     所以"广播能动、单只不动" = ID 对不上，"广播也不动" = 线/供电问题。
   ==================================================================== */

#define SERVO_SWEEP_TEST    1
#define SERVO_SWEEP_ROUNDS  3
#define SERVO_SWEEP_IDS     {0u, 1u, 2u}

void Servo_Sweep_Run(void);

#endif
