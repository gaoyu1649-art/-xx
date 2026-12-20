#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

/* AA 55 LEN CMD DATA[LEN] CRC8，CRC 覆盖 LEN 到 DATA。 */
#define RC_HDR0            0xAAu
#define RC_HDR1            0x55u

#define RC_CMD_STICK       0x01u    /* 摇杆数据（参与控制）*/
#define RC_CMD_KEY         0x02u    /* 按键数据（参与控制）*/
#define RC_CMD_MODE        0x03u    /* 遥控器模式（仅保活）*/
#define RC_CMD_HEARTBEAT   0x10u    /* 心跳（仅保活）*/
#define RC_CMD_DEBUG       0x20u    /* 调试负载（仅保活）*/

#define RC_DATA_LEN        9u       /* 原协议数据长度 */
#define RC_KEY_SHORT_LEN   1u       /* RC_Remote 的 Rc_Lora_SendKey */

#define RC_MAX_DATA        RC_DATA_LEN
#define RC_FRAME_MAX       (5u + RC_MAX_DATA)
#define RC_CRC_POLY        0x07u

#define RC_AXIS_MIN        (-1000)
#define RC_AXIS_MAX        (1000)

#define RC_KEY_TRACK_BLUE  (1u << 0)   /* K3：蓝方循迹 */
#define RC_KEY_CLAMP       (1u << 1)   /* bit1：夹爪 加紧(2200) ⇄ 放松(1000) */
#define RC_KEY_GANTRY      (1u << 2)   /* K5：龙门 收起(2500) ⇄ 放开(1500) */
#define RC_KEY_ARM         (1u << 3)   /* bit3：机械臂模式 ⇄ 遥控 */
#define RC_KEY_TRACK_RED   (1u << 4)   /* K8：红方循迹 */
#define RC_KEY_RGB_TOGGLE  (1u << 6)   /* K2/VR2：右摇杆按压，RGB 灯带 开 ⇄ 关 */

#define RC_LINK_TIMEOUT_MS  350u     /* 无有效帧超过该时间 → 判丢线 */

#define RC_DEADZONE         110      /* 摇杆死区 */

#define RC_VX_MAX           0.30f    /* 满杆前后（取反前）*/
#define RC_VY_MAX           0.15f    /* 满杆平移（取反前）*/
#define RC_W_MAX            1.20f    /* 满杆转向（取反后）*/

#define RC_STAGE1_END       300      /* 低速段终点（摇杆原始值 110~300）*/
#define RC_STAGE2_END       600      /* 中速段终点（摇杆原始值 300~600）*/
                                     /* 600~1000 为高速段 */

#define RC_SLOW_ATTEN       1.5f     /* 低速段斜率 = 中速段 / 这个值（越大越细）*/

#define RC_SEG1_WIDTH       (RC_STAGE1_END - RC_DEADZONE)      /* 190 */
#define RC_SEG2_WIDTH       (RC_STAGE2_END - RC_STAGE1_END)    /* 300 */
#define RC_SEG3_WIDTH       (RC_AXIS_MAX   - RC_STAGE2_END)    /* 400 */

#define RC_SLOPE_MID        (1.0f / (float)(RC_AXIS_MAX - RC_DEADZONE))   /* 1/890 */
#define RC_SLOPE_SLOW       (RC_SLOPE_MID / RC_SLOW_ATTEN)
#define RC_Y_AT_SEG1_END    ((float)RC_SEG1_WIDTH * RC_SLOPE_SLOW)
#define RC_Y_AT_SEG2_END    (RC_Y_AT_SEG1_END + (float)RC_SEG2_WIDTH * RC_SLOPE_MID)

/* 高速段增益大于 1 时提前达到满速，底盘和机械臂共用。 */
#define RC_HIGH_GAIN        1.8f

#define RC_SLOPE_HIGH       ((1.0f - RC_Y_AT_SEG2_END) / (float)RC_SEG3_WIDTH * RC_HIGH_GAIN)

/* 遥控底盘航向保持：松开转向摇杆后的惯性稳定窗口（30 × 5ms = 150ms），避免松手回弹 */
#define RC_YAW_SETTLE_TICKS  30u

/* 一帧摇杆数据：四个轴 -1000 ~ +1000 */
typedef struct {
    int16_t x, y, w, s;
} RC_Stick;

extern volatile float rc_mingling_vx;
extern volatile float rc_mingling_vy;
extern volatile float rc_mingling_omega;

/* 初始化（清状态 + 启动 UART5 接收）。必须在调度器起来之后调。 */
void  Remote_Control_Start(void);

void  RC_Judge(void);

/* 三段式摇杆曲线：-1000~+1000 → -1.0~+1.0（底盘和机械臂共用）*/
float Remote_Control_AxisNorm(int16_t v);

#endif /* REMOTE_CONTROL_H */
