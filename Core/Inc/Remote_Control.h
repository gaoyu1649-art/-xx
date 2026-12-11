#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

/* 复用工程里已有的类型：CarMode / CarControl / RcStick */
#include "car_control.h"

#define RC_HDR0            0xAAu
#define RC_HDR1            0x55u
#define RC_CMD_STICK       0x01u
#define RC_STICK_LEN       9u
#define RC_FRAME_MAX       21u
#define RC_CRC_POLY        0x07u
#define RC_AXIS_MIN        (-1000)
#define RC_AXIS_MAX        (1000)

#define RC_KEY_MODE        (1u << 0)   /* bit0：遥控 ⇄ 循迹 */
#define RC_KEY_ARM         (1u << 1)   /* bit1：机械臂模式 ⇄ 遥控 */
#define RC_KEY_CLAMP       (1u << 3)   /* bit3：夹爪 加紧(2200) ⇄ 放松(1000) */
#define RC_KEY_GANTRY      (1u << 4)   /* bit4：龙门 收起 ⇄ 放开 */

#define RC_LINK_TIMEOUT_MS  350u     /* 无有效帧超过该时间 → 判丢线 */
#define RC_STALE_FRAME_MS  1000u     /* 缓冲里超过该年纪的帧直接丢 */
#define RC_DEADZONE         110      /* 摇杆死区 */

#define RC_VX_MAX           0.15f    /* 满杆前后（取反前）*/
#define RC_VY_MAX           0.15f    /* 满杆平移（取反前）*/
#define RC_W_MAX            1.20f    /* 满杆转向（不取反）*/

/* ==========================================================================
 * 摇杆三段式映射（2026-12-11）
 *
 *   死区(0~110)  低速段(110~300)   中速段(300~600)   高速段(600~1000)
 *   ─────0─────  斜率小(除得多) ── 斜率=原来 ── 斜率大(除得少)──→ 1.0
 *
 *   小幅推杆更细腻（不会一点就窜），大幅推杆更快到满速。
 *   三段从上一段终点接着算，连续；满杆(1000)严格等于 1.0，顶部不饱和。
 *   改 RC_SLOW_ATTEN 只影响低速段细腻度，后面的斜率会自动反向补偿。
 * ========================================================================== */

#define RC_STAGE1_END       300      /* 低速段终点（摇杆原始值 110~300）*/
#define RC_STAGE2_END       600      /* 中速段终点（摇杆原始值 300~600）*/
                                     /* 600~1000 为高速段 */

#define RC_SLOW_ATTEN       1.5f     /* 低速段斜率 = 中速段 / 这个值（越大越细）*/

/* 每段宽度（已扣掉死区和前面各段）*/
#define RC_SEG1_WIDTH       (RC_STAGE1_END - RC_DEADZONE)      /* 190 */
#define RC_SEG2_WIDTH       (RC_STAGE2_END - RC_STAGE1_END)    /* 300 */
#define RC_SEG3_WIDTH       (RC_AXIS_MAX   - RC_STAGE2_END)    /* 400 */

#define RC_SLOPE_MID        (1.0f / (float)(RC_AXIS_MAX - RC_DEADZONE))   /* 原线性斜率 1/890 */
#define RC_SLOPE_SLOW       (RC_SLOPE_MID / RC_SLOW_ATTEN)                /* 低速段 */
#define RC_Y_AT_SEG1_END    ((float)RC_SEG1_WIDTH * RC_SLOPE_SLOW)
#define RC_Y_AT_SEG2_END    (RC_Y_AT_SEG1_END + (float)RC_SEG2_WIDTH * RC_SLOPE_MID)
#define RC_SLOPE_HIGH       ((1.0f - RC_Y_AT_SEG2_END) / (float)RC_SEG3_WIDTH)  /* 反算，保证满杆=1.0 */

typedef struct
{
    RcStick  stick;          /* 最新一帧摇杆数据 */
    uint32_t last_frame_ms;  /* 最后一帧有效数据的时刻 */
    uint8_t  last_len;       /* 上一个 CRC 通过的帧的 LEN（排查用）*/
    uint8_t  last_cmd;       /* 上一个 CRC 通过的帧的 CMD（排查用）*/
    uint8_t  keys_seen;      /* 【排查】开机以来收到过的所有按键位按位或：按过的位永远是 1 */
    uint8_t  key_hist[16];   /* 【排查】keys 字节变化序列（每个不同的值记一条）*/
    uint8_t  key_hist_n;     /* 已记录的条数（满 16 后不再增加）*/
    uint16_t frames;         /* 累计好帧数（调试）*/
    uint16_t errors;         /* 累计错误数（调试）*/
    uint32_t rx_bytes;       /* 累计从 UART5 收到的原始字节数（排查：0 = 一个字节都没来）*/
    bool     connected;      /* 链路是否在线 */
} Remote_Status;

/* 遥控状态整体暴露成全局，Live Watch 里可以直接展开看：
     g_rc_status.stick.x / .y / .w / .s / .keys
     g_rc_status.connected   链路在不在
     g_rc_status.frames      收到的好帧数（不涨 = 收不到数据）
     g_rc_status.errors      错误数（涨得快 = CRC/轴值异常） */
extern volatile Remote_Status g_rc_status;

/* ==========================================================================
 * 5. 接口
 * ========================================================================== */

/**
 * @brief  初始化并启动 UART5 单字节中断接收。
 * @note   在 UART5 初始化之后调用一次。内部会挂上 RxCplt / Error 回调。
 */
void Remote_Control_Start(void);

/**
 * @brief  喂一个字节（★ 中断上下文，来自 HAL_UART_RxCpltCallback）。
 */

/**
 * @brief  在任务里周期调用（建议 2~5ms）：组帧、校验、按键处理、判丢线。
 */
void Remote_Control_Poll(void);

/**
 * @brief  取状态快照（线程安全）。
 */


/**
 * @brief  取走最新摇杆数据（取走即清 fresh）。
 */

/**
 * @brief  摇杆 → 底盘三轴速度（已做死区和取反）。
 * @note   ★ vx / vy 已取反：循迹时车体倒着走，Chassis_decode 的正方向和
 *         "遥控往前推"相反；omega 不取反。
 *         只在 CAR_DRIVE 且在线时输出非零，其余情况全 0。
 */
void Remote_Control_Drive(float *vx, float *vy, float *omega);

/**
 * @brief  摇杆原始值 → 归一化（三段式，和底盘遥控共用同一支函数）
 * @param  v  原始轴值 -1000 ~ +1000
 * @return -1.0 ~ +1.0，死区(±110)内严格返回 0
 * @note   110~300 细调 / 300~600 中速 / 600~1000 快，
 *         机械臂的 Arm_Gantry/Arm_Clamp/Arm_Lift 也用它。
 */
float Remote_Control_AxisNorm(int16_t v);

/**
 * @brief  返回当前遥控状态（语义等同于旧的 car_radio.c 的 Radio_Read）。
 * @note   内部就是按 Remote_Status 组一个 CarControl 出来。
 *         rw.c 的 servo_rw、arm_position_allowed 等都靠它。
 */
CarControl Radio_Read(void);


#endif /* REMOTE_CONTROL_H */
