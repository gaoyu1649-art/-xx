#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/* ==========================================================================
 * 遥控数据结构（原 rc_rx.h 的类型，2026-12-11 随 rc_rx.c 一起并入这里）
 * ========================================================================== */

/* 一帧摇杆数据：四个轴 -1000 ~ +1000，keys 是按键位图 */
typedef struct {
    int16_t x, y, w, s;
    uint8_t keys;
} RcStick;

typedef enum { CAR_AUTO, CAR_STOP, CAR_DRIVE, CAR_ARM } CarMode;

/* 遥控状态快照：Remote_Control.c 的 Radio_Read() 负责组装 */
typedef struct {
    CarMode  mode;
    RcStick  stick;
    uint32_t received;
    uint8_t  previous_keys;
    bool     connected, yaw_centered, yaw_ready;
    uint32_t yaw_center_since;
} CarControl;

/* ==========================================================================
 * 遥控按键位（bit0~bit4，按位判断，支持同时按）
 * ========================================================================== */

#define RC_KEY_MODE    (1u << 0)   /* bit0：遥控 ⇄ 循迹 切换 */
#define RC_KEY_ARM     (1u << 1)   /* bit1：机械臂模式 ⇄ 遥控 */
#define RC_KEY_CLAMP   (1u << 3)   /* bit3：夹爪 加紧(2200) ⇄ 放松(1000) */
#define RC_KEY_GANTRY  (1u << 4)   /* bit4：龙门 收起(2450) ⇄ 放开(1500) */

/* ⚠️ 按设计【没有急停键】。出问题只能断电。 */

#endif /* CAR_CONTROL_H */
