#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H

#include "rc_rx.h"
#define RC_DIAOXIAN_MS 350u
#define RC_KEY_K5 (1u << 2)

typedef enum { CAR_AUTO, CAR_STOP, CAR_DRIVE, CAR_ARM } CarMode;

typedef struct {
    CarMode mode;
    RcStick stick;
    uint32_t received;
    uint8_t previous_keys;
    bool connected, yaw_centered, yaw_ready;
    bool arm_home_requested;
    uint32_t yaw_center_since;
} CarControl;

void Control_Accept(CarControl *car, const RcStick *stick, uint32_t now);
void Control_CheckLink(CarControl *car, uint32_t now);

#endif
