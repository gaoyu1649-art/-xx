#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H

#include "rc_rx.h"

typedef enum { CAR_AUTO, CAR_STOP, CAR_DRIVE, CAR_ARM } CarMode;

typedef struct {
    CarMode mode;
    RcStick stick;
    uint32_t received;
    uint8_t previous_keys;
    bool connected, yaw_centered, yaw_ready;
    uint32_t yaw_center_since;
} CarControl;

void Control_Accept(CarControl *car, const RcStick *stick, uint32_t now);
void Control_CheckLink(CarControl *car, uint32_t now);
void Control_Speed(const CarControl *car, float *vx, float *vy, float *omega);

#endif
