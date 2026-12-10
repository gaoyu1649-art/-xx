#ifndef DRIVE_LOG_H
#define DRIVE_LOG_H

#include "car_control.h"

typedef enum {
    DRIVE_IDLE, DRIVE_STRAFE, DRIVE_STRAIGHT, DRIVE_DIRECT, DRIVE_INTERLOCK
} DrivePath;

void DriveLog_Record(const CarControl *car, uint32_t now, DrivePath path,
                     const int command[4], const int correction[4],
                     int yaw_pwm, bool yaw_active, float yaw_target);

#endif
