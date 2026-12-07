#include "car_control.h"

enum { DRIVE_KEY = 1, ARM_KEY = 2, STOP_KEY = 8 };
enum { YAW_DEADZONE = 220, X_DEADZONE = 110 };

void Control_CheckLink(CarControl *car, uint32_t now)
{
    if (!car->connected || now - car->received < 1000u) return;
    car->connected = false;
    car->yaw_centered = car->yaw_ready = false;
    car->stick = (RcStick){0};
    if (car->mode == CAR_DRIVE) car->mode = CAR_STOP;
}

void Control_Accept(CarControl *car, const RcStick *stick, uint32_t now)
{
    Control_CheckLink(car, now);
    uint8_t keys = stick->keys;
    uint8_t pressed = car->connected ? keys & ~car->previous_keys : 0;
    car->previous_keys = keys;
    car->stick = *stick;
    car->received = now;
    car->connected = true;

    if (keys & STOP_KEY)
        car->mode = CAR_STOP;
    else if (keys == DRIVE_KEY && (pressed & DRIVE_KEY))
        car->mode = (car->mode == CAR_DRIVE || car->mode == CAR_ARM) ? CAR_AUTO : CAR_DRIVE;
    else if (keys == ARM_KEY && (pressed & ARM_KEY))
        car->mode = (car->mode == CAR_ARM) ? CAR_DRIVE : CAR_ARM;

    if (car->mode != CAR_DRIVE) {
        car->yaw_ready = car->yaw_centered = false;
    } else if (!car->yaw_ready) {
        if (stick->w < -YAW_DEADZONE || stick->w > YAW_DEADZONE) {
            car->yaw_centered = false;
        } else {
            if (!car->yaw_centered) car->yaw_center_since = now;
            car->yaw_centered = true;
            car->yaw_ready = now - car->yaw_center_since >= 40u;
        }
    }
}

void Control_Speed(const CarControl *car, float *vx, float *vy, float *omega)
{
    *vx = *vy = *omega = 0;
    if (!car->connected || car->mode != CAR_DRIVE) return;
    /* 手动车头与循迹方向相反，平移轴旋转 180 度。 */
    int x = car->stick.x;
    if (x > X_DEADZONE || x < -X_DEADZONE) {
        x += x > 0 ? -X_DEADZONE : X_DEADZONE;
        *vx = -x * (0.15f / (1000 - X_DEADZONE));   /* 满杆 0.40 m/s = 147 RPM，远高于死区下限 68 RPM */
    }
    *vy = -car->stick.y * 0.00015f;
    int w = car->stick.w;
    if (!car->yaw_ready || (w >= -YAW_DEADZONE && w <= YAW_DEADZONE)) return;
    w += w > 0 ? -YAW_DEADZONE : YAW_DEADZONE;
    *omega = -w * (1.2f / (1000 - YAW_DEADZONE));
}
