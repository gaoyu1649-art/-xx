#include "drive_log.h"
#include "xc.h"
#include "comp_imu.h"
#include <math.h>
#include <stddef.h>

extern volatile int lun_rpm[4];
extern volatile float imu_gz_real;

enum { LOG_CAPACITY = 384, LOG_VERSION = 1 };
#define LOG_MAGIC UINT32_C(0x444C4F47)

/* Motion sign follows the chassis mixer. The host labels the signs in the CSV. */
typedef enum {
    MOTION_STOP, MOTION_X_POS, MOTION_X_NEG, MOTION_Y_POS, MOTION_Y_NEG,
    MOTION_TURN_POS, MOTION_TURN_NEG, MOTION_MIXED, MOTION_GANTRY, MOTION_FAULT
} DriveMotion;

enum { LOG_ACTIVE = 1, LOG_K6, LOG_MODE_CHANGE, LOG_LINK_LOST };
enum {
    FLAG_LINK = 1, FLAG_IMU = 2, FLAG_YAW = 4, FLAG_STARTUP = 8
};

typedef struct {
    uint32_t elapsed_ms;
    int32_t x_ticks4, y_ticks4;        // 四轮等权投影的分子，解码时再除以 4
    int16_t yaw_cdeg, yaw_target_cdeg, yaw_rate_ddeg_s;
    int16_t rpm[4], target_rpm[4];
    int8_t base_pwm[4], trim_pwm[4], speed_pwm[4], yaw_pwm[4], output_pwm[4];
    uint8_t motion, flags;
} DriveSample;

typedef struct {
    uint32_t magic, version, sample_bytes, capacity;
    uint32_t count, status, missed, duration_ms;
    DriveSample samples[LOG_CAPACITY];
} DriveLog;

/* ST-Link reads this symbol only after the run has stopped. */
__attribute__((used)) volatile DriveLog drive_log;
_Static_assert(sizeof(DriveSample)==56 && offsetof(DriveLog,samples)==32,
               "Update the ST-Link reader when the recording layout changes");

static uint32_t started_at, sampled_at, motion_since;
static int32_t x_ticks4, y_ticks4;
static DriveMotion previous_motion;

static int16_t scaled(float value, float factor)
{
    if(!isfinite(value)) return 0;
    value*=factor;
    if(value>32767.0f) return INT16_MAX;
    if(value< -32768.0f) return INT16_MIN;
    return (int16_t)value;
}

static DriveMotion movement(DrivePath path, const int command[4], bool fault)
{
    if(path==DRIVE_INTERLOCK) return MOTION_GANTRY;
    if(fault) return MOTION_FAULT;
    if(path==DRIVE_STRAIGHT) return command[0]>0 ? MOTION_X_POS : MOTION_X_NEG;
    if(path==DRIVE_STRAFE) return command[0]<0 ? MOTION_Y_POS : MOTION_Y_NEG;
    if((command[0]|command[1]|command[2]|command[3])==0) return MOTION_STOP;
    if(command[0]==command[1] && command[2]==command[3] && command[0]==-command[2])
        return command[0]<0 ? MOTION_TURN_POS : MOTION_TURN_NEG;
    return MOTION_MIXED;
}

void DriveLog_Record(const CarControl *car, uint32_t now, DrivePath path,
                     const int command[4], const int correction[4],
                     int yaw_pwm, bool yaw_active, float yaw_target)
{
    if(drive_log.status!=LOG_ACTIVE) {
        if(!car->connected || car->mode!=CAR_DRIVE) return;
        started_at=sampled_at=motion_since=now;
        x_ticks4=y_ticks4=0;
        previous_motion=MOTION_STOP;
        drive_log.magic=LOG_MAGIC;
        drive_log.version=LOG_VERSION;
        drive_log.sample_bytes=sizeof(DriveSample);
        drive_log.capacity=LOG_CAPACITY;
        drive_log.count=drive_log.missed=drive_log.duration_ms=0;
        drive_log.status=LOG_ACTIVE;
    }

    drive_log.duration_ms=now-started_at;
    if(!car->connected || car->mode!=CAR_DRIVE) {
        drive_log.status=!car->connected ? LOG_LINK_LOST :
            ((car->stick.keys & 8u)!=0 ? LOG_K6 : LOG_MODE_CHANGE);
        return;
    }

    if(drive_log.count<LOG_CAPACITY) {
        x_ticks4+=lun_js[0]+lun_js[1]+lun_js[2]+lun_js[3];
        y_ticks4+=-lun_js[0]+lun_js[1]+lun_js[2]-lun_js[3];
    }
    const bool fault=pid_ting;
    const DriveMotion motion=movement(path,command,fault);
    const bool changed=motion!=previous_motion;
    if(changed) {
        previous_motion=motion;
        motion_since=now;
    }
    const bool startup=motion>=MOTION_X_POS && motion<=MOTION_MIXED && now-motion_since<350u;
    if(drive_log.count!=0 && !changed && now-sampled_at<(startup ? 10u : 50u)) return;
    sampled_at=now;
    if(drive_log.count==LOG_CAPACITY) {
        drive_log.missed++;
        return;
    }

    DriveSample sample={0};
    sample.elapsed_ms=now-started_at;
    sample.x_ticks4=x_ticks4;
    sample.y_ticks4=y_ticks4;
    sample.yaw_cdeg=scaled(remainderf(yaw_angle,360.0f),100.0f);
    sample.yaw_target_cdeg=scaled(remainderf(yaw_target,360.0f),100.0f);
    sample.yaw_rate_ddeg_s=scaled(imu_gz_real,10.0f);
    sample.motion=(uint8_t)motion;
    sample.flags=FLAG_LINK | (imu_ready ? FLAG_IMU : 0) |
        (yaw_active ? FLAG_YAW : 0) | (startup ? FLAG_STARTUP : 0);

    const bool closed=path==DRIVE_STRAFE || path==DRIVE_STRAIGHT;
    const bool strafe=path==DRIVE_STRAFE;
    const int direct_limit=motion==MOTION_TURN_POS || motion==MOTION_TURN_NEG ? XZ_ZB_SX : YK_ZB_SX;
    for(int i=0;i<4;i++) {
        const LunPz *wheel=&lun_pz[i];
        const int z=command[i];
        const int yaw=(i<2 ? -yaw_pwm : yaw_pwm)*(z<0 ? -1 : 1);
        sample.rpm[i]=(int16_t)lun_rpm[i];
        sample.target_rpm[i]=(int16_t)yk_target_rpm[i];
        sample.output_pwm[i]=(int8_t)(lun_zb[wheel->sc-1]*wheel->df);
        if(closed && z!=0) {
            sample.base_pwm[i]=(int8_t)(strafe ? dp_strafe_jb(sample.target_rpm[i]) : dp_zx_jb(z));
            sample.speed_pwm[i]=(int8_t)(correction[i]-yaw);
            sample.yaw_pwm[i]=(int8_t)yaw;
        } else if(path==DRIVE_DIRECT) {
            int duty=z<0 ? -z : z;
            sample.base_pwm[i]=(int8_t)(duty>direct_limit ? direct_limit : duty);
        }
    }
    drive_log.samples[drive_log.count]=sample;
    drive_log.count++;
}
