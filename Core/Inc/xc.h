#ifndef XC_H
#define XC_H
#include "car_control.h"

#define LUN_ZB_SX 95
#define STRAFE_MIN_COMMAND 6    // 纯平移的最小速度请求，单位为 4 RPM
#define STRAFE_LOW_COMMAND 12   // 小于该值时允许低速起步辅助
#define STRAFE_LOW_BASE_PWM 53
#define STRAFE_BREAKAWAY_PWM 62
#define STRAFE_BREAKAWAY_MS 220u
#define STRAFE_MAX_RPM 120
#define STRAFE_WHEEL_MAX_RPM 160
#define STRAFE_YAW_MAX_RPM 76
#define STRAFE_YAW_KP 2.2f             // RPM / 度
#define STRAFE_YAW_KI 1.3f             // RPM / (度·秒)
#define STRAFE_YAW_KD 0.8f             // RPM / (度/秒)
#define STRAFE_YAW_I_MAX_RPM 32.0f
#define YK_ZB_SX 75
#define XZ_ZB_SX 60
#define ZX_ZB_SX 85
#define YAW_FX 1       // 轮位校正后，转向混控与 IMU 航向同号
#define YAW_KP 1.1f    // 角度环比例(每偏1度补多少%占空比)
#define YAW_KD 0.10f   // 角度环阻尼(抑制摇头)
#define YAW_SQ 0.25f   // 角度死区(度)
#define YAW_SX 10      // 角度环最大修正占空比(%)

typedef struct {
    int bh,ms,xd,sd,jd;  // 舵机 ID、模式、P 值下限与上限、角度步长
} DjPz;

enum { DJ_CLAMP, DJ_GANTRY, DJ_LIFT, DJ_AXIS_COUNT };
typedef struct {
    int sc,bm,df,bf;     // 电机输出口、编码器口、输出极性、反馈极性
} LunPz;

enum {
    DJ_DAI,DJ_HAO,DJ_MS,DJ_WZ,DJ_PZ,
    DJ_YJ,DJ_BW,DJ_YD,DJ_FS,DJ_FK,
    DJ_JT,DJ_OK,DJ_SL,DJ_STOP_FAIL,DJ_LOW_VOLTAGE
};

typedef struct {
    int bh,zt,ms,qs,mb,dh,fh,sl;
} DjJg;

extern const DjPz dj_pz[3];
extern const int clamp_home_position;
extern const int gantry_down_position;
extern const unsigned gantry_ms_per_100_p;
extern const unsigned arm_step_ms[DJ_AXIS_COUNT],arm_refresh_ms;
extern const unsigned lift_speed_p,lift_frame_ms,lift_refresh_ms,lift_voltage_min;
extern const LunPz lun_pz[4];
extern volatile DjJg dj_jg[3];
extern volatile bool dj_wc,dj_jt;
extern volatile bool gantry_busy;
extern volatile int lift_bus_voltage;
extern volatile uint32_t boot_reset_flags;
extern volatile bool dp_ok;
extern volatile int lun_zb[4];      // 按电机插口索引，实际有符号 PWM 百分比
extern volatile int32_t lun_js[4];  // 按逻辑轮位索引，当前拍的有符号计数差
extern volatile int yk_target_rpm[4];
extern volatile bool pid_ting;
extern volatile int pid_gz;

void dj_cs(void);
void dj_tan(void);
void dj_sd(int i,int fx,bool new_gesture);
void dj_gantry(CarMode mode, int target);
void dj_home(void);
const DjPz *sd_fw(int i);
bool sd_yx(void);
bool sd_clamp_step_allowed(void);
bool arm_position_allowed(CarMode mode);
int du_ms(int bh);
int du_wz(int bh);
int du_voltage(int bh);
int dj_bz(const DjPz *p);
bool fa_wz(int i,int dq,int wz);
bool fa_clamp_enable(bool manual);
bool fa_axis_position(int axis,CarMode mode,int target,int duration);
bool fa_lift(int direction);
bool fa_lift_neutral(void);
bool fa_stop(int bh);
void deng(unsigned ms);

bool dp_cs(void);
void dp_sync_counts(void);
void dp_du(void);
void dp_xie(const int zb[4],const int bc[4]);
void dp_kh(const int zb[4]);
void dp_zx(const int zb[4],const int bc[4]);
bool dp_zhix(const int zb[4]);
int dp_zx_jb(int z);
bool dp_hy(const int zb[4]);
int dp_jb(int z,bool hy,int *sx);
int dp_strafe_jb(int rpm);
void lun_pid(int zb[4],int bc[4],uint32_t dt,CarMode ms,int yaw_rpm);
int pid_bu(float *jf,int wc,uint32_t dt,int xx,int sx,bool fk,bool hy);
void lun_kh(int zb[4],uint32_t dt);
bool lun_jc(const LunPz pz[4]);
bool yk_js(const CarControl *c,int zb[4]);
void yd_ji(const CarControl *c,uint32_t dt);

#endif
