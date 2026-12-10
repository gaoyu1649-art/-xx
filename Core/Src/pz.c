#include "xc.h"

//舵机配置
const DjPz dj_pz[3] = {
    [DJ_CLAMP]  = {2, 0, 1000, 2200, 10},
    [DJ_GANTRY] = {0, 0, 1500, 2500, 8},
    [DJ_LIFT]   = {1, 0,    0,    0, 0},  // 360° 定时，运行前读取实际模式
};

const int clamp_home_position=1500;  // 上电位置未读到时使用的夹爪回位点
const int gantry_down_position=2350;  // P 越大越往下，2300～2400 之间按现场行程微调
const unsigned gantry_ms_per_100_p=150;

/* 角度轴每次给一个有界目标，摇杆保持时提前刷新；升降使用 360° 定时模式。 */
const unsigned arm_step_ms[DJ_AXIS_COUNT]={[DJ_CLAMP]=220,[DJ_GANTRY]=160};
const unsigned arm_refresh_ms=80;
const unsigned lift_speed_p=300;      // P1500±300，当前范围 P1200～P1800
const unsigned lift_frame_ms=1000;
const unsigned lift_refresh_ms=900;
const unsigned lift_voltage_min=70;   // 0.1 V，连续两次低于 7.0 V 停升降

/* 逻辑顺序为左前、左后、右前、右后，对应新板 M4、M3、M2、M1。
   {输出口, 编码器口, 输出极性, 编码器极性}。
   极性与遥控轴一起校正，保持同一摇杆方向的各电机电气极性。 */
const LunPz lun_pz[4] = {
    {4,4, 1, 1},
    {3,3, 1, 1},
    {2,2,-1,-1},
    {1,1,-1,-1}
};
