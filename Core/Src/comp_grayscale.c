//
#include "bsp_grayscale.h"
#include "comp_grayscale.h"
#include <math.h>
#include "comp_state.h"

#define GRAY_KP      1.0f
#define GRAY_KD      0.2f
#define GRAY_KI      0.5f
#define CONFIRM      2        // 灰度状态防抖时间
#define BIAS_KI      0.020f   // 每拍积分增量
#define BIAS_DECAY   0.680f   // 每拍衰减
#define BIAS_MAX     1.500f   // 权重限幅
#define BIAS_DEAD    0.150f   // 死区限制

static float last_error = 0.0f;
static float gray_bias  = 0.0f;   // 两侧积分：>0 偏右 <0 偏左
volatile uint8_t Gray;
static gray_t last_state = Normal;
static uint8_t st_cnt = 0;

// 初始化
void Gray_Init(void)
{
    last_error = 0.0f;
    gray_bias  = 0.0f;
    last_state = Normal;
    st_cnt = 0;
    state = Normal;
    motion = none;
}

// 状态判断
void State_Judge(void) {
    gray_t raw_state;
    Gray = Gray_GetState();

    if (Gray == 0x1F) raw_state = All_Black;
    else if (Gray == 0x00) raw_state = All_White;
    else if (Gray == 0x04)
        raw_state = Middle;
    else raw_state = Normal;

    if (raw_state != last_state) {
        last_state = raw_state;
        st_cnt = 1;
    } else if (st_cnt < CONFIRM) {
        st_cnt++;
    }

    if (st_cnt >= CONFIRM) {          // 连续 N 拍一致才真正切换
        state = last_state;
    }
}

// 积分重置
void Gray_BiasReset(void)
{
    gray_bias = 0.0f;
}

// 旋转角度计算
float Gray_Omega(void)//判断偏转 + 权重积分
{
    /* ---- 6 种支路图样：直接给明确转向，不参与加权平均 ----
         10010 (0x12) ┐
         10110 (0x16) ├── 左支路 → 左转
         10111 (0x17) ┘
         01001 (0x09) ┐
         01101 (0x0D) ├── 右支路 → 右转
         11101 (0x1D) ┘ */

    // if (Gray == 0x12 || Gray == 0x16 || Gray == 0x17) {
    //     last_error = 0.0f;                    /* 不参与 D 项，避免下一拍假脉冲 */
    //     return -(GRAY_KP * 4.0f);
    // }
    // if (Gray == 0x09 || Gray == 0x0D || Gray == 0x1D) {
    //     last_error = 0.0f;
    //     return +(GRAY_KP * 4.0f);
    // }

    // 加权平均计算偏差
    int error_sum = 0;
    int active_count = 0;
    float error = 0.0f;

    if (Gray & (1 << 4)) { error_sum += +3; active_count++; } // 最右
    if (Gray & (1 << 3)) { error_sum += +1; active_count++; } // 右
    if (Gray & (1 << 2)) { error_sum +=  0; active_count++; } // 中
    if (Gray & (1 << 1)) { error_sum += -1; active_count++; } // 左
    if (Gray & (1 << 0)) { error_sum += -3; active_count++; } // 最左

    if (active_count > 0) {
        error = (float)error_sum / (float)active_count;
    } else {
        error = 0;
    }

    // 积分
    if (error >  BIAS_DEAD) gray_bias += BIAS_KI;
    if (error < -BIAS_DEAD) gray_bias -= BIAS_KI;
    gray_bias *= BIAS_DECAY;
    if (gray_bias >  BIAS_MAX) gray_bias =  BIAS_MAX;
    if (gray_bias < -BIAS_MAX) gray_bias = -BIAS_MAX;

    //PID
    float p_term = GRAY_KP * error;
    float d_term = GRAY_KD * (error - last_error);
    float i_term = GRAY_KI * gray_bias;
    last_error = error;

    return (p_term + d_term + i_term);
}
// Created by Lenovo on 2026/11/16.
//
