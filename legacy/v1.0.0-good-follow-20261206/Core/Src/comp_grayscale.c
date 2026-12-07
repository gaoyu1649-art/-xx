//
#include "bsp_grayscale.h"
#include "comp_grayscale.h"
#include <math.h>
#include "comp_state.h"

#define GRAY_KP 0.75f
#define GRAY_KD 0.1f
#define CONFIRM 2 // 灰度状态防抖时间

static float last_error = 0.0f;
volatile uint8_t Gray;
static Systemstate_t last_state = Normal;
static Motion_t last_motion = None;
static uint8_t st_cnt = 0;
static uint8_t mt_cnt = 0;

void Gray_Init(void)//初始化
{
    last_error = 0.0f;
    last_state = Normal;
    last_motion = None;
    st_cnt = 0;
    mt_cnt = 0;
    state = Normal;
    motion = None;
}

void Motion_Judge(void) {
    Motion_t raw_motion;
    if (Gray == 0x14) { // 10100 右转圈
        raw_motion = Right_Circle;
    }else if (Gray == 0x05) { // 00101 左转圈
        raw_motion = Left_Circle;
    }else if (Gray == 0x0C) { // 01100 右转
        raw_motion = Right;
    }else if (Gray == 0x06) { // 00110 左转
        raw_motion = Left;
    }else {
        raw_motion = None;
    }
    if (raw_motion != last_motion) {                   /* 变了就重新计数 */
        last_motion = raw_motion;
        mt_cnt  = 1;
    } else if (mt_cnt < CONFIRM) {
        mt_cnt++;
    }

    if (mt_cnt >= CONFIRM) {          /* 连续 N 拍一致才真正切换 */
        motion = last_motion;
    }
}

void State_Judge(void) {
    Systemstate_t raw_state;
    Gray = Gray_GetState();

    if (Gray == 0x1F) raw_state = All_Black;     /* 先算出这一拍看到的 */
    else if (Gray == 0x00) raw_state = All_White;
    /* 这几个图样【单独出现】时不转向，当作中线直行：
         00100 (0x04) 只有中
         10101 (0x15) 两端 + 中
         10100 (0x14) 右外 + 中
         00101 (0x05) 中 + 左外
       真正的环岛岔路要靠 freertos.c 里的【序列判定】才触发，
       单帧出现一律按直行处理，避免瞬时跳变把车甩出去。 */
    else if (Gray == 0x04 || Gray == 0x15 || Gray == 0x14 || Gray == 0x05)
        raw_state = Middle;
    else raw_state = Normal;

    if (raw_state != last_state) {                   /* 变了就重新计数 */
        last_state = raw_state;
        st_cnt = 1;
    } else if (st_cnt < CONFIRM) {
        st_cnt++;
    }

    if (st_cnt >= CONFIRM) {          /* 连续 N 拍一致才真正切换 */
        state = last_state;
    }
}

float Gray_Omega(void)//判断偏转
{
    /* ---- 6 种支路图样：直接给明确转向，不参与加权平均 ----
       实测这套判定效果很好，保留。

         10010 (0x12) ┐
         10110 (0x16) ├── 左支路 → 左转
         10111 (0x17) ┘
         01001 (0x09) ┐
         01101 (0x0D) ├── 右支路 → 右转
         11101 (0x1D) ┘ */
    if (Gray == 0x12 || Gray == 0x16 || Gray == 0x17) {
        last_error = 0.0f;                    /* 不参与 D 项，避免下一拍假脉冲 */
        return -(GRAY_KP * 3.0f);
    }
    if (Gray == 0x09 || Gray == 0x0D || Gray == 0x1D) {
        last_error = 0.0f;
        return +(GRAY_KP * 3.0f);
    }

    // 加权平均计算偏差
    int error_sum = 0;
    int active_count = 0;
    float error = 0.0f;

    if (Gray & (1 << 4)) { error_sum += +3; active_count++; } // 最右
    if (Gray & (1 << 3)) { error_sum += +1; active_count++; } // 右
    if (Gray & (1 << 2)) { error_sum +=  0; active_count++; } // 中
    if (Gray & (1 << 1)) { error_sum += -1; active_count++; } // 左
    if (Gray & (1 << 0)) { error_sum += -3; active_count++; } // 最左

    // if (error_sum == 4) return 5;
    // if (error_sum == -4) return -5; // 直角


    if (active_count > 0) {
        error = (float)error_sum / (float)active_count;
    } else {
        error = 0;
    }

    // PD计算
    float p_term = GRAY_KP * error;
    float d_term = GRAY_KD * (error - last_error);
    last_error = error;

    return (p_term + d_term);
}


// Created by Lenovo on 2026/11/16.
//
