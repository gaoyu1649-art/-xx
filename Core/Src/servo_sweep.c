#include "servo_sweep.h"
#include "main.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

/* 众灵单总线舵机：115200 8N1，ASCII 指令，帧内不做校验，靠 '#' + 3位ID + '!' 定界。
   运动指令本身【不返回任何东西】，所以这里完全不需要开接收，发完看动作即可。 */

static void sw_tx(const char *s)
{
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 100u);
}

static void sw_move(unsigned id, unsigned p, unsigned t)
{
    char buf[24];
    (void)snprintf(buf, sizeof(buf), "#%03uP%04uT%04u!", id, p, t);   /* P 4位、T 4位，不足补 0 */
    sw_tx(buf);
}

static void sw_cfg(unsigned id, const char *cmd)
{
    char buf[24];
    (void)snprintf(buf, sizeof(buf), "#%03u%s!", id, cmd);
    sw_tx(buf);
}

void Servo_Sweep_Run(void)
{
    static const unsigned ids[] = SERVO_SWEEP_IDS;
    const unsigned n = (unsigned)(sizeof(ids) / sizeof(ids[0]));

    HAL_Delay(300u);                     /* 等舵机上电自检完成再发第一条 */

    /* ① 广播回中：最容易看到效果的一步。
          三只都动 → 总线、供电、电平全通；
          都不动   → 供电/接线/引脚问题，别再看后面。 */
    sw_move(255u, 1500u, 1000u);
    HAL_Delay(1500u);

    for (unsigned r = 0u; SERVO_SWEEP_ROUNDS == 0u || r < SERVO_SWEEP_ROUNDS; r++) {
        for (unsigned i = 0u; i < n; i++) {
            unsigned id = ids[i];

            sw_cfg(id, "PULR");          /* 恢复扭力（防止之前被 UULK 释放过）*/
            HAL_Delay(100u);

            sw_move(id, 1500u, 800u);    /* 回中 */
            HAL_Delay(1100u);
            sw_move(id, 1800u, 800u);    /* 正方向 */
            HAL_Delay(1100u);
            sw_move(id, 1200u, 800u);    /* 反方向 */
            HAL_Delay(1100u);
            sw_move(id, 1500u, 800u);    /* 回中 */
            HAL_Delay(1100u);
        }
    }

    /* 收尾：全部回中，然后停住。
       这里死循环是故意的——扫完不启动调度器，避免测试固件顺手把车开走。 */
    for (unsigned i = 0u; i < n; i++) {
        sw_move(ids[i], 1500u, 800u);
        HAL_Delay(200u);
    }
    HAL_Delay(1200u);

    for (;;) {
        /* 停在空循环，复位即可重跑 */
    }
}
