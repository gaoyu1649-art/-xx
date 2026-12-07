#include "car_servo.h"
#include "usart.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

typedef struct {
    int id, negative, home, positive;
} ServoRange;

static volatile ServoRange range[3] = {
    {4, 1500, 1500, 1850},
    {3, 1500, 1500, 2135},
    {2, 1000, 1500, 2000},
};

volatile int servo_pos[3] = {1500, 1500, 1500};
volatile uint32_t servo_sent, servo_errors;

volatile struct {
    uint32_t done;
    int32_t pos0[3];
    int32_t pos1[3];
    int32_t tgt[3];
    int32_t pos2[3];
    int32_t pos3[3];
    uint8_t mod0[3][12];
    uint8_t mod1[3][12];
} servo_diag;

static bool configured(unsigned i)
{
    ServoRange r = range[i];
    if (r.id < 0 || r.id > 254) return false;
    for (unsigned j = 0; j < 3; j++)
        if (i != j && r.id == range[j].id) return false;
    int lo = r.negative < r.positive ? r.negative : r.positive;
    int hi = r.negative > r.positive ? r.negative : r.positive;
    return lo >= 500 && hi <= 2500 && lo < hi && r.home >= lo && r.home <= hi;
}

static void digits(uint8_t *end, unsigned n, unsigned width)
{
    while (width--) {
        *end-- = (uint8_t)('0' + n % 10u);
        n /= 10u;
    }
}

static void pb6_tx_mode(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = SERVO_Pin;
    g.Mode = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SERVO_GPIO_Port, &g);
}

static void pb6_rx_mode(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = SERVO_Pin;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(SERVO_GPIO_Port, &g);
}

static bool send_raw(const uint8_t *buf, unsigned len)
{
    vTaskSuspendAll();
    pb6_tx_mode();
    bool ok = HAL_HalfDuplex_EnableTransmitter(&huart2) == HAL_OK &&
              HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)len, 8) == HAL_OK;
    pb6_rx_mode();
    (void)xTaskResumeAll();
    return ok;
}

static bool move_t(unsigned id, int pulse, unsigned ms)
{
    uint8_t frame[] = "#000P0000T0000!";
    digits(frame + 3, id, 3);
    digits(frame + 8, (unsigned)pulse, 4);
    digits(frame + 13, ms, 4);
    return send_raw(frame, sizeof frame - 1);
}

static bool move(unsigned id, int pulse)
{
    return move_t(id, pulse, 100u);
}

static unsigned query_raw(const uint8_t *cmd, unsigned cmd_len, uint8_t *rx, unsigned rx_max)
{
    unsigned n = 0;
    vTaskSuspendAll();
    pb6_tx_mode();
    if (HAL_HalfDuplex_EnableTransmitter(&huart2) == HAL_OK &&
        HAL_UART_Transmit(&huart2, (uint8_t *)cmd, (uint16_t)cmd_len, 8) == HAL_OK) {
        pb6_rx_mode();
        __HAL_UART_CLEAR_OREFLAG(&huart2);
        (void)__HAL_UART_FLUSH_DRREGISTER(&huart2);
        (void)HAL_HalfDuplex_EnableReceiver(&huart2);
        uint32_t t0 = HAL_GetTick();
        while (n < rx_max && HAL_GetTick() - t0 < 25u) {
            uint8_t ch;
            if (HAL_UART_Receive(&huart2, &ch, 1, 3) != HAL_OK) continue;
            if (ch == '#') n = 0;
            if (n == 0 && ch != '#') continue;
            rx[n++] = ch;
            if (ch == '!') break;
        }
    }
    (void)xTaskResumeAll();
    return n;
}

static int query_prad(unsigned id)
{
    uint8_t q[] = "#000PRAD!";
    digits(q + 3, id, 3);
    uint8_t rx[16] = {0};
    unsigned n = query_raw(q, sizeof q - 1, rx, 15u);
    if (n != 10u || rx[0] != '#' || rx[4] != 'P' || rx[9] != '!') return -1;
    int v = 0;
    for (unsigned i = 5; i < 9; i++) {
        if (rx[i] < '0' || rx[i] > '9') return -1;
        v = v * 10 + (rx[i] - '0');
    }
    return v;
}

static void query_pmod(unsigned id, volatile uint8_t *dst)
{
    uint8_t q[] = "#000PMOD!";
    digits(q + 3, id, 3);
    uint8_t rx[12] = {0};
    unsigned n = query_raw(q, sizeof q - 1, rx, 11u);
    for (unsigned i = 0; i < 12u; i++) dst[i] = (i < n) ? rx[i] : 0;
}

void Servo_Probe(void)
{
    static const unsigned ids[3] = {2u, 3u, 4u};
    memset((void *)&servo_diag, 0, sizeof servo_diag);
    huart2.Init.BaudRate = 115200u;
    (void)HAL_HalfDuplex_Init(&huart2);
    pb6_rx_mode();
    osDelay(100);

    for (unsigned i = 0; i < 3u; i++) {
        query_pmod(ids[i], servo_diag.mod0[i]);
        osDelay(15);
        servo_diag.pos0[i] = query_prad(ids[i]);
        osDelay(15);
    }

    for (unsigned i = 0; i < 3u; i++) {
        uint8_t ulr[] = "#000PULR!";
        digits(ulr + 3, ids[i], 3);
        (void)send_raw(ulr, sizeof ulr - 1);
        osDelay(20);
        query_pmod(ids[i], servo_diag.mod1[i]);
        osDelay(15);
        servo_diag.pos1[i] = query_prad(ids[i]);
        osDelay(15);
    }

    for (unsigned i = 0; i < 3u; i++) {
        int cur = servo_diag.pos1[i];
        if (cur >= 600 && cur <= 2400) {
            int tgt = (cur <= 1500) ? (cur + 120) : (cur - 120);
            servo_diag.tgt[i] = tgt;
            (void)move_t(ids[i], tgt, 400u);
            osDelay(600);
            servo_diag.pos2[i] = query_prad(ids[i]);
            osDelay(20);
            (void)move_t(ids[i], cur, 400u);
            osDelay(600);
            servo_diag.pos3[i] = query_prad(ids[i]);
            osDelay(20);
        }
    }

    servo_diag.done = 1u;
}

void Servo_Update(const CarControl *car)
{
    if (!car->connected || car->mode != CAR_ARM) return;
    int command[3] = {car->stick.w, car->stick.x, car->stick.s};
    for (unsigned i = 0; i < 3; i++) {
        int value = command[i];
        if (!configured(i) || (value > -100 && value < 100)) continue;
        ServoRange r = range[i];
        int current = servo_pos[i] ? servo_pos[i] : r.home;
        int end = value > 0 ? r.positive : r.negative;
        int mag = value > 0 ? value : -value;
        int step = mag / 150;
        if (step < 1) step = 1;
        int next = current;
        if (end > current) next = current + step < end ? current + step : end;
        if (end < current) next = current - step > end ? current - step : end;
        if (next == current) continue;
        if (move((unsigned)r.id, next)) {
            servo_pos[i] = next;
            servo_sent++;
        } else {
            servo_errors++;
        }
    }
}
