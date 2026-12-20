#ifndef USART_USER_H
#define USART_USER_H

#include "main.h"
#include "Remote_Control.h"

/* ===== 视觉常量 / 类型（具体用法见 usart_user.c 顶部的“函数地图”注释） ===== */
#define VISION_READY_FRESH_MS        700u
#define VISION_START_RETRY_MS        100u
#define VISION_START_TIMEOUT_MS      1000u
#define VISION_RESET_RETRY_MS        200u
#define VISION_GREEN_RELEASE_FRAMES  2u
#define VISION_GREEN_RELEASE_GAP_MS  1500u
#define VISION_RED_STOP_HOLD_MS      7000u

#define VISION_DIGIT_SLOTS            5u
#define VISION_DIGIT_MIN_VOTES        3u
#define VISION_DIGIT_MAX_AGE_MS       700u

#define VISION_CMD_START          0x53u   /* 'S' */
#define VISION_CMD_RESET_DIGITS   0x4Eu   /* 'N' */

/* 视觉会话阶段：IDLE 待机采样数字 -> STARTING 发 S 等握手 -> RUNNING 自动运行 */
typedef enum {
    VISION_IDLE = 0,
    VISION_STARTING,
    VISION_RUNNING
} VisionStage_t;
extern volatile VisionStage_t vision_stage;

typedef struct {
    uint8_t value[VISION_DIGIT_SLOTS];
    uint32_t timestamp_ms[VISION_DIGIT_SLOTS];
    uint8_t count;
} DigitWindow;

typedef enum {
    DIGIT_SELECT_OK = 0,
    DIGIT_SELECT_UNFILLED,
    DIGIT_SELECT_STALE,
    DIGIT_SELECT_NO_MAJORITY,
    DIGIT_SELECT_TIE
} DigitSelect_t;



typedef struct {
    uint32_t seq_seen;
    uint32_t last_ms;
    uint8_t  hits;
} VisionGreenFilter_t;

void DigitWindow_Reset(DigitWindow *window);
void DigitWindow_Push(DigitWindow *window, uint8_t sample, uint32_t now_ms);
uint8_t DigitWindow_Select(const DigitWindow *window, uint32_t now_ms, DigitSelect_t *reason);
uint16_t Vision_CRC16Modbus(const uint8_t *data, uint16_t len);
uint16_t Vision_EscapeData(const uint8_t *in, uint16_t len, uint8_t *out, uint16_t cap);
uint16_t Vision_PackCommand(uint8_t cmd, uint8_t *out, uint16_t cap);
void Vision_GreenFilterReset(VisionGreenFilter_t *filter, uint32_t green_seq);
bool Vision_GreenReleaseConfirmed(VisionGreenFilter_t *filter, uint8_t light,
                                 uint32_t green_seq, uint32_t now_ms);


/* UART4：AA 类别 信息 0D，兼容旧版 AA 信息 0D / 二进制类别。 */
extern volatile uint8_t vision_route;         /* 本次 START 已选路线 n/w/h，0 未选 */
extern volatile uint8_t vision_light_enabled; /* 出环+直角确认后才置 1：开始接受灯色帧 */
extern volatile uint8_t vision_light;         /* 最近一帧有效灯色：e 红/黄，r 绿，0 无 */

void USART_Vision_StartDMA(void);
void USART_Vision_Service(void);
void USART_Vision_ResetState(void);
/* 冷启动及 MCU 被 IWDG 单独复位后调用：主动发 N 拉相机离开旧 LIGHT/DIGIT_READY，
   清掉数字/READY epoch，只接受复位后的新有效数字和 READY。 */
void USART_Vision_RequestResync(void);
void USART_Vision_SetLightEnabled(uint8_t enabled);
bool USART_Vision_ReadyFresh(uint32_t now_ms);
uint8_t USART_Vision_TrySelectRoute(uint32_t now_ms);
/* 选路成功(USART_Vision_TrySelectRoute 返回非 0)后调用：进入 STARTING。 */
bool USART_Vision_BeginStart(void);
/* LED 绿色状态指示：视觉初始化完成(数字+READY 锁存)且尚未开始过自动。 */
bool USART_Vision_StatusGreenActive(void);

/* 按键时刻：Service 用它算 START 的 1s 超时（USART_Vision_TrySelectRoute 写）。 */
typedef struct {
    uint32_t key_ms;
} VisionStartTiming;
extern volatile VisionStartTiming vision_start;

/* 控制要用的 3 个视觉计数（其余诊断字段已删）。 */
typedef struct {
    uint32_t ready_last_ms;   /* 最近一次 READY 时刻（ReadyFresh 700ms 用） */
    uint32_t ack_count;       /* START_ACK 累计（Service 与基线比对） */
    uint32_t green;           /* 有效绿灯帧累计（freertos 绿灯两帧确认的序号） */
} VisionLightStats;
extern volatile VisionLightStats vision_stats;

/* UART5 中断只交付通过 CRC 的完整帧及收帧时刻。 */
extern volatile uint8_t RC_zhen[RC_FRAME_MAX];
extern volatile uint8_t RC_zhen_changdu;
extern volatile uint8_t RC_zhen_jiuxu;
extern volatile uint32_t RC_zhen_shijian_ms;

/* 只保留 led_show 在用的 3 个计数（其余 RC 诊断字段已删）。 */
typedef struct {
    uint32_t led_zuida_jiange_ms, led_dma_cuowu, led_tiaoguo;
} RC_Diagnostics;
extern volatile RC_Diagnostics rc_zhenduan;

void USART_RC_IRQHandler(void);
void USART_User_Start(void);

#endif
