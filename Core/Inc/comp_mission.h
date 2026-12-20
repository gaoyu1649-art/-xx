#ifndef CARROTCUP_COMP_MISSION_H
#define CARROTCUP_COMP_MISSION_H

#include <stdbool.h>
#include <stdint.h>

/* 任务层/通信层共用的纯逻辑：不依赖 HAL/FreeRTOS，可直接在主机上测试。 */

#define MISSION_READY_FRESH_MS        700u
#define MISSION_START_RETRY_MS        100u
#define MISSION_START_TIMEOUT_MS      1000u
#define MISSION_RESET_RETRY_MS        200u
#define MISSION_RESET_ACK_TIMEOUT_MS  450u  /* 新相机回 RESET_ACK；旧相机无回执时兜底开门 */
#define MISSION_GREEN_RELEASE_FRAMES  2u    /* 红灯停车中提前放行需至少两帧有效绿灯 */
#define MISSION_GREEN_RELEASE_GAP_MS  1500u /* 两帧绿灯最大间隔；覆盖新相机逐帧识别与偶发漏帧(旧实测865ms也有效) */
/* 红/黄灯停车兜底：从真正进入 Red_Stop 起固定满 7 s 才允许超时放行；绿灯仍可提前放行。 */
#define MISSION_RED_STOP_HOLD_MS      7000u

#define VISION_DIGIT_SLOTS            5u
#define VISION_DIGIT_MIN_VOTES        3u
#define VISION_DIGIT_MAX_AGE_MS       700u

#define VISION_LIGHT_SLOTS            3u
#define VISION_LIGHT_MIN_VOTES        2u
#define VISION_LIGHT_MAX_AGE_MS       500u

typedef enum {
    MISSION_INIT = 0,
    MISSION_STANDBY,
    MISSION_STARTING,
    MISSION_AUTO_RUN,
    MISSION_AUTO_DONE,
    MISSION_MANUAL_FOLLOW
} MissionState_t;

extern volatile MissionState_t mission_state;
extern volatile uint8_t mission_init_complete;
extern volatile uint8_t auto_used;
extern volatile uint8_t auto_done;
extern volatile uint8_t mission_route;
extern volatile uint8_t mission_field;
extern volatile uint32_t mission_state_ms;
/* 灯带/通信只读锁存：有效数字由视觉 ISR 置位，N 复位清除；READY 亦随复位失效。 */
extern volatile uint8_t vision_valid_digit_seen;
extern volatile uint8_t vision_ready_latched;
/* 电控自身初始化完成锁存：首次 self_ready(IMU+Arm完成、舵机空闲) 置1，仅 Mission_Reset 清。
   它只表示“小车自身可手动操控”，不代表视觉完成；视觉初始化仍看 mission_init_complete。 */
extern volatile uint8_t mission_self_ready;
/* 1 = 本次上电因视觉未就绪，按循迹进入了无视觉的二道直线保底自动。 */
extern volatile uint8_t mission_vision_fallback;

void Mission_Reset(uint32_t now_ms);
bool Mission_InitTick(uint32_t now_ms, bool self_ready, bool ready_fresh);
/* 自身初始化完成后即可手动遥控/机械臂（包括视觉未就绪的 INIT 等待期）；
   自动运行/STARTING/简单循迹仍禁止手动。初始化成功绿灯仍只由 mission_init_complete 等视觉条件决定。 */
bool Mission_ManualControlAllowed(void);
bool Mission_BeginStart(uint8_t route, uint8_t field, uint32_t now_ms);
bool Mission_ConfirmStart(uint32_t now_ms);
bool Mission_StartFail(uint32_t now_ms);
bool Mission_EnterManualFollow(uint32_t now_ms);
bool Mission_RequestExit(uint32_t now_ms);
bool Mission_MarkAutoDone(uint32_t now_ms);
/* 电控自身初始化完成但视觉尚未就绪时，人工按循迹进入二道('w')无视觉保底自动。
   不走 STARTING/握手、不点亮初始化成功绿灯；auto_used 仍置 1，后续按正常规则退出/简单循迹。 */
bool Mission_EnterVisionFallback(uint8_t field, uint32_t now_ms);
/* 返回相对上次电平的新按下沿并更新 *previous_keys；按住/重复帧返回 0。 */
uint8_t Mission_KeyEdges(uint8_t keys, uint8_t *previous_keys);

void Mission_NoteValidDigit(void);
void Mission_NoteReadyLatch(void);
void Mission_ClearReadyLatch(void);
void Mission_ClearValidDigitLatch(void);
bool Mission_StatusGreenActive(void);
bool Mission_RedStopHoldElapsed(uint32_t now_ms, uint32_t stop_started_ms);

typedef struct {
    uint32_t seq_seen;
    uint32_t last_ms;
    uint8_t  hits;
} MissionGreenFilter_t;

void Mission_GreenFilterReset(MissionGreenFilter_t *filter, uint32_t green_seq);
bool Mission_GreenReleaseConfirmed(MissionGreenFilter_t *filter, uint8_t light,
                                   uint32_t green_seq, uint32_t now_ms);

/* 最近 5 个数字采样，value 依次为旧→新；unknown 用 '0' 占位。 */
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

void DigitWindow_Reset(DigitWindow *window);
void DigitWindow_Push(DigitWindow *window, uint8_t sample, uint32_t now_ms);
/* 返回路线 'n'/'w'/'h'，无有效多数返回 0；reason 可为 NULL。 */
uint8_t DigitWindow_Select(const DigitWindow *window, uint32_t now_ms,
                           DigitSelect_t *reason);

/* 最近 3 个有效灯色；只接收 'e'(红/黄) 与 'r'(绿)，unknown 不传入。 */
typedef struct {
    uint8_t color[VISION_LIGHT_SLOTS];
    uint32_t timestamp_ms[VISION_LIGHT_SLOTS];
    uint8_t count;
    uint8_t confirmed;       /* 'e'/'r'/0，无新结论时保持上次确认值 */
} LightVote;

void LightVote_Reset(LightVote *vote);
/* 加入一票；当前窗口成立新结论时返回该颜色并更新 confirmed，否则返回 0。 */
uint8_t LightVote_Add(LightVote *vote, uint8_t color, uint32_t now_ms);

/* 与视觉 pack_frame 相同的编码：
 * AA 55 | escaped(len=1, cmd, crc16_modbus_le) | 0D
 * 转义表：AA->1B A1, 55->1B 56, 0D->1B 0E, 1B->1B 1B。 */
#define VISION_CMD_START          0x53u   /* 'S' */
#define VISION_CMD_RESET_DIGITS   0x4Eu   /* 'N' */

uint16_t Vision_CRC16Modbus(const uint8_t *data, uint16_t len);
/* 成功返回转义后字节数（非 0），容量不足返回 0。 */
uint16_t Vision_EscapeData(const uint8_t *in, uint16_t len,
                           uint8_t *out, uint16_t cap);
/* 单字节命令组帧；成功返回完整帧长度（S/N 为 7），失败返回 0。 */
uint16_t Vision_PackCommand(uint8_t cmd, uint8_t *out, uint16_t cap);

#endif /* CARROTCUP_COMP_MISSION_H */
