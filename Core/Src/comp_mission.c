#include "comp_mission.h"
#include <string.h>

volatile MissionState_t mission_state = MISSION_INIT;
volatile uint8_t mission_init_complete = 0u;
volatile uint8_t auto_used = 0u;
volatile uint8_t auto_done = 0u;
volatile uint8_t mission_route = 0u;
volatile uint8_t mission_field = 0u;
volatile uint32_t mission_state_ms = 0u;
volatile uint8_t vision_valid_digit_seen = 0u;
volatile uint8_t vision_ready_latched = 0u;
volatile uint8_t mission_self_ready = 0u;
volatile uint8_t mission_vision_fallback = 0u;

void Mission_Reset(uint32_t now_ms)
{
    mission_state = MISSION_INIT;
    mission_init_complete = 0u;
    auto_used = 0u;
    auto_done = 0u;
    mission_route = 0u;
    mission_field = 0u;
    mission_state_ms = now_ms;
    vision_valid_digit_seen = 0u;
    vision_ready_latched = 0u;
    mission_self_ready = 0u;
    mission_vision_fallback = 0u;
}

bool Mission_InitTick(uint32_t now_ms, bool self_ready, bool ready_fresh)
{
    /* 自身初始化完成是锁存态：后续手动机械臂使 servo_busy 摆動不能把手动权限一起撤销。 */
    if (self_ready) mission_self_ready = 1u;
    if (mission_state != MISSION_INIT || !self_ready || !ready_fresh) return false;
    mission_init_complete = 1u;
    mission_state = MISSION_STANDBY;
    mission_state_ms = now_ms;
    return true;
}

bool Mission_ManualControlAllowed(void)
{
    /* 自身就绪后 INIT(等视觉/视觉失败) 即可手动；STANDBY/AUTO_DONE 继续可手动。
       STARTING/AUTO_RUN/MANUAL_FOLLOW 仍完全屏蔽遥控操控。 */
    return mission_self_ready &&
           (mission_state == MISSION_INIT || mission_state == MISSION_STANDBY ||
            mission_state == MISSION_AUTO_DONE);
}

bool Mission_BeginStart(uint8_t route, uint8_t field, uint32_t now_ms)
{
    if (mission_state != MISSION_STANDBY || !mission_init_complete || auto_used) return false;
    if (route != 'n' && route != 'w' && route != 'h') return false;
    mission_route = route;
    mission_field = field;
    mission_state = MISSION_STARTING;
    mission_state_ms = now_ms;
    return true;
}

bool Mission_ConfirmStart(uint32_t now_ms)
{
    if (mission_state != MISSION_STARTING) return false;
    mission_vision_fallback = 0u;
    auto_used = 1u;
    mission_state = MISSION_AUTO_RUN;
    mission_state_ms = now_ms;
    return true;
}

bool Mission_StartFail(uint32_t now_ms)
{
    if (mission_state != MISSION_STARTING) return false;
    mission_route = 0u;
    mission_state = MISSION_STANDBY;
    mission_state_ms = now_ms;
    return true;
}

bool Mission_EnterManualFollow(uint32_t now_ms)
{
    if (!(mission_init_complete || mission_vision_fallback) || !auto_used) return false;
    if (mission_state != MISSION_STANDBY && mission_state != MISSION_AUTO_DONE) return false;
    mission_state = MISSION_MANUAL_FOLLOW;
    mission_state_ms = now_ms;
    return true;
}

bool Mission_RequestExit(uint32_t now_ms)
{
    if (mission_state != MISSION_AUTO_RUN && mission_state != MISSION_MANUAL_FOLLOW) return false;
    mission_state = MISSION_STANDBY;
    mission_state_ms = now_ms;
    return true;
}

bool Mission_MarkAutoDone(uint32_t now_ms)
{
    if (mission_state != MISSION_AUTO_RUN) return false;
    auto_done = 1u;
    mission_state = MISSION_AUTO_DONE;
    mission_state_ms = now_ms;
    return true;
}

bool Mission_EnterVisionFallback(uint8_t field, uint32_t now_ms)
{
    if (mission_state != MISSION_INIT || !mission_self_ready || mission_vision_fallback) return false;
    mission_vision_fallback = 1u;
    mission_route = 'w';
    mission_field = field;
    auto_used = 1u;
    mission_state = MISSION_AUTO_RUN;
    mission_state_ms = now_ms;
    return true;
}

uint8_t Mission_KeyEdges(uint8_t keys, uint8_t *previous_keys)
{
    if (previous_keys == NULL) return 0u;
    uint8_t pressed = (uint8_t)(keys & (uint8_t)~(*previous_keys));
    *previous_keys = keys;
    return pressed;
}

void Mission_NoteValidDigit(void)
{
    vision_valid_digit_seen = 1u;
}

void Mission_NoteReadyLatch(void)
{
    vision_ready_latched = 1u;
}

void Mission_ClearReadyLatch(void)
{
    vision_ready_latched = 0u;
}

void Mission_ClearValidDigitLatch(void)
{
    vision_valid_digit_seen = 0u;
}

/* 灯带只读：自身+视觉初始化成功且尚未进入首次自动；AUTO_RUN/auto_used 后撤销覆盖。 */
bool Mission_StatusGreenActive(void)
{
    return mission_init_complete && !auto_used &&
           vision_valid_digit_seen && vision_ready_latched;
}

bool Mission_RedStopHoldElapsed(uint32_t now_ms, uint32_t stop_started_ms)
{
    return (uint32_t)(now_ms - stop_started_ms) >= MISSION_RED_STOP_HOLD_MS;
}

void Mission_GreenFilterReset(MissionGreenFilter_t *filter, uint32_t green_seq)
{
    if (filter == NULL) return;
    filter->seq_seen = green_seq;
    filter->last_ms = 0u;
    filter->hits = 0u;
}

bool Mission_GreenReleaseConfirmed(MissionGreenFilter_t *filter, uint8_t light,
                                   uint32_t green_seq, uint32_t now_ms)
{
    if (filter == NULL) return false;
    if (light == (uint8_t)'r') {
        if (green_seq != filter->seq_seen) {
            const uint32_t added = green_seq - filter->seq_seen;
            if (filter->hits != 0u &&
                (uint32_t)(now_ms - filter->last_ms) <= MISSION_GREEN_RELEASE_GAP_MS) {
                const uint32_t total = (uint32_t)filter->hits + added;
                filter->hits = (uint8_t)(total >= MISSION_GREEN_RELEASE_FRAMES
                                         ? MISSION_GREEN_RELEASE_FRAMES : total);
            } else {
                /* 第一帧之后若相隔过久，本次只作为新的第一帧重新确认。 */
                filter->hits = (added >= MISSION_GREEN_RELEASE_FRAMES
                                ? MISSION_GREEN_RELEASE_FRAMES : 1u);
            }
            filter->seq_seen = green_seq;
            filter->last_ms = now_ms;
        }
    } else {
        filter->hits = 0u;
        filter->seq_seen = green_seq;
    }
    return filter->hits >= MISSION_GREEN_RELEASE_FRAMES;
}

void DigitWindow_Reset(DigitWindow *window)
{
    if (window == NULL) return;
    memset(window, 0, sizeof *window);
}

void DigitWindow_Push(DigitWindow *window, uint8_t sample, uint32_t now_ms)
{
    if (window == NULL) return;
    if (sample != 'n' && sample != 'w' && sample != 'h') sample = '0';
    for (unsigned i = 1u; i < VISION_DIGIT_SLOTS; i++) {
        window->value[i - 1u] = window->value[i];
        window->timestamp_ms[i - 1u] = window->timestamp_ms[i];
    }
    window->value[VISION_DIGIT_SLOTS - 1u] = sample;
    window->timestamp_ms[VISION_DIGIT_SLOTS - 1u] = now_ms;
    if (window->count < VISION_DIGIT_SLOTS) window->count++;
}

uint8_t DigitWindow_Select(const DigitWindow *window, uint32_t now_ms,
                           DigitSelect_t *reason)
{
    if (reason != NULL) *reason = DIGIT_SELECT_OK;
    if (window == NULL || window->count < VISION_DIGIT_SLOTS) {
        if (reason != NULL) *reason = DIGIT_SELECT_UNFILLED;
        return 0u;
    }

    unsigned votes[3] = {0u, 0u, 0u};
    bool stale = false;
    for (unsigned i = 0u; i < VISION_DIGIT_SLOTS; i++) {
        if ((uint32_t)(now_ms - window->timestamp_ms[i]) > VISION_DIGIT_MAX_AGE_MS) {
            stale = true;
        }
        switch (window->value[i]) {
            case 'n': votes[0]++; break;
            case 'w': votes[1]++; break;
            case 'h': votes[2]++; break;
            default: break;   /* unknown 不投票 */
        }
    }
    if (stale) {
        if (reason != NULL) *reason = DIGIT_SELECT_STALE;
        return 0u;
    }

    unsigned winners = 0u;
    unsigned winner = 0u;
    for (unsigned i = 0u; i < 3u; i++) {
        if (votes[i] >= VISION_DIGIT_MIN_VOTES) {
            winners++;
            winner = i;
        }
    }
    if (winners == 1u) {
        static const uint8_t routes[3] = {'n', 'w', 'h'};
        return routes[winner];
    }
    if (winners > 1u) {
        if (reason != NULL) *reason = DIGIT_SELECT_TIE;
        return 0u;
    }

    if (reason != NULL) {
        unsigned top = votes[0];
        unsigned tied = 0u;
        for (unsigned i = 0u; i < 3u; i++) {
            if (votes[i] > top) top = votes[i];
        }
        for (unsigned i = 0u; i < 3u; i++) {
            if (votes[i] == top && top > 0u) tied++;
        }
        *reason = (tied > 1u) ? DIGIT_SELECT_TIE : DIGIT_SELECT_NO_MAJORITY;
    }
    return 0u;
}

void LightVote_Reset(LightVote *vote)
{
    if (vote == NULL) return;
    memset(vote, 0, sizeof *vote);
}

uint8_t LightVote_Add(LightVote *vote, uint8_t color, uint32_t now_ms)
{
    if (vote == NULL || (color != 'e' && color != 'r')) return 0u;
    for (unsigned i = 1u; i < VISION_LIGHT_SLOTS; i++) {
        vote->color[i - 1u] = vote->color[i];
        vote->timestamp_ms[i - 1u] = vote->timestamp_ms[i];
    }
    vote->color[VISION_LIGHT_SLOTS - 1u] = color;
    vote->timestamp_ms[VISION_LIGHT_SLOTS - 1u] = now_ms;
    if (vote->count < VISION_LIGHT_SLOTS) vote->count++;

    unsigned e = 0u, r = 0u;
    for (unsigned i = 0u; i < VISION_LIGHT_SLOTS; i++) {
        if ((uint32_t)(now_ms - vote->timestamp_ms[i]) > VISION_LIGHT_MAX_AGE_MS) continue;
        if (vote->color[i] == 'e') e++;
        else if (vote->color[i] == 'r') r++;
    }
    if (e >= VISION_LIGHT_MIN_VOTES && r < VISION_LIGHT_MIN_VOTES) {
        vote->confirmed = 'e';
        return 'e';
    }
    if (r >= VISION_LIGHT_MIN_VOTES && e < VISION_LIGHT_MIN_VOTES) {
        vote->confirmed = 'r';
        return 'r';
    }
    return 0u;   /* 票不足/混合/过期：保持已确认值 */
}

uint16_t Vision_CRC16Modbus(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    if (data == NULL) return crc;
    for (uint16_t i = 0u; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0u; bit < 8u; bit++) {
            if (crc & 0x0001u) crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            else crc = (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

uint16_t Vision_EscapeData(const uint8_t *in, uint16_t len,
                           uint8_t *out, uint16_t cap)
{
    if ((in == NULL && len != 0u) || out == NULL) return 0u;
    uint16_t used = 0u;
    for (uint16_t i = 0u; i < len; i++) {
        uint8_t byte = in[i];
        uint16_t need = 1u;
        uint8_t second = 0u;
        bool escape = false;
        switch (byte) {
            case 0xAAu: escape = true; second = 0xA1u; break;
            case 0x55u: escape = true; second = 0x56u; break;
            case 0x0Du: escape = true; second = 0x0Eu; break;
            case 0x1Bu: escape = true; second = 0x1Bu; break;
            default: break;
        }
        if (escape) need = 2u;
        if ((uint32_t)used + need > (uint32_t)cap) return 0u;
        if (escape) {
            out[used++] = 0x1Bu;
            out[used++] = second;
        } else {
            out[used++] = byte;
        }
    }
    return used;
}

uint16_t Vision_PackCommand(uint8_t cmd, uint8_t *out, uint16_t cap)
{
    if (out == NULL) return 0u;
    uint8_t raw[4] = {1u, cmd, 0u, 0u};
    uint16_t crc = Vision_CRC16Modbus(raw, 2u);
    raw[2] = (uint8_t)(crc & 0xFFu);
    raw[3] = (uint8_t)((crc >> 8) & 0xFFu);
    uint8_t escaped[8];
    uint16_t elen = Vision_EscapeData(raw, sizeof raw, escaped, sizeof escaped);
    if (elen == 0u || cap < (uint16_t)(2u + elen + 1u)) return 0u;
    out[0] = 0xAAu;
    out[1] = 0x55u;
    memcpy(&out[2], escaped, elen);
    out[2u + elen] = 0x0Du;
    return (uint16_t)(2u + elen + 1u);
}
