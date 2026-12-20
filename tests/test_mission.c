#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "comp_mission.h"

static unsigned checks;
static unsigned failures;

#define CHECK(cond) do { \
    checks++; \
    if (!(cond)) { \
        failures++; \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    } \
} while (0)

static void test_pack(void)
{
    static const uint8_t ascii[] = "123456789";
    CHECK(Vision_CRC16Modbus(ascii, 9u) == 0x4B37u);
    CHECK(Vision_CRC16Modbus(NULL, 0u) == 0xFFFFu);

    uint8_t out[16];
    memset(out, 0, sizeof out);
    uint16_t len = Vision_PackCommand(VISION_CMD_START, out, sizeof out);
    static const uint8_t expect_s[] = {0xAA, 0x55, 0x01, 0x53, 0x40, 0x1D, 0x0D};
    CHECK(len == sizeof expect_s);
    CHECK(memcmp(out, expect_s, sizeof expect_s) == 0);

    memset(out, 0, sizeof out);
    len = Vision_PackCommand(VISION_CMD_RESET_DIGITS, out, sizeof out);
    static const uint8_t expect_n[] = {0xAA, 0x55, 0x01, 0x4E, 0x80, 0x14, 0x0D};
    CHECK(len == sizeof expect_n);
    CHECK(memcmp(out, expect_n, sizeof expect_n) == 0);

    memset(out, 0xCC, sizeof out);
    CHECK(Vision_PackCommand(VISION_CMD_START, out, 6u) == 0u);
    CHECK(out[0] == 0xCCu);
    len = Vision_PackCommand(VISION_CMD_START, out, 7u);
    CHECK(len == 7u && memcmp(out, expect_s, sizeof expect_s) == 0);

    static const uint8_t raw[] = {0xAA, 0x55, 0x0D, 0x1B, 0x00, 0xFF};
    static const uint8_t escaped[] = {
        0x1B, 0xA1, 0x1B, 0x56, 0x1B, 0x0E, 0x1B, 0x1B, 0x00, 0xFF
    };
    uint8_t esc[32];
    uint16_t elen = Vision_EscapeData(raw, sizeof raw, esc, sizeof esc);
    CHECK(elen == sizeof escaped);
    CHECK(memcmp(esc, escaped, sizeof escaped) == 0);
    CHECK(Vision_EscapeData(raw, sizeof raw, esc, (uint16_t)(sizeof escaped - 1u)) == 0u);

    /* 构造会命中保留字节的单字节命令：len=1 固定；覆盖任意命令中 CRC 字节被转义的路径。 */
    bool saw_escape = false;
    for (unsigned cmd = 0u; cmd < 256u; cmd++) {
        memset(out, 0, sizeof out);
        len = Vision_PackCommand((uint8_t)cmd, out, sizeof out);
        if (len <= 7u) continue;
        saw_escape = true;
        CHECK(out[0] == 0xAAu && out[1] == 0x55u && out[len - 1u] == 0x0Du);
        CHECK(len <= 11u);
    }
    CHECK(saw_escape);
}

static DigitWindow window_with(const uint8_t *values, uint32_t first_ms, uint32_t step_ms)
{
    DigitWindow w;
    DigitWindow_Reset(&w);
    for (unsigned i = 0u; i < 5u; i++) {
        DigitWindow_Push(&w, values[i], first_ms + i * step_ms);
    }
    return w;
}

static void test_digit_window(void)
{
    DigitWindow w;
    DigitSelect_t reason = DIGIT_SELECT_OK;
    DigitWindow_Reset(&w);
    CHECK(w.count == 0u);
    CHECK(DigitWindow_Select(&w, 0u, &reason) == 0u && reason == DIGIT_SELECT_UNFILLED);

    const uint8_t n3w2[5] = {'w', 'n', 'w', 'n', 'n'};
    w = window_with(n3w2, 1000u, 100u);
    CHECK(DigitWindow_Select(&w, 1500u, &reason) == 'n');
    CHECK(reason == DIGIT_SELECT_OK);
    CHECK(w.value[0] == 'w' && w.value[4] == 'n');
    CHECK(DigitWindow_Select(&w, 1700u, &reason) == 'n');   /* oldest age = 700 边界 */
    CHECK(DigitWindow_Select(&w, 1701u, &reason) == 0u && reason == DIGIT_SELECT_STALE);

    DigitWindow snapshot = w;
    DigitWindow_Push(&w, 'h', 1600u);
    CHECK(DigitWindow_Select(&snapshot, 1500u, &reason) == 'n'); /* 快照不受后续帧影响 */
    CHECK(w.value[0] == 'n' && w.value[4] == 'h');              /* 滑动仍保留 5 槽 */

    const uint8_t unknown_fill[5] = {'0', 'w', 'h', 'w', 'w'};
    w = window_with(unknown_fill, 100u, 50u);
    CHECK(w.count == 5u);
    CHECK(DigitWindow_Select(&w, 400u, &reason) == 'w');

    const uint8_t unknown_not_vote[5] = {'w', 'n', '0', 'h', 'n'};
    w = window_with(unknown_not_vote, 100u, 50u);
    CHECK(DigitWindow_Select(&w, 400u, &reason) == 0u && reason == DIGIT_SELECT_NO_MAJORITY);

    const uint8_t tie[5] = {'n', 'w', 'n', 'w', '0'};
    w = window_with(tie, 100u, 50u);
    CHECK(DigitWindow_Select(&w, 400u, &reason) == 0u && reason == DIGIT_SELECT_TIE);

    const uint8_t h3[5] = {'h', '0', 'h', 'w', 'h'};
    w = window_with(h3, 100u, 50u);
    CHECK(DigitWindow_Select(&w, 400u, &reason) == 'h');

    DigitWindow_Reset(&w);
    DigitWindow_Push(&w, 'n', 900u);
    CHECK(DigitWindow_Select(&w, 901u, &reason) == 0u && reason == DIGIT_SELECT_UNFILLED);

    /* 毫秒计数回绕：用无符号差计算年龄。 */
    const uint32_t base = UINT32_MAX - 250u;
    const uint8_t wrap[5] = {'w', 'w', 'w', 'w', 'w'};
    w = window_with(wrap, base, 100u);
    CHECK(DigitWindow_Select(&w, 449u, &reason) == 'w');
}

static void test_light_vote(void)
{
    LightVote v;
    uint8_t result;
    LightVote_Reset(&v);
    result = LightVote_Add(&v, 'e', 100u);
    CHECK(result == 0u && v.confirmed == 0u);
    result = LightVote_Add(&v, 'e', 100u + 500u);
    CHECK(result == 'e' && v.confirmed == 'e');       /* 500 ms 边界仍有效 */

    LightVote_Reset(&v);
    CHECK(LightVote_Add(&v, 'e', 1000u) == 0u);
    CHECK(LightVote_Add(&v, 'e', 1501u) == 0u && v.confirmed == 0u);

    LightVote_Reset(&v);
    CHECK(LightVote_Add(&v, 'e', 0u) == 0u);
    CHECK(LightVote_Add(&v, 'r', 100u) == 0u);
    CHECK(LightVote_Add(&v, 'e', 200u) == 'e' && v.confirmed == 'e');
    CHECK(LightVote_Add(&v, 'r', 300u) == 'r' && v.confirmed == 'r');
    CHECK(LightVote_Add(&v, 'r', 800u) == 'r'); /* 窗口内 r,r + 旧 e(过期) */
    CHECK(LightVote_Add(&v, '0', 900u) == 0u && v.confirmed == 'r');
    CHECK(v.color[2] == 'r');                           /* 非法颜色不占票位/不覆盖已确认 */

    LightVote_Reset(&v);
    CHECK(LightVote_Add(&v, 'e', 10u) == 0u);
    CHECK(LightVote_Add(&v, 'r', 20u) == 0u);
    CHECK(LightVote_Add(&v, 'r', 30u) == 'r');
    CHECK(LightVote_Add(&v, 'e', 600u) == 0u && v.confirmed == 'r'); /* e,e 中最旧已过期 */
}

static void test_mission(void)
{
    Mission_Reset(0u);
    CHECK(mission_state == MISSION_INIT);
    CHECK(!mission_init_complete && !auto_used && !auto_done);
    CHECK(!Mission_ManualControlAllowed());
    CHECK(!Mission_StatusGreenActive());

    Mission_NoteValidDigit();
    Mission_NoteReadyLatch();
    CHECK(!Mission_StatusGreenActive());                /* 自身/任务尚未就绪 */
    CHECK(!Mission_InitTick(100u, false, true));
    CHECK(mission_state == MISSION_INIT);
    CHECK(!Mission_InitTick(110u, true, false));
    CHECK(mission_state == MISSION_INIT);
    CHECK(Mission_InitTick(120u, true, true));
    CHECK(mission_state == MISSION_STANDBY && mission_init_complete);
    CHECK(Mission_ManualControlAllowed());
    CHECK(Mission_StatusGreenActive());                 /* 自身+READY+有效数字 */

    Mission_ClearReadyLatch();
    CHECK(!Mission_StatusGreenActive());
    Mission_NoteReadyLatch();
    Mission_ClearValidDigitLatch();
    CHECK(!Mission_StatusGreenActive());
    Mission_NoteValidDigit();
    CHECK(Mission_StatusGreenActive());

    CHECK(!Mission_BeginStart('x', 0u, 200u));
    CHECK(!auto_used && mission_state == MISSION_STANDBY);
    CHECK(Mission_BeginStart('n', 1u, 210u));
    CHECK(mission_state == MISSION_STARTING && mission_route == 'n' && mission_field == 1u);
    CHECK(!auto_used && !Mission_ManualControlAllowed());
    CHECK(Mission_StatusGreenActive());                 /* 握手未确认前仍提示 */
    CHECK(Mission_StartFail(220u));
    CHECK(mission_state == MISSION_STANDBY && mission_route == 0u && !auto_used);
    CHECK(Mission_ManualControlAllowed());

    /* 模拟 N 复位后重新收到有效数字和 READY，才再次满足绿灯条件。 */
    Mission_ClearValidDigitLatch();
    Mission_ClearReadyLatch();
    CHECK(!Mission_StatusGreenActive());
    Mission_NoteValidDigit();
    CHECK(!Mission_StatusGreenActive());
    Mission_NoteReadyLatch();
    CHECK(Mission_StatusGreenActive());

    CHECK(Mission_BeginStart('w', 0u, 300u));
    CHECK(Mission_ConfirmStart(310u));
    CHECK(mission_state == MISSION_AUTO_RUN && auto_used && !auto_done);
    CHECK(!Mission_ManualControlAllowed());
    CHECK(!Mission_StatusGreenActive());                /* auto_used 后撤销绿灯覆盖 */
    CHECK(!Mission_BeginStart('h', 0u, 320u));          /* 自动机会仅一次 */
    CHECK(!Mission_ConfirmStart(320u));

    CHECK(Mission_RequestExit(400u));
    CHECK(mission_state == MISSION_STANDBY && auto_used && !auto_done);
    CHECK(Mission_ManualControlAllowed());
    CHECK(!Mission_BeginStart('h', 0u, 410u));

    CHECK(Mission_EnterManualFollow(500u));
    CHECK(mission_state == MISSION_MANUAL_FOLLOW && auto_used && !auto_done);
    CHECK(!Mission_ManualControlAllowed());
    CHECK(!Mission_StatusGreenActive());
    CHECK(!Mission_EnterManualFollow(505u));
    CHECK(Mission_RequestExit(510u));
    CHECK(mission_state == MISSION_STANDBY && auto_used && !auto_done);
    CHECK(Mission_ManualControlAllowed());
    CHECK(Mission_EnterManualFollow(520u));
    CHECK(mission_state == MISSION_MANUAL_FOLLOW);
    CHECK(Mission_RequestExit(530u));
    CHECK(mission_state == MISSION_STANDBY && auto_used);
    CHECK(!Mission_RequestExit(540u));

    /* 另一场：正常终点回执后 AUTO_DONE，仍可恢复手动并反复进入简单循迹。 */
    Mission_Reset(1000u);
    CHECK(!auto_used && !auto_done && !mission_init_complete);
    CHECK(!Mission_EnterManualFollow(1001u));
    Mission_NoteValidDigit();
    Mission_NoteReadyLatch();
    CHECK(!Mission_StatusGreenActive());
    CHECK(Mission_InitTick(1100u, true, true));
    CHECK(Mission_StatusGreenActive());
    CHECK(Mission_BeginStart('h', 0u, 1110u));
    CHECK(Mission_ConfirmStart(1120u));
    CHECK(auto_used && !auto_done && !Mission_StatusGreenActive());
    CHECK(Mission_MarkAutoDone(1200u));
    CHECK(mission_state == MISSION_AUTO_DONE && auto_used && auto_done);
    CHECK(Mission_ManualControlAllowed());
    CHECK(!Mission_StatusGreenActive());
    CHECK(!Mission_MarkAutoDone(1210u));
    CHECK(!Mission_RequestExit(1215u));
    CHECK(Mission_EnterManualFollow(1220u));
    CHECK(mission_state == MISSION_MANUAL_FOLLOW && auto_done);
    CHECK(Mission_RequestExit(1230u));
    CHECK(mission_state == MISSION_STANDBY && auto_used && auto_done);
    CHECK(Mission_ManualControlAllowed());
    CHECK(Mission_EnterManualFollow(1240u));
    CHECK(Mission_RequestExit(1250u));
    CHECK(mission_state == MISSION_STANDBY && auto_used && auto_done);
}

static void test_key_edges(void)
{
    const uint8_t blue = 0x01u, red = 0x10u, clamp = 0x02u;
    uint8_t previous = 0u;
    CHECK(Mission_KeyEdges(blue, &previous) == blue); /* 初始化期间旧按住：调用方处于 INIT 会丢弃动作 */
    CHECK(Mission_KeyEdges(blue, &previous) == 0u);   /* 按住不放无新沿 */
    CHECK(previous == blue);
    CHECK(Mission_KeyEdges(blue | clamp, &previous) == clamp);
    CHECK(Mission_KeyEdges(0u, &previous) == 0u && previous == 0u);
    CHECK(Mission_KeyEdges(red, &previous) == red);   /* 松开后重新按才是新沿 */
    CHECK(Mission_KeyEdges(blue | red, &previous) == blue);
    CHECK(Mission_KeyEdges(blue | red, &previous) == 0u);
    CHECK(Mission_KeyEdges(blue | red, NULL) == 0u);
}

static void test_vision_fallback(void)
{
    /* 自身未就绪绝不允许保底起步。 */
    Mission_Reset(0u);
    CHECK(!Mission_EnterVisionFallback(0u, 10u));
    CHECK(mission_state == MISSION_INIT && !auto_used && !mission_vision_fallback);
    CHECK(!mission_self_ready && !Mission_ManualControlAllowed());

    /* 自身初始化完成但视觉未 READY：初始化不完成、不亮绿灯，但允许人工保底。 */
    CHECK(!Mission_InitTick(20u, true, false));
    CHECK(mission_self_ready && mission_state == MISSION_INIT && !mission_init_complete);
    Mission_NoteValidDigit();
    Mission_NoteReadyLatch();   /* 即便锁存有残留，未完成初始化也不能误亮绿灯 */
    CHECK(!Mission_StatusGreenActive());
    /* 小车自身初始化完成即可手动遥控/机械臂夹方块，即使视觉尚未 READY。 */
    CHECK(Mission_ManualControlAllowed());
    CHECK(!Mission_InitTick(25u, false, false));       /* 后续舵机忙不会清掉自身已完成锁存 */
    CHECK(mission_self_ready && Mission_ManualControlAllowed());
    CHECK(mission_state == MISSION_INIT && !mission_init_complete);

    CHECK(Mission_EnterVisionFallback(1u, 30u));
    CHECK(mission_state == MISSION_AUTO_RUN && auto_used && !auto_done);
    CHECK(mission_vision_fallback && mission_route == 'w' && mission_field == 1u);
    CHECK(!mission_init_complete);
    CHECK(!Mission_StatusGreenActive());        /* 灯控逻辑保持：不以保底冒充视觉初始化成功 */
    CHECK(!Mission_ManualControlAllowed());     /* 自动进行中忽略操控 */
    CHECK(!Mission_EnterVisionFallback(0u, 31u));
    CHECK(!Mission_BeginStart('h', 0u, 32u));
    CHECK(!Mission_ConfirmStart(33u));
    CHECK(!Mission_EnterManualFollow(34u));

    /* 第一次自动机会已经消耗；退出后恢复手动，下一次循迹只能进简单循迹。 */
    CHECK(Mission_RequestExit(40u));
    CHECK(mission_state == MISSION_STANDBY && mission_vision_fallback && auto_used && !auto_done);
    CHECK(Mission_ManualControlAllowed());
    CHECK(!Mission_BeginStart('w', 0u, 41u));
    CHECK(Mission_EnterManualFollow(50u));
    CHECK(mission_state == MISSION_MANUAL_FOLLOW);
    CHECK(Mission_RequestExit(60u));
    CHECK(mission_state == MISSION_STANDBY && Mission_ManualControlAllowed());

    /* 保底也能正常走到 AUTO_DONE，之后仍可恢复手动与反复简单循迹。 */
    Mission_Reset(100u);
    CHECK(!Mission_InitTick(110u, true, false));
    CHECK(Mission_EnterVisionFallback(0u, 120u));
    CHECK(Mission_MarkAutoDone(130u));
    CHECK(mission_state == MISSION_AUTO_DONE && auto_done && auto_used && mission_vision_fallback);
    CHECK(Mission_ManualControlAllowed());
    CHECK(!Mission_StatusGreenActive());
    CHECK(Mission_EnterManualFollow(140u));
    CHECK(mission_state == MISSION_MANUAL_FOLLOW);
    CHECK(Mission_RequestExit(150u) && Mission_ManualControlAllowed());

    /* 重新上电复位全部锁存。 */
    Mission_Reset(200u);
    CHECK(mission_state == MISSION_INIT && !mission_self_ready && !mission_vision_fallback);
    CHECK(!mission_init_complete && !auto_used && !auto_done);
    CHECK(!Mission_ManualControlAllowed());

    /* 正常视觉握手路径仍要求 READY，且不会标成保底。 */
    Mission_NoteValidDigit();
    Mission_NoteReadyLatch();
    CHECK(Mission_InitTick(210u, true, true));
    CHECK(!mission_vision_fallback && mission_state == MISSION_STANDBY);
    CHECK(Mission_BeginStart('h', 0u, 220u));
    CHECK(Mission_ConfirmStart(230u));
    CHECK(mission_state == MISSION_AUTO_RUN && !mission_vision_fallback && auto_used);
}

static void test_red_stop_hold(void)
{
    /* 红/黄灯从实际进入停车起必须给足 7 s，不能沿用旧的 5 s。 */
    CHECK(MISSION_RED_STOP_HOLD_MS == 7000u);
    CHECK(!Mission_RedStopHoldElapsed(6999u, 0u));
    CHECK(Mission_RedStopHoldElapsed(7000u, 0u));
    const uint32_t start = 0xFFFFF000u;
    CHECK(!Mission_RedStopHoldElapsed(start + 3000u, start));
    CHECK(!Mission_RedStopHoldElapsed(start + 6999u, start));
    CHECK(Mission_RedStopHoldElapsed(start + 7000u, start)); /* 回绕后累计满 7000 ms */
}

static void test_green_release_filter(void)
{
    MissionGreenFilter_t f;
    Mission_GreenFilterReset(&f, 0u);
    CHECK(!Mission_GreenReleaseConfirmed(&f, 'r', 1u, 100u));  /* 单帧绿不能提前放行 */
    CHECK(!Mission_GreenReleaseConfirmed(&f, 'r', 1u, 105u));  /* 同一帧重复调用不累计 */
    CHECK(!Mission_GreenReleaseConfirmed(&f, 'e', 1u, 110u));  /* 红覆盖 -> 计数清零 */
    CHECK(!Mission_GreenReleaseConfirmed(&f, 'r', 2u, 115u));
    CHECK(Mission_GreenReleaseConfirmed(&f, 'r', 3u, 150u));   /* 第二帧有效绿到 */
    CHECK(Mission_GreenReleaseConfirmed(&f, 'r', 3u, 155u));   /* 已确认后保持 */

    Mission_GreenFilterReset(&f, 9u);
    CHECK(!Mission_GreenReleaseConfirmed(&f, 'r', 10u, 1000u));
    CHECK(Mission_GreenReleaseConfirmed(&f, 'r', 11u, 1865u)); /* 实车旧节拍865ms，两帧有效应确认 */

    Mission_GreenFilterReset(&f, 20u);
    CHECK(!Mission_GreenReleaseConfirmed(&f, 'r', 21u, 1000u));
    CHECK(!Mission_GreenReleaseConfirmed(&f, 'r', 22u, 2501u)); /* 间隔1501ms，首帧过期 */
    CHECK(Mission_GreenReleaseConfirmed(&f, 'r', 23u, 2530u)); /* 2501帧重新计，2530是第二帧 */
    CHECK(Mission_GreenReleaseConfirmed(&f, 'r', 24u, 3560u));

    Mission_GreenFilterReset(&f, 0u);
    CHECK(Mission_GreenReleaseConfirmed(&f, 'r', 2u, 500u));   /* 两次检查间已到两帧 */

    Mission_GreenFilterReset(&f, 0xFFFFFFFFu);
    CHECK(!Mission_GreenReleaseConfirmed(&f, 'r', 0u, 0xFFFFFF00u));
    CHECK(Mission_GreenReleaseConfirmed(&f, 'r', 1u, 0x00000020u)); /* 序号和tick均回绕 */
    CHECK(!Mission_GreenReleaseConfirmed(NULL, 'r', 2u, 50u));
}

int main(void)
{
    test_pack();
    test_digit_window();
    test_light_vote();
    test_key_edges();
    test_mission();
    test_vision_fallback();
    test_red_stop_hold();
    test_green_release_filter();
    CHECK(checks > 0u);
    if (failures != 0u) {
        printf("FAILED %u/%u checks\n", failures, checks);
        return 1;
    }
    printf("PASS %u checks\n", checks);
    return 0;
}
