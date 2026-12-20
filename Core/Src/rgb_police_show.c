/* ==========================================================================
 * rgb_police_show.c —— 警灯连播秀（WS2812 / PB15 / SPI2+DMA 发送）
 *
 * 灯效算法来自 robocup-police-show handoff 包（main_ws2812_police_show.c），
 * 这里只保留纯灯效部分；发送改为 SPI2＋DMA，不关中断、不阻塞任务。
 *
 * 硬件：
 *   PB15 = SPI2_MOSI → WS2812 DIN（物理接线不变，只把 PB15 切成复用推挽）
 *   PB13(SPI2_SCK) 不动：SPI 内部位时钟照常产生、MOSI 时序不变，
 *     WS2812 不需要时钟线，所以不占用/不翻动 PB13
 *   SPI2 在 APB1=36MHz，pre /16 → 2.25MHz；一个 WS2812 bit 用 3 个 SPI bit：
 *     0 -> 100   1 -> 110
 *   → 0.444us 高 + 0.889us 低 / 0.889us 高 + 0.444us 低（W2812 容差内）
 *   DMA1_Channel5 (SPI2_TX) 后台搬 1800 字节/帧，CPU 不参与。
 *
 * 时序：整场 SHOW_TOTAL_MS = 10344ms 一轮，循环播放；用 HAL_GetTick() 计时。
 * ========================================================================== */
#include "cmsis_os.h"
#include "main.h"
#include "spi.h"
#include "rgb_police_show.h"

/* ---- 灯带/分区基础参数（同 handoff 包）---- */
#define LED_NUM        200u      /* 整帧发送颗数，覆盖名义到 200 的四分区 */
#define EFFECT_N       140u      /* 实际灯带估算颗数：扫场彗星只在 1..EFFECT_N 内跑 */

#define Z1_MASK  (1u << 0)       /* 左外侧 序号 1~50 */
#define Z2_MASK  (1u << 1)       /* 左内侧 序号 51~71 */
#define Z3_MASK  (1u << 2)       /* 右内侧 序号 72~92 */
#define Z4_MASK  (1u << 3)       /* 右外侧 序号 93~200 */
#define LEFT_RED    (Z1_MASK | Z2_MASK)
#define RIGHT_BLUE  (Z3_MASK | Z4_MASK)
#define OUTER_PAIR  (Z1_MASK | Z4_MASK)      /* 左右最外两段 */
#define INNER_PAIR  (Z2_MASK | Z3_MASK)      /* 靠中线的两段 */
#define ALL_BANKS   (LEFT_RED | RIGHT_BLUE)  /* 四个分区全上 */

#define BRIGHT_LEVEL        255u   /* 单侧 / 小负载：满亮 */
#define BRIGHT_OUTER_PAIR   220u   /* 两侧外段同时亮：略降峰值 */
#define BRIGHT_ALL_BANKS    160u   /* 四区同时齐爆：压低总电流，实测这项很关键 */

/* ---- 整组亮灭节目用的节奏表：每行 { 持续毫秒, 这一拍亮哪些分区 } ---- */
typedef struct {
  uint16_t ms;
  uint8_t  mask;
} PoliceStep;

/* #1 经典交替双闪：一轮 820ms */
#define CLASSIC_CYCLE_MS   820u
static const PoliceStep k_classic[] = {
  {  90u, LEFT_RED   },   /* 左红 第1闪 */
  {  70u, 0u         },
  {  90u, LEFT_RED   },   /* 左红 第2闪 */
  { 160u, 0u         },
  {  90u, RIGHT_BLUE },   /* 右蓝 第1闪 */
  {  70u, 0u         },
  {  90u, RIGHT_BLUE },   /* 右蓝 第2闪 */
  { 160u, 0u         },
};

/* #4 四区外↔内交闪：一轮 280ms */
#define WING_ON_MS     85u
#define WING_OFF_MS    55u
#define WING_CYCLE_MS  (2u * (WING_ON_MS + WING_OFF_MS))   /* 280 */
static const PoliceStep k_wing[] = {
  { WING_ON_MS,  OUTER_PAIR },   /* 左外红 + 右外蓝 同时亮 */
  { WING_OFF_MS, 0u         },
  { WING_ON_MS,  INNER_PAIR },   /* 左内红 + 右内蓝 同时亮 */
  { WING_OFF_MS, 0u         },
};

/* #5 左右交替四连闪：一轮 912ms（左四连闪456ms + 右四连蓝456ms） */
#define ALTQUAD_ON_MS    45u
#define ALTQUAD_OFF_MS   42u
#define ALTQUAD_GAP_MS  150u
#define ALTQUAD_SIDE_MS (4u * ALTQUAD_ON_MS + 3u * ALTQUAD_OFF_MS + ALTQUAD_GAP_MS) /* 456 */
#define ALTQUAD_CYCLE_MS (2u * ALTQUAD_SIDE_MS)                                      /* 912 */
static const PoliceStep k_altquad[] = {
  { ALTQUAD_ON_MS,  LEFT_RED }, { ALTQUAD_OFF_MS, 0u },
  { ALTQUAD_ON_MS,  LEFT_RED }, { ALTQUAD_OFF_MS, 0u },
  { ALTQUAD_ON_MS,  LEFT_RED }, { ALTQUAD_OFF_MS, 0u },
  { ALTQUAD_ON_MS,  LEFT_RED }, { ALTQUAD_GAP_MS, 0u },
  { ALTQUAD_ON_MS,  RIGHT_BLUE }, { ALTQUAD_OFF_MS, 0u },
  { ALTQUAD_ON_MS,  RIGHT_BLUE }, { ALTQUAD_OFF_MS, 0u },
  { ALTQUAD_ON_MS,  RIGHT_BLUE }, { ALTQUAD_OFF_MS, 0u },
  { ALTQUAD_ON_MS,  RIGHT_BLUE }, { ALTQUAD_GAP_MS, 0u },
};

/* #6 全带齐爆四连闪：一轮（一簇四连爆+间隔）750ms */
#define ALLQUAD_ON_MS     60u
#define ALLQUAD_OFF_MS    45u
#define ALLQUAD_GAP_MS   375u
#define ALLQUAD_CYCLE_MS (4u * ALLQUAD_ON_MS + 3u * ALLQUAD_OFF_MS + ALLQUAD_GAP_MS) /* 750 */
static const PoliceStep k_allquad[] = {
  { ALLQUAD_ON_MS,  ALL_BANKS }, { ALLQUAD_OFF_MS, 0u },
  { ALLQUAD_ON_MS,  ALL_BANKS }, { ALLQUAD_OFF_MS, 0u },
  { ALLQUAD_ON_MS,  ALL_BANKS }, { ALLQUAD_OFF_MS, 0u },
  { ALLQUAD_ON_MS,  ALL_BANKS }, { ALLQUAD_GAP_MS, 0u },
};

/* ---- 各节目时长与节目单 ---- */
#define CLASSIC_ROUNDS     2u
#define ACT1_DURATION_MS   (CLASSIC_CYCLE_MS * CLASSIC_ROUNDS)        /* 1640 */

#define ROT_LAP_MS          900u
#define ROT_LAPS              2u
#define ACT2_DURATION_MS   (ROT_LAP_MS * ROT_LAPS)                    /* 1800 */

#define CONV_TRAVEL_MS      420u
#define CONV_IMPACT_MS       55u
#define CONV_GAP_MS          95u
#define CONV_CYCLE_MS       (CONV_TRAVEL_MS + CONV_IMPACT_MS + CONV_GAP_MS) /* 570 */
#define CONV_ROUNDS           3u
#define ACT3_DURATION_MS   (CONV_CYCLE_MS * CONV_ROUNDS)              /* 1710 */

#define WING_ROUNDS           4u
#define ACT4_DURATION_MS   (WING_CYCLE_MS * WING_ROUNDS)              /* 1120 */

#define ALTQUAD_ROUNDS        2u
#define ACT5_DURATION_MS   (ALTQUAD_CYCLE_MS * ALTQUAD_ROUNDS)        /* 1824 */

#define ALLQUAD_ROUNDS        3u
#define ACT6_DURATION_MS   (ALLQUAD_CYCLE_MS * ALLQUAD_ROUNDS)        /* 2250 */

#define ACT1_START          0u
#define ACT2_START          (ACT1_START + ACT1_DURATION_MS)           /* 1640 */
#define ACT3_START          (ACT2_START + ACT2_DURATION_MS)           /* 3440 */
#define ACT4_START          (ACT3_START + ACT3_DURATION_MS)           /* 5150 */
#define ACT5_START          (ACT4_START + ACT4_DURATION_MS)           /* 6270 */
#define ACT6_START          (ACT5_START + ACT5_DURATION_MS)           /* 8094 */
#define SHOW_TOTAL_MS       (ACT6_START + ACT6_DURATION_MS)           /* 10344 */

/* ---- 彗星扫场参数 ---- */
#define LEFT_LAST_INDEX    70u                                   /* Z2 最后一颗的下标 */
#define RIGHT_FIRST_INDEX  71u                                   /* Z3 第一颗的下标 */
#define COMET_TAIL_LEN     24u                                   /* 尾巴从亮头往后渐暗的颗数 */
#define COMET_TAIL_Q       (COMET_TAIL_LEN * 256u)               /* Q8 距离 */
#define ROT_SPAN           (EFFECT_N + COMET_TAIL_LEN)           /* 亮头走完整个有效段+尾巴 */
#define CONV_LEFT_SPAN     (LEFT_LAST_INDEX)                     /* 70，0→70 */
#define CONV_RIGHT_SPAN    ((EFFECT_N - 1u) - RIGHT_FIRST_INDEX) /* 68，139→71 */

/* 发送缓冲：200 x 3 = 600 字节（RGB），放 .bss，不占栈 */
static uint8_t s_buf[LED_NUM * 3u];

/* 人眼序号 ordinal（1..200）→ 分区掩码 Z1..Z4 中的一位。
   50 随区域1（Z1，左）；51~71 为区域2 小数半边（Z2，左）；
   72~92 为区域2 大数半边（Z3，右）；93 起随区域3（Z4，右）。 */
static uint8_t zone_mask_of(uint32_t ordinal)
{
  if (ordinal <= 50u)  return Z1_MASK;
  if (ordinal <= 71u)  return Z2_MASK;
  if (ordinal <= 92u)  return Z3_MASK;
  return Z4_MASK;
}

/* 整组块亮灭：选中的分区亮（左边红、右边蓝），没选中的全灭。
   亮度按同时亮的范围选：单侧满亮；两侧外段一起亮用220；四区全上齐爆用160。
   这样既保留视觉冲击，又把两侧高峰值压到约1.4A级别，避免拉塌供电导致 HardFault。 */
static void fill_mask(uint8_t active_mask)
{
  uint8_t level = (uint8_t)BRIGHT_LEVEL;
  if (active_mask == OUTER_PAIR) {
    level = (uint8_t)BRIGHT_OUTER_PAIR;
  } else if (active_mask == ALL_BANKS) {
    level = (uint8_t)BRIGHT_ALL_BANKS;
  }
  for (uint32_t i = 0; i < LED_NUM; i++) {
    uint8_t zm = zone_mask_of(i + 1u);
    uint8_t on = (active_mask & zm) ? 1U : 0U;
    uint8_t r = 0U, g = 0U, b = 0U;
    if (on) {
      if (zm & LEFT_RED) {
        r = level;
      } else {
        b = level;
      }
    }
    s_buf[i * 3 + 0] = r;
    s_buf[i * 3 + 1] = g;
    s_buf[i * 3 + 2] = b;
  }
}

static void clear_buf(void)
{
  for (uint32_t i = 0; i < (uint32_t)sizeof(s_buf); i++) s_buf[i] = 0U;
}

/* 彗星尾巴亮度：dist_q8 是这颗灯落后亮头多少个 Q8 灯位（0 = 亮头正中）。
   二次方衰减：尾巴越长越暗，头部 255 → 尾端 0，到 COMET_TAIL_LEN 颗外全黑。 */
static uint32_t comet_level(int32_t dist_q8)
{
  if (dist_q8 < 0) return 0U;
  uint32_t d = (uint32_t)dist_q8;
  if (d >= COMET_TAIL_Q) return 0U;
  uint32_t r = COMET_TAIL_Q - d;
  return (uint32_t)(((uint64_t)r * (uint64_t)r * 255ULL)
                    / ((uint64_t)COMET_TAIL_Q * (uint64_t)COMET_TAIL_Q));
}

/* 把一颗渐变亮度的灯写进缓冲：左边（下标0~70）发红，右边（下标71起）发蓝。
   调用前缓冲已清零，所以只写自己的颜色通道。 */
static void put_gradient(uint32_t idx, uint32_t level)
{
  if (idx <= LEFT_LAST_INDEX) {
    s_buf[idx * 3u + 0u] = (uint8_t)level;   /* R */
  } else {
    s_buf[idx * 3u + 2u] = (uint8_t)level;   /* B */
  }
}

/* 按节奏表取当前拍要亮的掩码，整组刷新。t_local 在节目内可能跨多轮，按 cycle_ms 取模。 */
static void render_table(uint32_t t_local, const PoliceStep *steps,
                         uint32_t count, uint32_t cycle_ms)
{
  uint32_t t = t_local % cycle_ms;
  uint32_t acc = 0U;
  for (uint32_t k = 0; k < count; k++) {
    acc += (uint32_t)steps[k].ms;
    if (t < acc) {
      fill_mask(steps[k].mask);
      return;
    }
  }
  fill_mask(0U);   /* 理论上到不了：表长应等于 cycle_ms */
}

/* #2 旋转扫场：一颗亮头带 24 颗二次方渐暗尾巴，来回各扫一趟（2026-12-19 晚改）：
     第 1 圈（lap 偶数）：头→尾，亮头从下标 0 往右扫到 EFFECT_N-1，尾巴拖在左边；
     第 2 圈（lap 奇数）：尾→头，亮头从下标 EFFECT_N-1 往左扫回 0，尾巴拖在右边。
   亮头行程用 Q8 定点数 progress_q8 从 0 连续推进到 ROT_SPAN（有效段长+尾巴长），到端点
   自然淡出后折返。颜色只看灯的位置：左半红、右半蓝，所以去程是红→蓝、回程是蓝→红。 */
static void render_rotate(uint32_t t_local)
{
  uint32_t lap  = t_local / ROT_LAP_MS;
  uint32_t t    = t_local % ROT_LAP_MS;
  uint32_t progress_q8 = (uint32_t)(((uint64_t)t * ((uint64_t)ROT_SPAN << 8u)) / (uint64_t)ROT_LAP_MS);

  clear_buf();
  if ((lap & 1u) == 0u) {
    /* 去程（头→尾，向右）：身后是更小的下标 */
    for (uint32_t i = 0; i < EFFECT_N; i++) {
      int32_t dist = (int32_t)progress_q8 + 128 - (int32_t)(i << 8u);  /* +128：亮头对中半颗 */
      uint32_t lv = comet_level(dist);
      if (lv != 0U) put_gradient(i, lv);
    }
  } else {
    /* 回程（尾→头，向左）：亮头实际位置 = (EFFECT_N-1) - progress，身后是更大的下标。
       把 dist 写成 progress + i*256 - (EFFECT_N-1)*256 +128，全程在 int32 范围内。 */
    const int32_t last_q8 = (int32_t)((EFFECT_N - 1u) << 8u);
    for (uint32_t i = 0; i < EFFECT_N; i++) {
      int32_t dist = (int32_t)progress_q8 + (int32_t)(i << 8u) - last_q8 + 128;
      uint32_t lv = comet_level(dist);
      if (lv != 0U) put_gradient(i, lv);
    }
  }
}

/* #3 红蓝对冲扫：红彗星从最左端(下标0)向中线右侧扫，蓝彗星从最右端(139)向中线左侧扫；
   两束同时到达交界后，内区 Z2+Z3 整组满亮 55ms 当"对撞爆点"，全灭 95ms 后下一轮。
   红束尾巴留在它身后（左边低序号），蓝束尾巴留在右边高序号，方向固定不用换尾。 */
static void render_converge(uint32_t t_local)
{
  uint32_t t = t_local % CONV_CYCLE_MS;

  if (t < CONV_TRAVEL_MS) {
    uint32_t left_q8  = (uint32_t)(((uint64_t)t * ((uint64_t)CONV_LEFT_SPAN << 8u))
                                   / (uint64_t)CONV_TRAVEL_MS);
    uint32_t r_drop   = (uint32_t)(((uint64_t)t * ((uint64_t)CONV_RIGHT_SPAN << 8u))
                                   / (uint64_t)CONV_TRAVEL_MS);
    uint32_t right_q8 = ((EFFECT_N - 1u) << 8u) - r_drop;

    clear_buf();
    /* 红束：向右（序号增大）移动，身后是更小的下标 */
    for (uint32_t i = 0; i <= LEFT_LAST_INDEX; i++) {
      int32_t dist = (int32_t)left_q8 + 128 - (int32_t)(i << 8u);
      uint32_t lv = comet_level(dist);
      if (lv != 0U) put_gradient(i, lv);
    }
    /* 蓝束：向左（序号减小）移动，身后是更大的下标 */
    for (uint32_t i = RIGHT_FIRST_INDEX; i < EFFECT_N; i++) {
      int32_t dist = (int32_t)(i << 8u) - (int32_t)right_q8 + 128;
      uint32_t lv = comet_level(dist);
      if (lv != 0U) put_gradient(i, lv);
    }
  } else if (t < (CONV_TRAVEL_MS + CONV_IMPACT_MS)) {
    fill_mask(INNER_PAIR);        /* 对撞爆点：左内红 + 右内蓝 一起满亮 */
  } else {
    clear_buf();                  /* 暗场换气 */
  }
}

/* 整场调度：按节目单时间选当前节目，传给对应 renderer */
static void render_show(uint32_t t_ms)
{
  if (t_ms < ACT2_START) {
    render_table(t_ms - ACT1_START, k_classic,
                 (uint32_t)(sizeof(k_classic) / sizeof(k_classic[0])), CLASSIC_CYCLE_MS);
  } else if (t_ms < ACT3_START) {
    render_rotate(t_ms - ACT2_START);
  } else if (t_ms < ACT4_START) {
    render_converge(t_ms - ACT3_START);
  } else if (t_ms < ACT5_START) {
    render_table(t_ms - ACT4_START, k_wing,
                 (uint32_t)(sizeof(k_wing) / sizeof(k_wing[0])), WING_CYCLE_MS);
  } else if (t_ms < ACT6_START) {
    render_table(t_ms - ACT5_START, k_altquad,
                 (uint32_t)(sizeof(k_altquad) / sizeof(k_altquad[0])), ALTQUAD_CYCLE_MS);
  } else {
    render_table(t_ms - ACT6_START, k_allquad,
                 (uint32_t)(sizeof(k_allquad) / sizeof(k_allquad[0])), ALLQUAD_CYCLE_MS);
  }
}

/* ==========================================================================
 * WS2812 发送 —— SPI2 + DMA1_Channel5
 * ========================================================================== */

#define WS_SPI_BUF_LEN  (LED_NUM * 9u)     /* 200 颗 × 24bit × 3bit = 1800 B */

static uint8_t  ws_spi_buf[WS_SPI_BUF_LEN];
static uint8_t  ws_lut[256][3];            /* 1 个 WS2812 字节 → 3 个 SPI 字节 */
static volatile uint8_t ws_tx_done = 1u;

SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi2_tx;

static void ws_lut_init(void)
{
    for (uint32_t v = 0; v < 256u; v++) {
        uint32_t acc = 0u;
        for (int bit = 7; bit >= 0; bit--) {
            acc = (acc << 3) | (((v >> bit) & 1u) ? 0b110u : 0b100u);
        }
        ws_lut[v][0] = (uint8_t)(acc >> 16);
        ws_lut[v][1] = (uint8_t)(acc >> 8);
        ws_lut[v][2] = (uint8_t)(acc);
    }
}

/* s_buf(RGB) → ws_spi_buf(GRB + 3bit 编码) */
static void ws_encode(const uint8_t *rgb, uint32_t n)
{
    uint32_t o = 0u;
    for (uint32_t i = 0; i < n; i++) {
        const uint8_t g = rgb[i * 3u + 1u];
        const uint8_t r = rgb[i * 3u + 0u];
        const uint8_t b = rgb[i * 3u + 2u];

        ws_spi_buf[o++] = ws_lut[g][0]; ws_spi_buf[o++] = ws_lut[g][1]; ws_spi_buf[o++] = ws_lut[g][2];
        ws_spi_buf[o++] = ws_lut[r][0]; ws_spi_buf[o++] = ws_lut[r][1]; ws_spi_buf[o++] = ws_lut[r][2];
        ws_spi_buf[o++] = ws_lut[b][0]; ws_spi_buf[o++] = ws_lut[b][1]; ws_spi_buf[o++] = ws_lut[b][2];
    }
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI2) {
        ws_tx_done = 1u;
    }
}

/* 初始化 SPI2 + DMA + PB13/PB15（物理接线不变，只是把 PB13/PB15 切到复用功能） */
void RgbPoliceShow_Init(void)
{
    ws_lut_init();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* 只把 PB15 切成 SPI2_MOSI 复用推挽。
       PB13(SPI2_SCK) 保持 GPIO 不动：SPI 主机内部的位时钟照常产生、
       MOSI 照样按时序输出，只是 SCK 脚不翻——WS2812 本来就不需要时钟线，
       这样也不会动到别的引脚。 */
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin   = GPIO_PIN_15;
    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    hspi2.Instance               = SPI2;
    hspi2.Init.Mode              = SPI_MODE_MASTER;
    hspi2.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi2.Init.NSS               = SPI_NSS_SOFT;
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;   /* 36MHz/16 = 2.25MHz */
    hspi2.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi2.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial     = 10;
    (void)HAL_SPI_Init(&hspi2);

    hdma_spi2_tx.Instance                 = DMA1_Channel5;      /* SPI2_TX */
    hdma_spi2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_spi2_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_spi2_tx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_spi2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_spi2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_spi2_tx.Init.Mode                = DMA_NORMAL;
    hdma_spi2_tx.Init.Priority            = DMA_PRIORITY_MEDIUM;
    (void)HAL_DMA_Init(&hdma_spi2_tx);
    __HAL_LINKDMA(&hspi2, hdmatx, hdma_spi2_tx);

    HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

    /* 先发一帧全黑，把灯带清掉 */
    for (uint32_t i = 0; i < WS_SPI_BUF_LEN; i++) ws_spi_buf[i] = 0u;
    ws_tx_done = 0u;
    (void)HAL_SPI_Transmit_DMA(&hspi2, ws_spi_buf, WS_SPI_BUF_LEN);
}

/* 任务：一直循环播放整场节目 */
void RgbPoliceShow_Task(void *argument)
{
    (void)argument;
    uint32_t show_start = HAL_GetTick();

    for (;;) {
        uint32_t now     = HAL_GetTick();
        uint32_t elapsed = now - show_start;
        while (elapsed >= SHOW_TOTAL_MS) {
            show_start += SHOW_TOTAL_MS;
            elapsed    -= SHOW_TOTAL_MS;
        }

        /* 渲染只在 CPU 上算 600 字节，几十微秒 */
        render_show(elapsed);

        /* 等上一帧 DMA 发完再改缓冲 */
        while (!ws_tx_done) {
            osDelay(1);
        }
        ws_encode(s_buf, LED_NUM);
        ws_tx_done = 0u;
        (void)HAL_SPI_Transmit_DMA(&hspi2, ws_spi_buf, WS_SPI_BUF_LEN);

        osDelay(1);
    }
}