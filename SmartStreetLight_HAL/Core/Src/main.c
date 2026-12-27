/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Smart Street Light System - CSE331L Group 8 (HAL version)
  ******************************************************************************
  * Board: STM32F103C8T6 "Blue Pill", STM32 HAL, clock = HSI 8 MHz
  *
  * Pin map:
  *   PA0  - LDR / 10k divider (ADC1_IN0). More light -> higher value.
  *   PA6  - LED1   (TIM3_CH1 PWM)
  *   PA7  - LED2   (TIM3_CH2 PWM)
  *   PB0  - LED3   (TIM3_CH3 PWM)
  *   PB1  - buzzer (TIM3_CH4, 1 kHz tone)
  *   PB6  - OLED SCL (I2C1)
  *   PB7  - OLED SDA (I2C1)
  *   PC13 - on-board LED heartbeat (blinks = program running)
  *
  * Behaviour:
  *   DAY        bright          -> lamps off
  *   AFTERNOON  medium light    -> lamps 10..40 %, dimmer light = brighter lamps
  *   NIGHT      dark            -> lamps 40..100 %, darker = brighter
  *   Mode changes use hysteresis + a 1 s debounce so they don't flicker;
  *   the lamps fade smoothly and a short beep marks each mode change.
  *   The 0.96" SSD1306 OLED (I2C 0x3C) shows mode, light % and lamp %.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* LDR values are raw ADC 0..4095 (calibrated in the lab) */
#define LDR_DAY          1000u   /* above this -> DAY   (flashlight ~1775, room ~405) */
#define LDR_NIGHT         200u   /* below this -> NIGHT (dim ~75, covered ~30)        */
#define LDR_DARKEST        40u   /* at/below this -> lamps 100 %                      */
#define HYST_DAY          100u   /* dead band around LDR_DAY                          */
#define HYST_NIGHT         40u   /* dead band around LDR_NIGHT                        */
#define MODE_DEBOUNCE_MS 1000u   /* a new mode must hold this long                    */

#define AFT_MIN           100u   /* lamp permille at the bright end of AFTERNOON */
#define AFT_MAX           400u   /* lamp permille at the dark end of AFTERNOON   */
#define NIGHT_MAX        1000u   /* lamp permille in full darkness               */
#define FADE_MS_FULL     4000u   /* ms for a full 0 -> 100 % fade (bigger = slower) */

#define BUZZER_ON_CCR     500u   /* 50 % duty at 1 kHz: works for active + passive */
#define BEEP_MS            80u
#define DISPLAY_PERIOD_MS 200u
#define OLED_ADDR      (0x3Cu << 1)   /* HAL wants the 8-bit address (0x78) */
#define OLED_TIMEOUT_MS    50u
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
/* Debug block: watch it in CubeIDE "Live Expressions" (g_dbg) or with monitor.ps1 */
struct dbg {
  uint32_t magic;      /* 0x01ED1306 marker              */
  uint32_t ldr;        /* raw 0..4095                    */
  uint32_t mode;       /* 0 DAY, 1 AFTERNOON, 2 NIGHT    */
  uint32_t target;     /* lamp target, permille          */
  uint32_t out;        /* lamp output now, permille      */
  uint32_t oled_ok;    /* 1 = display answered           */
  uint32_t oled_err;   /* I2C errors                     */
  uint32_t frames;     /* display frames sent            */
};
volatile struct dbg g_dbg __attribute__((used));

enum { DAY, AFTERNOON, NIGHT };
static const char *const mode_name[] = { "DAY", "AFTERNOON", "NIGHT" };

static uint8_t fb[8][128];       /* what we want on screen        */
static uint8_t shown[8][128];    /* what the OLED last received   */
static uint8_t page_ok[8];       /* 1 = shown[p] matches the OLED */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
static void     i2c_bus_recover(void);
static int      oled_write(uint8_t ctrl, uint8_t *data, uint16_t len);
static int      oled_init(void);
static int      oled_flush(int force);
static void     fb_clear(void);
static void     text(int x, int page, const char *s);
static void     text2(int x, int page, const char *s);
static void     text_pct(int x, int y, const char *label, uint32_t pct);
static int      slen(const char *s);
static uint32_t ldr_read(void);
static void     lamps(uint32_t permille);
static void     buzzer(int on);
static int      mode_for(uint32_t ldr, int cur);
static uint32_t lamp_target(int mode, uint32_t ldr);
static void     draw(int mode, uint32_t ldr, uint32_t out);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ======================= LDR (ADC1 channel 0) ======================= */
/* Average of 16 conversions, 0..4095 */
static uint32_t ldr_read(void)
{
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++)
  {
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    sum += HAL_ADC_GetValue(&hadc1);
  }
  return sum / 16u;
}

/* ======================= Lamps + buzzer (TIM3 PWM) ======================= */
/* Brightness 0..1000 as the eye sees it. PWM = brightness^2 (gamma 2), so the
 * fade looks even instead of jumping at the start. */
static void lamps(uint32_t permille)
{
  if (permille > 1000u) permille = 1000u;
  uint32_t pwm = (permille * permille + 500u) / 1000u;   /* 0..1000 */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);     /* LED1 PA6 */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm);     /* LED2 PA7 */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pwm);     /* LED3 PB0 */
}

static void buzzer(int on)
{
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, on ? BUZZER_ON_CCR : 0u);  /* PB1 */
}

/* ======================= Light logic ======================= */
/* Mode from light level. The current mode's border is moved outward
 * (hysteresis), so it is easier to stay in a mode than to enter it. */
static int mode_for(uint32_t ldr, int cur)
{
  uint32_t day_th   = (cur == DAY)   ? LDR_DAY - HYST_DAY     : LDR_DAY + HYST_DAY;
  uint32_t night_th = (cur == NIGHT) ? LDR_NIGHT + HYST_NIGHT : LDR_NIGHT - HYST_NIGHT;

  if (ldr > day_th)   return DAY;
  if (ldr < night_th) return NIGHT;
  return AFTERNOON;
}

/* Straight line from (v_hi -> out_hi) to (v_lo -> out_lo), clamped */
static uint32_t lerp(uint32_t v, uint32_t v_hi, uint32_t v_lo, uint32_t out_hi, uint32_t out_lo)
{
  if (v >= v_hi) return out_hi;
  if (v <= v_lo) return out_lo;
  return out_hi + (v_hi - v) * (out_lo - out_hi) / (v_hi - v_lo);
}

/* Lamp brightness (permille) for a mode and light level */
static uint32_t lamp_target(int mode, uint32_t ldr)
{
  switch (mode)
  {
    case DAY:       return 0;                                                   /* off        */
    case AFTERNOON: return lerp(ldr, LDR_DAY, LDR_NIGHT, AFT_MIN, AFT_MAX);     /* 10 -> 40 % */
    case NIGHT:     return lerp(ldr, LDR_NIGHT, LDR_DARKEST, AFT_MAX, NIGHT_MAX); /* 40 -> 100 % */
    default:        return NIGHT_MAX;
  }
}

/* ======================= OLED (SSD1306 over I2C1) ======================= */
/* Free a slave that holds SDA low (e.g. after a reset in the middle of a
 * transfer): clock SCL 9 times by hand, then send a STOP. */
static void i2c_bus_recover(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin   = OLED_SCL_Pin | OLED_SDA_Pin;
  g.Mode  = GPIO_MODE_OUTPUT_OD;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOB, OLED_SCL_Pin | OLED_SDA_Pin, GPIO_PIN_SET);
  HAL_GPIO_Init(GPIOB, &g);

  for (int i = 0; i < 9; i++)
  {
    HAL_GPIO_WritePin(GPIOB, OLED_SCL_Pin, GPIO_PIN_RESET); for (volatile int d = 0; d < 20; d++) { }
    HAL_GPIO_WritePin(GPIOB, OLED_SCL_Pin, GPIO_PIN_SET);   for (volatile int d = 0; d < 20; d++) { }
  }
  HAL_GPIO_WritePin(GPIOB, OLED_SDA_Pin, GPIO_PIN_RESET);   for (volatile int d = 0; d < 20; d++) { }
  HAL_GPIO_WritePin(GPIOB, OLED_SDA_Pin, GPIO_PIN_SET);     /* STOP: SDA rises while SCL high */
  HAL_GPIO_DeInit(GPIOB, OLED_SCL_Pin | OLED_SDA_Pin);       /* MspInit sets them to I2C again */
}

/* Send [ctrl byte][data...] to the OLED. ctrl 0x00 = commands, 0x40 = pixels.
 * Returns 0 when the display acknowledged everything. */
static int oled_write(uint8_t ctrl, uint8_t *data, uint16_t len)
{
  HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, ctrl, I2C_MEMADD_SIZE_8BIT,
                                           data, len, OLED_TIMEOUT_MS);
  if (st == HAL_OK) return 0;

  g_dbg.oled_err++;
  if (st == HAL_TIMEOUT || st == HAL_BUSY)      /* bus stuck: reset it */
  {
    HAL_I2C_DeInit(&hi2c1);
    i2c_bus_recover();
    HAL_I2C_Init(&hi2c1);
  }
  return -1;
}

static int oled_init(void)
{
  static uint8_t init_cmds[] = {
    0xAE,             /* display off                       */
    0xD5, 0x80,       /* clock divide                      */
    0xA8, 0x3F,       /* multiplex 64                      */
    0xD3, 0x00,       /* display offset 0                  */
    0x40,             /* start line 0                      */
    0x8D, 0x14,       /* charge pump on                    */
    0x20, 0x02,       /* PAGE addressing: every row is addressed explicitly */
    0xA1, 0xC8,       /* flip so text is the right way up  */
    0xDA, 0x12,       /* COM pins                          */
    0x81, 0xCF,       /* contrast                          */
    0xD9, 0xF1,       /* pre-charge                        */
    0xDB, 0x40,       /* VCOMH                             */
    0xA4, 0xA6,       /* show RAM, normal (not inverted)   */
    0x2E,             /* scrolling off                     */
    0xAF              /* display on                        */
  };
  for (int p = 0; p < 8; p++) page_ok[p] = 0;
  return oled_write(0x00, init_cmds, sizeof init_cmds);
}

/* Send only the pages (8-pixel rows) that changed. Each page first sets its
 * own row + column 0, so a glitch can never shift data into other rows.
 * force = 1 re-sends everything (periodic self-heal). */
static int oled_flush(int force)
{
  for (int p = 0; p < 8; p++)
  {
    int same = page_ok[p] && !force;
    for (int x = 0; same && x < 128; x++) same = (fb[p][x] == shown[p][x]);
    if (same) continue;

    uint8_t pos[] = { (uint8_t)(0xB0 | p), 0x00, 0x10 };   /* page p, column 0 */
    if (oled_write(0x00, pos, sizeof pos) || oled_write(0x40, fb[p], 128))
    {
      for (int q = 0; q < 8; q++) page_ok[q] = 0;          /* resend all later */
      return -1;
    }
    for (int x = 0; x < 128; x++) shown[p][x] = fb[p][x];
    page_ok[p] = 1;
  }
  return 0;
}

/* 5x7 font, ASCII 0x20..0x5A (lower case is drawn as upper case) */
static const uint8_t font[][5] = {
  {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
  {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
  {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x08,0x2A,0x1C,0x2A,0x08},{0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
  {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
  {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
  {0x00,0x08,0x14,0x22,0x41},{0x14,0x14,0x14,0x14,0x14},{0x41,0x22,0x14,0x08,0x00},{0x02,0x01,0x51,0x09,0x06},
  {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x01,0x01},{0x3E,0x41,0x41,0x51,0x32},
  {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
  {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x04,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
  {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x7F,0x20,0x18,0x20,0x7F},
  {0x63,0x14,0x08,0x14,0x63},{0x03,0x04,0x78,0x04,0x03},{0x61,0x51,0x49,0x45,0x43},
};

static const uint8_t *glyph(char c)
{
  if (c >= 'a' && c <= 'z') c = (char)(c - 32);
  if (c < 0x20 || c > 0x5A) c = '?';
  return font[c - 0x20];
}

static void fb_clear(void)
{
  for (int p = 0; p < 8; p++)
    for (int x = 0; x < 128; x++)
      fb[p][x] = 0;
}

static int slen(const char *s) { int n = 0; while (s[n]) n++; return n; }

/* Normal text: 6 px per char, one page (8 px) high */
static void text(int x, int page, const char *s)
{
  for (; *s && x <= 122; s++, x += 6)
  {
    const uint8_t *g = glyph(*s);
    for (int i = 0; i < 5; i++) fb[page][x + i] = g[i];
  }
}

/* Double size text: 12 px per char, two pages high */
static void text2(int x, int page, const char *s)
{
  for (; *s && x <= 116; s++, x += 12)
  {
    const uint8_t *g = glyph(*s);
    for (int i = 0; i < 5; i++)
    {
      uint16_t col = 0;
      for (int b = 0; b < 8; b++) if (g[i] & (1u << b)) col |= (uint16_t)(3u << (2 * b));
      for (int d = 0; d < 2; d++)
      {
        fb[page][x + 2 * i + d]     = (uint8_t)col;
        fb[page + 1][x + 2 * i + d] = (uint8_t)(col >> 8);
      }
    }
  }
}

/* Normal text at any pixel row y (0..56), so lines can be spaced freely */
static void text_y(int x, int y, const char *s)
{
  if (y < 0)  y = 0;
  if (y > 56) y = 56;
  int page = y / 8, shift = y % 8;
  for (; *s && x <= 122; s++, x += 6)
  {
    const uint8_t *g = glyph(*s);
    for (int i = 0; i < 5; i++)
    {
      uint16_t col = (uint16_t)(g[i] << shift);
      fb[page][x + i] |= (uint8_t)col;
      if (shift && page < 7) fb[page + 1][x + i] |= (uint8_t)(col >> 8);
    }
  }
}

/* "LABEL: NN%" at pixel row y */
static void text_pct(int x, int y, const char *label, uint32_t pct)
{
  char buf[20];
  int i = 0;
  if (pct > 100u) pct = 100u;
  while (*label) buf[i++] = *label++;
  buf[i++] = ':';
  buf[i++] = ' ';
  if (pct >= 100u) buf[i++] = '1';
  if (pct >= 10u)  buf[i++] = (char)('0' + (pct / 10u) % 10u);
  buf[i++] = (char)('0' + pct % 10u);
  buf[i++] = '%';
  buf[i] = 0;
  text_y(x, y, buf);
}

static void draw(int mode, uint32_t ldr, uint32_t out)
{
  fb_clear();
  text(10, 0, "SMART STREET LIGHT");
  const char *m = mode_name[mode];
  text2((128 - slen(m) * 12) / 2 + 1, 2, m);
  text_pct(4, 40, "LIGHT", ldr * 100u / 4095u);   /* rows 40-47           */
  text_pct(4, 52, "LAMP", (out + 5u) / 10u);     /* rows 52-59: 4 px gap */
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();

  /* USER CODE BEGIN 2 */
  HAL_ADCEx_Calibration_Start(&hadc1);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);   /* LED1   */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);   /* LED2   */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);   /* LED3   */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);   /* buzzer */

  HAL_Delay(50);                              /* OLED power-up */
  g_dbg.magic   = 0x01ED1306u;
  g_dbg.oled_ok = (oled_init() == 0);

  /* Self-test: splash screen, lamps fade up + down, beep */
  fb_clear();
  text2(10, 2, "CSE331L");
  text(22, 5, "GROUP 8 BOOT");
  if (g_dbg.oled_ok) oled_flush(1);
  for (int p = 0; p <= 1000; p += 10)  { lamps((uint32_t)p); HAL_Delay(10); }   /* 1 s up   */
  for (int p = 1000; p >= 0; p -= 10)  { lamps((uint32_t)p); HAL_Delay(10); }   /* 1 s down */
  buzzer(1);
  HAL_Delay(120);
  buzzer(0);

  uint32_t ldr_f = ldr_read() * 8u;           /* slow filter, x8 */
  int      mode  = mode_for(ldr_f / 8u, AFTERNOON);
  uint32_t pending_since = 0;
  uint32_t out = 0, beep_until = 0, fade_acc = 0;
  uint32_t t_fade = HAL_GetTick(), t_disp = 0, t_beat = 0, t_retry = 0, t_full = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now = HAL_GetTick();

    /* 1. Read the light level (filtered) */
    ldr_f += ldr_read();
    ldr_f -= ldr_f / 8u;
    uint32_t ldr = ldr_f / 8u;

    /* 2. Pick the mode; a change must hold for MODE_DEBOUNCE_MS */
    int want = mode_for(ldr, mode);
    if (want != mode)
    {
      if (!pending_since) pending_since = now ? now : 1;
      else if (now - pending_since >= MODE_DEBOUNCE_MS)
      {
        mode = want;
        pending_since = 0;
        beep_until = now + BEEP_MS;           /* short beep on every mode change */
      }
    }
    else
    {
      pending_since = 0;
    }

    /* 3. Fade the lamps smoothly towards the target */
    uint32_t target = lamp_target(mode, ldr);
    fade_acc += (now - t_fade) * 1000u;
    t_fade = now;
    uint32_t step = fade_acc / FADE_MS_FULL;
    fade_acc %= FADE_MS_FULL;
    if (out < target) out = (target - out > step) ? out + step : target;
    else              out = (out - target > step) ? out - step : target;
    lamps(out);

    buzzer((int32_t)(beep_until - now) > 0);

    /* 4. Update the OLED every 200 ms */
    if (now - t_disp >= DISPLAY_PERIOD_MS)
    {
      t_disp = now;
      if (!g_dbg.oled_ok && now - t_retry >= 1000u)      /* display missing: retry */
      {
        t_retry = now;
        g_dbg.oled_ok = (oled_init() == 0);
      }
      if (g_dbg.oled_ok)
      {
        draw(mode, ldr, out);
        int full = (now - t_full >= 2000u);              /* self-heal every 2 s */
        if (full) t_full = now;
        if (oled_flush(full) == 0) g_dbg.frames++;
        else g_dbg.oled_ok = 0;
      }
    }

    /* 5. Heartbeat LED on PC13 */
    if (now - t_beat >= 500u)
    {
      t_beat = now;
      HAL_GPIO_TogglePin(HEARTBEAT_GPIO_Port, HEARTBEAT_Pin);
    }

    g_dbg.ldr    = ldr;
    g_dbg.mode   = (uint32_t)mode;
    g_dbg.target = target;
    g_dbg.out    = out;
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration: HSI 8 MHz, no PLL
  *        SYSCLK = HCLK = PCLK1 = PCLK2 = 8 MHz, ADC clock = 4 MHz
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function: channel 0 (PA0), single conversion
  * @retval None
  */
static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function: 100 kHz standard mode (OLED)
  * @retval None
  */
static void MX_I2C1_Init(void)
{
  /* USER CODE BEGIN I2C1_Init 0 */
  i2c_bus_recover();   /* free the bus in case the OLED was left mid-transfer */
  /* USER CODE END I2C1_Init 0 */

  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function: 1 kHz PWM, duty 0..1000
  *        8 MHz / (7+1) = 1 MHz tick, period 1000 ticks = 1 kHz
  * @retval None
  */
static void MX_TIM3_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 8 - 1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 1000 - 1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK) Error_Handler();

  HAL_TIM_MspPostInit(&htim3);
}

/**
  * @brief GPIO Initialization Function: PC13 heartbeat LED
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Configure GPIO pin Output Level (PC13 LED is active low: SET = off) */
  HAL_GPIO_WritePin(HEARTBEAT_GPIO_Port, HEARTBEAT_Pin, GPIO_PIN_SET);

  /* Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = HEARTBEAT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(HEARTBEAT_GPIO_Port, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  *         The PC13 LED blinks fast so you can see something went wrong.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
    HAL_GPIO_TogglePin(HEARTBEAT_GPIO_Port, HEARTBEAT_Pin);
    for (volatile uint32_t d = 0; d < 100000u; d++) { }
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif /* USE_FULL_ASSERT */
