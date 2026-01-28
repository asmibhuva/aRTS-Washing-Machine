/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications (CMSIS-RTOS v2 style)
  ******************************************************************************
  */
/* USER CODE END Header */

#include <stdbool.h>
#include "cmsis_os.h"
#include "main.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

/* ------------------- Types ------------------- */
typedef enum
{
  EVT_NONE = 0,
  EVT_STARTSTOP,
  EVT_PROG_NEXT,
  EVT_MODE_NEXT,
  EVT_DOOR_OPEN,
  EVT_DOOR_CLOSE,
  EVT_VIB_ON,
  EVT_VIB_OFF
} WM_EventType_t;

typedef struct
{
  WM_EventType_t type;
  uint32_t       tick; /* stores microseconds (DWT-based) */
} WM_Event_t;

#define UART_MSG_MAX 96
typedef struct
{
  char text[UART_MSG_MAX];
} UartMsg_t;

/* ------------------- RTOS handles ------------------- */
osMessageQueueId_t qEventsHandle;
osMessageQueueId_t qUartHandle;
osMutexId_t        mxSensorsHandle;
osTimerId_t        tmBeepHandle;

/* ------------------- Beep state ------------------- */
/* Timer tick = 10ms */
static volatile uint8_t  gBeepRemaining = 0;
static volatile uint16_t gBeepOnTicks   = 0;
static volatile uint16_t gBeepOffTicks  = 0;
static volatile uint16_t gBeepCounter   = 0;
static volatile uint8_t  gBeepIsOn      = 0;

/* Fault override to force buzzer ON */
static volatile uint8_t  gBuzzerForceOn = 0;

/* NOTE: This is heavy-handed but acceptable for your demo.
   True RTOS-safe I2C would use a mutex; here you prevent task switches. */
static inline void I2C_Lock(void)   { taskENTER_CRITICAL(); }
static inline void I2C_Unlock(void) { taskEXIT_CRITICAL();  }

/* ------------------- Washing-machine Control types ------------------- */
typedef enum
{
  PH_IDLE = 0,
  PH_FILL,
  PH_WASH,
  PH_RINSE,
  PH_DRAIN,
  PH_SPIN,
  PH_DONE
} WM_Phase_t;

typedef enum
{
  FAULT_NONE = 0,
  FAULT_DOOR,   /* treated as PAUSE */
  FAULT_VIB,    /* treated as PAUSE */
  FAULT_WATER   /* treated as hard fault (requires acknowledge) */
} WM_Fault_t;

static const char* PhaseTo3(WM_Phase_t ph)
{
  switch (ph)
  {
    case PH_IDLE:  return "IDL";
    case PH_FILL:  return "FIL";
    case PH_WASH:  return "WSH";
    case PH_RINSE: return "RIN";
    case PH_DRAIN: return "DRN";
    case PH_SPIN:  return "SPN";
    case PH_DONE:  return "DON";
    default:       return "UNK";
  }
}

static const char* FaultToStr(WM_Fault_t f)
{
  switch (f)
  {
    case FAULT_NONE:  return "NONE";
    case FAULT_DOOR:  return "DOOR";
    case FAULT_VIB:   return "VIB";
    case FAULT_WATER: return "WATER";
    default:          return "UNK";
  }
}

/* =================== Sensors + LCD =================== */
typedef enum
{
  WATER_LEVEL_EMPTY = 0,
  WATER_LEVEL_LOW,
  WATER_LEVEL_MID,
  WATER_LEVEL_HIGH
} WaterLevel_t;

typedef struct
{
  uint32_t     distance_cm;
  WaterLevel_t level;
  float        temp_user_c;
} WM_Sensors_t;

static WM_Sensors_t gSensors = {0};

/* Ultrasonic thresholds (cm) */
#define ULTRA_EMPTY_THRESHOLD_CM  45U
#define ULTRA_LOW_THRESHOLD_CM    35U
#define ULTRA_MID_THRESHOLD_CM    25U

static WaterLevel_t Water_LevelFromDistance(uint32_t distance_cm)
{
  if (distance_cm > ULTRA_EMPTY_THRESHOLD_CM) return WATER_LEVEL_EMPTY;
  if (distance_cm > ULTRA_LOW_THRESHOLD_CM)   return WATER_LEVEL_LOW;
  if (distance_cm > ULTRA_MID_THRESHOLD_CM)   return WATER_LEVEL_MID;
  return WATER_LEVEL_HIGH;
}

static const char* WaterLevel_ToString3(WaterLevel_t lvl)
{
  switch (lvl)
  {
    case WATER_LEVEL_EMPTY: return "EMP";
    case WATER_LEVEL_LOW:   return "LOW";
    case WATER_LEVEL_MID:   return "MID";
    case WATER_LEVEL_HIGH:  return "HIG";
    default:                return "UNK";
  }
}

/* Program-dependent target fill:
   P1->LOW, P2->MID, P3->HIGH */
static WaterLevel_t TargetFillByProgram(uint8_t program_index)
{
  switch (program_index)
  {
    case 0: return WATER_LEVEL_LOW;
    case 1: return WATER_LEVEL_MID;
    default:return WATER_LEVEL_HIGH;
  }
}

/* Temperature clamp by program */
static float ClampTempByProgram(float user_temp, uint8_t program_index)
{
  float tmin, tmax;
  switch (program_index)
  {
    case 0: tmin = 20.0f; tmax = 40.0f; break;
    case 1: tmin = 30.0f; tmax = 60.0f; break;
    default:tmin = 40.0f; tmax = 80.0f; break;
  }
  if (user_temp < tmin) user_temp = tmin;
  if (user_temp > tmax) user_temp = tmax;
  return user_temp;
}

/* =================== LCD (PCF8574 I2C backpack, bit-bang) =================== */
/* SCL=PB8, SDA=PB9 */
#define I2C_SCL_PORT GPIOB
#define I2C_SCL_PIN  GPIO_PIN_8
#define I2C_SDA_PORT GPIOB
#define I2C_SDA_PIN  GPIO_PIN_9

#define LCD_ADDR_7B_0      0x27u
#define LCD_ADDR_7B_1      0x3Fu

#define LCD_BACKLIGHT     0x08
#define LCD_ENABLE        0x04
#define LCD_RW            0x02
#define LCD_RS            0x01

static void DWT_InitOnce(void);
static void delay_us(uint32_t us);
static uint8_t gLcdAddr8 = 0;

/* =================== DWT microsecond time + stats =================== */
static inline uint32_t dwt_us_now(void)
{
  uint32_t div = (SystemCoreClock / 1000000U);
  if (div == 0U) div = 1U;
  return DWT->CYCCNT / div;
}

typedef struct
{
  uint32_t min_v;
  uint32_t max_v;
  uint64_t sum_v;
  uint32_t cnt;
} StatU32_t;

static inline void Stat_Reset(StatU32_t *s)
{
  s->min_v = 0xFFFFFFFFu;
  s->max_v = 0u;
  s->sum_v = 0u;
  s->cnt   = 0u;
}

static inline void Stat_Add(StatU32_t *s, uint32_t v)
{
  if (v < s->min_v) s->min_v = v;
  if (v > s->max_v) s->max_v = v;
  s->sum_v += (uint64_t)v;
  s->cnt++;
}

static inline uint32_t Stat_Avg(const StatU32_t *s)
{
  if (s->cnt == 0u) return 0u;
  return (uint32_t)(s->sum_v / s->cnt);
}

static inline uint32_t Stat_Jitter(const StatU32_t *s)
{
  if (s->cnt == 0u) return 0u;
  return (s->max_v - s->min_v);
}

/* ------------------- Forward declarations ------------------- */
static void BeepTimerCb(void *argument);
static void Task_UART(void *argument);
static void Task_IO(void *argument);
static void Task_Control(void *argument);
static void Task_Sensors(void *argument);
static void Task_LCD(void *argument);

static void SendEvent(WM_EventType_t type);
static void UART_QueuePrintf(const char *fmt, ...);

/* Pretty-print stats in us + ms, and handle empty windows cleanly */
static void UART_PrintStatPeriod(const char *tag, const StatU32_t *s)
{
  if (s->cnt == 0u)
  {
    UART_QueuePrintf("%s: N/A (no samples)\r\n", tag);
    return;
  }
  uint32_t avg = Stat_Avg(s);
  uint32_t jit = Stat_Jitter(s);
  UART_QueuePrintf(
    "%s: min=%lu us (%.3f ms) max=%lu us (%.3f ms) avg=%lu us (%.3f ms) jitter=%lu us (%.3f ms)\r\n",
    tag,
    (unsigned long)s->min_v, (double)s->min_v / 1000.0,
    (unsigned long)s->max_v, (double)s->max_v / 1000.0,
    (unsigned long)avg,      (double)avg / 1000.0,
    (unsigned long)jit,      (double)jit / 1000.0
  );
}

static void UART_PrintStatSimple(const char *tag, const StatU32_t *s)
{
  if (s->cnt == 0u)
  {
    UART_QueuePrintf("%s: N/A (no samples)\r\n", tag);
    return;
  }
  uint32_t avg = Stat_Avg(s);
  UART_QueuePrintf(
    "%s: min=%lu us (%.3f ms) max=%lu us (%.3f ms) avg=%lu us (%.3f ms)\r\n",
    tag,
    (unsigned long)s->min_v, (double)s->min_v / 1000.0,
    (unsigned long)s->max_v, (double)s->max_v / 1000.0,
    (unsigned long)avg,      (double)avg / 1000.0
  );
}

/* Motor helpers */
static void Motor_InitOnce(void);
static void Motor_Stop(void);
static void Motor_SetCW(uint8_t duty_percent);
static void Motor_SetCCW(uint8_t duty_percent);
static void Motor_SetDuty(uint8_t duty_percent);

/* Step-5 helpers */
static uint8_t Ultrasonic_MeasureDistanceCm(uint32_t *distance_cm);
static uint16_t POT_ReadRaw(void);
static float POT_ReadTemperatureUser(void);

/* LCD helpers */
static uint8_t LCD_DetectAddress8(void);
static void LCD_SendInternal(uint8_t data, uint8_t flags);
static void LCD_SendCommand(uint8_t cmd);
static void LCD_SendData(uint8_t data);
static void LCD_Init(void);
static void LCD_Clear(void);
static void LCD_SetCursor(uint8_t col, uint8_t row);
static void LCD_Print(const char *str);

/* =================== DWT timing =================== */
static void DWT_InitOnce(void)
{
  static uint8_t inited = 0;
  if (inited) return;
  inited = 1;

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void delay_us(uint32_t us)
{
  DWT_InitOnce();
  uint32_t start = DWT->CYCCNT;
  uint32_t cycles = (SystemCoreClock / 1000000U) * us;
  while ((DWT->CYCCNT - start) < cycles) { }
}

/* =================== Bit-bang I2C =================== */
static void I2C_Delay(void) { delay_us(12); }

static void I2C_SCL_High(void){ HAL_GPIO_WritePin(I2C_SCL_PORT, I2C_SCL_PIN, GPIO_PIN_SET); I2C_Delay(); }
static void I2C_SCL_Low(void) { HAL_GPIO_WritePin(I2C_SCL_PORT, I2C_SCL_PIN, GPIO_PIN_RESET); I2C_Delay(); }
static void I2C_SDA_High(void){ HAL_GPIO_WritePin(I2C_SDA_PORT, I2C_SDA_PIN, GPIO_PIN_SET); I2C_Delay(); }
static void I2C_SDA_Low(void) { HAL_GPIO_WritePin(I2C_SDA_PORT, I2C_SDA_PIN, GPIO_PIN_RESET); I2C_Delay(); }
static GPIO_PinState I2C_SDA_Read(void){ return HAL_GPIO_ReadPin(I2C_SDA_PORT, I2C_SDA_PIN); }

static void SDA_AsODOutput(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = I2C_SDA_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(I2C_SDA_PORT, &GPIO_InitStruct);
}
static void SDA_AsInput(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = I2C_SDA_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(I2C_SDA_PORT, &GPIO_InitStruct);
}

static void I2C_Start(void){ I2C_SDA_High(); I2C_SCL_High(); I2C_SDA_Low(); I2C_SCL_Low(); }
static void I2C_Stop(void) { I2C_SDA_Low(); I2C_SCL_High(); I2C_SDA_High(); }

/* returns 0=ACK, 1=NACK */
static uint8_t I2C_WriteByte_LL(uint8_t data)
{
  for (int i = 7; i >= 0; i--)
  {
    if (data & (1 << i)) I2C_SDA_High();
    else                 I2C_SDA_Low();

    I2C_SCL_High();
    I2C_SCL_Low();
  }

  SDA_AsInput();
  I2C_SCL_High();
  uint8_t nack = (I2C_SDA_Read() == GPIO_PIN_RESET) ? 0U : 1U;
  I2C_SCL_Low();
  SDA_AsODOutput();
  return nack;
}

static void I2C_WriteBuffer(uint8_t addr8, const uint8_t *buf, uint8_t len)
{
  I2C_Lock();
  I2C_Start();
  (void)I2C_WriteByte_LL(addr8);
  for (uint8_t i = 0; i < len; i++) (void)I2C_WriteByte_LL(buf[i]);
  I2C_Stop();
  I2C_Unlock();
}

/* ------------------- Public API ------------------- */
void Beep_Request(uint8_t count, uint16_t on_ms, uint16_t off_ms)
{
  if (on_ms < 10)  on_ms  = 10;
  if (off_ms < 10) off_ms = 10;

  gBeepRemaining = count;
  gBeepOnTicks   = (uint16_t)(on_ms / 10);
  gBeepOffTicks  = (uint16_t)(off_ms / 10);

  if (gBeepOnTicks == 0)  gBeepOnTicks = 1;
  if (gBeepOffTicks == 0) gBeepOffTicks = 1;

  gBeepCounter = 0;
  gBeepIsOn    = 0;
}

/* ------------------- UART queue printf ------------------- */
static void UART_QueuePrintf(const char *fmt, ...)
{
  if (qUartHandle == NULL) return;

  UartMsg_t m;
  memset(&m, 0, sizeof(m));

  va_list ap;
  va_start(ap, fmt);
  vsnprintf(m.text, UART_MSG_MAX, fmt, ap);
  va_end(ap);

  (void)osMessageQueuePut(qUartHandle, &m, 0U, 0U);
}

static void SendEvent(WM_EventType_t type)
{
  if (qEventsHandle == NULL) return;

  WM_Event_t ev;
  ev.type = type;
  ev.tick = dwt_us_now(); /* microseconds timestamp for latency */
  (void)osMessageQueuePut(qEventsHandle, &ev, 0U, 0U);
}

/* ------------------- Beep timer callback (10ms) ------------------- */
static void BeepTimerCb(void *argument)
{
  (void)argument;

  if (gBuzzerForceOn)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    return;
  }

  if (gBeepRemaining == 0)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
    gBeepIsOn = 0;
    gBeepCounter = 0;
    return;
  }

  gBeepCounter++;

  if (!gBeepIsOn)
  {
    if (gBeepCounter >= gBeepOffTicks)
    {
      gBeepCounter = 0;
      gBeepIsOn = 1;
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    }
  }
  else
  {
    if (gBeepCounter >= gBeepOnTicks)
    {
      gBeepCounter = 0;
      gBeepIsOn = 0;
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
      if (gBeepRemaining > 0) gBeepRemaining--;
    }
  }
}

/* ------------------- UART task ------------------- */
static void Task_UART(void *argument)
{
  (void)argument;
  extern UART_HandleTypeDef huart2;
  UartMsg_t m;

  for (;;)
  {
    if (osMessageQueueGet(qUartHandle, &m, NULL, osWaitForever) == osOK)
      HAL_UART_Transmit(&huart2, (uint8_t*)m.text, (uint16_t)strlen(m.text), HAL_MAX_DELAY);
  }
}

/* ------------------- IO task ------------------- */
static void Task_IO(void *argument)
{
  (void)argument;

  const uint32_t IO_PERIOD_MS  = 10;
  const uint32_t DEBOUNCE_MS   = 30;
  const uint32_t LONG_PRESS_MS = 700;

  uint8_t b1_prev = 1, b1_now = 1;
  uint8_t mode_prev = 1, mode_now = 1;

  bool b1_pressed = false;
  uint32_t b1_press_tick = 0;

  bool mode_pressed = false;
  uint32_t mode_press_tick = 0;

  uint8_t door_prev = 1;
  uint8_t vib_prev  = 0;

  /* ---- timing stats ---- */
  uint32_t last_loop_us = dwt_us_now();
  StatU32_t st_period;
  Stat_Reset(&st_period);
  uint32_t last_report_tick = osKernelGetTickCount();

  b1_prev   = (uint8_t)HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13);
  mode_prev = (uint8_t)HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7);
  door_prev = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10);
  vib_prev  = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5);

  for (;;)
  {
    /* period measurement */
    uint32_t now_us = dwt_us_now();
    uint32_t per_us = now_us - last_loop_us;
    last_loop_us = now_us;
    Stat_Add(&st_period, per_us);

    if ((osKernelGetTickCount() - last_report_tick) >= 5000U)
    {
      last_report_tick = osKernelGetTickCount();
      UART_PrintStatPeriod("IO period", &st_period);
      Stat_Reset(&st_period);
    }

    uint32_t now = osKernelGetTickCount();

    /* B1 PC13 */
    b1_now = (uint8_t)HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13);

    if ((b1_prev == 1U) && (b1_now == 0U)) { b1_pressed = true; b1_press_tick = now; }

    if ((b1_prev == 0U) && (b1_now == 1U))
    {
      if (b1_pressed)
      {
        uint32_t dur = now - b1_press_tick;
        if (dur >= DEBOUNCE_MS)
        {
          if (dur < LONG_PRESS_MS) SendEvent(EVT_STARTSTOP);
          else                     SendEvent(EVT_PROG_NEXT);
        }
      }
      b1_pressed = false;
    }
    b1_prev = b1_now;

    /* Mode PC7 */
    mode_now = (uint8_t)HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7);

    if ((mode_prev == 1U) && (mode_now == 0U)) { mode_pressed = true; mode_press_tick = now; }

    if ((mode_prev == 0U) && (mode_now == 1U))
    {
      if (mode_pressed)
      {
        uint32_t dur = now - mode_press_tick;
        if (dur >= DEBOUNCE_MS) SendEvent(EVT_MODE_NEXT);
      }
      mode_pressed = false;
    }
    mode_prev = mode_now;

    /* Door PA10 (closed = LOW) */
    uint8_t door_now = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10);
    if (door_now != door_prev)
    {
      osDelay(10);
      door_now = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10);
      if (door_now != door_prev)
      {
        if (door_now == 0U) SendEvent(EVT_DOOR_CLOSE);
        else                SendEvent(EVT_DOOR_OPEN);
        door_prev = door_now;
      }
    }

    /* Vibration PB5 (active HIGH) */
    uint8_t vib_now = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5);
    if (vib_now != vib_prev)
    {
      osDelay(10);
      vib_now = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5);
      if (vib_now != vib_prev)
      {
        if (vib_now != 0U) SendEvent(EVT_VIB_ON);
        else               SendEvent(EVT_VIB_OFF);
        vib_prev = vib_now;
      }
    }

    osDelay(IO_PERIOD_MS);
  }
}

/* ------------------- Motor helpers ------------------- */
static uint8_t motor_inited = 0;

static void Motor_InitOnce(void)
{
  if (motor_inited) return;
  motor_inited = 1;

  extern TIM_HandleTypeDef htim4;
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  Motor_Stop();
}

static void Motor_Stop(void)
{
  extern TIM_HandleTypeDef htim4;
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET); /* IN1 */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET); /* IN2 */
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
}

static void Motor_SetDuty(uint8_t duty_percent)
{
  if (duty_percent > 100) duty_percent = 100;
  extern TIM_HandleTypeDef htim4;
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim4);
  if (arr == 0) arr = 1;
  uint32_t ccr = (arr * duty_percent) / 100U;
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, ccr);
}

static void Motor_SetCW(uint8_t duty_percent)
{
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
  Motor_SetDuty(duty_percent);
}

static void Motor_SetCCW(uint8_t duty_percent)
{
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);
  Motor_SetDuty(duty_percent);
}

/* =================== Ultrasonic + Pot =================== */
static uint8_t Ultrasonic_MeasureDistanceCm(uint32_t *distance_cm)
{
  /* TRIG: PA8, ECHO: PA9 */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
  delay_us(2);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
  delay_us(10);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);

  uint32_t waited = 0;
  while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
  {
    delay_us(5);
    waited += 5;
    if (waited >= 30000U) return 0;
  }

  uint32_t pw = 0;
  while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_SET)
  {
    delay_us(2);
    pw += 2;
    if (pw >= 30000U) return 0;
  }

  *distance_cm = pw / 58U;
  return 1;
}

static uint16_t POT_ReadRaw(void)
{
  extern ADC_HandleTypeDef hadc1;
  if (HAL_ADC_Start(&hadc1) != HAL_OK) return 0;
  if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) { HAL_ADC_Stop(&hadc1); return 0; }
  uint16_t v = (uint16_t)HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);
  return v;
}

static float POT_ReadTemperatureUser(void)
{
  uint16_t raw = POT_ReadRaw();
  const float T_MIN = 20.0f;
  const float T_MAX = 80.0f;
  float ratio = (float)raw / 4095.0f;
  return T_MIN + (T_MAX - T_MIN) * ratio;
}

/* =================== LCD detect/init/print =================== */
static uint8_t LCD_DetectAddress8(void)
{
  if (gLcdAddr8 != 0U) return gLcdAddr8;

  const uint8_t candidates7b[] = { LCD_ADDR_7B_0, LCD_ADDR_7B_1 };
  for (unsigned i = 0; i < (unsigned)(sizeof(candidates7b)/sizeof(candidates7b[0])); i++)
  {
    uint8_t addr8 = (uint8_t)(candidates7b[i] << 1);
    I2C_Lock(); I2C_Start(); uint8_t nack = I2C_WriteByte_LL(addr8); I2C_Stop(); I2C_Unlock();
    if (nack == 0U) { gLcdAddr8 = addr8; return gLcdAddr8; }
  }

  for (uint8_t a7 = 1U; a7 < 127U; a7++)
  {
    uint8_t addr8 = (uint8_t)(a7 << 1);
    I2C_Lock(); I2C_Start(); uint8_t nack = I2C_WriteByte_LL(addr8); I2C_Stop(); I2C_Unlock();
    if (nack == 0U) { gLcdAddr8 = addr8; return gLcdAddr8; }
  }
  return 0U;
}

static void LCD_SendInternal(uint8_t data, uint8_t flags)
{
  uint8_t addr8 = LCD_DetectAddress8();
  if (addr8 == 0U) return;

  uint8_t high = data & 0xF0;
  uint8_t low  = (uint8_t)((data << 4) & 0xF0);

  uint8_t buf[4];
  buf[0] = high | flags | LCD_BACKLIGHT | LCD_ENABLE;
  buf[1] = high | flags | LCD_BACKLIGHT;
  buf[2] = low  | flags | LCD_BACKLIGHT | LCD_ENABLE;
  buf[3] = low  | flags | LCD_BACKLIGHT;

  I2C_WriteBuffer(addr8, buf, 4);
}

static void LCD_SendCommand(uint8_t cmd){ LCD_SendInternal(cmd, 0x00); osDelay(2); }
static void LCD_SendData(uint8_t data)  { LCD_SendInternal(data, LCD_RS); }

static void LCD_Init(void)
{
  uint8_t addr8 = LCD_DetectAddress8();
  if (addr8 == 0U) return;

  osDelay(50);

  uint8_t seq[2];
  seq[0] = 0x30 | LCD_BACKLIGHT | LCD_ENABLE;
  seq[1] = 0x30 | LCD_BACKLIGHT;
  I2C_WriteBuffer(addr8, seq, 2); osDelay(5);
  I2C_WriteBuffer(addr8, seq, 2); osDelay(5);
  I2C_WriteBuffer(addr8, seq, 2); osDelay(5);

  seq[0] = 0x20 | LCD_BACKLIGHT | LCD_ENABLE;
  seq[1] = 0x20 | LCD_BACKLIGHT;
  I2C_WriteBuffer(addr8, seq, 2); osDelay(5);

  LCD_SendCommand(0x28);
  LCD_SendCommand(0x08);
  LCD_SendCommand(0x01); osDelay(2);
  LCD_SendCommand(0x06);
  LCD_SendCommand(0x0C);
}

static void LCD_Clear(void){ LCD_SendCommand(0x01); osDelay(2); }
static void LCD_SetCursor(uint8_t col, uint8_t row)
{
  uint8_t addr = (row == 0) ? (uint8_t)(0x00 + col) : (uint8_t)(0x40 + col);
  LCD_SendCommand((uint8_t)(0x80 | addr));
}
static void LCD_Print(const char *str){ while (*str) { LCD_SendData((uint8_t)(*str)); str++; } }

/* =================== Task_Sensors =================== */
static void Task_Sensors(void *argument)
{
  (void)argument;
  uint32_t last_ultra = 0;
  uint32_t last_pot   = 0;

  /* ---- timing stats ---- */
  uint32_t last_loop_us = dwt_us_now();
  StatU32_t st_period, st_ultra_exec;
  Stat_Reset(&st_period);
  Stat_Reset(&st_ultra_exec);
  uint32_t last_report_tick = osKernelGetTickCount();

  for (;;)
  {
    uint32_t now_us = dwt_us_now();
    Stat_Add(&st_period, (now_us - last_loop_us));
    last_loop_us = now_us;

    uint32_t now = osKernelGetTickCount();

    if ((now - last_ultra) >= 500U)
    {
      last_ultra = now;
      uint32_t dist = 0;

      uint32_t t0 = dwt_us_now();
      uint8_t ok = Ultrasonic_MeasureDistanceCm(&dist);
      uint32_t ex = dwt_us_now() - t0;
      Stat_Add(&st_ultra_exec, ex);

      if (ok)
      {
        WaterLevel_t lvl = Water_LevelFromDistance(dist);
        if (mxSensorsHandle) osMutexAcquire(mxSensorsHandle, osWaitForever);
        gSensors.distance_cm = dist;
        gSensors.level       = lvl;
        if (mxSensorsHandle) osMutexRelease(mxSensorsHandle);
      }
    }

    if ((now - last_pot) >= 1000U)
    {
      last_pot = now;
      float t_user = POT_ReadTemperatureUser();
      if (mxSensorsHandle) osMutexAcquire(mxSensorsHandle, osWaitForever);
      gSensors.temp_user_c = t_user;
      if (mxSensorsHandle) osMutexRelease(mxSensorsHandle);
    }

    if ((osKernelGetTickCount() - last_report_tick) >= 5000U)
    {
      last_report_tick = osKernelGetTickCount();
      UART_PrintStatPeriod("SENS period", &st_period);
      UART_PrintStatSimple("ULTRA exec", &st_ultra_exec);
      Stat_Reset(&st_period);
      Stat_Reset(&st_ultra_exec);
    }

    osDelay(20);
  }
}

/* =================== Timings (NOW REALISTICALLY DIFFERENT PER MODE) =================== */
typedef struct { uint32_t fill, wash, rinse, drain, spin; } ModeTimes_t;

/*
  Mode totals are intentionally different now:
  M1 Quick      ~45s
  M2 Normal     ~60s
  M3 Intensive  ~75s
*/
static const ModeTimes_t gModeTimes[3] =
{
  {  7000, 14000,  9000,  6000,  9000 }, /* M1 = 45s */
  { 11000, 17000, 14000,  8000, 10000 }, /* M2 = 60s */
  { 15000, 20000, 16000,  9000, 15000 }  /* M3 = 75s */
};

static uint32_t TotalModeMs(uint8_t mode)
{
  const ModeTimes_t *t = &gModeTimes[mode];
  return t->fill + t->wash + t->rinse + t->drain + t->spin;
}

/* Wash/Rinse/Spin duty per program */
static const uint8_t gProgDuty[3][3] =
{
  { 25, 30, 70 }, /* P1 */
  { 35, 40, 80 }, /* P2 */
  { 45, 50, 90 }  /* P3 */
};

/* Fill/Drain realistic timing guards */
#define WM_FILL_MIN_TIME_MS    2000U
#define WM_FILL_MAX_TIME_MS   20000U
#define WM_DRAIN_MIN_TIME_MS   2000U
#define WM_DRAIN_MAX_TIME_MS  20000U

static uint32_t PhaseNominalMs(uint8_t mode, WM_Phase_t ph)
{
  const ModeTimes_t *t = &gModeTimes[mode];
  switch (ph)
  {
    case PH_FILL:  return t->fill;
    case PH_WASH:  return t->wash;
    case PH_RINSE: return t->rinse;
    case PH_DRAIN: return t->drain;
    case PH_SPIN:  return t->spin;
    default:       return 0U;
  }
}

static uint32_t RemainingMs(uint8_t mode, WM_Phase_t ph, uint32_t phase_start, uint32_t now)
{
  if (ph == PH_DONE) return 0U;
  if (ph == PH_IDLE) return TotalModeMs(mode);

  uint32_t rem = 0U;
  uint32_t cur = PhaseNominalMs(mode, ph);
  uint32_t el  = now - phase_start;
  if (el < cur) rem += (cur - el);

  const WM_Phase_t seq[] = { PH_FILL, PH_WASH, PH_RINSE, PH_DRAIN, PH_SPIN };
  bool add = false;
  for (unsigned i=0;i<5;i++)
  {
    if (!add)
    {
      if (seq[i] == ph) add = true;
    }
    else
    {
      rem += PhaseNominalMs(mode, seq[i]);
    }
  }
  return rem;
}

/* =================== Task_LCD =================== */
static void Task_LCD(void *argument)
{
  (void)argument;

  uint32_t last_loop_us = dwt_us_now();
  StatU32_t st_period, st_lcd_exec;
  Stat_Reset(&st_period);
  Stat_Reset(&st_lcd_exec);
  uint32_t last_report_tick = osKernelGetTickCount();

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_SET);
  osDelay(20);

  gLcdAddr8 = 0;
  uint8_t a = LCD_DetectAddress8();
  UART_QueuePrintf("LCD addr8=0x%02X\r\n", a);

  if (a == 0U) for(;;) osDelay(1000);

  LCD_Init();
  LCD_Clear();

  extern volatile uint8_t  gUiProg;
  extern volatile uint8_t  gUiMode;
  extern volatile uint8_t  gUiRun;
  extern volatile uint8_t  gUiPhase;
  extern volatile uint8_t  gUiFault;
  extern volatile uint32_t gUiRemSec;
  extern volatile int16_t  gUiTempC;

  for (;;)
  {
    uint32_t now_us = dwt_us_now();
    Stat_Add(&st_period, (now_us - last_loop_us));
    last_loop_us = now_us;

    WM_Sensors_t s = {0};
    if (mxSensorsHandle) osMutexAcquire(mxSensorsHandle, osWaitForever);
    s = gSensors;
    if (mxSensorsHandle) osMutexRelease(mxSensorsHandle);

    char l1[17], l2[17];

    const char *ph = (gUiFault != 0) ? "FLT" : PhaseTo3((WM_Phase_t)gUiPhase);

    snprintf(l1, sizeof(l1), "P%u M%u R:%s %s",
             (unsigned)(gUiProg+1),
             (unsigned)(gUiMode+1),
             gUiRun ? "ON " : "OFF",
             ph);
    l1[16] = '\0';

    if (gUiFault == 0)
    {
      snprintf(l2, sizeof(l2), "T:%2dC L:%s%3lus",
               (int)gUiTempC,
               WaterLevel_ToString3(s.level),
               (unsigned long)gUiRemSec);
    }
    else
    {
      snprintf(l2, sizeof(l2), "ERR:%-12s", FaultToStr((WM_Fault_t)gUiFault));
    }
    l2[16] = '\0';

    uint32_t t0 = dwt_us_now();

    LCD_SetCursor(0,0); LCD_Print("                ");
    LCD_SetCursor(0,0); LCD_Print(l1);

    LCD_SetCursor(0,1); LCD_Print("                ");
    LCD_SetCursor(0,1); LCD_Print(l2);

    uint32_t ex = dwt_us_now() - t0;
    Stat_Add(&st_lcd_exec, ex);

    if ((osKernelGetTickCount() - last_report_tick) >= 5000U)
    {
      last_report_tick = osKernelGetTickCount();
      UART_PrintStatPeriod("LCD period", &st_period);
      UART_PrintStatSimple("LCD exec", &st_lcd_exec);
      Stat_Reset(&st_period);
      Stat_Reset(&st_lcd_exec);
    }

    osDelay(500);
  }
}

/* =================== UI shared vars (written by control, read by LCD) =================== */
volatile uint8_t  gUiProg   = 0;
volatile uint8_t  gUiMode   = 0;
volatile uint8_t  gUiRun    = 0;
volatile uint8_t  gUiPhase  = 0;
volatile uint8_t  gUiFault  = 0;
volatile uint32_t gUiRemSec = 0;
volatile int16_t  gUiTempC  = 0;

/* =================== CONTROL task (PAUSE/RESUME on DOOR/VIB) =================== */
static void Task_Control(void *argument)
{
  (void)argument;

  Motor_InitOnce();

  uint8_t program_index = 0; /* P1,P2,P3 */
  uint8_t mode_index    = 0; /* M1,M2,M3 */

  uint8_t running       = 0; /* user requested running */
  uint8_t paused        = 0; /* pause due to DOOR/VIB */

  WM_Phase_t phase      = PH_IDLE;
  WM_Fault_t fault      = FAULT_NONE;

  uint8_t door_closed   = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET) ? 1 : 0;
  uint8_t vib_active    = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) != GPIO_PIN_RESET) ? 1 : 0;

  uint32_t phase_start  = osKernelGetTickCount();
  uint32_t pause_start  = 0;

  uint8_t  dir = 0;
  uint32_t last_dir_toggle = phase_start;

  /* ---- timing stats ---- */
  uint32_t last_loop_us = dwt_us_now();
  StatU32_t st_ctrl_period, st_evt_lat;
  Stat_Reset(&st_ctrl_period);
  Stat_Reset(&st_evt_lat);
  uint32_t last_report_tick = osKernelGetTickCount();

  UART_QueuePrintf("CONTROL: started\r\n");

  for (;;)
  {
    uint32_t now_us = dwt_us_now();
    Stat_Add(&st_ctrl_period, (now_us - last_loop_us));
    last_loop_us = now_us;

    /* -------- consume events -------- */
    WM_Event_t ev;
    while (osMessageQueueGet(qEventsHandle, &ev, NULL, 0) == osOK)
    {
      uint32_t lat_us = dwt_us_now() - ev.tick;
      Stat_Add(&st_evt_lat, lat_us);

      switch (ev.type)
      {
        case EVT_DOOR_OPEN:
          door_closed = 0;
          UART_QueuePrintf("Door: OPEN\r\n");
          Beep_Request(1, 200, 60);

          /* PAUSE instead of restart */
          if (running && !paused && fault == FAULT_NONE)
          {
            paused = 1;
            fault  = FAULT_DOOR;
            pause_start = osKernelGetTickCount();
            Motor_Stop();
            UART_QueuePrintf("WM PAUSE: DOOR\r\n");
          }
          break;

        case EVT_DOOR_CLOSE:
          door_closed = 1;
          UART_QueuePrintf("Door: CLOSED\r\n");
          Beep_Request(2, 80, 80);

          /* RESUME if paused by DOOR and no other blocking condition */
          if (paused && fault == FAULT_DOOR && vib_active == 0)
          {
            uint32_t now = osKernelGetTickCount();
            /* freeze time: shift phase_start by pause duration */
            phase_start += (now - pause_start);
            last_dir_toggle += (now - pause_start);

            paused = 0;
            fault  = FAULT_NONE;
            gBuzzerForceOn = 0;
            UART_QueuePrintf("WM RESUME: DOOR cleared\r\n");
            Beep_Request(1, 150, 50);
          }
          break;

        case EVT_VIB_ON:
          vib_active = 1;
          UART_QueuePrintf("Vibration: ON\r\n");

          /* PAUSE instead of restart */
          if (running && !paused && fault == FAULT_NONE)
          {
            paused = 1;
            fault  = FAULT_VIB;
            pause_start = osKernelGetTickCount();
            Motor_Stop();
            UART_QueuePrintf("WM PAUSE: VIB\r\n");
          }
          break;

        case EVT_VIB_OFF:
          vib_active = 0;
          UART_QueuePrintf("Vibration: OFF\r\n");

          /* RESUME if paused by VIB and door is closed */
          if (paused && fault == FAULT_VIB && door_closed)
          {
            uint32_t now = osKernelGetTickCount();
            phase_start += (now - pause_start);
            last_dir_toggle += (now - pause_start);

            paused = 0;
            fault  = FAULT_NONE;
            gBuzzerForceOn = 0;
            UART_QueuePrintf("WM RESUME: VIB cleared\r\n");
            Beep_Request(1, 150, 50);
          }
          break;

        case EVT_PROG_NEXT:
          if (!running && !paused && fault == FAULT_NONE)
          {
            program_index = (uint8_t)((program_index + 1U) % 3U);
            UART_QueuePrintf("Program -> P%u\r\n", (unsigned)(program_index + 1U));
            Beep_Request(1, 80, 50);
          }
          break;

        case EVT_MODE_NEXT:
          if (!running && !paused && fault == FAULT_NONE)
          {
            mode_index = (uint8_t)((mode_index + 1U) % 3U);
            UART_QueuePrintf("Mode -> M%u\r\n", (unsigned)(mode_index + 1U));
            Beep_Request(1, 120, 80);
          }
          break;

        case EVT_STARTSTOP:
          /* If WATER fault: allow acknowledge/clear only */
          if (fault == FAULT_WATER)
          {
            UART_QueuePrintf("Clearing WATER fault\r\n");
            fault = FAULT_NONE;
            paused = 0;
            running = 0;
            phase = PH_IDLE;
            Motor_Stop();
            gBuzzerForceOn = 0;
            Beep_Request(2, 60, 60);
            break;
          }

          /* If paused by DOOR/VIB, treat STARTSTOP as user stop */
          if (paused)
          {
            UART_QueuePrintf("WM STOP: user (from pause)\r\n");
            running = 0;
            paused  = 0;
            fault   = FAULT_NONE;
            phase   = PH_IDLE;
            Motor_Stop();
            gBuzzerForceOn = 0;
            Beep_Request(1, 100, 50);
            break;
          }

          if (!running)
          {
            if (!door_closed) { UART_QueuePrintf("START blocked: door open\r\n"); Beep_Request(3,60,60); break; }
            if (vib_active)   { UART_QueuePrintf("START blocked: vibration\r\n"); Beep_Request(3,60,60); break; }

            running = 1;
            phase   = PH_FILL;
            phase_start = osKernelGetTickCount();
            last_dir_toggle = phase_start;
            dir = 0;

            UART_QueuePrintf("WM START: P%u M%u -> FILL\r\n",
                             (unsigned)(program_index + 1U),
                             (unsigned)(mode_index + 1U));
            Beep_Request(1, 150, 50);
          }
          else
          {
            UART_QueuePrintf("WM STOP: user\r\n");
            running = 0;
            phase   = PH_IDLE;
            Motor_Stop();
            Beep_Request(1, 100, 50);
          }
          break;

        default:
          break;
      }
    }

    /* -------- relay + buzzer -------- */
    if (fault == FAULT_WATER)
    {
      gBuzzerForceOn = 1;
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
    }
    else if (fault == FAULT_DOOR || fault == FAULT_VIB)
    {
      /* pause: relay OFF, buzzer can beep but not forced ON forever */
      gBuzzerForceOn = 0;
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
    }
    else
    {
      gBuzzerForceOn = 0;
      if (running && door_closed && !vib_active) HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
      else                                      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
    }

    /* -------- read sensors snapshot -------- */
    WM_Sensors_t s;
    if (mxSensorsHandle) osMutexAcquire(mxSensorsHandle, osWaitForever);
    s = gSensors;
    if (mxSensorsHandle) osMutexRelease(mxSensorsHandle);

    float temp_eff = ClampTempByProgram(s.temp_user_c, program_index);

    /* -------- phase machine + motor patterns + WATER logic -------- */
    if (running && !paused && (fault == FAULT_NONE))
    {
      uint32_t now = osKernelGetTickCount();
      uint32_t elapsed = now - phase_start;

      const ModeTimes_t *tm = &gModeTimes[mode_index];
      uint8_t wash_spd  = gProgDuty[program_index][0];
      uint8_t rinse_spd = gProgDuty[program_index][1];
      uint8_t spin_spd  = gProgDuty[program_index][2];

      switch (phase)
      {
        case PH_FILL:
        {
          Motor_Stop();

          WaterLevel_t target = TargetFillByProgram(program_index);
          bool level_ok = (s.level >= target);

          if ((elapsed >= WM_FILL_MIN_TIME_MS) && level_ok)
          {
            phase = PH_WASH;
            phase_start = now;
            last_dir_toggle = now;
            dir = 0;
            UART_QueuePrintf("Phase -> WASH (level ok)\r\n");
          }
          else if ((elapsed >= WM_FILL_MAX_TIME_MS) && !level_ok)
          {
            UART_QueuePrintf("WATER FAULT in FILL\r\n");
            running = 0;
            paused  = 0;
            fault   = FAULT_WATER;
            phase   = PH_IDLE;
            Motor_Stop();
          }
          else if (elapsed >= tm->fill)
          {
            phase = PH_WASH;
            phase_start = now;
            last_dir_toggle = now;
            dir = 0;
            UART_QueuePrintf("Phase -> WASH (time)\r\n");
          }
          break;
        }

        case PH_WASH:
          if ((now - last_dir_toggle) >= 3000U) { last_dir_toggle = now; dir ^= 1U; }
          if (dir == 0) Motor_SetCW(wash_spd);
          else          Motor_SetCCW(wash_spd);

          if (elapsed >= tm->wash)
          {
            phase = PH_RINSE;
            phase_start = now;
            last_dir_toggle = now;
            dir = 0;
            UART_QueuePrintf("Phase -> RINSE\r\n");
          }
          break;

        case PH_RINSE:
          if ((now - last_dir_toggle) >= 2000U) { last_dir_toggle = now; dir ^= 1U; }
          if (dir == 0) Motor_SetCW(rinse_spd);
          else          Motor_SetCCW(rinse_spd);

          if (elapsed >= tm->rinse)
          {
            phase = PH_DRAIN;
            phase_start = now;
            UART_QueuePrintf("Phase -> DRAIN\r\n");
          }
          break;

        case PH_DRAIN:
        {
          Motor_Stop();
          bool drained_ok = (s.level == WATER_LEVEL_EMPTY || s.level == WATER_LEVEL_LOW);

          if ((elapsed >= WM_DRAIN_MIN_TIME_MS) && drained_ok)
          {
            phase = PH_SPIN;
            phase_start = now;
            UART_QueuePrintf("Phase -> SPIN (drained)\r\n");
          }
          else if ((elapsed >= WM_DRAIN_MAX_TIME_MS) && !drained_ok)
          {
            UART_QueuePrintf("WATER FAULT in DRAIN\r\n");
            running = 0;
            paused  = 0;
            fault   = FAULT_WATER;
            phase   = PH_IDLE;
            Motor_Stop();
          }
          else if (elapsed >= tm->drain)
          {
            phase = PH_SPIN;
            phase_start = now;
            UART_QueuePrintf("Phase -> SPIN (time)\r\n");
          }
          break;
        }

        case PH_SPIN:
          Motor_SetCW(spin_spd);

          if (elapsed >= tm->spin)
          {
            running = 0;
            phase = PH_DONE;
            Motor_Stop();
            UART_QueuePrintf("DONE: cycle complete\r\n");
            Beep_Request(5, 80, 80);
          }
          break;

        default:
          break;
      }

      /* update UI */
      gUiProg   = program_index;
      gUiMode   = mode_index;
      gUiRun    = 1;
      gUiPhase  = (uint8_t)phase;
      gUiFault  = (uint8_t)fault;

      uint32_t rem = RemainingMs(mode_index, phase, phase_start, now);
      gUiRemSec = (rem + 500U) / 1000U;
      gUiTempC  = (int16_t)(temp_eff + 0.5f);
    }
    else
    {
      /* STOPPED OR PAUSED:
         Show "remaining time" as:
         - if paused: frozen remaining time computed at pause_start
         - if stopped/idle: total duration of selected mode (instead of 0s)
      */
      uint32_t now = osKernelGetTickCount();
      uint32_t now_eff = (paused ? pause_start : now);

      gUiProg   = program_index;
      gUiMode   = mode_index;
      gUiRun    = (paused ? 0 : 0);
      gUiPhase  = (uint8_t)((fault == FAULT_NONE) ? ((phase == PH_DONE) ? PH_DONE : PH_IDLE) : phase);
      gUiFault  = (uint8_t)fault;

      uint32_t rem_ms;
      if (paused && (fault == FAULT_DOOR || fault == FAULT_VIB))
        rem_ms = RemainingMs(mode_index, phase, phase_start, now_eff);
      else if (!running && phase == PH_IDLE)
        rem_ms = TotalModeMs(mode_index);
      else if (!running && phase == PH_DONE)
        rem_ms = 0;
      else
        rem_ms = TotalModeMs(mode_index);

      gUiRemSec = (rem_ms + 500U) / 1000U;
      gUiTempC  = (int16_t)(ClampTempByProgram(s.temp_user_c, program_index) + 0.5f);
      Motor_Stop();
    }

    if ((osKernelGetTickCount() - last_report_tick) >= 5000U)
    {
      last_report_tick = osKernelGetTickCount();
      UART_PrintStatPeriod("CTRL period", &st_ctrl_period);
      UART_PrintStatSimple("EVT latency", &st_evt_lat);
      Stat_Reset(&st_ctrl_period);
      Stat_Reset(&st_evt_lat);
    }

    osDelay(10);
  }
}

/* ------------------- MX_FREERTOS_Init ------------------- */
void MX_FREERTOS_Init(void)
{
  DWT_InitOnce();

  qEventsHandle   = osMessageQueueNew(16, sizeof(WM_Event_t), NULL);
  qUartHandle     = osMessageQueueNew(12, sizeof(UartMsg_t), NULL);
  mxSensorsHandle = osMutexNew(NULL);

  tmBeepHandle = osTimerNew(BeepTimerCb, osTimerPeriodic, NULL, NULL);
  if (tmBeepHandle != NULL) osTimerStart(tmBeepHandle, 10);

  (void)osThreadNew(Task_UART, NULL, &(osThreadAttr_t){
    .name="uartTask", .stack_size=512*4, .priority=osPriorityLow });

  (void)osThreadNew(Task_IO, NULL, &(osThreadAttr_t){
    .name="ioTask", .stack_size=512*4, .priority=osPriorityHigh });

  (void)osThreadNew(Task_Control, NULL, &(osThreadAttr_t){
    .name="ctrlTask", .stack_size=1024*4, .priority=osPriorityAboveNormal });

  (void)osThreadNew(Task_Sensors, NULL, &(osThreadAttr_t){
    .name="sensTask", .stack_size=1024*4, .priority=osPriorityNormal });

  (void)osThreadNew(Task_LCD, NULL, &(osThreadAttr_t){
    .name="lcdTask", .stack_size=1024*4, .priority=osPriorityBelowNormal });

  UART_QueuePrintf("RTOS: started\r\n");
  UART_QueuePrintf("Mode totals: M1=%lus M2=%lus M3=%lus\r\n",
                   (unsigned long)(TotalModeMs(0)/1000U),
                   (unsigned long)(TotalModeMs(1)/1000U),
                   (unsigned long)(TotalModeMs(2)/1000U));
  Beep_Request(2, 100, 100);
}
