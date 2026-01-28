#ifndef WM_RTOS_H
#define WM_RTOS_H

#include "cmsis_os.h"
#include <stdint.h>
#include <stdbool.h>

/* ---- Event types from IO task to Control task ---- */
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
  uint32_t       tick;   /* osKernelGetTickCount() snapshot */
} WM_Event_t;

/* ---- Sensor snapshot (SENSORS task -> CONTROL/LCD) ---- */
typedef struct
{
  uint32_t distance_cm;
  uint8_t  water_level;      /* 0..3 */
  float    temp_user_c;
  float    temp_effective_c;
} WM_Sensors_t;

/* ---- UART message ---- */
#define UART_MSG_MAX 96
typedef struct
{
  char text[UART_MSG_MAX];
} UartMsg_t;

/* ---- RTOS objects (created in freertos.c) ---- */
extern osMessageQueueId_t qEventsHandle;
extern osMessageQueueId_t qUartHandle;
extern osMutexId_t        mxSensorsHandle;
extern osTimerId_t        tmBeepHandle;

/* ---- Shared sensor snapshot ---- */
extern WM_Sensors_t gSensors;

/* ---- Beep request API (timer-driven) ---- */
void Beep_Request(uint8_t count, uint16_t on_ms, uint16_t off_ms);

#endif
