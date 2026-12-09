/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "FATFS_SD.h"
#include "LCD.h"
#include "CAN.h"
#include "stdio.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "checkpoint.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

CAN_HandleTypeDef hcan1;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi3;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

osThreadId defaultTaskHandle;
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_SPI1_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_SPI3_Init(void);
static void MX_USART2_UART_Init(void);
void StartDefaultTask(void const * argument);

/* USER CODE BEGIN PFP */

extern volatile uint16_t Timer1, Timer2;

uint8_t Buffer[25] = {0};
uint8_t Space[] = " - ";
uint8_t StartMSG[] = "Starting I2C Scanning: \r\n";
uint8_t EndMSG[] = "Done! \r\n\r\n";





/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#define DBG_LOG_BUF_SIZE 2048u                 /* must be a power of 2 */
static char dbgLogBuf[DBG_LOG_BUF_SIZE];
static volatile uint32_t dbgLogHead = 0, dbgLogTail = 0;
static volatile uint32_t dbgLogDropped = 0;

/* Safe from any task, ISR, or before the scheduler starts */
static void DbgLog_PutChar(char c)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint32_t next = (dbgLogHead + 1u) & (DBG_LOG_BUF_SIZE - 1u);
  if (next != dbgLogTail) {
    dbgLogBuf[dbgLogHead] = c;
    dbgLogHead = next;
  } else {
    dbgLogDropped++;                           /* buffer full: drop */
  }
  __set_PRIMASK(primask);
}

static size_t DbgLog_Read(char *dst, size_t max)
{
  size_t n = 0;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  while (n < max && dbgLogTail != dbgLogHead) {
    dst[n++] = dbgLogBuf[dbgLogTail];
    dbgLogTail = (dbgLogTail + 1u) & (DBG_LOG_BUF_SIZE - 1u);
  }
  __set_PRIMASK(primask);
  return n;
}


TaskHandle_t StartSdTask = NULL;
TaskHandle_t LCD_Task = NULL;
TaskHandle_t ThrottleCanTask = NULL;
QueueHandle_t lcdUpdateQueue = NULL;
static QueueHandle_t canLogQueue = NULL;
TaskHandle_t ServoTask = NULL;
static StaticTask_t ServoTaskTCB;
static StackType_t ServoTaskStack[128];

#define LCD_SD_STATUS_LENGTH (LCD_COLS + 1U)


static void SetSdLcdStatus(const char *status)
{
  LCD_Update update = {0};
  update.type = LCD_UPDATE_SD_STATUS;
  snprintf(update.data.sdStatus, sizeof(update.data.sdStatus), "%s", status);
  // xQueueOverwrite(lcdUpdateQueue, &update);
  xQueueSend(lcdUpdateQueue, &update, 0);
}

static void SetSdLcdError(const char *operation, FRESULT result)
{
  char status[LCD_SD_STATUS_LENGTH];
  snprintf(status, sizeof(status), "SD: %s ERR %u",
           operation, (unsigned)result);
  SetSdLcdStatus(status);
}

#define GPS_FIX_TIMEOUT_MS  1500u   /* no fix message this long = GPS gone */
#define OLD_SPEED_HOLD_MS   5000u
#define WHEEL_MAX_AGE_MS    300u
#define SPEED_REDRAW_MS     200u

/* Average mph of all wheels reporting recently */
static bool GetWheelMph(float *mph)
{
  static const uint8_t wheels[] = {0, 1, 2, 3};
  float sum = 0.0f;
  int n = 0;
  WheelData w;
  for (unsigned i = 0; i < sizeof wheels; i++) {
    if (CAN_GetWheel(wheels[i], WHEEL_MAX_AGE_MS, &w)) {
      sum += w.mph_filt;
      n++;
    }
  }
  if (n == 0) return false;
  *mph = sum / (float)n;
  return true;
}


// static void vLCD_Task(void *pvParameters)
// {
//   (void)pvParameters;
//   static LCD_Handle lcd;
//   LCD_Update update;

//   LCD_Init(&lcd, &hspi3, GPIOB, GPIO_PIN_4, GPIOB, GPIO_PIN_6);
//   LCD_DisplaySpeed(&lcd, 0.0f, 2);
//   LCD_DisplayTime(&lcd, 0, false);
//   LCD_PrintLinePadded(&lcd, 3, "SD: STARTING");
//   bool hasSpeed = false;
//   bool has_fix = false;
//   uint32_t last_GPSLock = 0;
//   float last_speed = 0.0f;
//   //lcdUpdateQueue = xQueueCreate(8, sizeof(LCD_Update));
//   for (;;)
//   {
//     if (xQueueReceive(lcdUpdateQueue, &update, portMAX_DELAY) == pdPASS)
//     {
//       // if (update.type == LCD_UPDATE_SD_STATUS)
//       // {
//       //   LCD_PrintLinePadded(&lcd, 3, update.data.sdStatus);
//       // }
//       if(update.type == LCD_UPDATE_CHECKPOINT)
//       {
//         printf("inside checkpoint update\r\n");
//         LCD_DisplayCheckpointDelta(&lcd, update.data.checkpoint.checkpoint_idx, update.data.checkpoint.delta_ms, true);
//       }
//       else if (update.type == LCD_UPDATE_CAN_MESSAGE)
//       {
//         CAN_Message *message = &update.data.canMessage;
//         uint64_t raw_data = CAN_Message_ToU64(message);
//         uint32_t base_id = message->id & 0xFFFFFFC0;
//         printf("LCD task received CAN message: ID=0x%X, extended=%d, DLC=%d\r\n",
//                (unsigned)message->id, (int)message->is_extended,
//                (int)message->dlc);
//         if(!has_fix && message->is_extended && base_id == 117815488u){
//           // float vel   = extract_float32(raw_data, 32);
//           // if(vel > 0.0f){
//           //   LCD_DisplaySpeed(&lcd, vel, 3);
//           // }
//           WheelData w;
//           printf("HELLO Checking wheel data for node 3\r\n");
//           if (CAN_GetWheel(3, 300, &w)) {
//               LCD_DisplaySpeed(&lcd, w.mph_filt, 3);   /* state 3 = RPM-derived speed */
//           }
//         }
//         if (message->id == 0x007u)
//         {
//           // printf("GPS speed message received\r\n");
//           has_fix = extract_bits(raw_data, 0, 1) != 0;

//           float speed_mph =
//               (float)extract_bits(raw_data, 1, 20) * SPEED_SCALE;
//           last_speed = speed_mph;
//           if(has_fix){
//             last_GPSLock = HAL_GetTick();
//           }
//           if(!has_fix && (HAL_GetTick() - last_GPSLock < 5000)){
//             speed_mph = last_speed;
//             LCD_DisplaySpeed(&lcd, speed_mph, 1);
//           }else if(!has_fix && (HAL_GetTick() - last_GPSLock >= 5000)){
//             LCD_DisplaySpeed(&lcd, speed_mph, 2);
//             hasSpeed = false;
//           }else{
//             LCD_DisplaySpeed(&lcd, speed_mph, 0);
//           }
//           if(has_fix && !hasSpeed){
//             hasSpeed = true;
//           }
//         }
//         else if (message->id == 0x002u)
//         {
//           bool has_time = extract_bits(raw_data, 0, 1) != 0;
//           if (has_time)
//           {
//             uint64_t unix_time_ms = (uint64_t)(TIME_OFFSET * 1000.0) +
//                                     extract_bits(raw_data, 8, 40);
//             uint32_t seconds_since_midnight =
//                 (uint32_t)((unix_time_ms / 1000u) % 86400u);
//             LCD_DisplayTime(&lcd, seconds_since_midnight, true);
//           }
//           else
//           {
//             LCD_DisplayTime(&lcd, 0, false);
//           }
//         }
//       }
//     }
//   }
// }

static void vLCD_Task(void *pvParameters)
{
  (void)pvParameters;
  static LCD_Handle lcd;
  LCD_Update update;

  float    gps_speed      = 0.0f;
  float    last_good_gps  = 0.0f;
  bool     gps_fix        = false;
  bool     ever_fixed     = false;
  uint32_t last_fix_tick  = 0;

  int      shown_state    = -1;
  int32_t  shown_tenths   = -1;
  uint32_t last_draw      = 0;

  LCD_Init(&lcd, &hspi3, GPIOB, GPIO_PIN_4, GPIOB, GPIO_PIN_6);
  LCD_DisplaySpeed(&lcd, 0.0f, 2);            /* SPEED: WAITING */
  LCD_DisplayTime(&lcd, 0, false);
  LCD_PrintLinePadded(&lcd, 3, "SD: STARTING");

  for (;;)
  {
    /* Wake on a message, or at least every 100 ms */
    if (xQueueReceive(lcdUpdateQueue, &update, pdMS_TO_TICKS(100)) == pdPASS)
    {
      if (update.type == LCD_UPDATE_CHECKPOINT)
      {
        LCD_DisplayCheckpointDelta(&lcd, update.data.checkpoint.checkpoint_idx,
                                   update.data.checkpoint.delta_ms, true);
      }
      else if (update.type == LCD_UPDATE_CAN_MESSAGE)
      {
        CAN_Message *message = &update.data.canMessage;
        uint64_t raw_data = CAN_Message_ToU64(message);

        if (message->id == 0x007u)            /* GPS speed: just record state */
        {
          gps_fix   = extract_bits(raw_data, 0, 1) != 0;
          gps_speed = (float)extract_bits(raw_data, 1, 20) * SPEED_SCALE;
          if (gps_fix) {
            last_good_gps = gps_speed;
            last_fix_tick = HAL_GetTick();
            ever_fixed    = true;
          }
        }
        else if (message->id == 0x002u)       /* GPS time */
        {
          bool has_time = extract_bits(raw_data, 0, 1) != 0;
          if (has_time) {
            uint64_t unix_time_ms = (uint64_t)(TIME_OFFSET * 1000.0) +
                                    extract_bits(raw_data, 8, 40);
            LCD_DisplayTime(&lcd, (uint32_t)((unix_time_ms / 1000u) % 86400u), true);
          } else {
            LCD_DisplayTime(&lcd, 0, false);
          }
        }
      }
    }

    /* Pick the speed source, at most every 200 ms */
    uint32_t now = HAL_GetTick();
    if (now - last_draw < SPEED_REDRAW_MS) continue;
    last_draw = now;

    bool  fix_fresh = ever_fixed && gps_fix &&
                      (now - last_fix_tick) < GPS_FIX_TIMEOUT_MS;
    float wheel_mph;
    float spd = 0.0f;
    int   state;

    if (fix_fresh) {
      state = 0; spd = gps_speed;                          /* GPS */
    } else if (GetWheelMph(&wheel_mph)) {
      state = 3; spd = wheel_mph;                          /* wheels */
    } else if (ever_fixed && (now - last_fix_tick) < OLD_SPEED_HOLD_MS) {
      state = 1; spd = last_good_gps;                      /* stale GPS */
    } else {
      state = 2;                                           /* waiting */
    }

    /* Redraw only when the visible value changes */
    int32_t tenths = (int32_t)(spd * 10.0f + 0.5f);
    if (state != shown_state || tenths != shown_tenths) {
      LCD_DisplaySpeed(&lcd, spd, state);
      shown_state  = state;
      shown_tenths = tenths;
    }
  }
}

static void vCAN_RxTask(void *pvParameters)
{
  (void)pvParameters;
  CAN_Comm_SetRxTask(xTaskGetCurrentTaskHandle());
  //printf("CAN RX task started\r\n");
  for (;;)
  {
    //printf("Starting CAN RX task!\n");
    CAN_Message message;
    while (CAN_Comm_Pop(&message))
    {
      /* Keep the receiver draining promptly; the LCD only needs GPS speed. */
      //printf("CAN RX PARSING MESSAGE\n");
      if (!message.is_extended &&
          ((message.id == 0x007u && message.dlc >= 3) ||
           (message.id == 0x002u && message.dlc >= 6)))
      {
        LCD_Update update = {0};
        update.type = LCD_UPDATE_CAN_MESSAGE;
        update.data.canMessage = message;
        //xQueueOverwrite(lcdUpdateQueue, &update);
        xQueueSend(lcdUpdateQueue, &update, 0);
      }
      handle_message(&message);
      /* The raw CAN_Message is also the record to pass to a future SD logger. */
    }

    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  }
}

static void vThrottleCanTask(void *pvParameters)
{
  (void)pvParameters;
  printf("Throttle CAN task started\r\n");

  for (;;)
  {
    // printf("Throttle CAN task running\r\n");
    uint8_t throttle_percent;
    HAL_StatusTypeDef status =
        Read_ADC_Throttle_Percent(&hadc1, &throttle_percent);
        // printf("Throttle ADC read: %u%%\r\n", throttle_percent);
    if (status == HAL_OK)
    {
      status = CAN_Comm_Send(&hcan1, THROTTLE_CAN_ID, false,
                             &throttle_percent, 1);
      // printf("Throttle CAN task sent: %u%%\r\n", throttle_percent);
    }

    if (status != HAL_OK)
    {
      printf("%lu Throttle CAN task failed: %d\r\n", (unsigned long)HAL_GetTick(), (int)status);
    }

    vTaskDelay(pdMS_TO_TICKS(THROTTLE_CAN_PERIOD_MS));
  }
}
TaskHandle_t CAN_Task_Handle = NULL;


static TaskHandle_t canRxHandle = NULL;
static TaskHandle_t throttleTxHandle = NULL;

#define SD_LOG_SYNC_ROWS 16U
#define SD_LOG_SYNC_INTERVAL_MS 1000U

// static void vSdLoggerTask(void *pvParameters)
// {
//   (void)pvParameters;
//   static FIL logFile;
//   static FIL dbgFile;
//   char logPath[sizeof(USERPath) + sizeof("LOG.CSV")];
//   char row[CAN_LOG_ROW_SIZE + 2];
//   FRESULT result;
//   int pathLength;
//   bool dbgOpen = false;
//   bool dbgDirty = false;
  
//   pathLength = snprintf(logPath, sizeof(logPath), "%sLOG.CSV", USERPath);
//   if (pathLength < 0 || pathLength >= (int)sizeof(logPath))
//   {
//     printf("SD logger: CSV path is too long\r\n");
//     SetSdLcdStatus("SD: PATH ERROR");
//     vTaskDelete(NULL);
//     return;
//   }

//   SetSdLcdStatus("SD: MOUNTING");
//   for (;;)
//   {
//     result = f_mount(&USERFatFS, USERPath, 1);
//     if (result == FR_OK)
//     {
//       printf("SD logger: card mounted\r\n");
//       SetSdLcdStatus("SD: MOUNTED");
//       printf("SD stack free: %lu words\r\n",
//        (unsigned long)uxTaskGetStackHighWaterMark(NULL));
//       break;
//     }

//     printf("SD logger: mount failed (%d), retrying\r\n", (int)result);
//     SetSdLcdError("MOUNT", result);
//     vTaskDelay(pdMS_TO_TICKS(1000));
//   }
//   //loads checkpoints from data.csv
//   FRESULT res = load_checkpoints("0:/data.csv");
//   if(res != FR_OK){
//     printf("Failed to load checkpoints from data.csv (err: %d)\r\n", res);
//     SetSdLcdStatus("SD: CP LOAD ERR");
//     vTaskDelete(NULL);
//     return;
//   }

//   SetSdLcdStatus("SD: OPENING FILE");
//   for (;;)
//   {
//     result = f_open(&logFile, logPath, FA_OPEN_APPEND | FA_WRITE);
//     if (result == FR_OK)
//     {
//       SetSdLcdStatus("SD: LOGGING");
//       break;
//     }
//     printf("SD logger: opening %s failed (%d), retrying\r\n",
//            logPath, (int)result);
//     SetSdLcdError("OPEN", result);
//     vTaskDelay(pdMS_TO_TICKS(1000));
//   }

//   dbgOpen = (f_open(&dbgFile, "0:/DEBUG.TXT", FA_OPEN_APPEND | FA_WRITE) == FR_OK);
//   dbgDirty = false;
//   if (!dbgOpen) printf("SD logger: DEBUG.TXT open failed\r\n");
//   else          printf("\r\n===== BOOT =====\r\n");

//   if (f_size(&logFile) == 0)
//   {
//     const char header[] = CAN_LOG_CSV_HEADER;
//     UINT bytesWritten = 0;
//     result = f_write(&logFile, header, sizeof(header) - 1, &bytesWritten);
//     if (result != FR_OK || bytesWritten != sizeof(header) - 1)
//     {
//       printf("SD logger: writing CSV header failed (%d, %u bytes)\r\n",
//              (int)result, (unsigned)bytesWritten);
//       SetSdLcdError("WRITE", result);
//       f_close(&logFile);
//       vTaskDelete(NULL);
//       return;
//     }
//     result = f_sync(&logFile);
//     if (result != FR_OK)
//     {
//       printf("SD logger: syncing CSV header failed (%d)\r\n", (int)result);
//       SetSdLcdError("SYNC", result);
//       f_close(&logFile);
//       vTaskDelete(NULL);
//       return;
//     }
//   }
//     if (result != FR_OK || bytesWritten != sizeof(header) - 1)
//     {
//       printf("SD logger: writing CSV header failed (%d, %u bytes)\r\n",
//              (int)result, (unsigned)bytesWritten);
//       SetSdLcdError("WRITE", result);
//       f_close(&logFile);
//       vTaskDelete(NULL);
//       return;
//     }

//     result = f_sync(&logFile);
//     if (dbgOpen)
//     {
//       char chunk[128];
//       size_t n;
//       printf("SD logger: writing CSV header failed (%d, %u bytes)\r\n",
//              (int)result, (unsigned)bytesWritten);
//       while ((n = DbgLog_Read(chunk, sizeof(chunk))) > 0)
//       {
//         UINT bw = 0;
//         f_write(&dbgFile, chunk, (UINT)n, &bw);
//       }
//       f_sync(&dbgFile);
//       f_close(&dbgFile);
//     }
//     if (result != FR_OK)
//     {
//       printf("SD logger: syncing CSV header failed (%d)\r\n", (int)result);
//       SetSdLcdError("SYNC", result);
//       f_close(&logFile);
//       vTaskDelete(NULL);
//       return;
//     }
//   }

//   uint32_t rowsSinceSync = 0;
//   TickType_t lastSync = xTaskGetTickCount();

//   for (;;)
//   {
//     if (CAN_Comm_ReadLogRow(row, pdMS_TO_TICKS(100)))
//     {
//       size_t rowLength = strlen(row);
//       row[rowLength] = '\r';
//       row[rowLength + 1] = '\n';
//       UINT writeLength = (UINT)(rowLength + 2);
//       UINT bytesWritten = 0;
//       result = f_write(&logFile, row, writeLength, &bytesWritten);
//       if (result != FR_OK || bytesWritten != writeLength)
//       {
//         printf("SD logger: writing CSV row failed (%d, %u/%u bytes)\r\n",
//                (int)result, (unsigned)bytesWritten, (unsigned)writeLength);
//         SetSdLcdError("WRITE", result);
//         f_close(&logFile);
//         vTaskDelete(NULL);
//         return;
//       }

//       rowsSinceSync++;
//       //printf("SD logger: wrote CSV row (%u bytes)\r\n",
//       //       (unsigned)writeLength);
//     }

    // TickType_t now = xTaskGetTickCount();
    // if (rowsSinceSync >= SD_LOG_SYNC_ROWS ||
    //     (rowsSinceSync > 0 &&
    //      now - lastSync >= pdMS_TO_TICKS(SD_LOG_SYNC_INTERVAL_MS)))
    // {
    //   result = f_sync(&logFile);
    //   if (result != FR_OK)
    //   {
    //     printf("SD logger: syncing CSV failed (%d)\r\n", (int)result);
    //     SetSdLcdError("SYNC", result);
    //     f_close(&logFile);
    //     vTaskDelete(NULL);
    //     return;
    //   }

    //   rowsSinceSync = 0;
    //   lastSync = now;
    // }

    //FOR LOGGING:
        /* Drain printf ring buffer into DEBUG.TXT */
//     if (dbgOpen)
//     {
//       static char chunk[128];                  /* static: keep off the stack */
//       size_t n;
//       while ((n = DbgLog_Read(chunk, sizeof(chunk))) > 0)
//       {
//         UINT bw = 0;
//         if (f_write(&dbgFile, chunk, (UINT)n, &bw) != FR_OK || bw != n)
//         {
//           dbgOpen = false;                     /* give up on debug log, keep CSV going */
//           printf("SD logger: DEBUG.TXT write failed\r\n");
//           break;
//         }
//         dbgDirty = true;
//       }
//     }

//     TickType_t now = xTaskGetTickCount();
//     bool timeUp = (now - lastSync) >= pdMS_TO_TICKS(SD_LOG_SYNC_INTERVAL_MS);
//     if (rowsSinceSync >= SD_LOG_SYNC_ROWS ||
//         ((rowsSinceSync > 0 || dbgDirty) && timeUp))
//     {
//       result = f_sync(&logFile);
//       if (result != FR_OK)
//       {
//         printf("SD logger: syncing CSV failed (%d)\r\n", (int)result);
//         SetSdLcdError("SYNC", result);
//         f_close(&logFile);
//         vTaskDelete(NULL);
//         return;
//       }
//       if (dbgOpen && f_sync(&dbgFile) != FR_OK)
//       {
//         dbgOpen = false;
//       }

//       rowsSinceSync = 0;
//       dbgDirty = false;
//       lastSync = now;
//     }
//   }
// }

static void vSdLoggerTask(void *pvParameters)
{
  (void)pvParameters;
  static FIL logFile;
  static FIL dbgFile;
  static char chunk[128];                       /* debug drain buffer, off the stack */
  char logPath[sizeof(USERPath) + sizeof("LOG1.CSV")];
  char row[CAN_LOG_ROW_SIZE + 2];
  FRESULT result;
  int pathLength;
  bool dbgOpen = false;
  bool dbgDirty = false;

  pathLength = snprintf(logPath, sizeof(logPath), "%sLOG1.CSV", USERPath);
  if (pathLength < 0 || pathLength >= (int)sizeof(logPath))
  {
    printf("SD logger: CSV path is too long\r\n");
    SetSdLcdStatus("SD: PATH ERROR");
    vTaskDelete(NULL);
    return;
  }

  /* ---- Mount ---- */
  SetSdLcdStatus("SD: MOUNTING");
  for (;;)
  {
    result = f_mount(&USERFatFS, USERPath, 1);
    if (result == FR_OK)
    {
      printf("SD logger: card mounted\r\n");
      SetSdLcdStatus("SD: MOUNTED");
      break;
    }
    printf("%lu SD logger: mount failed (%d), retrying\r\n", (unsigned long)HAL_GetTick(), (int)result);
    SetSdLcdError("MOUNT", result);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }

  /* ---- Checkpoints ---- */
  result = load_checkpoints("0:/data.csv");
  if (result != FR_OK)
  {
    printf("%lu Failed to load checkpoints from data.csv (err: %d)\r\n", (unsigned long)HAL_GetTick(), (int)result);
    SetSdLcdStatus("SD: CP LOAD ERR");
    vTaskDelete(NULL);
    return;
  }
  printf("SD stack free: %lu words\r\n",
         (unsigned long)uxTaskGetStackHighWaterMark(NULL));

  /* ---- Open CSV log ---- */
  SetSdLcdStatus("SD: OPENING FILE");
  for (;;)
  {
    result = f_open(&logFile, logPath, FA_OPEN_APPEND | FA_WRITE);
    if (result == FR_OK)
    {
      SetSdLcdStatus("SD: LOGGING");
      break;
    }
    printf("%lu SD logger: opening %s failed (%d), retrying\r\n",
           (unsigned long)HAL_GetTick(), logPath, (int)result);
    SetSdLcdError("OPEN", result);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }

  /* ---- Open debug log ---- */
  dbgOpen = (f_open(&dbgFile, "0:/DEBUG2.TXT", FA_OPEN_APPEND | FA_WRITE) == FR_OK);
  if (!dbgOpen) printf("%lu SD logger: DEBUG2.TXT open failed\r\n", (unsigned long)HAL_GetTick());
  else          printf("\r\n===== BOOT =====\r\n");

  /* ---- CSV header for a new file ---- */
  if (f_size(&logFile) == 0)
  {
    const char header[] = CAN_LOG_CSV_HEADER;
    UINT bytesWritten = 0;
    result = f_write(&logFile, header, sizeof(header) - 1, &bytesWritten);
    if (result != FR_OK || bytesWritten != sizeof(header) - 1)
    {
      printf("%lu SD logger: writing CSV header failed (%d, %u bytes)\r\n",
             (unsigned long)HAL_GetTick(), (int)result, (unsigned)bytesWritten);
      SetSdLcdError("WRITE", result);
      f_close(&logFile);
      vTaskDelete(NULL);
      return;
    }
    result = f_sync(&logFile);
    if (result != FR_OK)
    {
      printf("%lu SD logger: syncing CSV header failed (%d)\r\n", (unsigned long)HAL_GetTick(), (int)result);
      SetSdLcdError("SYNC", result);
      f_close(&logFile);
      vTaskDelete(NULL);
      return;
    }
  }

  /* ---- Main loop ---- */
  uint32_t rowsSinceSync = 0;
  TickType_t lastSync = xTaskGetTickCount();

  for (;;)
  {
    /* CAN rows -> LOG.CSV */
    if (CAN_Comm_ReadLogRow(row, pdMS_TO_TICKS(100)))
    {
      size_t rowLength = strlen(row);
      row[rowLength] = '\r';
      row[rowLength + 1] = '\n';
      UINT writeLength = (UINT)(rowLength + 2);
      UINT bytesWritten = 0;
      result = f_write(&logFile, row, writeLength, &bytesWritten);
      if (result != FR_OK || bytesWritten != writeLength)
      {
        printf("%lu SD logger: writing CSV row failed (%d, %u/%u bytes)\r\n",
               (unsigned long)HAL_GetTick(), (int)result, (unsigned)bytesWritten, (unsigned)writeLength);
        SetSdLcdError("WRITE", result);
        f_close(&logFile);
        vTaskDelete(NULL);
        return;
      }
      rowsSinceSync++;
    }

    /* printf ring buffer -> DEBUG.TXT */
    if (dbgOpen)
    {
      size_t n;
      while ((n = DbgLog_Read(chunk, sizeof(chunk))) > 0)
      {
        UINT bw = 0;
        if (f_write(&dbgFile, chunk, (UINT)n, &bw) != FR_OK || bw != n)
        {
          dbgOpen = false;                     /* give up on debug log, keep CSV going */
          printf("%lu SD logger: DEBUG.TXT write failed\r\n", (unsigned long)HAL_GetTick());
          break;
        }
        dbgDirty = true;
      }
    }

    /* Periodic sync */
    TickType_t now = xTaskGetTickCount();
    bool timeUp = (now - lastSync) >= pdMS_TO_TICKS(SD_LOG_SYNC_INTERVAL_MS);
    if (rowsSinceSync >= SD_LOG_SYNC_ROWS ||
        ((rowsSinceSync > 0 || dbgDirty) && timeUp))
    {
      result = f_sync(&logFile);
      if (result != FR_OK)
      {
        printf("%lu SD logger: syncing CSV failed (%d)\r\n", (unsigned long)HAL_GetTick(), (int)result);
        SetSdLcdError("SYNC", result);
        f_close(&logFile);
        vTaskDelete(NULL);
        return;
      }
      if (dbgOpen && f_sync(&dbgFile) != FR_OK)
      {
        dbgOpen = false;
      }
      rowsSinceSync = 0;
      dbgDirty = false;
      lastSync = now;
    }
  }
}

static void PrintCanFrame(const CAN_Message *msg)
{
    printf("RX %c ID=0x%0*lX DLC=%u DATA=",
           msg->is_extended ? 'E' : 'S',
           msg->is_extended ? 8 : 3,
           (unsigned long)msg->id, (unsigned)msg->dlc);

    for (uint8_t i = 0; i < msg->dlc; i++)
    {
        printf("%02X%s", (unsigned)msg->data[i],
               (i + 1u < msg->dlc) ? " " : "");
    }

    printf("\r\n");
}

static void CanRxTask(void *arg)
{
  printf("CAN RX task started\n");
    (void)arg;
    CAN_Message msg;
    for (;;)
    {
        printf("RX handling message\n");
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   /* sleep until ISR wakes us */

        while (CAN_Comm_Pop(&msg))
        {
            PrintCanFrame(&msg);  /* Temporary raw-frame diagnostic */
            handle_message(&msg);
        }
    }
}

static void vServoTask(void *arg) {
  (void)arg;
  uint16_t pos;
  for (;;) {
    for (pos = 1700; pos >= 1250; pos -= 30) {
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pos);
      vTaskDelay(pdMS_TO_TICKS(80));
    }
    for (pos = 1250; pos <= 1700; pos += 30) {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pos);
        vTaskDelay(pdMS_TO_TICKS(80));
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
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

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CAN1_Init();
  MX_SPI1_Init();
  MX_FATFS_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_SPI3_Init();
  MX_USART2_UART_Init();
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  //1750 right end
  //1500 middle
  //1200 left end
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 1500 );
  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN 2 */
  printf("HELLO THERE!\r\n");
  canLogQueue = xQueueCreate(CAN_LOG_QUEUE_LENGTH, CAN_LOG_ROW_SIZE);
  if (canLogQueue == NULL)
  {
    printf("%lu CAN log queue creation failed, free heap = %u\r\n",
           (unsigned long)HAL_GetTick(), (unsigned)xPortGetFreeHeapSize());
    Error_Handler();
  }
  CAN_Comm_SetLogQueue(canLogQueue);
  lcdUpdateQueue = xQueueCreate(8, sizeof(LCD_Update));
  
  

  if (lcdUpdateQueue == NULL)
  {
    printf("LCD update queue creation failed, free heap = %u\r\n",
           (unsigned)xPortGetFreeHeapSize());
    Error_Handler();
  }
  if (lcdUpdateQueue == NULL)
  {
    printf("LCD update queue creation failed, free heap = %u\r\n",
           (unsigned)xPortGetFreeHeapSize());
    Error_Handler();
  }

  BaseType_t sdLoggerTaskStatus =
      xTaskCreate(vSdLoggerTask, "sdLogger", 1024, NULL,
                  tskIDLE_PRIORITY + 4, &StartSdTask);
  if (sdLoggerTaskStatus != pdPASS)
  {
    printf("SD logger task creation failed, free heap = %u\r\n",
           (unsigned)xPortGetFreeHeapSize());
    Error_Handler();
  }
  BaseType_t okLCD = xTaskCreate(vLCD_Task, "LCD", 256, NULL, 5 , &LCD_Task);
    if (okLCD != pdPASS)
  {
    printf("LCD task create failed, free heap = %u\r\n", (unsigned)xPortGetFreeHeapSize());
    Error_Handler();
  }


  BaseType_t canRxTaskStatus =
      xTaskCreate(vCAN_RxTask, "canrx", 1028, NULL,
                  tskIDLE_PRIORITY + 3, &canRxHandle);
  if (canRxTaskStatus != pdPASS)
  {
    printf("CAN RX task creation failed, free heap = %u\r\n",
           (unsigned)xPortGetFreeHeapSize());
    Error_Handler();
  }
  CAN_Comm_SetRxTask(canRxHandle);

    if (CAN_Comm_Init(&hcan1) != HAL_OK)
        Error_Handler();
    BaseType_t throttleTaskStatus =
        xTaskCreate(vThrottleCanTask, "throttleTX", 512, NULL,
                    tskIDLE_PRIORITY + 2, &throttleTxHandle);
    if (throttleTaskStatus != pdPASS)
    {
      printf("Throttle CAN task creation failed, free heap = %u\r\n",
             (unsigned)xPortGetFreeHeapSize());
      Error_Handler();
    }

    ServoTask = xTaskCreateStatic(vServoTask, "servo",
                                 128, NULL, tskIDLE_PRIORITY + 6,
                                 ServoTaskStack, &ServoTaskTCB);
    if (ServoTask == NULL) {
      printf("Servo task creation failed\r\n");
      Error_Handler();
    }

  /* USER CODE END 2 */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  

  // // /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 16;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;   /* was 2CYCLES_5 */
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 2;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi3.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 31;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_SWAP_INIT;
  huart2.AdvancedInit.Swap = UART_ADVFEATURE_SWAP_ENABLE;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4|GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA4 PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB4 PB6 PB7 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
  #define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif /* __GNUC__ */
PUTCHAR_PROTOTYPE
{
  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 0xFFFF);
  DbgLog_PutChar((char)ch);
  return ch;

}


void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  printf("\r\nSTACK OVERFLOW: %s\r\n", pcTaskName);
  for (;;);
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
    if (Timer1 > 0) Timer1--;
    if (Timer2 > 0) Timer2--;

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
