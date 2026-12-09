/*
 * can_comm.h
 * CAN RX ring buffer, DBC signal decoding, CAN TX helper, throttle ADC and
 * thermistor helpers for the DAQ board (STM32L4 bxCAN + FreeRTOS).
 */
#ifndef CAN_H
#define CAN_H

#include "main.h"          /* pulls in the HAL (CAN, ADC) headers */
#include "FreeRTOS.h"
#include "queue.h"
#include <stdint.h>
#include <stdbool.h>

/* ------------------------------------------------------------------ */
/* Configuration                                                       */
/* ------------------------------------------------------------------ */
#define QUEUE_SIZE      64          /* RX ring buffer depth (frames)   */
#define CAN_LOG_ROW_SIZE 128
#define CAN_LOG_QUEUE_LENGTH 32
#define CAN_LOG_CSV_HEADER \
    "uptime_ms,format,id,message,valid,node_id,signal1,signal1_value,signal2,signal2_value, signal3,signal3_value\r\n"

/* CAN data decoding constants from the provided DBC file */
#define TIME_SCALE      0.001
#define TIME_OFFSET     1577840400.0

#define POS_SCALE       0.000001
#define LAT_OFFSET      (-90.0)
#define LONG_OFFSET     (-180.0)

#define SPEED_SCALE     0.001

#define ACCEL_SCALE     0.125
#define ACCEL_OFFSET    (-64.0)
#define ANGULAR_SCALE   0.25
#define ANGULAR_OFFSET  (-256.0)

/* Throttle potentiometer calibration (12-bit ADC, inverted pot) */
#define THROTTLE_ADC_MIN   370u     /* reading at 100 % throttle */
#define THROTTLE_ADC_MAX   4095u    /* reading at 0 % throttle   */
#define THROTTLE_CAN_ID    0x300u   /* Check against the vehicle-wide CAN allocation */
#define THROTTLE_CAN_PERIOD_MS 100

/* Thermistor divider constants */
#define R_FIXED     10000.0f
#define R0          5000.0f         /* thermistor resistance at 25 C */
#define T0          298.15f
#define BETA        3960.0f         /* fit for ~25-85 C              */
#define ADC_MAX     4095.0f         /* 12-bit                        */

/* ------------------------------------------------------------------ */
/* Types                                                               */
/* ------------------------------------------------------------------ */
typedef struct {
    uint8_t  is_extended;
    uint8_t  dlc;
    uint32_t id;
    uint8_t  data[8];
    unsigned long rx_tick;   /* HAL_GetTick() at reception */
} CAN_Message;

typedef struct {
    float    rpm;          /* raw, forward = positive */
    float    rpm_filt;     /* smoothed */
    float    mph;          /* raw speed from rpm */
    float    mph_filt;     /* smoothed speed, for the display */
    double   total_revs;
    float    distance_m;
    uint32_t last_update;
} WheelData;
/* ------------------------------------------------------------------ */
/* CAN RX / TX                                                         */
/* ------------------------------------------------------------------ */

/* Configure an accept-all filter, start the peripheral and enable the
 * FIFO0 message-pending interrupt. Call once before osKernelStart(). */
HAL_StatusTypeDef CAN_Comm_Init(CAN_HandleTypeDef *hcan);

/* Register the task to wake (via task notification) when frames arrive.
 * Pass the handle returned by osThreadCreate(). Optional: if never set,
 * the consumer must poll CAN_Comm_Pop(). */
void CAN_Comm_SetRxTask(void *task_handle);

/* Pop the oldest received frame. Returns true if one was available.
 * Call from ONE consumer task only (single-producer/single-consumer). */
bool CAN_Comm_Pop(CAN_Message *out);

/* Number of frames dropped because the ring buffer was full. */
uint32_t CAN_Comm_GetDropCount(void);

/* Register a queue whose item size is CAN_LOG_ROW_SIZE bytes. */
void CAN_Comm_SetLogQueue(QueueHandle_t log_queue);

/* Read one formatted CSV row into a CAN_LOG_ROW_SIZE-byte buffer. */
bool CAN_Comm_ReadLogRow(char row[CAN_LOG_ROW_SIZE], TickType_t wait_ticks);

/* Rows dropped because the log queue was unavailable, full, or too small. */
uint32_t CAN_Comm_GetLogQueueDropCount(void);

/* Send a frame (standard or extended ID). Returns HAL_BUSY if all three
 * TX mailboxes are full. Call only from the CAN TX task. */
HAL_StatusTypeDef CAN_Comm_Send(CAN_HandleTypeDef *hcan, uint32_t id,
                                bool is_extended, const uint8_t *data,
                                uint8_t len);

/* ------------------------------------------------------------------ */
/* Signal decoding (little-endian / Intel DBC signals)                 */
/* ------------------------------------------------------------------ */

/* Pack the 8 data bytes of a frame into a 64-bit word (byte 0 = LSB). */
uint64_t CAN_Message_ToU64(const CAN_Message *msg);

uint64_t extract_bits(uint64_t raw_data, int start, int length);
int64_t  extract_signed(uint64_t raw_data, int start, int length);
int32_t  extract_signed32(uint64_t raw_data, int start);
float    extract_float32(uint64_t raw_data, int start);

/* offset + scale * unsigned raw value */
double decode_physical_value(uint64_t raw_data, int start, int length,
                             double offset, double scale);
/* offset + scale * signed raw value */
double decode_physical_signed(uint64_t raw_data, int start, int length,
                              double offset, double scale);

/* ------------------------------------------------------------------ */
/* Analog inputs                                                       */
/* ------------------------------------------------------------------ */

/* Blocking single conversion. If convert is true, returns throttle 0-100 %,
 * otherwise the raw 12-bit value. */
uint32_t Read_ADC_Value(ADC_HandleTypeDef *hadc, bool convert);
HAL_StatusTypeDef Read_ADC_Throttle_Percent(ADC_HandleTypeDef *hadc,
                                            uint8_t *percent);

void handle_message(const CAN_Message *msg);

/* Thermistor temperature in degrees Fahrenheit (NaN if adc is invalid). */
float readTempC(int adc);

bool CAN_GetWheel(uint8_t node, uint32_t timeout_ms, WheelData *out);

HAL_StatusTypeDef Throttle_Sample(ADC_HandleTypeDef *hadc);
uint8_t           Throttle_GetCommand(float dt_s);

#endif /* CAN_COMM_H */

