/*
 * can_comm.c
 */
#include "CAN.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <stdio.h>
#include <stdarg.h>
#include "checkpoint.h"

/* ------------------------------------------------------------------ */
/* RX ring buffer (ISR = producer, one task = consumer)                */
/* ------------------------------------------------------------------ */
static CAN_Message can_queue[QUEUE_SIZE];
static volatile uint32_t write_index = 0;   /* written only by the ISR  */
static volatile uint32_t read_index  = 0;   /* written only by the task */
static volatile uint32_t drop_count  = 0;
static volatile uint32_t log_queue_drop_count = 0;

static TaskHandle_t rx_task = NULL;
static QueueHandle_t log_queue = NULL;
static bool     first = true;      /* checkpoint timing */
static uint32_t zero_time = 0;

/* forward declarations: defined further down */
static void queue_log_row(const char *format, ...);
static void format_float_milli(char *out, size_t out_size, float value);

#define WHEEL_NODE_MAX     64u
#define RPM_WINDOW_MS      100u
#define RPM_ALPHA          0.3f
#define ANGLE_FULL_REV     1.0f      /* 1.0 if angle is 0..1 rot, 1000.0 if 0..1000 mrot */
#define ENC_TO_WHEEL       1.0f      /* encoder revs per wheel rev */
#define WHEEL_DIAMETER_IN  10.8f
#define WHEEL_CIRC_M       (3.14159265f * WHEEL_DIAMETER_IN * 0.0254f)
#define RPM_TO_MPH         (3.14159265f * WHEEL_DIAMETER_IN * 60.0f / 63360.0f)

static const int8_t s_wheel_dir[WHEEL_NODE_MAX] = {
    [0] =  1,   /* left  */
    [1] = -1,   /* right */
    [2] =  1,   /* left  */
    [3] = -1,   /* right */
};

static WheelData s_wheels[WHEEL_NODE_MAX];

/* unwrap/window state: only touched by the CAN RX task */
static float    s_last_angle[WHEEL_NODE_MAX];
static bool     s_have_angle[WHEEL_NODE_MAX];
static float    s_win_revs[WHEEL_NODE_MAX];
static uint32_t s_win_start[WHEEL_NODE_MAX];

static void wheel_update(uint8_t node, float ang, uint32_t now)
{
    if (node >= WHEEL_NODE_MAX || s_wheel_dir[node] == 0) return;

    if (!s_have_angle[node]) {
        s_last_angle[node] = ang;
        s_win_start[node]  = now;
        s_win_revs[node]   = 0.0f;
        s_have_angle[node] = true;
        return;
    }

    /* unwrap across the 0/1 boundary */
    float d = ang - s_last_angle[node];
    if (d >  0.5f) d -= 1.0f;
    else if (d < -0.5f) d += 1.0f;
    s_last_angle[node] = ang;
    d *= (float)s_wheel_dir[node] / ENC_TO_WHEEL;   /* forward = positive */

    s_win_revs[node] += d;

    taskENTER_CRITICAL();
    s_wheels[node].total_revs += d;
    s_wheels[node].distance_m  = (float)(s_wheels[node].total_revs * WHEEL_CIRC_M);
    taskEXIT_CRITICAL();

    uint32_t dt = now - s_win_start[node];
    if (dt < RPM_WINDOW_MS) return;

    float rpm = s_win_revs[node] * 60000.0f / (float)dt;
    s_win_revs[node]  = 0.0f;
    s_win_start[node] = now;

    taskENTER_CRITICAL();
    WheelData *w   = &s_wheels[node];
    w->rpm         = rpm;
    w->rpm_filt   += RPM_ALPHA * (rpm - w->rpm_filt);
    w->mph         = rpm         * RPM_TO_MPH;
    w->mph_filt    = w->rpm_filt * RPM_TO_MPH;
    w->last_update = now;
    WheelData snap = *w;
    taskEXIT_CRITICAL();
    // printf("%lu WHEEL %u: rpm=%.1f filt=%.1f mph=%.2f filt=%.2f dist_m=%.2f\r\n",
    //        (unsigned long)now, (unsigned)node, snap.rpm, snap.rpm_filt, snap.mph, snap.mph_filt, snap.distance_m);
    char rpm_txt[16], mph_txt[16], dist_txt[16];
    format_float_milli(rpm_txt,  sizeof rpm_txt,  snap.rpm);
    format_float_milli(mph_txt,  sizeof mph_txt,  snap.mph);
    format_float_milli(dist_txt, sizeof dist_txt, snap.distance_m);
    queue_log_row("%lu,WHEEL,%u,ENCODER,%s, NODE, %u, RPM,%s, MPH,%s, DIST_M,%s",
                  (unsigned long)now, (unsigned)node, (unsigned)node, rpm_txt, mph_txt, dist_txt);

}

bool CAN_GetWheel(uint8_t node_id, uint32_t max_age_ms, WheelData *out)
{
    if (node_id >= WHEEL_NODE_MAX || out == NULL) return false;
    taskENTER_CRITICAL();
    WheelData w = s_wheels[node_id];
    taskEXIT_CRITICAL();
    if (w.last_update == 0 || (HAL_GetTick() - w.last_update) > max_age_ms)
        return false;
    *out = w;
    return true;
}

#define ENCODER_DEBUG_PRINT_INTERVAL_MS 250U

static bool encoder_debug_print_due(uint8_t frame_index)
{
    static uint32_t last_print_ms[3];
    static bool has_printed[3];
    uint32_t now = HAL_GetTick();

    if (frame_index >= 3) return false;
    if (!has_printed[frame_index] ||
        (uint32_t)(now - last_print_ms[frame_index]) >=
            ENCODER_DEBUG_PRINT_INTERVAL_MS)
    {
        last_print_ms[frame_index] = now;
        has_printed[frame_index] = true;
        return true;
    }

    return false;
}

static void queue_log_row(const char *format, ...)
{
    char row[CAN_LOG_ROW_SIZE] = {0};
    va_list args;
    va_start(args, format);
    int length = vsnprintf(row, sizeof row, format, args);
    va_end(args);

    if (length < 0 || length >= (int)sizeof row || log_queue == NULL ||
        xQueueSend(log_queue, row, 0) != pdPASS)
    {
        log_queue_drop_count++;
    }
}

static void format_milli_value(char *out, size_t out_size, int32_t value)
{
    uint32_t magnitude = (value < 0)
        ? (uint32_t)(-(int64_t)value)
        : (uint32_t)value;

    snprintf(out, out_size, "%s%lu.%03lu", value < 0 ? "-" : "",
             (unsigned long)(magnitude / 1000u),
             (unsigned long)(magnitude % 1000u));
}

static void format_int_value(char *out, size_t out_size, int32_t value)
{
    snprintf(out, out_size, "%ld", (long)value);
}

static void format_microdegrees(char *out, size_t out_size, int32_t value)
{
    uint32_t magnitude = (value < 0)
        ? (uint32_t)(-(int64_t)value)
        : (uint32_t)value;

    snprintf(out, out_size, "%s%lu.%06lu", value < 0 ? "-" : "",
             (unsigned long)(magnitude / 1000000u),
             (unsigned long)(magnitude % 1000000u));
}

static void format_u64_decimal(char out[21], uint64_t value)
{
    char reversed[20];
    size_t digits = 0;

    do {
        reversed[digits++] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value != 0 && digits < sizeof reversed);

    for (size_t i = 0; i < digits; i++)
        out[i] = reversed[digits - i - 1];
    out[digits] = '\0';
}



static bool format_utc_timestamp(char out[25], uint64_t unix_time_ms)
{
    time_t unix_seconds = (time_t)(unix_time_ms / 1000u);
    struct tm *utc_time = gmtime(&unix_seconds);

    if (utc_time == NULL)
        return false;

    return snprintf(out, 25, "%04d-%02d-%02dT%02d:%02d:%02d.%03luZ",
                    utc_time->tm_year + 1900, utc_time->tm_mon + 1,
                    utc_time->tm_mday, utc_time->tm_hour, utc_time->tm_min,
                    utc_time->tm_sec,
                    (unsigned long)(unix_time_ms % 1000u)) == 24;
}

static void format_float_milli(char *out, size_t out_size, float value)
{
    double scaled = (double)value * 1000.0;
    if (!isfinite(value) || scaled > INT32_MAX || scaled < INT32_MIN)
    {
        snprintf(out, out_size, "NaN");
        return;
    }

    format_milli_value(out, out_size, (int32_t)scaled);
}



HAL_StatusTypeDef CAN_Comm_Init(CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef f = {0};

    /* Accept-all filter into FIFO0. Tighten this to your DBC IDs later
     * to cut ISR load. */
    f.FilterBank           = 0;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh         = 0x0000;
    f.FilterIdLow          = 0x0000;
    f.FilterMaskIdHigh     = 0x0000;
    f.FilterMaskIdLow      = 0x0000;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation     = CAN_FILTER_ENABLE;
    f.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(hcan, &f) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_Start(hcan) != HAL_OK)            return HAL_ERROR;
    return HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void CAN_Comm_SetRxTask(void *task_handle)
{
    rx_task = (TaskHandle_t)task_handle;
}

/* Overrides the weak HAL callback. Define this only once in the project. */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    //printf("Message received in callback");
    CAN_RxHeaderTypeDef hdr;
    uint8_t data[8];
    bool got_any = false;

    /* Drain everything pending in the FIFO */
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK)
            break;

        uint32_t next = (write_index + 1) % QUEUE_SIZE;
        if (next == read_index)          /* buffer full: drop frame */
        {
            drop_count++;
            continue;
        }

        CAN_Message *slot = &can_queue[write_index];
        slot->rx_tick = HAL_GetTick();
        uint8_t len = (hdr.DLC > 8) ? 8 : (uint8_t)hdr.DLC;

        memset(slot->data, 0, sizeof slot->data);
        memcpy(slot->data, data, len);
        slot->dlc = len;

        if (hdr.IDE == CAN_ID_EXT) {
            slot->id = hdr.ExtId;
            slot->is_extended = 1;
        } else {
            slot->id = hdr.StdId;
            slot->is_extended = 0;
        }

        write_index = next;              /* publish after slot is filled */
        got_any = true;
    }

    /* Wake the CAN RX task */
    if (got_any && rx_task != NULL)
    {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(rx_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

bool CAN_Comm_Pop(CAN_Message *out)
{
    if (read_index == write_index) return false;     /* empty */

    *out = can_queue[read_index];
    read_index = (read_index + 1) % QUEUE_SIZE;
    return true;
}

uint32_t CAN_Comm_GetDropCount(void)
{
    return drop_count;
}

void CAN_Comm_SetLogQueue(QueueHandle_t queue)
{
    log_queue = queue;
}

bool CAN_Comm_ReadLogRow(char row[CAN_LOG_ROW_SIZE], TickType_t wait_ticks)
{
    if (log_queue == NULL || row == NULL) return false;
    return xQueueReceive(log_queue, row, wait_ticks) == pdPASS;
}

uint32_t CAN_Comm_GetLogQueueDropCount(void)
{
    return log_queue_drop_count;
}

HAL_StatusTypeDef CAN_Comm_Send(CAN_HandleTypeDef *hcan, uint32_t id,
                                bool is_extended, const uint8_t *data,
                                uint8_t len)
{
    CAN_TxHeaderTypeDef hdr = {0};
    uint32_t mailbox;

    if (len > 8) len = 8;
    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0) return HAL_BUSY;

    if (is_extended) {
        hdr.IDE   = CAN_ID_EXT;
        hdr.ExtId = id;
    } else {
        hdr.IDE   = CAN_ID_STD;
        hdr.StdId = id;
    }
    hdr.RTR = CAN_RTR_DATA;
    hdr.DLC = len;
    hdr.TransmitGlobalTime = DISABLE;

    return HAL_CAN_AddTxMessage(hcan, &hdr, (uint8_t *)data, &mailbox);
}

/* ------------------------------------------------------------------ */
/* Signal decoding                                                     */
/* ------------------------------------------------------------------ */
uint64_t CAN_Message_ToU64(const CAN_Message *msg)
{
    uint64_t raw = 0;
    for (int i = 7; i >= 0; i--)
        raw = (raw << 8) | msg->data[i];     /* byte 0 -> bits 0..7 */
    return raw;
}

uint64_t extract_bits(uint64_t raw_data, int start, int length)
{
    if (length <= 0 || start < 0 || start >= 64) return 0;
    if (length >= 64) return raw_data >> start;

    uint64_t mask = (1ULL << length) - 1;
    return (raw_data >> start) & mask;
}

int64_t extract_signed(uint64_t raw_data, int start, int length)
{
    if (length <= 0) return 0;
    uint64_t v = extract_bits(raw_data, start, length);

    if (length < 64 && (v & (1ULL << (length - 1))))
        v |= ~((1ULL << length) - 1);        /* sign-extend */
    return (int64_t)v;
}

int32_t extract_signed32(uint64_t raw_data, int start)
{
    return (int32_t)extract_signed(raw_data, start, 32);
}

float extract_float32(uint64_t raw_data, int start)
{
    uint32_t bits = (uint32_t)extract_bits(raw_data, start, 32);
    float f;
    memcpy(&f, &bits, sizeof f);
    return f;
}

double decode_physical_value(uint64_t raw_data, int start, int length,
                             double offset, double scale)
{
    uint64_t raw = extract_bits(raw_data, start, length);
    return offset + scale * (double)raw;
}

double decode_physical_signed(uint64_t raw_data, int start, int length,
                              double offset, double scale)
{
    int64_t raw = extract_signed(raw_data, start, length);
    return offset + scale * (double)raw;
}

/* ------------------------------------------------------------------ */
/* Analog inputs                                                       */
/* ------------------------------------------------------------------ */
static uint8_t throttle_percent_from_adc(uint32_t adc_val)
{
    if (adc_val > THROTTLE_ADC_MAX) adc_val = THROTTLE_ADC_MAX;
    if (adc_val < THROTTLE_ADC_MIN) adc_val = THROTTLE_ADC_MIN;

    return (uint8_t)((THROTTLE_ADC_MAX - adc_val) * 100u /
                     (THROTTLE_ADC_MAX - THROTTLE_ADC_MIN));
}

HAL_StatusTypeDef Read_ADC_Throttle_Percent(ADC_HandleTypeDef *hadc,
                                            uint8_t *percent)
{
    if (hadc == NULL || percent == NULL) return HAL_ERROR;

    HAL_StatusTypeDef status = HAL_ADC_Start(hadc);
    if (status != HAL_OK) return status;

    status = HAL_ADC_PollForConversion(hadc, 10);
    if (status != HAL_OK)
    {
        HAL_ADC_Stop(hadc);
        return status;
    }

    uint32_t adc_val = HAL_ADC_GetValue(hadc);
    status = HAL_ADC_Stop(hadc);
    if (status != HAL_OK) return status;

    *percent = throttle_percent_from_adc(adc_val);
    char throttle_text[16];
    format_int_value(throttle_text, sizeof throttle_text,*percent);
    queue_log_row("%lu, STR, 0x300, THROTTLE,1,-,throttle_%%,%s",
                        (unsigned long)HAL_GetTick(), throttle_text);

    return HAL_OK;
}

uint32_t Read_ADC_Value(ADC_HandleTypeDef *hadc, bool convert)
{
    uint32_t adc_val = 0;

    HAL_ADC_Start(hadc);
    if (HAL_ADC_PollForConversion(hadc, 10) == HAL_OK)
        adc_val = HAL_ADC_GetValue(hadc);
    HAL_ADC_Stop(hadc);

    if (!convert) return adc_val;

    return throttle_percent_from_adc(adc_val);
}

float readTempC(int adc)
{
    if (adc <= 0 || adc >= (int)ADC_MAX) return NAN;   /* open/short */

    float r    = R_FIXED * (ADC_MAX - (float)adc) / (float)adc;
    float invT = 1.0f / T0 + logf(r / R0) / BETA;
    float tempC = 1.0f / invT - 273.15f;
    return tempC * 9.0f / 5.0f + 32.0f;   /* returns Fahrenheit */
}


void handle_message(const CAN_Message *msg)
{
    uint64_t raw_data = CAN_Message_ToU64(msg);

    if (msg->is_extended)
    {
        uint32_t base_id = msg->id & 0xFFFFFFC0u;
        uint8_t  node_id = msg->id & 0x3Fu;

        if (base_id == 117815424u)       /* PERIODIC_FRAME_2: angle */
        {
            float ang = extract_float32(raw_data, 32) / ANGLE_FULL_REV;
            wheel_update(node_id, ang, msg->rx_tick);
        }
        return;                           /* all other extended frames ignored */
    }

    /* Standard IDs */
    switch (msg->id)
    {
    case 0x300: /*throttle*/
        if (extract_bits(raw_data, 0, 1)) {
            uint8_t throttle = (uint8_t)decode_physical_value(raw_data, 8, 8, 0, 1.0f);
            char throttle_text[16];
            format_int_value(throttle_text, sizeof throttle_text, throttle);
            queue_log_row("%lu, STR, 0x300, THROTTLE,1,-,throttle_%%,%s",
                          (unsigned long)HAL_GetTick(), throttle_text);

            // printf("Throttle: %u%%\n", throttle);
        }
        break;
    case 0x002: /* GPS time */
        if (extract_bits(raw_data, 0, 1)) {
            uint64_t unix_time_ms = (uint64_t)(TIME_OFFSET * 1000.0) +
                                    extract_bits(raw_data, 8, 40);
            char unix_time_text[21];
            char utc_time_text[25];
            format_u64_decimal(unix_time_text, unix_time_ms);
            if (format_utc_timestamp(utc_time_text, unix_time_ms)) {
                queue_log_row("%lu,STD,0x002,GPS_TIME,1,-,"
                              "utc_time,%s,unix_time_ms,%s",
                              (unsigned long)HAL_GetTick(),
                              utc_time_text, unix_time_text);
            } else {
                queue_log_row("%lu,STD,0x002,GPS_TIME,1,-,"
                              "utc_time,INVALID,unix_time_ms,%s",
                              (unsigned long)HAL_GetTick(), unix_time_text);
            }
        } else {
            queue_log_row("%lu,STD,0x002,GPS_TIME,0,-,,,,",
                          (unsigned long)HAL_GetTick());
        }
        break;

    case 0x003: /* GPS position */
        if (extract_bits(raw_data, 0, 1) ) {
            int32_t lat_microdegrees =
                (int32_t)extract_bits(raw_data, 1, 28) +
                (int32_t)(LAT_OFFSET * 1000000.0);
            int32_t lon_microdegrees =
                (int32_t)extract_bits(raw_data, 29, 29) +
                (int32_t)(LONG_OFFSET * 1000000.0);
            char lat_text[16];
            char lon_text[16];
            format_microdegrees(lat_text, sizeof lat_text, lat_microdegrees);
            format_microdegrees(lon_text, sizeof lon_text, lon_microdegrees);
            queue_log_row("%lu,STD,0x003,GPS_POSITION,1,-,"
                          "latitude_deg,%s,longitude_deg,%s",
                          (unsigned long)HAL_GetTick(), lat_text, lon_text);
            double lat = decode_physical_value(raw_data, 1,  28, LAT_OFFSET,  POS_SCALE);
            double lon = decode_physical_value(raw_data, 29, 29, LONG_OFFSET, POS_SCALE);
            //CHECKPOINT MATH BELOW
            if(first == true){
                zero_time = HAL_GetTick();
                first = false;
            }
            checkpoint_math(lat, lon, HAL_GetTick() - zero_time);
            // printf("GPS position (deg, deg): %f, %f\n", lat, lon);
        } else {
            queue_log_row("%lu,STD,0x003,GPS_POSITION,0,-,,,,",
                          (unsigned long)HAL_GetTick());
        }
        break;

    // case 0x006: /* GPS distance */
    //     if (extract_bits(raw_data, 0, 1)) {
    //         trip_distance  = extract_bits(raw_data, 1, 22);   /* m  */
    //         total_distance = extract_bits(raw_data, 42, 22);  /* km */
    //     }
    //     break;

    case 0x007: /* GPS speed */
        if (extract_bits(raw_data, 0, 1)) {
            char speed_text[16];
            format_milli_value(speed_text, sizeof speed_text,
                               (int32_t)extract_bits(raw_data, 1, 20));
            queue_log_row("%lu,STD,0x007,GPS_SPEED,1,-,"
                          "speed_scaled,%s,,",
                          (unsigned long)HAL_GetTick(), speed_text);
            // printf("1GPS current speed: %s\r\n", speed_text);
            // LCD_DisplaySpeed(&lcd, speed_text, true);

        } else {
            queue_log_row("%lu,STD,0x007,GPS_SPEED,0,-,,,,",
                          (unsigned long)HAL_GetTick());
            // printf("GPS current speed: invalid\r\n");
        }
        break;

    // case 0x009: /* IMU */
    //     if (extract_bits(raw_data, 0, 1)) {
    //         double accel[3], angular[3];
    //         accel[0]   = decode_physical_value(raw_data, 1,  10, ACCEL_OFFSET,   ACCEL_SCALE);
    //         accel[1]   = decode_physical_value(raw_data, 11, 10, ACCEL_OFFSET,   ACCEL_SCALE);
    //         accel[2]   = decode_physical_value(raw_data, 21, 10, ACCEL_OFFSET,   ACCEL_SCALE);
    //         angular[0] = decode_physical_value(raw_data, 31, 11, ANGULAR_OFFSET, ANGULAR_SCALE);
    //         angular[1] = decode_physical_value(raw_data, 42, 11, ANGULAR_OFFSET, ANGULAR_SCALE);
    //         angular[2] = decode_physical_value(raw_data, 53, 11, ANGULAR_OFFSET, ANGULAR_SCALE);
    //         /* log_imu_data_to_sd(accel, angular); */
    //     }
    //     break;

    default: break;
    }
}
