#include "LCD.h"
#include <string.h>
#include <stdio.h>

static void sendByte(LCD_Handle *lcd, uint8_t value, bool isData)
{
    HAL_GPIO_WritePin(lcd->rs_port, lcd->rs_pin, isData ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(lcd->cs_port, lcd->cs_pin, GPIO_PIN_RESET);
    //HAL_SPI_Transmit(lcd->hspi, &value, 1, HAL_MAX_DELAY);
        HAL_StatusTypeDef st = HAL_SPI_Transmit(lcd->hspi, &value, 1, 100);
if (st != HAL_OK) {
    printf("SPI fail: st=%d state=%d err=0x%lx\r\n",
           st, lcd->hspi->State, lcd->hspi->ErrorCode);
}
//     if (st != HAL_OK) {
//     printf("SPI err %d, state=%d, errcode=0x%lx\r\n",
//            st, lcd->hspi->State, lcd->hspi->ErrorCode);
// }
    HAL_GPIO_WritePin(lcd->cs_port, lcd->cs_pin, GPIO_PIN_SET);
    HAL_Delay(1);
}

static void sendCommand(LCD_Handle *lcd, uint8_t cmd) { sendByte(lcd, cmd, false); }
static void sendData(LCD_Handle *lcd, uint8_t data)   { sendByte(lcd, data, true); }

void LCD_Init(LCD_Handle *lcd, SPI_HandleTypeDef *hspi,
              GPIO_TypeDef *cs_port, uint16_t cs_pin,
              GPIO_TypeDef *rs_port, uint16_t rs_pin)
{
    lcd->hspi = hspi;
    lcd->cs_port = cs_port;
    lcd->cs_pin = cs_pin;
    lcd->rs_port = rs_port;
    lcd->rs_pin = rs_pin;


    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);   /* CSB idle HIGH */
    HAL_Delay(50);                                      /* power-up settle */

    sendCommand(lcd, 0x38);   /* Function set: 8-bit, N=1 (gives 4 rows at 20 cols) */
    HAL_Delay(2);
    sendCommand(lcd, 0x0C);   /* Display ON, cursor off, blink off */
    HAL_Delay(2);
    sendCommand(lcd, 0x01);   /* Clear */
    HAL_Delay(5);
    sendCommand(lcd, 0x06);   /* Entry mode: increment, no shift */
    HAL_Delay(2);
    HAL_Delay(50);

    lcd->displayControl = LCD_DISPLAYON;
}

void LCD_Clear(LCD_Handle *lcd)
{
    sendCommand(lcd, LCD_CLEARDISPLAY);
    HAL_Delay(2);
}

void LCD_Display(LCD_Handle *lcd, bool turnOn)
{
    if (turnOn) lcd->displayControl |= LCD_DISPLAYON;
    else        lcd->displayControl &= ~LCD_DISPLAYON;
    sendCommand(lcd, LCD_DISPLAYCONTROL | lcd->displayControl);
}

void LCD_CursorMode(LCD_Handle *lcd, bool underline, bool blink)
{
    if (underline) lcd->displayControl |= LCD_CURSORON;
    else           lcd->displayControl &= ~LCD_CURSORON;

    if (blink) lcd->displayControl |= LCD_BLINKON;
    else       lcd->displayControl &= ~LCD_BLINKON;

    sendCommand(lcd, LCD_DISPLAYCONTROL | lcd->displayControl);
}

void LCD_SetCursor(LCD_Handle *lcd, uint8_t col, uint8_t row)
{
    static const uint8_t rowOffsets[LCD_ROWS] = {0x00, 0x40, 0x14, 0x54};

    if (row >= LCD_ROWS) row = LCD_ROWS - 1;
    if (col >= LCD_COLS) col = LCD_COLS - 1;

    sendCommand(lcd, LCD_SETDDRAMADDR | (col + rowOffsets[row]));
}

void LCD_PrintChar(LCD_Handle *lcd, char c)
{
    sendData(lcd, (uint8_t)c);
}

void LCD_PrintStr(LCD_Handle *lcd, const char *str)
{
    while (*str) {
        sendData(lcd, (uint8_t)*str++);
    }
}

void LCD_PrintCharAt(LCD_Handle *lcd, uint8_t col, uint8_t row, char c)
{
    LCD_SetCursor(lcd, col, row);
    LCD_PrintChar(lcd, c);
}

void LCD_PrintStrAt(LCD_Handle *lcd, uint8_t col, uint8_t row, const char *str)
{
    LCD_SetCursor(lcd, col, row);
    LCD_PrintStr(lcd, str);
}

/* Prints at most 20 chars, pads the rest with spaces */
void LCD_PrintLinePadded(LCD_Handle *lcd, uint8_t row, const char *text)
{
    LCD_SetCursor(lcd, 0, row);

    uint8_t i = 0;
    while (text[i] && i < LCD_COLS) {
        sendData(lcd, (uint8_t)text[i]);
        i++;
    }
    for (; i < LCD_COLS; i++) {
        sendData(lcd, ' ');
    }
}


//state 0 = has fix 
//state 1 = has fix, <5 s old
//state 2 = has fix, >5 s old
/* Formats "<label><whole>.<tenth><unit>" from a float, integer-only */
static void formatTenths(char *buf, size_t size, const char *label,
                         float value, const char *unit)
{
    if (value < 0.0f) value = 0.0f;
    uint32_t tenths = (uint32_t)(value * 10.0f + 0.5f);
    if (tenths > 999999u) tenths = 999999u;
    snprintf(buf, size, "%s%lu.%lu%s", label,
             (unsigned long)(tenths / 10u), (unsigned long)(tenths % 10u), unit);
}


void LCD_DisplaySpeed(LCD_Handle *lcd, float speed_mph, int state)
{
    LCD_PrintLinePadded(lcd, 0, "CURRENT SPEED");

    char buf[21];

    if (state == 0) {
        formatTenths(buf, sizeof(buf), "SPEED: ", speed_mph, " MPH");
        LCD_PrintLinePadded(lcd, 1, buf);
    } else if (state == 1) {
        formatTenths(buf, sizeof(buf), "OLD SPD: ", speed_mph, " MPH");
        LCD_PrintLinePadded(lcd, 1, buf);
    } else if (state == 3) {
        formatTenths(buf, sizeof(buf), "RPM SPD: ", speed_mph, " MPH");
        LCD_PrintLinePadded(lcd, 1, buf);
    }
    else { // state 2
        LCD_PrintLinePadded(lcd, 1, "SPEED: WAITING");
    }

}

void LCD_DisplayTime(LCD_Handle *lcd, uint32_t seconds_since_midnight,
                     bool has_time)
{
    if (!has_time) {
        LCD_PrintLinePadded(lcd, 2, "UTC: WAITING");
        return;
    }

    seconds_since_midnight %= 86400u;
    uint32_t hours = seconds_since_midnight / 3600u;
    uint32_t minutes = (seconds_since_midnight / 60u) % 60u;
    uint32_t seconds = seconds_since_midnight % 60u;
    char buf[21];
    snprintf(buf, sizeof(buf), "UTC: %02lu:%02lu:%02lu",
             (unsigned long)hours, (unsigned long)minutes,
             (unsigned long)seconds);
    LCD_PrintLinePadded(lcd, 2, buf);
}

void LCD_DisplayCheckpointDelta(LCD_Handle *lcd, uint32_t checkpoint_idx,
                                int32_t delta_ms, bool has_checkpoint)
{
    if (!has_checkpoint) {
        LCD_PrintLinePadded(lcd, 3, "CP: WAITING");
        return;
    }

    const char *state = (delta_ms >= 0) ? "AHEAD" : "BEHIND";
    char sign = (delta_ms >= 0) ? '+' : '-';
    //REVIEW THIS CODE PLEASE
    uint32_t abs_ms = (delta_ms >= 0)
                          ? (uint32_t)delta_ms
                          : (uint32_t)(-(int64_t)delta_ms);

    uint32_t total_sec = (abs_ms + 500u) / 1000u;

    char buf[21];
    // Formats as e.g. "CP02 AHEAD +1s" or "CP02 BEHIND -12s"
    snprintf(buf, sizeof(buf), "CP%02lu %s %c%lus",
             (unsigned long)checkpoint_idx,
             state,
             sign,
             (unsigned long)total_sec);

    LCD_PrintLinePadded(lcd, 3, buf);
}
