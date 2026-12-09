#ifndef INC_LCD_H_
#define INC_LCD_H_

#include "stm32l4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include "CAN.h"

#ifdef __cplusplus
extern "C" {
#endif

/* RW1063 / HD44780 instruction opcodes */
#define LCD_CLEARDISPLAY   0x01
#define LCD_RETURNHOME     0x02
#define LCD_ENTRYMODESET   0x04
#define LCD_DISPLAYCONTROL 0x08
#define LCD_CURSORSHIFT    0x10
#define LCD_FUNCTIONSET    0x20
#define LCD_SETCGRAMADDR   0x40
#define LCD_SETDDRAMADDR   0x80

/* Command flags */
#define LCD_ENTRYLEFT      0x02
#define LCD_DISPLAYON      0x04
#define LCD_CURSORON       0x02
#define LCD_BLINKON        0x01

#define LCD_COLS 20
#define LCD_ROWS 4

extern QueueHandle_t lcdUpdateQueue;

typedef enum
{
  LCD_UPDATE_CAN_MESSAGE,
  LCD_UPDATE_SD_STATUS,
  LCD_UPDATE_CHECKPOINT
} LCD_UpdateType;

typedef struct {
    LCD_UpdateType type;
    union {
        char sdStatus[21];
        CAN_Message canMessage;
        struct {
            uint32_t checkpoint_idx;
            int32_t delta_ms;   // positive = ahead of expected time, negative = behind
        } checkpoint;
    } data;
} LCD_Update;


typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    GPIO_TypeDef *rs_port;
    uint16_t rs_pin;
    uint8_t displayControl;
} LCD_Handle;

void LCD_Init(LCD_Handle *lcd, SPI_HandleTypeDef *hspi,
              GPIO_TypeDef *cs_port, uint16_t cs_pin,
              GPIO_TypeDef *rs_port, uint16_t rs_pin);

void LCD_Clear(LCD_Handle *lcd);
void LCD_Display(LCD_Handle *lcd, bool turnOn);
void LCD_CursorMode(LCD_Handle *lcd, bool underline, bool blink);
void LCD_SetCursor(LCD_Handle *lcd, uint8_t col, uint8_t row);

void LCD_PrintChar(LCD_Handle *lcd, char c);
void LCD_PrintStr(LCD_Handle *lcd, const char *str);
void LCD_PrintCharAt(LCD_Handle *lcd, uint8_t col, uint8_t row, char c);
void LCD_PrintStrAt(LCD_Handle *lcd, uint8_t col, uint8_t row, const char *str);
void LCD_PrintLinePadded(LCD_Handle *lcd, uint8_t row, const char *text);

void LCD_DisplaySpeed(LCD_Handle *lcd, float speed_mph, int state);
void LCD_DisplayTime(LCD_Handle *lcd, uint32_t seconds_since_midnight,
                     bool has_time);

void LCD_DisplayCheckpointDelta(LCD_Handle *lcd, uint32_t checkpoint_idx,
                                int32_t delta_ms, bool show);
                                #ifdef __cplusplus
}
#endif

#endif /* INC_LCD_H_ */
