/* Register-level port of the Panda LCD1602.c example (Panda_Firmware.zip). */
#include "Lcd.h"
#include "Lcd_Private.h"
#include "Dwt.h"
#include "Gpio.h"
#include "Rcc.h"

static void Lcd_WriteNibble(uint8 Nibble)
{
    Gpio_WritePin(PANDA_LCD_D4_PORT, PANDA_LCD_D4_PIN, (uint8)(Nibble & 1U));
    Gpio_WritePin(PANDA_LCD_D5_PORT, PANDA_LCD_D5_PIN, (uint8)((Nibble >> 1U) & 1U));
    Gpio_WritePin(PANDA_LCD_D6_PORT, PANDA_LCD_D6_PIN, (uint8)((Nibble >> 2U) & 1U));
    Gpio_WritePin(PANDA_LCD_D7_PORT, PANDA_LCD_D7_PIN, (uint8)((Nibble >> 3U) & 1U));

    /* Data is latched on the EN falling edge; setup time t_DSW = 80 ns. */
    Gpio_WritePin(PANDA_LCD_EN_PORT, PANDA_LCD_EN_PIN, HIGH);
    Dwt_DelayUs(LCD_EN_PULSE_US);
    Gpio_WritePin(PANDA_LCD_EN_PORT, PANDA_LCD_EN_PIN, LOW);
    Dwt_DelayUs(LCD_EN_PULSE_US);
}

static void Lcd_WriteByte(uint8 Byte, uint8 Rs)
{
    Gpio_WritePin(PANDA_LCD_RS_PORT, PANDA_LCD_RS_PIN, Rs);
    Lcd_WriteNibble((uint8)(Byte >> 4U));
    Lcd_WriteNibble((uint8)(Byte & 0x0FU));
    Dwt_DelayUs(LCD_EXEC_US);
}

void Lcd_InitPins(void)
{
    Rcc_Enable(RCC_GPIOA);
    Rcc_Enable(RCC_GPIOB);

    Gpio_Init(PANDA_LCD_RS_PORT, PANDA_LCD_RS_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_Init(PANDA_LCD_EN_PORT, PANDA_LCD_EN_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_Init(PANDA_LCD_D4_PORT, PANDA_LCD_D4_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_Init(PANDA_LCD_D5_PORT, PANDA_LCD_D5_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_Init(PANDA_LCD_D6_PORT, PANDA_LCD_D6_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_Init(PANDA_LCD_D7_PORT, PANDA_LCD_D7_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);

    Gpio_WritePin(PANDA_LCD_RS_PORT, PANDA_LCD_RS_PIN, LOW);
    Gpio_WritePin(PANDA_LCD_EN_PORT, PANDA_LCD_EN_PIN, LOW);
    Gpio_WritePin(PANDA_LCD_D4_PORT, PANDA_LCD_D4_PIN, LOW);
    Gpio_WritePin(PANDA_LCD_D5_PORT, PANDA_LCD_D5_PIN, LOW);
    Gpio_WritePin(PANDA_LCD_D6_PORT, PANDA_LCD_D6_PIN, LOW);
    Gpio_WritePin(PANDA_LCD_D7_PORT, PANDA_LCD_D7_PIN, LOW);
}

void Lcd_Init(Lcd_DelayMsType DelayMs)
{
    if (DelayMs == NULL) {
        return;
    }

    /* Figure 24: > 40 ms after VCC rises, then three 8-bit function sets
     * (only the upper nibble is wired) and the switch to 4-bit mode. */
    Gpio_WritePin(PANDA_LCD_RS_PORT, PANDA_LCD_RS_PIN, LOW);
    DelayMs(50U);
    Lcd_WriteNibble(0x3U);
    DelayMs(5U);              /* > 4.1 ms */
    Lcd_WriteNibble(0x3U);
    DelayMs(1U);              /* > 100 us */
    Lcd_WriteNibble(0x3U);
    DelayMs(1U);
    Lcd_WriteNibble(0x2U);    /* 4-bit interface from here on */
    DelayMs(1U);

    Lcd_WriteCommand(LCD_CMD_FUNCTION_4BIT);
    Lcd_WriteCommand(LCD_CMD_DISPLAY_OFF);
    Lcd_WriteCommand(LCD_CMD_CLEAR);
    DelayMs(2U);              /* clear takes 1.52 ms */
    Lcd_WriteCommand(LCD_CMD_ENTRY_INC);
    Lcd_WriteCommand(LCD_CMD_DISPLAY_ON);
}

void Lcd_WriteCommand(uint8 Command)
{
    Lcd_WriteByte(Command, LOW);
}

void Lcd_WriteData(uint8 Data)
{
    Lcd_WriteByte(Data, HIGH);
}

void Lcd_SetCursor(uint8 Row, uint8 Column)
{
    if (Row >= LCD_ROWS || Column >= LCD_COLUMNS) {
        return;
    }
    Lcd_WriteCommand((uint8)(LCD_CMD_SET_DDRAM
            | (Row == 0U ? 0U : LCD_ROW1_ADDRESS) | Column));
}

void Lcd_WriteString(const char *Str)
{
    if (Str == NULL) {
        return;
    }
    while (*Str != '\0') {
        Lcd_WriteData((uint8)*Str);
        ++Str;
    }
}

void Lcd_Clear(void)
{
    Lcd_WriteCommand(LCD_CMD_CLEAR);
    Dwt_DelayUs(LCD_CLEAR_US);
}
