/* Register-level port of the Panda LCD1602.c example (Panda_Firmware.zip). */
#include "Lcd.h"
#include "Lcd_Private.h"
#include "Dwt.h"
#include "Gpio.h"
#include "Rcc.h"

static Lcd_ConfigType Lcd_Config;

static void Lcd_WriteNibble(uint8 Nibble)
{
    uint8 Line;

    for (Line = 0U; Line < LCD_DATA_LINES; ++Line) {
        Gpio_WritePin(Lcd_Config.DataPort[Line], Lcd_Config.DataPin[Line],
                      (uint8)((Nibble >> Line) & 1U));
    }

    /* Data is latched on the EN falling edge; setup time t_DSW = 80 ns. */
    Gpio_WritePin(Lcd_Config.EnPort, Lcd_Config.EnPin, HIGH);
    Dwt_DelayUs(LCD_EN_PULSE_US);
    Gpio_WritePin(Lcd_Config.EnPort, Lcd_Config.EnPin, LOW);
    Dwt_DelayUs(LCD_EN_PULSE_US);
}

static void Lcd_WriteByte(uint8 Byte, uint8 Rs)
{
    Gpio_WritePin(Lcd_Config.RsPort, Lcd_Config.RsPin, Rs);
    Lcd_WriteNibble((uint8)(Byte >> 4U));
    Lcd_WriteNibble((uint8)(Byte & 0x0FU));
}

static void Lcd_InitOutput(uint8 Port, uint8 Pin)
{
    Gpio_Init(Port, Pin, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_WritePin(Port, Pin, LOW);
}

void Lcd_InitPins(const Lcd_ConfigType *Config)
{
    uint8 Line;

    if (Config == NULL) {
        return;
    }
    Lcd_Config = *Config;

    Rcc_Enable(RCC_GPIOA);
    Rcc_Enable(RCC_GPIOB);
    Rcc_Enable(RCC_GPIOC);

    Lcd_InitOutput(Lcd_Config.RsPort, Lcd_Config.RsPin);
    Lcd_InitOutput(Lcd_Config.EnPort, Lcd_Config.EnPin);
    for (Line = 0U; Line < LCD_DATA_LINES; ++Line) {
        Lcd_InitOutput(Lcd_Config.DataPort[Line], Lcd_Config.DataPin[Line]);
    }
}

void Lcd_Init(Lcd_DelayMsType DelayMs)
{
    if (DelayMs == NULL) {
        return;
    }

    /* Figure 24: > 40 ms after VCC rises, then three 8-bit function sets
     * (only the upper nibble is wired) and the switch to 4-bit mode. */
    Gpio_WritePin(Lcd_Config.RsPort, Lcd_Config.RsPin, LOW);
    DelayMs(50U);
    Lcd_WriteNibble(0x3U);
    DelayMs(5U);              /* > 4.1 ms */
    Lcd_WriteNibble(0x3U);
    DelayMs(1U);              /* > 100 us */
    Lcd_WriteNibble(0x3U);
    DelayMs(1U);
    Lcd_WriteNibble(0x2U);    /* 4-bit interface from here on */
    DelayMs(1U);

    /* Each instruction takes <= 37 us; clear takes 1.52 ms. */
    Lcd_WriteCommand(LCD_CMD_FUNCTION_4BIT);
    DelayMs(1U);
    Lcd_WriteCommand(LCD_CMD_DISPLAY_OFF);
    DelayMs(1U);
    Lcd_WriteCommand(LCD_CMD_CLEAR);
    DelayMs(2U);
    Lcd_WriteCommand(LCD_CMD_ENTRY_INC);
    DelayMs(1U);
    Lcd_WriteCommand(LCD_CMD_DISPLAY_ON);
    DelayMs(1U);
}

void Lcd_WriteCommand(uint8 Command)
{
    Lcd_WriteByte(Command, LOW);
}

void Lcd_WriteData(uint8 Data)
{
    Lcd_WriteByte(Data, HIGH);
}
