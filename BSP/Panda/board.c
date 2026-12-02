#include "board.h"
#include "Rcc.h"
#include "stm32f1xx.h"

const Lcd_ConfigType Panda_LcdConfig = {
    PANDA_LCD_RS_PORT, PANDA_LCD_RS_PIN,
    PANDA_LCD_EN_PORT, PANDA_LCD_EN_PIN,
    { PANDA_LCD_D4_PORT, PANDA_LCD_D5_PORT, PANDA_LCD_D6_PORT, PANDA_LCD_D7_PORT },
    { PANDA_LCD_D4_PIN, PANDA_LCD_D5_PIN, PANDA_LCD_D6_PIN, PANDA_LCD_D7_PIN }
};

void Panda_DisableBuzzer(void)
{
    Rcc_Enable(RCC_GPIOB);
    Rcc_Enable(RCC_AFIO);

    /* Prepare the low GPIO output before releasing PB4 from NJTRST. */
    Gpio_Init(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, LOW);

    /* SWJ_CFG=001: free PB4 only; retain JTAG and SWD. These bits have
     * undefined readback, so replace the entire field explicitly. */
    AFIO->MAPR = (AFIO->MAPR & ~AFIO_MAPR_SWJ_CFG) | AFIO_MAPR_SWJ_CFG_NOJNTRST;
}

/* Drive the output register low before switching the pin to output mode, so
 * an output never glitches high (ODR is applied as soon as MODE != 00). */
static void Panda_InitOutputLow(uint8 Port, uint8 Pin)
{
    GPIO_TypeDef *Gpio = (Port == GPIO_A) ? GPIOA : (Port == GPIO_B) ? GPIOB : GPIOC;
    Gpio->BSRR = 1UL << (Pin + 16U);
    Gpio_Init(Port, Pin, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_WritePin(Port, Pin, LOW);
}

void Panda_InitThermalIo(void)
{
    Rcc_Enable(RCC_GPIOA);
    Rcc_Enable(RCC_GPIOB);
    Rcc_Enable(RCC_GPIOC);

    /* Safe state: cooling off, alarm off, LEDs off. */
    Panda_InitOutputLow(PANDA_RELAY1_PORT, PANDA_RELAY1_PIN);
    Panda_InitOutputLow(PANDA_RELAY2_PORT, PANDA_RELAY2_PIN);
    Panda_InitOutputLow(PANDA_FAULT_LED_PORT, PANDA_FAULT_LED_PIN);
    Panda_InitOutputLow(PANDA_PWM_LED_PORT, PANDA_PWM_LED_PIN); /* Pwm_Init takes it over */
    Panda_InitOutputLow(PANDA_PROBE_CTRL_PORT, PANDA_PROBE_CTRL_PIN);
    Panda_InitOutputLow(PANDA_PROBE_ALARM_PORT, PANDA_PROBE_ALARM_PIN);
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, LOW);

    /* RM0008 11.12: an ADC pin must be in analog mode (CNF/MODE = 0000). */
    Gpio_Init(PANDA_POT_PORT, PANDA_POT_PIN, GPIO_ANALOG, GPIO_NO_PULL_DOWN);

    /* Idle high through the pull-up; a press or jumper to GND gives a falling edge. */
    Gpio_Init(PANDA_URGENT_PORT, PANDA_URGENT_PIN, GPIO_INPUT, GPIO_PULL_UP);
}
