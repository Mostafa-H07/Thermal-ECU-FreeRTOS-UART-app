/* Adapted from stm32f4-sec8/Usart/Usart.c for STM32F1 USART1. */
#include "Usart.h"
#include "Usart_Private.h"
#include "Gpio.h"
#include "Rcc.h"

/* TX ring: tasks write Head under PRIMASK, the TXE interrupt advances Tail.
 * One slot stays empty so Head == Tail always means "empty". */
static volatile uint8 Usart1_TxBuffer[USART1_TX_BUFFER_SIZE];
static volatile uint16 Usart1_TxHead;
static volatile uint16 Usart1_TxTail;
static Usart1_RxCallbackType Usart1_RxCallback;

void Usart1_Init(void)
{
    Rcc_Enable(RCC_GPIOA);
    Rcc_Enable(RCC_USART1);

    /* F1 default USART1 mapping: TX is AF output; RX is an input, no AF7. */
    Gpio_Init(GPIO_A, USART1_TX_PIN, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_Init(GPIO_A, USART1_RX_PIN, GPIO_INPUT, GPIO_PULL_UP);

    USART1->CR1 = 0U; /* Disable USART; 8 data bits, no parity or interrupts. */
    USART1->CR2 = 0U; /* Asynchronous mode, one stop bit. */
    USART1->CR3 = 0U; /* No hardware flow control or DMA. */

    /* USART1 is on APB2. F103 oversampling is fixed at 16, so BRR encodes
     * 16 * USARTDIV = PCLK2 / baud, rounded (RM0008 27.3.4).
     * 72 MHz / 9600 = 7500 (0x1D4C); 8 MHz / 9600 = 833. */
    USART1->BRR = (Rcc_GetPclk2Hz() + USART1_BAUD_RATE / 2UL) / USART1_BAUD_RATE;

    Usart1_TxHead = 0U;
    Usart1_TxTail = 0U;

    /* Clear any old receive data/errors by reading SR followed by DR. */
    (void)USART1->SR;
    (void)USART1->DR;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

uint8 Usart1_TransmitByte(uint8 Byte)
{
    if ((USART1->SR & USART_SR_TXE) == 0U) {
        return Tx_NOK;
    }

    /* The SR read above followed by this DR write clears TC. */
    USART1->DR = Byte;
    while ((USART1->SR & USART_SR_TC) == 0U) { }
    return Tx_OK;
}

void Usart1_TransmitString(const char *Str)
{
    if (Str == NULL) {
        return;
    }

    while (*Str != '\0') {
        if (Usart1_TransmitByte((uint8)*Str) == Tx_OK) {
            ++Str;
        }
    }
}

uint8 Usart1_RecieveByte(void)
{
    while (1) {
        uint32 status = USART1->SR;
        if ((status & (USART_SR_RXNE | USART1_RECEIVE_ERROR_FLAGS | USART_SR_ORE)) != 0U) {
            /* SR then DR clears RXNE and error flags, including an overrun.
             * An overrun loses newer bytes; the pending byte can still be valid. */
            uint8 Byte = (uint8)USART1->DR;
            if ((status & USART_SR_RXNE) != 0U
                    && (status & USART1_RECEIVE_ERROR_FLAGS) == 0U) {
                return Byte;
            }
        }
    }
}

void Usart1_EnableRxInterrupt(Usart1_RxCallbackType Callback)
{
    Usart1_RxCallback = Callback;
    (void)USART1->SR;
    (void)USART1->DR;
    /* RXNEIE also raises the interrupt on ORE (RM0008 27.4, figure 286). */
    USART1->CR1 |= USART_CR1_RXNEIE;
}

static uint16 Usart1_TxUsed(void)
{
    return (uint16)((Usart1_TxHead - Usart1_TxTail) & (USART1_TX_BUFFER_SIZE - 1U));
}

uint16 Usart1_TxFree(void)
{
    return (uint16)(USART1_TX_BUFFER_SIZE - 1U - Usart1_TxUsed());
}

uint8 Usart1_WriteBuffered(const uint8 *Data, uint16 Length, uint16 KeepFree)
{
    uint32 Primask;
    uint16 Head;
    uint16 Index;

    if (Data == NULL) {
        return NOK;
    }

    /* Several tasks may write; the check and copy must be one step. */
    Primask = __get_PRIMASK();
    __disable_irq();

    if ((uint32)Length + KeepFree > Usart1_TxFree()) {
        __set_PRIMASK(Primask);
        return NOK;
    }

    Head = Usart1_TxHead;
    for (Index = 0U; Index < Length; ++Index) {
        Usart1_TxBuffer[Head] = Data[Index];
        Head = (uint16)((Head + 1U) & (USART1_TX_BUFFER_SIZE - 1U));
    }
    Usart1_TxHead = Head;

    /* TXE is set while DR is empty, so enabling TXEIE starts the transfer. */
    USART1->CR1 |= USART_CR1_TXEIE;
    __set_PRIMASK(Primask);
    return OK;
}

void USART1_IRQHandler(void)
{
    uint32 Status = USART1->SR;

    if ((Status & (USART_SR_RXNE | USART1_RECEIVE_ERROR_FLAGS | USART_SR_ORE)) != 0U) {
        /* SR read followed by DR read clears RXNE, PE, FE, NE and ORE. */
        uint8 Byte = (uint8)USART1->DR;
        uint8 HasError = ((Status & (USART1_RECEIVE_ERROR_FLAGS | USART_SR_ORE)) != 0U)
                ? TRUE : FALSE;
        if (Usart1_RxCallback != NULL) {
            Usart1_RxCallback(Byte, HasError);
        }
    }

    if ((USART1->CR1 & USART_CR1_TXEIE) != 0U && (Status & USART_SR_TXE) != 0U) {
        if (Usart1_TxHead != Usart1_TxTail) {
            USART1->DR = Usart1_TxBuffer[Usart1_TxTail];
            Usart1_TxTail = (uint16)((Usart1_TxTail + 1U) & (USART1_TX_BUFFER_SIZE - 1U));
        } else {
            USART1->CR1 &= ~USART_CR1_TXEIE; /* ring empty */
        }
    }
}
