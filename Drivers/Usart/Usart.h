#ifndef USART_H
#define USART_H

#include "Std_Types.h"

#define Tx_OK  0U
#define Tx_NOK 1U

/* Software TX ring size; a power of two. */
#define USART1_TX_BUFFER_SIZE 256U

/* RX callback, called from USART1_IRQHandler for every received byte.
 * HasError is TRUE when PE, FE, NE or ORE accompanied the byte. Keep it short:
 * it runs in interrupt context. */
typedef void (*Usart1_RxCallbackType)(uint8 Byte, uint8 HasError);

/* Call Rcc_Init first. USART1 uses PA9 TX / PA10 RX, 9600 baud, 8N1.
 * BRR follows the PCLK2 frequency selected by Rcc_Init. */
void Usart1_Init(void);

/* ---- Polling API (kept for compatibility; do not mix with the ring) ---- */

/* Returns Tx_NOK if TXE is not ready; Tx_OK after the byte has left the pin. */
uint8 Usart1_TransmitByte(uint8 Byte);
void Usart1_TransmitString(const char *Str);

/* Waits for a received byte. Keep the section-8 spelling for compatibility. */
uint8 Usart1_RecieveByte(void);

/* ---- Interrupt API. The application sets the USART1 NVIC priority and
 * enables USART1_IRQn; USART1_IRQHandler is defined in Usart.c. ---- */

/* Enable RXNE (and error) interrupts and register the byte callback. */
void Usart1_EnableRxInterrupt(Usart1_RxCallbackType Callback);

/* Copy Length bytes into the TX ring and start TXE-interrupt transmission.
 * All or nothing: the bytes are queued only if at least KeepFree bytes stay
 * free afterwards, so low-priority output can leave room for replies.
 * Safe from several tasks (short PRIMASK section). Returns OK or NOK. */
uint8 Usart1_WriteBuffered(const uint8 *Data, uint16 Length, uint16 KeepFree);

/* Free bytes in the TX ring at the time of the call. */
uint16 Usart1_TxFree(void);

#endif
