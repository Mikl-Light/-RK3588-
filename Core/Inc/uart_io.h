#ifndef __UART_IO_H__
#define __UART_IO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "usart.h"
#include <stdint.h>
#include <stdarg.h>
#include <stdbool.h>

#define UART_RX_BUF_SIZE    256
#define UART_TX_BUF_SIZE    512
#define UART_TX_RING_SIZE   2048

void UART_IO_Init(void);

void UART_IO_PutChar(char c);

void UART_IO_Print(const char *str);

void UART_IO_SendBytes(const uint8_t *data, uint16_t len);

void UART_IO_Printf(const char *fmt, ...);

bool UART_IO_GetChar(uint8_t *ch);

uint16_t UART_IO_Available(void);

void UART_IO_Flush(void);

void UART_IO_FlushTx(void);

void UART_IO_RxCallback(uint8_t byte);

void USART2_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif
