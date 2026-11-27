#include "uart_io.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

static uint8_t  rx_buf[UART_RX_BUF_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
static volatile bool rx_full = false;

#define TX_BLOCK_WAIT_MS     20U
#define TX_FLUSH_TIMEOUT_MS 200U

static uint8_t  tx_ring[UART_TX_RING_SIZE];
static volatile uint16_t tx_head = 0;
static volatile uint16_t tx_tail = 0;
static volatile bool     tx_dma_busy = false;
static volatile uint16_t tx_dma_len = 0;
static volatile uint32_t tx_drop_count = 0;
static bool              tx_dma_ok = false;
static DMA_HandleTypeDef hdma_uart2_tx;

static void UART_IO_TxPump(void);
static void UART_TxDmaCplt(DMA_HandleTypeDef *hdma);
static void UART_TxDmaError(DMA_HandleTypeDef *hdma);

void UART_IO_Init(void)
{

    rx_head = 0;
    rx_tail = 0;
    rx_full = false;
    tx_head = 0;
    tx_tail = 0;
    tx_dma_busy = false;
    tx_drop_count = 0;

    huart2.Instance->CR1 |= (USART_CR1_TE | USART_CR1_RE);

    __HAL_RCC_DMA1_CLK_ENABLE();

    hdma_uart2_tx.Instance                 = DMA1_Stream6;
    hdma_uart2_tx.Init.Channel             = DMA_CHANNEL_4;
    hdma_uart2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_uart2_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_uart2_tx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_uart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_uart2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_uart2_tx.Init.Mode                = DMA_NORMAL;
    hdma_uart2_tx.Init.Priority            = DMA_PRIORITY_HIGH;
    hdma_uart2_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_uart2_tx) == HAL_OK) {
        hdma_uart2_tx.XferCpltCallback  = UART_TxDmaCplt;
        hdma_uart2_tx.XferErrorCallback = UART_TxDmaError;
        HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
        huart2.Instance->CR3 |= USART_CR3_DMAT;

        tx_dma_ok = true;
    }

    HAL_NVIC_SetPriority(USART2_IRQn, 0, 1);
    HAL_NVIC_EnableIRQ(USART2_IRQn);

    __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
}

void UART_IO_PutChar(char c)
{
    if (!tx_dma_ok) {
        while (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_TXE) == RESET);
        huart2.Instance->DR = (uint8_t)c;
        return;
    }

    uint32_t wait_start = HAL_GetTick();
    while (((tx_head + 1) % UART_TX_RING_SIZE) == tx_tail) {
        if (HAL_GetTick() - wait_start >= TX_BLOCK_WAIT_MS) {
            tx_drop_count++;
            return;
        }
    }

    tx_ring[tx_head] = (uint8_t)c;
    tx_head = (uint16_t)((tx_head + 1) % UART_TX_RING_SIZE);

    UART_IO_TxPump();
}

void UART_IO_FlushTx(void)
{

    if (!tx_dma_ok) {
        while (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_TC) == RESET);
        return;
    }

    uint32_t wait_start = HAL_GetTick();
    while (tx_head != tx_tail || tx_dma_busy) {
        if (HAL_GetTick() - wait_start >= TX_FLUSH_TIMEOUT_MS) break;
    }
}

void UART_IO_Print(const char *str)
{

    while (*str) {
        UART_IO_PutChar(*str++);
    }
}

void UART_IO_SendBytes(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        UART_IO_PutChar((char)data[i]);
    }
}

void UART_IO_Printf(const char *fmt, ...)
{

    static char tx_buf[UART_TX_BUF_SIZE];

    va_list args;
    va_start(args, fmt);
    vsnprintf(tx_buf, sizeof(tx_buf), fmt, args);
    va_end(args);
    UART_IO_Print(tx_buf);
}

static void UART_IO_TxPump(void)
{

    if (!tx_dma_ok || tx_dma_busy) return;

    uint16_t head = tx_head;
    uint16_t tail = tx_tail;

    if (head == tail) return;

    uint16_t avail = (uint16_t)((head - tail + UART_TX_RING_SIZE) % UART_TX_RING_SIZE);
    uint16_t chunk = (uint16_t)(UART_TX_RING_SIZE - tail);
    if (chunk > avail) chunk = avail;

    tx_dma_len  = chunk;
    tx_dma_busy = true;

    if (HAL_DMA_Start_IT(&hdma_uart2_tx,
                         (uint32_t)&tx_ring[tail],
                         (uint32_t)&huart2.Instance->DR,
                         chunk) != HAL_OK) {

        tx_dma_busy = false;
        tx_tail = (uint16_t)((tail + chunk) % UART_TX_RING_SIZE);
        UART_IO_TxPump();
    }
}

static void UART_TxDmaCplt(DMA_HandleTypeDef *hdma)
{
    (void)hdma;

    tx_tail = (uint16_t)((tx_tail + tx_dma_len) % UART_TX_RING_SIZE);
    tx_dma_busy = false;
    UART_IO_TxPump();
}

static void UART_TxDmaError(DMA_HandleTypeDef *hdma)
{
    __HAL_DMA_DISABLE(hdma);
    tx_tail = (uint16_t)((tx_tail + tx_dma_len) % UART_TX_RING_SIZE);
    tx_dma_busy = false;
    UART_IO_TxPump();
}

void DMA1_Stream6_IRQHandler(void)
{

    HAL_DMA_IRQHandler(&hdma_uart2_tx);
}

bool UART_IO_GetChar(uint8_t *ch)
{
    bool got = false;

    __disable_irq();
    if (rx_head != rx_tail || rx_full) {
        *ch = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1) % UART_RX_BUF_SIZE;
        rx_full = false;
        got = true;
    }
    __enable_irq();

    return got;
}

uint16_t UART_IO_Available(void)
{
    uint16_t count;
    __disable_irq();
    if (rx_full) {
        count = UART_RX_BUF_SIZE;
    } else {

        count = (rx_head - rx_tail + UART_RX_BUF_SIZE) % UART_RX_BUF_SIZE;
    }
    __enable_irq();
    return count;
}

void UART_IO_Flush(void)
{
    __disable_irq();
    rx_head = 0;
    rx_tail = 0;
    rx_full = false;
    __enable_irq();
}

void UART_IO_RxCallback(uint8_t byte)
{
    if (rx_full) {

        rx_tail = (rx_tail + 1) % UART_RX_BUF_SIZE;
    }

    rx_buf[rx_head] = byte;
    rx_head = (rx_head + 1) % UART_RX_BUF_SIZE;

    if (rx_head == rx_tail) {
        rx_full = true;
    }
}

void USART2_IRQHandler(void)
{

    uint32_t sr = huart2.Instance->SR;

    if (sr & USART_SR_RXNE) {

        uint8_t byte = (uint8_t)(huart2.Instance->DR & 0xFF);
        UART_IO_RxCallback(byte);
    }

    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        (void)huart2.Instance->DR;
    }

    if (huart2.Instance->SR & USART_SR_RXNE) {
        (void)huart2.Instance->DR;
    }
}

#ifdef __GNUC__
int _write(int file, char *ptr, int len)
{
    (void)file;

    for (int i = 0; i < len; i++) {
        if (ptr[i] == '\n') UART_IO_PutChar('\r');
        UART_IO_PutChar(ptr[i]);
    }
    return len;
}
#endif

int __io_putchar(int ch)
{
    if (ch == '\n') UART_IO_PutChar('\r');
    UART_IO_PutChar((char)ch);
    return ch;
}
