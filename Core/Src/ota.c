#include "ota.h"
#include "uart_io.h"
#include "main.h"
#include <string.h>

bool OTA_HandleCommand(const char *cmd)
{

    if (strcmp(cmd, "CMD_GET_VERSION") == 0) {
        UART_IO_Printf("VERSION:" FIRMWARE_VERSION " " FIRMWARE_DATE "\r\n");
        return true;
    }

    if (strcmp(cmd, "CMD_OTA_START") == 0) {

        UART_IO_Print("OK OTA reboot\r\n");
        UART_IO_FlushTx();

        HAL_FLASH_Unlock();

        FLASH_EraseInitTypeDef ei = {0};
        uint32_t page_err = 0;
        ei.TypeErase    = FLASH_TYPEERASE_SECTORS;
        ei.Banks        = FLASH_BANK_1;
        ei.Sector       = FLASH_SECTOR_3;
        ei.NbSectors    = 1;
        ei.VoltageRange = FLASH_VOLTAGE_RANGE_3;

        if (HAL_FLASHEx_Erase(&ei, &page_err) != HAL_OK ||
            HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                              OTA_FLAG_ADDR, OTA_FLAG_MAGIC) != HAL_OK) {
            HAL_FLASH_Lock();
            UART_IO_Print("ERR OTA flag write\r\n");
            return true;
        }

        HAL_FLASH_Lock();

        UART_IO_FlushTx();
        HAL_Delay(50);
        NVIC_SystemReset();
    }

    return false;
}
