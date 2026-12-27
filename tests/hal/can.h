#pragma once
#include "main.h"
#define CAN_ID_STD 0U
#define CAN_ID_EXT 4U
#define CAN_RTR_DATA 0U
#define CAN_RTR_REMOTE 2U
struct CAN_TxHeaderTypeDef {
    uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime;
};
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT };
extern int hcan;
HAL_StatusTypeDef HAL_CAN_AddTxMessage(int*, CAN_TxHeaderTypeDef*, uint8_t*, uint32_t*);
