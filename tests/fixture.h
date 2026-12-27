#pragma once
#include "../RS/Robstride.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <vector>

struct Frame {
    uint32_t id, rtr, dlc, timestamp;
    uint8_t data[8];
    int index() const {
        return id >> 24 == 18 ? data[0] | data[1] << 8 : -1;
    }
    float value() const {
        float v;
        std::memcpy(&v, data + 4, sizeof(v));
        return v;
    }
};

int hcan;
uint32_t ticks;
uint32_t HAL_GetTick() { return ticks; }
void HAL_Delay(uint32_t ms) { ticks += ms; }
std::vector<Frame> sent;
HAL_StatusTypeDef (*on_send)(const Frame&);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(int*, CAN_TxHeaderTypeDef* tx, uint8_t* data, uint32_t*) {
    Frame f = {tx->IDE == CAN_ID_STD ? tx->StdId : tx->ExtId,
               tx->RTR, tx->DLC, tx->TransmitGlobalTime, {}};
    std::memcpy(f.data, data, 8);
    sent.push_back(f);
    return on_send ? on_send(f) : HAL_OK;
}
