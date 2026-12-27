#include "fixture.h"
static RobStride_Motor m(0x7F, false);
static uint8_t uid[] = {1,2,3,4,5,6,7,8};
int main() {
    uint8_t other[] = {8,7,6,5,4,3,2,1};
    assert(!m.Set_CAN_ID(2)); // No identity response. No readdressing.
    for (const auto& f : sent) assert(f.id >> 24 != 7);
    on_send = [](const Frame& f) {
        replyToStartStop(m, f);
        if ((f.id >> 24) == 4) busy_polls = 20;
        if ((f.id >> 24) == 7) pending_polls = 20;
        if ((f.id >> 24) == 0) m.RobStride_Motor_Analysis(uid, 0x7FFE);
        return HAL_OK;
    };
    // The reply window starts after the Type 7 transmission.
    assert(m.Set_CAN_ID(2));
    HAL_Delay(30);
    assert(sent.back().id == 0x0702FD7F);
    m.RobStride_Motor_Analysis(other, 0x02FE);
    m.RobStride_Motor_Analysis(uid, 0x03FE);
    m.Get_RobStride_Motor_parameter(0x7005);
    assert(sent.back().id == 0x1100FD7F);
    m.RobStride_Motor_Analysis(uid, 0x02FE);
    m.Get_RobStride_Motor_parameter(0x7005);
    assert(sent.back().id == 0x1100FD02);
}
