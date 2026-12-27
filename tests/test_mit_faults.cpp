#include "fixture.h"
int main() {
    static RobStride_Motor motor(0x7F, true);
    uint8_t status[8] = {0x7F, 0x80, 0, 0x80, 8, 0, 1, 4};
    motor.RobStride_Motor_Analysis(status, 0xFD);
    uint8_t fault[8] = {0x7F, 0, 0, 1, 0, 0, 0, 0};
    busy_polls = 20;
    pending_polls = 20;
    assert(motor.QueryMITFaults());
    assert(ticks == 40);
    motor.RobStride_Motor_Analysis(fault, 0xFD);
    assert(motor.MITFaultWord() == 0x10000 && motor.Pos_Info.Temp == 26.f);
    uint8_t zero[8] = {0x7F};
    motor.RobStride_Motor_Analysis(zero, 0xFD);
    assert(motor.Pos_Info.Temp == 0.f); // Without a query zero-tail data can be telemetry.
    motor.RobStride_Motor_MIT_ClearOrCheckError(0);
    motor.RobStride_Motor_Analysis(zero, 0xFD);
    assert(motor.MITFaultWord() == 0);
    motor.RobStride_Motor_MIT_ClearOrCheckError(0);
    HAL_Delay(100);
    motor.RobStride_Motor_Analysis(status, 0xFD);
    assert(motor.Pos_Info.Temp == 26.f);
    // An interrupt can also deliver the reply while TXOK is still pending.
    on_send = [](const Frame&) {
        HAL_Delay(20);
        uint8_t reply[8] = {0x7F, 2};
        motor.RobStride_Motor_Analysis(reply, 0xFD);
        return HAL_OK;
    };
    assert(motor.QueryMITFaults());
    assert(motor.MITFaultWord() == 2 && motor.Pos_Info.Temp == 26.f);
    motor.RobStride_Motor_Analysis(zero, 0xFD);
    assert(motor.Pos_Info.Temp == 0.f); // One response, no second arming.
    motor.RobStride_Motor_Analysis(status, 0xFD);
    on_send = [](const Frame&) { return HAL_ERROR; };
    motor.RobStride_Motor_MIT_ClearOrCheckError(0);
    motor.RobStride_Motor_Analysis(zero, 0xFD);
    assert(motor.Pos_Info.Temp == 0.f);
}
