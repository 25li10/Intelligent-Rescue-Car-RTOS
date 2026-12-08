#ifndef REMOTE_DRIVE_H
#define REMOTE_DRIVE_H

#include "2_Device/Remote/dvc_sbus.h"
#include "rescue_mission.h"

class Class_Remote_Drive
{
public:
    static constexpr uint16_t Switch_Low_Threshold = 600U;
    static constexpr uint16_t Switch_High_Threshold = 1400U;

    // true 表示本轮用遥控器的底盘指令，包括接管前和退出时的停车指令。
    bool Update(const Struct_Sbus_Input &input, bool manual_allowed, bool drive_healthy,
                bool can_enable, bool stop_pressed, Struct_Mission_Output &command);
    bool Is_Manual() const { return Current == State::Manual; }
    bool Has_Actuator_Control() const { return Current == State::Awaiting_Neutral || Is_Manual(); }
    void Disarm();

private:
    enum class State : uint8_t { Mission, Disarmed, Awaiting_Neutral, Manual };
    State Current = State::Mission;
};

#endif
