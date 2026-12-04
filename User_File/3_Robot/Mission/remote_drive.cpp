#include "remote_drive.h"

#include <algorithm>
#include <cmath>

namespace
{
constexpr int Stick_Center = 1000;
constexpr float Stick_Dead_Zone = 0.05f;
constexpr float Max_Linear_Mps = 0.15f;
constexpr float Max_Angular_Rad_S = 0.60f;
constexpr uint16_t Stop_Threshold = 600U;
constexpr uint16_t Mission_Threshold = 1400U;

float Normalize_Stick(uint16_t raw, float half_range)
{
    const float unit = std::clamp((static_cast<int>(raw) - Stick_Center) / half_range, -1.0f, 1.0f);
    const float magnitude = std::max(0.0f, std::fabs(unit) - Stick_Dead_Zone);
    return std::copysign(magnitude / (1.0f - Stick_Dead_Zone), unit);
}
}

bool Class_Remote_Drive::Update(const Struct_Sbus_Input &input, bool manual_allowed,
                                bool drive_healthy, bool can_enable, bool stop_pressed,
                                Struct_Mission_Output &command)
{
    const bool remote_selected = manual_allowed && input.valid && input.left_switch < Mission_Threshold;
    if (Current == State::Mission && !remote_selected)
    {
        return false;
    }

    command.drive_action = drive_healthy ? DRIVE_ACTION_SOFT_STOP : DRIVE_ACTION_EMERGENCY_STOP;
    if (!drive_healthy || stop_pressed)
    {
        Current = State::Disarmed;
        return true;
    }

    if (!remote_selected)
    {
        const bool was_manual = Current == State::Manual;
        Current = State::Disarmed;
        if (!was_manual && can_enable)
        {
            Current = State::Mission;
        }
        return true;  // 交还底盘的这一轮仍执行停车，任务需等待新的按键事件。
    }

    if (input.left_switch < Stop_Threshold)
    {
        Current = State::Awaiting_Neutral;
        return true;
    }

    if (Current == State::Mission)
    {
        Current = State::Disarmed;  // 中档上线必须先回低档，再回中使能。
        return true;
    }

    const float forward = Normalize_Stick(input.right_stick_y, 400.0f);  // CH2 实测 600～1400。
    const float right = Normalize_Stick(input.right_stick_x, 400.0f);    // CH1 实测 600～1400。
    const bool centered = forward == 0.0f && right == 0.0f;
    // 低档已确认时，中档可以继续等待车停稳和摇杆回中。
    if (Current == State::Awaiting_Neutral && can_enable && centered)
    {
        Current = State::Manual;
    }
    if (Current == State::Manual && !centered)
    {
        command.drive_action = DRIVE_ACTION_VELOCITY;
        command.linear_mps = forward * Max_Linear_Mps;
        command.angular_rad_s = -right * Max_Angular_Rad_S;  // 底盘角速度向左为正。
    }
    return true;
}

void Class_Remote_Drive::Disarm()
{
    if (Current != State::Mission)
    {
        Current = State::Disarmed;
    }
}
