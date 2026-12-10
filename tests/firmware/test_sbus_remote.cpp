#include "2_Device/Remote/dvc_sbus.h"
#include "3_Robot/Mission/remote_drive.h"

#include <array>
#include <cassert>

namespace
{
constexpr std::array<uint16_t, 8> Channels = {600, 1400, 1800, 1000, 200, 1800, 2047, 0};

std::array<uint8_t, 25> Frame(uint8_t flags, uint8_t footer)
{
    std::array<uint8_t, 25> bytes{};
    bytes[0] = 0x0F;
    for (unsigned ch = 0; ch < Channels.size(); ++ch)
    {
        const unsigned offset = ch * 11U;
        const unsigned index = 1U + offset / 8U;
        const uint32_t bits = static_cast<uint32_t>(Channels[ch]) << (offset % 8U);
        bytes[index] |= static_cast<uint8_t>(bits);
        bytes[index + 1U] |= static_cast<uint8_t>(bits >> 8U);
        bytes[index + 2U] |= static_cast<uint8_t>(bits >> 16U);
    }
    bytes[23] = flags;
    bytes[24] = footer;
    return bytes;
}

void Test_Decoder()
{
    for (uint8_t footer : {0x00, 0x04, 0x14, 0x24, 0x34})
    {
        Class_Sbus_Decoder decoder;
        const auto frame = Frame(0, footer);
        const uint8_t noise[] = {0x5A, 0x00};
        decoder.Push_Bytes(noise, sizeof(noise), 1);
        auto bad = Frame(0, 0xFF);
        decoder.Push_Bytes(bad.data(), bad.size(), 2);
        assert(!decoder.Get_Input().valid);
        decoder.Push_Bytes(frame.data(), 7, 3);
        decoder.Push_Bytes(nullptr, frame.size(), 4);
        decoder.Push_Bytes(frame.data(), 0, 5);
        assert(!decoder.Get_Input().valid);
        decoder.Push_Bytes(frame.data() + 7, frame.size() - 7, 6);
        const auto &in = decoder.Get_Input();
        const std::array<uint16_t, 8> actual = {in.right_stick_x, in.right_stick_y, in.left_stick_y,
            in.left_stick_x, in.left_switch, in.right_switch, in.left_knob, in.right_knob};
        assert(in.valid && actual == Channels && in.last_frame_ms == 6);
        decoder.Check_Timeout(55);
        assert(in.valid);
        decoder.Check_Timeout(56);
        assert(!in.valid);
    }

    Class_Sbus_Decoder decoder;
    const auto lost = Frame(0x04, 0);
    decoder.Push_Bytes(lost.data(), lost.size(), 30);
    assert(decoder.Get_Input().frame_lost && !decoder.Get_Input().valid);
    const auto failsafe = Frame(0x08, 0);
    decoder.Push_Bytes(failsafe.data(), failsafe.size(), 40);
    assert(decoder.Get_Input().failsafe && !decoder.Get_Input().valid);
    const auto good = Frame(0, 0);
    decoder.Push_Bytes(good.data(), good.size(), UINT32_MAX - 20U);
    decoder.Check_Timeout(28U);
    assert(decoder.Get_Input().valid);
    decoder.Check_Timeout(29U);
    assert(!decoder.Get_Input().valid);
    decoder.Push_Bytes(good.data(), good.size(), 30);
    decoder.Push_Bytes(good.data(), 6, 31);
    decoder.Invalidate();
    assert(!decoder.Get_Input().valid);
    decoder.Push_Bytes(good.data() + 6, good.size() - 6, 32);
    assert(!decoder.Get_Input().valid);
}

void Test_Remote()
{
    Class_Remote_Drive drive;
    Struct_Sbus_Input input{};
    Struct_Mission_Output cmd{};
    input.valid = true;
    input.left_switch = 1000;
    input.left_stick_x = input.left_stick_y = 1000;
    input.right_stick_x = 600;
    input.right_stick_y = 1400;
    const auto step = [&](bool bench = true, bool healthy = true, bool stopped = true, bool key = false) {
        cmd = {};
        return drive.Update(input, bench, healthy, stopped, key, cmd);
    };

    assert(!step(false));
    assert(step() && !drive.Is_Manual());
    input.left_switch = 200;
    assert(step() && drive.Has_Actuator_Control() && !drive.Is_Manual());
    input.left_switch = 1000;
    input.left_stick_y = 1800;
    assert(step() && !drive.Is_Manual());
    input.left_stick_y = 1010;
    assert(step() && drive.Is_Manual() && cmd.drive_action == DRIVE_ACTION_SOFT_STOP);
    input.left_stick_x = 1400;
    input.left_stick_y = 200;
    assert(step() && cmd.drive_action == DRIVE_ACTION_VELOCITY);
    assert(cmd.linear_mps == -0.15f && cmd.angular_rad_s == -0.60f);
    input.left_stick_x = 600;
    input.left_stick_y = 1800;
    assert(step() && cmd.drive_action == DRIVE_ACTION_VELOCITY);
    assert(cmd.linear_mps == 0.15f && cmd.angular_rad_s == 0.60f);

    input.left_switch = 200;
    assert(step() && drive.Is_Manual() && cmd.drive_action == DRIVE_ACTION_VELOCITY);
    input.left_switch = 1000;

    input.valid = false;
    assert(step(true, true, false) && !drive.Has_Actuator_Control() && cmd.drive_action == DRIVE_ACTION_SOFT_STOP);
    assert(step() && !step());
    assert(!step(false));
    input.valid = true;
    assert(step() && !drive.Is_Manual());
    input.left_switch = 200;
    assert(step());
    input.left_switch = 1000;
    input.left_stick_x = input.left_stick_y = 1000;
    assert(step() && drive.Is_Manual());
    assert(step(true, true, true, true) && !drive.Is_Manual());
    assert(step() && !drive.Is_Manual());
    assert(step(true, false) && cmd.drive_action == DRIVE_ACTION_EMERGENCY_STOP);
    input.left_switch = 1800;
    assert(step() && !step());
}
}

int main()
{
    Test_Decoder();
    Test_Remote();
}
