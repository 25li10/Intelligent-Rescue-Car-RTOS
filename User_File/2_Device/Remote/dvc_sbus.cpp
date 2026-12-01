#include "dvc_sbus.h"

namespace
{
constexpr uint8_t Frame_Start = 0x0FU;
constexpr uint8_t Flags_Index = 23U;
}

void Class_Sbus_Decoder::Push_Bytes(const uint8_t *bytes, uint16_t length, uint32_t now_ms)
{
    Check_Timeout(now_ms);
    if (bytes == nullptr || length == 0U)
    {
        return;
    }

    for (uint16_t i = 0U; i < length; ++i)
    {
        if (Frame_Size == 0U && bytes[i] != Frame_Start)
        {
            continue;
        }

        Frame[Frame_Size++] = bytes[i];
        Last_Byte_Ms = now_ms;
        if (Frame_Size < Frame_Length)
        {
            continue;
        }

        const uint8_t footer = Frame[Frame_Length - 1U];
        // SBUS 的帧尾是 0x00，SBUS2 可在 bit 4～5 携带时隙组编号。
        if ((Frame[Flags_Index] & 0xF0U) == 0U &&
            (footer == 0x00U || (footer & 0xCFU) == 0x04U))
        {
            Decode_Frame(now_ms);
            Frame_Size = 0U;
            continue;
        }

        // 帧校验失败，从当前缓冲中下一个可能的帧头继续拼接。
        uint8_t start = 1U;
        while (start < Frame_Length && Frame[start] != Frame_Start)
        {
            ++start;
        }
        Frame_Size = Frame_Length - start;
        for (uint8_t j = 0U; j < Frame_Size; ++j)
        {
            Frame[j] = Frame[start + j];
        }
    }
}


void Class_Sbus_Decoder::Decode_Frame(uint32_t now_ms)
{
    static constexpr uint16_t Struct_Sbus_Input::* Channel_Fields[] = {
        &Struct_Sbus_Input::right_stick_x,
        &Struct_Sbus_Input::right_stick_y,
        &Struct_Sbus_Input::left_stick_y,
        &Struct_Sbus_Input::left_stick_x,
        &Struct_Sbus_Input::left_switch,
        &Struct_Sbus_Input::right_switch,
        &Struct_Sbus_Input::left_knob,
        &Struct_Sbus_Input::right_knob,
    };
    uint32_t packed = 0U;
    uint8_t bits = 0U;
    uint8_t index = 1U;
    for (const auto field : Channel_Fields)
    {
        while (bits < 11U)
        {
            packed |= static_cast<uint32_t>(Frame[index++]) << bits;
            bits += 8U;
        }
        Latest.*field = static_cast<uint16_t>(packed & 0x07FFU);
        packed >>= 11U;
        bits -= 11U;
    }

    const uint8_t flags = Frame[Flags_Index];
    Latest.frame_lost = (flags & 0x04U) != 0U;
    Latest.failsafe = (flags & 0x08U) != 0U;
    Latest.last_frame_ms = now_ms;
    Latest.valid = !Latest.frame_lost && !Latest.failsafe;
}

void Class_Sbus_Decoder::Check_Timeout(uint32_t now_ms)
{
    if (now_ms - Latest.last_frame_ms >= Timeout_Ms)
    {
        Latest.valid = false;
    }
    if (now_ms - Last_Byte_Ms >= Timeout_Ms)
    {
        Frame_Size = 0U;
    }
}

void Class_Sbus_Decoder::Invalidate()
{
    Latest.valid = false;
    Frame_Size = 0U;
}
