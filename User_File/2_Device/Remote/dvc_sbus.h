#ifndef DVC_SBUS_H
#define DVC_SBUS_H

#include <stdint.h>

struct Struct_Sbus_Input
{
    // 原始 11 位读数。注释按最小值、中值、最大值记录实测结果。
    uint16_t right_stick_x = 0U;  // CH1 右摇杆左右，600 / 1000 / 1400
    uint16_t right_stick_y = 0U;  // CH2 右摇杆上下，600 / 1000 / 1400
    uint16_t left_stick_y = 0U;   // CH3 左摇杆上下，200 / 1000 / 1800
    uint16_t left_stick_x = 0U;   // CH4 左摇杆左右，600 / 1000 / 1400
    uint16_t left_switch = 0U;    // CH5 左三段拨杆，200 / 1000 / 1800
    uint16_t right_switch = 0U;   // CH6 右三段拨杆，200 / 1000 / 1800
    uint16_t left_knob = 0U;      // CH7 左旋钮，200～1800
    uint16_t right_knob = 0U;     // CH8 右旋钮，200～1800
    uint32_t last_frame_ms = 0U;
    bool frame_lost = false;
    bool failsafe = false;
    // 仅在 valid 为 true 时使用通道值，失联时保留读数供诊断。
    bool valid = false;
};

class Class_Sbus_Decoder
{
public:
    static constexpr uint32_t Timeout_Ms = 50U;

    void Push_Bytes(const uint8_t *bytes, uint16_t length, uint32_t now_ms);
    void Check_Timeout(uint32_t now_ms);
    void Invalidate();
    const Struct_Sbus_Input &Get_Input() const { return Latest; }

private:
    static constexpr uint8_t Frame_Length = 25U;

    void Decode_Frame(uint32_t now_ms);

    uint8_t Frame[Frame_Length] = {};
    uint8_t Frame_Size = 0U;
    uint32_t Last_Byte_Ms = 0U;
    Struct_Sbus_Input Latest;
};

void SBUS_Init();
// 在状态任务处理 UART5 DMA 恢复和链路超时。
void SBUS_Service();
// 从任务上下文读取一致的通道快照。
Struct_Sbus_Input SBUS_Get_Input();

#endif
