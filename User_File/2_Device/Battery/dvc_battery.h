#ifndef DVC_BATTERY_H
#define DVC_BATTERY_H

#include <stdint.h>

// 板载ADC仅测整包电压，单节电压是6串电池的平均值。
class Class_Battery
{
public:
    void Update(float pack_voltage, uint32_t now_ms)
    {
        Pack_Voltage = pack_voltage;
        Last_Sample_Ms = now_ms;
        Sample_Received = true;
        if (pack_voltage >= 6.0f * 3.3f)
        {
            Valid_Voltage_Seen = true;
            Undervoltage_Streak = 0U;
            return;
        }
        // 冷启动尚未检测到有效 6S 电池电压前（如仅 USB 供电或上电爬升期）不锁死，接上正常电池自动就绪。
        if (!Valid_Voltage_Seen)
        {
            return;
        }
        // 运行中连续多帧欠压才锁存保护，避免瞬态压降误锁红灯。
        const uint8_t streak = static_cast<uint8_t>(Undervoltage_Streak + 1U);
        Undervoltage_Streak = streak;
        if (streak >= 10U)
        {
            Stop();
        }
    }

    void Check_Timeout(uint32_t now_ms)
    {
        if (!Sample_Received)
        {
            return;
        }
        const uint32_t elapsed = static_cast<uint32_t>(now_ms - Last_Sample_Ms);
        // 忽略 ADC 中断写入更新时间戳（now_ms 略落后 1 tick）的良性时钟推进，仅对真实超时锁停。
        if (elapsed < 0x80000000U && elapsed >= 100U)
        {
            Stop();
        }
    }

    void Stop()
    {
        // 低压或采样故障后不因电压回弹自动恢复，重新上电/复位才解除。
        Stop_Latched = true;
    }

    bool Can_Run() const
    {
        return Sample_Received && Valid_Voltage_Seen && !Stop_Latched;
    }

    bool Is_Fault_Latched() const
    {
        return Stop_Latched;
    }

    float Get_Pack_Voltage() const
    {
        return Pack_Voltage;
    }

    float Get_Cell_Voltage() const
    {
        return Pack_Voltage / 6.0f;
    }

    uint8_t Get_LED_Green() const
    {
        if (!Can_Run())
        {
            return 0;
        }
        // 3.6 V为纯红，4.2 V为纯绿；中间线性混色。
        float green = (Get_Cell_Voltage() - 3.6f) / (4.2f - 3.6f);
        if (green <= 0.0f)
        {
            return 0;
        }
        if (green >= 1.0f)
        {
            return 255;
        }
        return (uint8_t)(green * 255.0f + 0.5f);
    }

private:
    volatile float Pack_Voltage = 0.0f;
    volatile uint32_t Last_Sample_Ms = 0;
    volatile bool Sample_Received = false;
    volatile bool Valid_Voltage_Seen = false;
    volatile uint8_t Undervoltage_Streak = 0U;
    volatile bool Stop_Latched = false;
};

#endif
