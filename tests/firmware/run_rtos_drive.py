"""Exercise the actual task's drive, mission, servo cold-boot, and protocol gates with mocks."""
import os
from pathlib import Path
import subprocess

repo = Path(__file__).resolve().parents[2]
out = repo / "build/native-rtos"
out.mkdir(parents=True, exist_ok=True)
task = (repo / "User_File/4_Task/tsk_config_and_callback.cpp").read_text(encoding="utf-8")
globals_text = task[task.index("bool init_finished"):task.index("/* Private function declarations")]
functions = task[task.index("static void Vision_Uart_RxCallback"):task.index("static void Wait_For_Next_Period")]
stub = r'''
#include "1_Middleware/Protocol/rescue_protocol.h"
#include "2_Device/Battery/dvc_battery.h"
#include "2_Device/Remote/dvc_sbus.h"
#include "2_Device/Servo/dvc_servo.h"
#include "3_Robot/Drive/chassis_drive.h"
#include "3_Robot/Drive/straight_drive.h"
#include "3_Robot/Mission/remote_drive.h"
#include "3_Robot/Mission/rescue_mission.h"
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

static Struct_Sbus_Input sbus_input{};
Struct_Sbus_Input SBUS_Get_Input() { return sbus_input; }

constexpr float BASIC_MATH_RPM_TO_RADPS = 3.14159265358979323846f / 30.0f;
enum Enum_Motor_DJI_ID { Motor_DJI_ID_0x201 = 1, Motor_DJI_ID_0x202 = 2 };
struct Struct_WS2812_Color { uint8_t Red, Green, Blue; };
struct Class_Motor_DJI_C610 {
    float angle = 0;
    float omega = 0;
    float torque = 0;
    float Get_Now_Angle() const { return angle; }
    float Get_Now_Omega() const { return omega; }
    void Set_Target_Torque(float t) { torque = t; }
    void TIM_Calculate_PeriodElapsedCallback() {}
};
struct Class_PWM_Servo {
    Class_Servo_Controller ctrl;
    bool initialized = false;
    bool fail_enable = false;
    int enable_calls = 0;
    int disable_calls = 0;
    bool Init_Mock(const Struct_Servo_Config &cfg, bool start_immediately = false) {
        ctrl.Init(cfg);
        initialized = true;
        if (!start_immediately) {
            ctrl.Disable();
        }
        return true;
    }
    void Set_Target_Us(uint16_t us) { ctrl.Set_Target_Us(us); }
    void Update_1ms() { ctrl.Update_1ms(); }
    void Disable() { ++disable_calls; ctrl.Disable(); }
    bool Enable() {
        ++enable_calls;
        if (!initialized || fail_enable) {
            ctrl.Disable();
            return false;
        }
        if (!ctrl.Is_Enabled()) {
            ctrl.Enable_At_Current();
        }
        return true;
    }
    bool Is_Enabled() const { return ctrl.Is_Enabled(); }
    bool Is_Settled() const { return ctrl.Is_Settled(); }
    uint16_t Get_Current_Us() const { return ctrl.Get_Current_Us(); }
    uint16_t Get_Target_Us() const { return ctrl.Get_Target_Us(); }
};
constexpr int FDCAN_DLC_BYTES_8 = 8, HAL_OK = 0, HAL_UART_STATE_READY = 0, HAL_UART_STATE_BUSY_TX = 1;
struct UART_HandleTypeDef {
    int gState = HAL_UART_STATE_READY;
    bool rx_healthy = true;
    bool rx_fault_latched = false;
    uint32_t rx_epoch = 0U;
    int service_rx_calls = 0;
    bool inject_fault_after_epoch_read = false;
    unsigned inject_fault_at_epoch_read = 0U;
    uint8_t last_tx[RESCUE_PROTO_MAX_FRAME] = {};
    uint16_t last_tx_len = 0U;
    int tx_calls = 0;
    void (*tx_cb)(bool) = nullptr;
    void complete_tx() {
        gState = HAL_UART_STATE_READY;
        if (tx_cb != nullptr) { tx_cb(true); }
    }
    void fail_tx() {
        gState = HAL_UART_STATE_READY;
        last_tx_len = 0U;
        if (tx_cb != nullptr) { tx_cb(false); }
    }
};
UART_HandleTypeDef huart1;
int UART_Transmit_Data(UART_HandleTypeDef *h, uint8_t *buf, uint16_t len) {
    if (h == nullptr || buf == nullptr || len == 0U || len > sizeof(h->last_tx) ||
        h->gState != HAL_UART_STATE_READY) {
        return 1;
    }
    std::memcpy(h->last_tx, buf, len);
    h->last_tx_len = len;
    h->gState = HAL_UART_STATE_BUSY_TX;
    ++h->tx_calls;
    return HAL_OK;
}
bool UART_Service_Rx_Recovery(UART_HandleTypeDef *h) {
    ++h->service_rx_calls;
    return !h->rx_fault_latched;
}
bool UART_Is_Rx_Healthy(UART_HandleTypeDef *h) { return h->rx_healthy && !h->rx_fault_latched; }
bool UART_Is_Rx_Fault_Latched(UART_HandleTypeDef *h) { return h->rx_fault_latched; }
uint32_t UART_Get_Rx_Epoch(UART_HandleTypeDef *h) {
    const uint32_t sampled = h->rx_epoch;
    if (h->inject_fault_after_epoch_read ||
        (h->inject_fault_at_epoch_read != 0U && --h->inject_fault_at_epoch_read == 0U)) {
        h->inject_fault_after_epoch_read = false;
        h->rx_healthy = false;
        ++h->rx_epoch;
    }
    return sampled;
}
struct Mock_Usb_State {
    bool configured = false;
    bool tx_busy = false;
    bool fail_tx = false;
    uint32_t rx_epoch = 0U;
    uint8_t last_tx[RESCUE_PROTO_MAX_FRAME] = {};
    uint16_t last_tx_len = 0U;
    int tx_calls = 0;
    void (*tx_cb)(bool) = nullptr;
    void connect() {
        configured = true;
        tx_busy = false;
        ++rx_epoch;
    }
    void disconnect() {
        configured = false;
        tx_busy = false;
        ++rx_epoch;
        if (tx_cb != nullptr) { tx_cb(false); }
    }
    void complete_tx() {
        tx_busy = false;
        if (tx_cb != nullptr) { tx_cb(true); }
    }
};
Mock_Usb_State usb_mock;
bool USB_Is_Rx_Healthy() { return usb_mock.configured; }
bool USB_Is_Tx_Ready() { return usb_mock.configured && !usb_mock.tx_busy; }
uint32_t USB_Get_Rx_Epoch() { return usb_mock.rx_epoch; }
uint8_t USB_Transmit_Data(uint8_t *buf, uint16_t len) {
    if (!usb_mock.configured || usb_mock.tx_busy || usb_mock.fail_tx ||
        buf == nullptr || len == 0U || len > sizeof(usb_mock.last_tx)) {
        return 1U;
    }
    std::memcpy(usb_mock.last_tx, buf, len);
    usb_mock.last_tx_len = len;
    usb_mock.tx_busy = true;
    ++usb_mock.tx_calls;
    return 0U;
}
struct FDCAN_HandleTypeDef {
    bool fail = false;
    bool hold_tx = false;
    bool bus_off_latched = false;
    bool psr_bo = false;
    bool ir_bo = false;
    uint32_t bus_off_count = 0U;
    uint8_t next_slot = 0U;
    uint32_t latest_tx_buf = 0U;
    uint32_t txbrp = 0U;
    uint32_t txbto = 0U;
    uint32_t txbcf = 0U;
    uint32_t rx_fifo0_level = 0U;
    int tx_calls = 0;
    int cancels = 0;
    void complete_tx() {
        txbto |= txbrp;
        txbrp = 0U;
    }
    void cancel_tx(uint32_t mask) {
        const uint32_t hit = txbrp & mask;
        txbrp &= ~hit;
        txbcf |= hit;
        if (hit != 0U) { ++cancels; }
    }
    void inject_hw_bus_off_pending() {
        psr_bo = true;
        ir_bo = true;
    }
    void clear_hw_bus_off() {
        psr_bo = false;
        ir_bo = false;
    }
    void inject_bus_off() {
        bus_off_latched = true;
        psr_bo = false;
        ir_bo = false;
        ++bus_off_count;
        latest_tx_buf = 0U;
        txbrp = 0U;
        txbto = 0U;
        txbcf = 0U;
    }
};
FDCAN_HandleTypeDef hfdcan1, hfdcan2;
uint8_t CAN1_0x200_Tx_Data[8], CAN2_0x200_Tx_Data[8];
uint32_t now_ms = 0, irq_mask = 0;
bool key = false;
constexpr int KEY__INPUT_GPIO_Port = 0, KEY__INPUT_Pin = 0, GPIO_PIN_RESET = 0;
uint32_t HAL_GetTick() { return now_ms; }
void (*irq_after_unmask)() = nullptr;
void (*each_mask)() = nullptr;
void (*each_unmask)() = nullptr;
void (*on_can_tx)(FDCAN_HandleTypeDef *) = nullptr;
void (*on_can_consume_bus_off)(FDCAN_HandleTypeDef *) = nullptr;
uint32_t __get_PRIMASK() { return irq_mask; }
void __disable_irq() {
    irq_mask = 1;
    if (each_mask != nullptr) {
        each_mask();
    }
}
void __set_PRIMASK(uint32_t mask) {
    irq_mask = mask;
    if (mask == 0U && each_unmask != nullptr) {
        each_unmask();
    }
    if (mask == 0U && irq_after_unmask != nullptr) {
        auto fn = irq_after_unmask;
        irq_after_unmask = nullptr;
        fn();
    }
}
void __DMB() {}
int HAL_GPIO_ReadPin(int, int) { return key ? 0 : 1; }
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(FDCAN_HandleTypeDef *c) { return c->latest_tx_buf; }
bool HAL_FDCAN_IsTxBufferMessagePending(FDCAN_HandleTypeDef *c, uint32_t buf) {
    return buf != 0U && (c->txbrp & buf) != 0U;
}
void HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *c, uint32_t buf) { c->cancel_tx(buf); }
bool CAN_Is_Tx_Buffer_Occurred(const FDCAN_HandleTypeDef *c, uint32_t buf) {
    return buf != 0U && (c->txbto & buf) != 0U && (c->txbrp & buf) == 0U && (c->txbcf & buf) == 0U;
}
bool CAN_Is_Rx_Fifo0_Empty(const FDCAN_HandleTypeDef *c) { return c->rx_fifo0_level == 0U; }
bool CAN_Is_Bus_Off_Active(const FDCAN_HandleTypeDef *c) { return c != nullptr && (c->psr_bo || c->ir_bo); }
bool CAN_Is_Bus_Off_Latched(const FDCAN_HandleTypeDef *c) {
    return c != nullptr && (c->bus_off_latched || c->psr_bo || c->ir_bo);
}
bool CAN_Consume_Bus_Off(FDCAN_HandleTypeDef *c) {
    if (c == nullptr) { return false; }
    if (on_can_consume_bus_off != nullptr) { on_can_consume_bus_off(c); }
    const bool v = c->bus_off_latched || c->psr_bo || c->ir_bo;
    c->bus_off_latched = false;
    return v;
}
uint32_t CAN_Get_Bus_Off_Count(const FDCAN_HandleTypeDef *c) { return (c != nullptr) ? c->bus_off_count : 0U; }
int CAN_Transmit_Data(FDCAN_HandleTypeDef *c, int, uint8_t *, int) {
    ++c->tx_calls;
    if (on_can_tx != nullptr) { on_can_tx(c); }
    if (c->fail) { return 1; }
    const uint32_t mask = (1U << (c->next_slot & 7U));
    c->next_slot = static_cast<uint8_t>((c->next_slot + 1U) & 7U);
    c->latest_tx_buf = mask;
    c->txbto &= ~mask;
    c->txbcf &= ~mask;
    if (c->hold_tx) {
        c->txbrp |= mask;
    } else {
        c->txbrp &= ~mask;
        c->txbto |= mask;
    }
    return 0;
}
struct { float volume = 0; void Set_Loudness(float v) { volume = v; } } BSP_Buzzer;
struct {
    bool dc24_0 = false;
    bool dc24_1 = false;
    bool dc5 = false;
    void Set_DC24_0(bool v) { dc24_0 = v; }
    void Set_DC24_1(bool v) { dc24_1 = v; }
    void Set_DC5(bool v) { dc5 = v; }
} BSP_Power;
'''
checks = r'''
void Feed_Config(uint8_t team, uint8_t zone, uint8_t mode) {
    uint8_t buf[RESCUE_PROTO_MAX_FRAME];
    static uint8_t seq = 1U;
    const size_t n = Rescue_Encode_Set_Config(seq++, {team, zone, mode, 1U}, buf, sizeof(buf));
    Vision_Uart_RxCallback(buf, static_cast<uint16_t>(n));
}
void Feed_Bench_Cmd(uint8_t gate_cmd, uint8_t pitch_cmd) {
    uint8_t buf[RESCUE_PROTO_MAX_FRAME];
    static uint8_t seq = 50U;
    const size_t n = Rescue_Encode_Bench_Actuator(seq++, {gate_cmd, pitch_cmd, 0U}, buf, sizeof(buf));
    Vision_Uart_RxCallback(buf, static_cast<uint16_t>(n));
}
Struct_Rescue_Telemetry Decode_Last_Telemetry() {
    assert(huart1.last_tx_len > 0U);
    Class_Rescue_Protocol_Parser p;
    Struct_Rescue_Frame frame{};
    bool got = false;
    for (uint16_t i = 0U; i < huart1.last_tx_len; ++i) {
        if (p.Feed_Byte(huart1.last_tx[i], frame)) {
            got = true;
            break;
        }
    }
    assert(got && frame.msg_type == RESCUE_MSG_TELEMETRY);
    Struct_Rescue_Telemetry tel{};
    assert(Rescue_Decode_Telemetry(frame, tel));
    return tel;
}
void Feed_Vision_Raw(uint16_t frame_seq, uint16_t flags) {
    uint8_t buf[RESCUE_PROTO_MAX_FRAME];
    static uint8_t seq = 10U;
    Struct_Vision_State vis{};
    vis.frame_seq = frame_seq;
    vis.camera_view = CAMERA_VIEW_FAR;
    vis.target_type = TARGET_GREEN_MATERIAL;
    vis.flags = flags;
    vis.target_dist_mm = 500U;
    vis.confidence = 90U;
    const size_t n = Rescue_Encode_Vision_State(seq++, vis, buf, sizeof(buf));
    Vision_Uart_RxCallback(buf, static_cast<uint16_t>(n));
}
void Feed_Vision(uint16_t frame_seq, uint16_t flags = VIS_FLAG_TARGET_VALID) {
    if ((flags & VIS_FLAG_PRE_MATCH_GEN_MASK) == 0U) {
        flags |= static_cast<uint16_t>(Telemetry_Snapshot.status_flags & TEL_FLAG_PRE_MATCH_GEN_MASK);
    }
    Feed_Vision_Raw(frame_seq, flags);
}
void Feed_Config_Usb(uint8_t team, uint8_t zone, uint8_t mode) {
    uint8_t buf[RESCUE_PROTO_MAX_FRAME];
    static uint8_t seq = 120U;
    const size_t n = Rescue_Encode_Set_Config(seq++, {team, zone, mode, 1U}, buf, sizeof(buf));
    Vision_Usb_RxCallback(buf, static_cast<uint16_t>(n));
}
void Feed_Vision_Usb(uint16_t frame_seq, uint16_t flags = VIS_FLAG_TARGET_VALID) {
    if ((flags & VIS_FLAG_PRE_MATCH_GEN_MASK) == 0U) {
        flags |= static_cast<uint16_t>(Telemetry_Snapshot.status_flags & TEL_FLAG_PRE_MATCH_GEN_MASK);
    }
    uint8_t buf[RESCUE_PROTO_MAX_FRAME];
    static uint8_t seq = 140U;
    Struct_Vision_State vis{};
    vis.frame_seq = frame_seq;
    vis.camera_view = CAMERA_VIEW_FAR;
    vis.target_type = TARGET_GREEN_MATERIAL;
    vis.flags = flags;
    vis.target_dist_mm = 500U;
    vis.confidence = 90U;
    const size_t n = Rescue_Encode_Vision_State(seq++, vis, buf, sizeof(buf));
    Vision_Usb_RxCallback(buf, static_cast<uint16_t>(n));
}
Struct_Rescue_Telemetry Decode_Last_Usb_Telemetry() {
    assert(usb_mock.last_tx_len > 0U);
    Class_Rescue_Protocol_Parser p;
    Struct_Rescue_Frame frame{};
    bool got = false;
    for (uint16_t i = 0U; i < usb_mock.last_tx_len; ++i) {
        if (p.Feed_Byte(usb_mock.last_tx[i], frame)) {
            got = true;
            break;
        }
    }
    assert(got && frame.msg_type == RESCUE_MSG_TELEMETRY);
    Struct_Rescue_Telemetry tel{};
    assert(Rescue_Decode_Telemetry(frame, tel));
    return tel;
}
void Step(uint32_t t, bool pressed, bool imu = true, bool update_battery = true) {
    now_ms = t; key = pressed;
    if (update_battery) {
        Battery.Update(24.0f, t);
    }
    M2006_Feedback_Received[0] = M2006_Feedback_Received[1] = true;
    M2006_Last_Feedback_Ms[0] = M2006_Last_Feedback_Ms[1] = t;
    M2006_Feedback_Seq[0] = M2006_Feedback_Seq[0] + 1U;
    M2006_Feedback_Seq[1] = M2006_Feedback_Seq[1] + 1U;
    Attitude_Valid = imu; Attitude_Sample_Ms = t; Imu_Quiet = true;
    Drive_Control();
    assert(irq_mask == 0);
    // 1 ms Drive_Control() MUST NEVER invoke blocking UART_Service_Rx_Recovery().
    assert(huart1.service_rx_calls == 0);
}
void Stopped() {
    assert(!Straight_Drive.Is_Running());
    assert(!Chassis_Drive.Is_Active());
    assert(M2006[0].torque == 0 && M2006[1].torque == 0);
}
int main(int argc, char **argv) {
    // Match Task_Init(): configure timers with PWM stopped until first valid battery ADC sample.
    Gate_Servo.Init_Mock(Gate_Servo_Config, false);
    Pitch_Servo.Init_Mock(Pitch_Servo_Config, false);
    huart1.tx_cb = Telemetry_Uart_Tx_Callback;
    usb_mock.tx_cb = Telemetry_Usb_Tx_Callback;
    const bool held = argc > 1 && std::strcmp(argv[1], "held") == 0;
    const bool comp = argc > 1 && std::strcmp(argv[1], "comp") == 0;
    const bool can_fault = argc > 1 && std::strcmp(argv[1], "can_fault") == 0;
    const bool frozen = argc > 1 && std::strcmp(argv[1], "frozen") == 0;
    const bool cold_boot = argc > 1 && std::strcmp(argv[1], "cold_boot") == 0;
    const bool servo_fail = argc > 1 && std::strcmp(argv[1], "servo_fail") == 0;
    const bool reverse_abort = argc > 1 && std::strcmp(argv[1], "reverse_abort") == 0;
    const bool uart_unhealthy = argc > 1 && std::strcmp(argv[1], "uart_unhealthy") == 0;
    const bool usb_dual = argc > 1 && std::strcmp(argv[1], "usb_dual") == 0;

    if (argc > 1 && std::strcmp(argv[1], "remote_ctrl") == 0) {
        uint32_t t = 0U;
        uint16_t seq = 1U;
        Feed_Config(RESCUE_TEAM_BLUE, 2U, RESCUE_MODE_BENCH_STRAIGHT);
        sbus_input.valid = true;
        sbus_input.left_switch = 200U;
        sbus_input.left_stick_x = sbus_input.left_stick_y = 1000U;
        sbus_input.right_switch = 200U;
        Step(++t, false);
        assert(!Remote_Drive.Is_Manual());
        Stopped();
        assert(Gate_Servo.Get_Target_Us() == 1513U && Pitch_Servo.Get_Target_Us() == 900U);
        sbus_input.left_switch = 1000U;
        sbus_input.right_switch = 1000U;
        Step(++t, false);
        assert(Remote_Drive.Is_Manual());
        Stopped();
        assert(Gate_Servo.Get_Target_Us() == 2100U && Pitch_Servo.Get_Target_Us() == 1138U);
        sbus_input.right_switch = 1800U;
        sbus_input.left_stick_y = 1800U;
        Step(++t, false);
        assert(Gate_Servo.Get_Target_Us() == 2100U && Pitch_Servo.Get_Target_Us() == 1300U);
        // Full-stick first tick produces the torque from the 120 rpm/s ramp.
        assert(M2006[0].torque < -0.0015f && M2006[1].torque > 0.0015f);

        sbus_input.left_stick_y = 1000U;
        sbus_input.left_stick_x = 1400U;
        sbus_input.left_switch = 200U;
        sbus_input.right_switch = 200U;
        for (unsigned i = 0; i < 10; ++i) { Step(++t, false); }
        assert(Remote_Drive.Is_Manual());
        assert(Gate_Servo.Get_Target_Us() == 1513U && Pitch_Servo.Get_Target_Us() == 900U);
        assert(M2006[0].torque > 0 && M2006[1].torque > 0);

        sbus_input.left_switch = 1800U;
        Step(++t, false);
        assert(!Remote_Drive.Is_Manual() && Chassis_Drive.Get_Mode() == CHASSIS_MODE_STOPPING);
        assert(Gate_Servo.Get_Target_Us() == 2100U && Pitch_Servo.Get_Target_Us() == 1300U);
        for (unsigned i = 0; i < 100; ++i) { Step(++t, false); }
        Stopped();

        sbus_input.left_stick_x = 1000U;
        sbus_input.left_switch = 200U;
        Step(++t, false);
        sbus_input.left_switch = 1000U;
        Step(++t, false);
        assert(Remote_Drive.Is_Manual());
        sbus_input.left_stick_x = 1400U;
        Step(++t, false);

        sbus_input.valid = false;
        Step(++t, false);
        assert(!Remote_Drive.Is_Manual() && Chassis_Drive.Get_Mode() == CHASSIS_MODE_STOPPING);
        for (unsigned i = 0; i < 100; ++i) { Step(++t, false); }
        Stopped();
        sbus_input.valid = true;  // A reconnect in CH5 mid cannot drive even with a nonzero command.
        Step(++t, false);
        assert(!Remote_Drive.Is_Manual());
        Stopped();

        sbus_input.left_switch = 200U;
        sbus_input.left_stick_x = 1000U;
        Step(++t, false);
        sbus_input.left_switch = 1000U;
        Step(++t, false);
        assert(Remote_Drive.Is_Manual());
        sbus_input.left_stick_y = 1800U;
        Step(++t, false);
        sbus_input.valid = false;
        Feed_Config(RESCUE_TEAM_BLUE, 2U, RESCUE_MODE_COMPETITION);
        Step(++t, false);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_STOPPING);
        for (unsigned i = 0; i < 1200; ++i) {
            if ((i % 40U) == 0U) { Feed_Vision(seq++); }
            Step(++t, false);
        }
        Stopped();
        assert(Rescue_Mission.Get_Run_Mode() == RESCUE_MODE_COMPETITION);
        Step(++t, true);
        t += 30U;
        Step(t, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        std::puts("PASS: hand back stopped remote drive to competition with transmitter off");
        return 0;
    }

    if (usb_dual) {
        // Dual-transport test: USB CDC operates seamlessly alongside USART1, floating USART1 noise
        // does not kill active USB control, USB disconnect immediately stops wheels and latches
        // FAULT_FLAG_UART_RX until USB telemetry TX completes, and hot-failover back to UART works.
        uint32_t t = 0U;
        uint16_t fseq = 1U;
        usb_mock.connect();
        // Simulate unplugged floating PA10 triggering UART RX errors before USB frames arrive.
        huart1.rx_healthy = false;
        huart1.rx_fault_latched = true;
        Step(t += 10U, false);

        // First valid USB frames lock active transport to USB and clear cold-boot UART glitch once reported.
        Feed_Config_Usb(RESCUE_TEAM_RED, 2U, RESCUE_MODE_COMPETITION);
        for (int i = 0; i < 200; ++i) {
            ++t;
            if ((i % 40) == 0) {
                Feed_Vision_Usb(fseq++);
            }
            Step(t, false);
        }
        assert(Active_Vision_Transport == VISION_TRANSPORT_USB);
        assert(Servos_Started && Gate_Servo.Is_Settled() && Pitch_Servo.Is_Settled());
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) != 0U);
        // Boot-time UART fault stays latched until USB TX completes (UART TX alone MUST NOT clear it!).
        assert(Telemetry_Service_Tx());
        assert(usb_mock.tx_calls == 1);
        huart1.complete_tx();
        Step(t += 10U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        usb_mock.complete_tx();
        Step(t += 10U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) == 0U);
        assert(Decode_Last_Usb_Telemetry().team == RESCUE_TEAM_RED);

        // Press start key -> launches competition over USB even while unplugged USART1 is fault-latched!
        Step(t += 10U, true);
        Step(t += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(Chassis_Drive.Is_Active());
        Step(t += 10U, false);
        Step(t += 30U, false);

        // Mid-run USB disconnect MUST immediately invalidate vision, raise FAULT_FLAG_UART_RX, and inhibit motion!
        usb_mock.disconnect();
        Step(t += 10U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_STOPPING || Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        for (int k = 0; k < 100 && Chassis_Drive.Is_Active(); ++k) {
            Step(++t, false);
        }
        Stopped();

        // Reconnect USB + send fresh frames -> vision recovers cleanly, diagnostic clears after USB TX completes.
        usb_mock.connect();
        Step(t += 10U, false);
        Feed_Vision_Usb(fseq++);
        Step(t += 10U, false);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) != 0U);
        assert(Telemetry_Service_Tx());
        assert((Decode_Last_Usb_Telemetry().fault_flags & FAULT_FLAG_UART_RX) != 0U);
        usb_mock.complete_tx();
        huart1.complete_tx();
        Step(t += 10U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) == 0U);

        // USB ring overflow MUST invalidate vision and reset USB parser; recovery tick re-arms ring before new frame.
        uint8_t pad[Vision_Rx_Ring_Size + 16U] = {};
        Vision_Usb_RxCallback(pad, sizeof(pad));
        Step(t += 10U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        Step(t += 10U, false);
        Feed_Vision_Usb(fseq++);
        Step(t += 10U, false);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) != 0U);

        // Active USB (< 200 ms since last USB frame) ignores simultaneous UART frames (no ping-pong).
        huart1.rx_fault_latched = false;
        huart1.rx_healthy = true;
        ++huart1.rx_epoch;
        Step(t += 10U, false);
        Feed_Vision(fseq++);
        Step(t += 10U, false);
        assert(Active_Vision_Transport == VISION_TRANSPORT_USB);

        // Once USB goes silent >= 200 ms, valid UART frame seamlessly switches active transport back to UART.
        t += 220U;
        Feed_Vision(fseq++);
        Step(t, false);
        assert(Active_Vision_Transport == VISION_TRANSPORT_UART);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) != 0U);
        std::puts("PASS: dual UART/USB CDC transport isolation, disconnect stop, overflow, and failover");
        return 0;
    }

    if (uart_unhealthy) {
        // Finding 6 (R5): 1 ms Drive_Control() uses non-blocking UART_Is_Rx_Healthy(),
        // NEVER calls blocking UART_Service_Rx_Recovery(), blocks pre-match launch while RX is unhealthy,
        // immediately inhibits motion during active competition when RX goes unhealthy, and latches
        // MISSION_FAULT_STOP if RX recovery permanently faults.
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        uint16_t fseq = 1U;
        uint32_t t = 0U;
        for (; t < 200U; ++t) {
            if ((t % 40U) == 0U) { Feed_Vision(fseq++); }
            Step(t, false);
        }
        assert(Servos_Started && Gate_Servo.Is_Settled() && Pitch_Servo.Is_Settled());

        // Transient RX recovery pending (not yet fault-latched) MUST block competition launch immediately.
        huart1.rx_healthy = false;
        Step(t += 10U, true);
        Step(t += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        Stopped();

        // Release button, restore RX health WITHOUT a new vision frame ->
        // cached pre-fault vision MUST remain invalidated (TEL_FLAG_VISION_FRESH == 0, launch blocked)!
        Step(t += 10U, false);
        Step(t += 30U, false);
        // Queue a pre-recovery vision frame while RX is STILL unhealthy -> must be flushed on recovery!
        Feed_Vision(fseq++);
        Step(t += 5U, false);
        huart1.rx_healthy = true;
        Step(t += 5U, true);
        Step(t += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        Stopped();

        // Release button and deliver a brand-new post-recovery vision frame -> launch now succeeds cleanly!
        Step(t += 10U, false);
        Step(t += 30U, false);
        Feed_Vision(fseq++);
        Step(t += 10U, true);
        Step(t += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(M2006[0].torque < 0.0f && M2006[1].torque > 0.0f);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) != 0U);
        // FAULT_FLAG_UART_RX remains latched across ticks until USART1 DMA TX actually completes!
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        assert(Telemetry_Service_Tx());
        assert(huart1.gState == HAL_UART_STATE_BUSY_TX);
        assert((Decode_Last_Telemetry().fault_flags & FAULT_FLAG_UART_RX) != 0U);
        // Still pending while DMA is in flight (not yet completed)!
        Step(t += 1U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        // DMA completes -> next tick clears FAULT_FLAG_UART_RX!
        huart1.complete_tx();
        Step(t += 1U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) == 0U);

        // Sub-millisecond recovery epoch bump (rx_healthy stayed true between Drive_Control ticks!)
        // with pre-recovery bytes queued in ring buffer -> MUST flush ring, invalidate vision, and inhibit motion!
        Feed_Vision(fseq++);
        ++huart1.rx_epoch;
        Step(t += 5U, false);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_STOPPING || Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        for (int k = 0; k < 100 && Chassis_Drive.Is_Active(); ++k) {
            Step(++t, false);
        }
        Stopped();

        // New post-epoch frame restores VISION_FRESH cleanly.
        Feed_Vision(fseq++);
        Step(t += 5U, false);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) != 0U);

        // RX becomes transiently unhealthy mid-run -> motion MUST inhibit immediately (even while latest frame is < 50 ms old)!
        huart1.rx_healthy = false;
        Step(t += 5U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        // Even after restoring rx_healthy=true with NO new frame, VISION_FRESH MUST stay 0 and motion stopped!
        huart1.rx_healthy = true;
        Step(t += 5U, false);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        Stopped();

        // Permanently latched RX fault -> immediately latches MISSION_FAULT_STOP.
        huart1.rx_fault_latched = true;
        Step(t += 5U, false);
        assert(Rescue_Mission.Get_State() == MISSION_FAULT_STOP);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        Stopped();
        assert(huart1.service_rx_calls == 0);
        std::puts("PASS: non-blocking UART RX health/epoch gate flushes pre-recovery bytes, invalidates vision, blocks motion until new frame");
        return 0;
    }

    const bool standstill_can = argc > 1 && std::strcmp(argv[1], "standstill_can") == 0;
    if (standstill_can) {
        // Finding 1 (R6): Reverse stop interlock MUST NOT release on pre-stop cached CAN samples!
        // Last zero-speed CAN sample at t=6 ms -> reverse accelerates t=7..95 ms with no CAN update ->
        // clearance lost at t=96 ms -> t=97 ms (no new CAN) MUST stay IDLE (NOT TURN!) ->
        // t=98 ms (only motor 0 updated) MUST STILL stay IDLE ->
        // t=99 ms (BOTH motors deliver new standstill samples) releases cleanly to CHASSIS_MODE_TURN!
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        Struct_Vision_State vis{};
        vis.frame_seq = 1U;
        vis.camera_view = CAMERA_VIEW_FAR;
        vis.target_type = TARGET_GREEN_MATERIAL;
        vis.target_dist_mm = 190U;
        vis.flags = VIS_FLAG_TARGET_VALID;
        assert(Rescue_Mission.On_Vision_State(vis, 1U));
        Step(0U, false);
        Struct_Mission_Inputs min{};
        min.can_launch = min.hardware_ready = min.wheels_still = min.gate_settled = min.camera_settled = true;
        min.now_ms = 1U;
        // First tick observing settled open/FAR anchors boundary; strictly newer FAR frame echoing settle gen authorizes launch.
        Rescue_Mission.Update(min);
        vis.frame_seq++;
        vis.flags = VIS_FLAG_TARGET_VALID | static_cast<uint16_t>(
            (Rescue_Mission.Get_Pre_Match_Settle_Gen() & 0x3U) << VIS_FLAG_PRE_MATCH_GEN_SHIFT);
        assert(Rescue_Mission.On_Vision_State(vis, 1U));
        min.button_pressed = true;
        Rescue_Mission.Update(min);
        min.button_pressed = false;
        min.chassis_motion_done = true;
        min.now_ms = 2U;
        Rescue_Mission.Update(min);
        min.chassis_motion_done = false;
        min.now_ms = 3U;
        Rescue_Mission.Update(min);
        min.now_ms = 4U;
        Rescue_Mission.Update(min);
        assert(Rescue_Mission.Get_State() == MISSION_INSPECT_CORRAL);
        vis.frame_seq++;
        vis.camera_view = CAMERA_VIEW_NEAR;
        vis.corral_cyan_cnt = 1U;
        assert(Rescue_Mission.On_Vision_State(vis, 5U));
        min.now_ms = 5U;
        Rescue_Mission.Update(min);
        assert(Rescue_Mission.Get_State() == MISSION_BACK_OUT_SEPARATE);
        vis.frame_seq++;
        vis.flags = VIS_FLAG_REAR_CLEAR;
        assert(Rescue_Mission.On_Vision_State(vis, 6U));
        Step(6U, false);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_DISTANCE);

        auto drive_no_can = [&](uint32_t tm) {
            now_ms = tm;
            Battery.Update(24.0f, tm);
            Attitude_Sample_Ms = tm;
            Drive_Control();
        };
        float modeled_omega = 0.0f;
        for (uint32_t tm = 7U; tm < 96U; ++tm) {
            drive_no_can(tm);
            modeled_omega += 40.0f * M2006_Direction[0] * M2006[0].torque * 0.001f;
        }
        assert(modeled_omega < -0.1f);
        // Cancel reverse at t=96 ms while CAN feedback is still cached from t=6 ms (omega == 0)!
        vis.frame_seq++;
        vis.flags = 0U;
        assert(Rescue_Mission.On_Vision_State(vis, 96U));
        drive_no_can(96U);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        assert(M2006[0].torque == 0.0f && M2006[1].torque == 0.0f);

        // Tick 97: NO new CAN sample -> MUST stay IDLE (never release on pre-stop t=6 ms sample!).
        drive_no_can(97U);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        assert(M2006[0].torque == 0.0f && M2006[1].torque == 0.0f);

        // Tick 98: ONLY motor 0 receives a fresh standstill CAN sample -> MUST STILL stay IDLE!
        M2006_Last_Feedback_Ms[0] = 98U;
        M2006_Feedback_Seq[0] = M2006_Feedback_Seq[0] + 1U;
        drive_no_can(98U);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);

        // Tick 99: Motor 1 also delivers a fresh standstill CAN sample -> now cleanly releases to CHASSIS_MODE_TURN!
        M2006_Last_Feedback_Ms[1] = 99U;
        M2006_Feedback_Seq[1] = M2006_Feedback_Seq[1] + 1U;
        drive_no_can(99U);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_TURN);
        std::puts("PASS: reverse standstill interlock rejects pre-stop CAN samples and requires fresh post-stop standstill from EACH motor");
        return 0;
    }

    const bool irq_races = argc > 1 && std::strcmp(argv[1], "irq_races") == 0;
    if (irq_races) {
        // Finding 2 (R7): UART RX fault injected immediately after pre-drain epoch read MUST suppress
        // frame commit, VISION_FRESH publication, competition launch, and motor torque in the same tick!
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        Feed_Vision(1U);
        for (uint32_t tm = 0U; tm < 40U; ++tm) { Step(tm, false); }
        Step(40U, true);
        Feed_Vision(2U);
        huart1.inject_fault_after_epoch_read = true;
        Step(70U, true);
        assert(!huart1.rx_healthy);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert(!Rescue_Mission.Is_Config_Locked());
        Stopped();

        // Finding 1 (R7): CAN zero-speed IRQs arriving AFTER Drive_Control's initial snapshot but BEFORE
        // Emergency_Stop is applied (while still reversing!) MUST NOT release the standstill interlock on the next tick!
        // Test BOTH abrupt reverse abort AND normal reverse completion!
        huart1.rx_healthy = true;
        Step(80U, false);
        Step(110U, false);
        uint16_t fseq = 10U;
        auto feed_far_r7 = [&](uint16_t s, uint8_t target, uint16_t flags, uint16_t dist_mm) {
            uint8_t buf[RESCUE_PROTO_MAX_FRAME];
            static uint8_t pseq = 20U;
            Struct_Vision_State vis{};
            vis.frame_seq = s;
            vis.camera_view = CAMERA_VIEW_FAR;
            vis.target_type = target;
            vis.flags = flags | static_cast<uint16_t>(Telemetry_Snapshot.status_flags & TEL_FLAG_PRE_MATCH_GEN_MASK);
            vis.target_dist_mm = dist_mm;
            vis.confidence = 95U;
            const size_t n = Rescue_Encode_Vision_State(pseq++, vis, buf, sizeof(buf));
            Vision_Uart_RxCallback(buf, static_cast<uint16_t>(n));
        };
        auto feed_near_r7 = [&](uint16_t s, uint8_t g, uint8_t c, uint16_t flags) {
            uint8_t buf[RESCUE_PROTO_MAX_FRAME];
            static uint8_t pseq = 80U;
            Struct_Vision_State vis{};
            vis.frame_seq = s;
            vis.camera_view = CAMERA_VIEW_NEAR;
            vis.flags = flags;
            vis.corral_green_cnt = g;
            vis.corral_cyan_cnt = c;
            vis.confidence = 95U;
            const size_t n = Rescue_Encode_Vision_State(pseq++, vis, buf, sizeof(buf));
            Vision_Uart_RxCallback(buf, static_cast<uint16_t>(n));
        };
        uint32_t tm = 120U;
        for (; tm < 260U; ++tm) {
            if ((tm % 30U) == 0U) { feed_far_r7(fseq++, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 190U); }
            Step(tm, false);
        }
        Step(tm += 10U, true);
        Step(tm += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        // Advance straight to reach SEARCH -> APPROACH -> INSPECT -> cyan -> BACK_OUT_SEPARATE.
        for (int k = 0; k < 8000 && Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS; ++k) {
            ++tm;
            if ((tm % 40U) == 0U) { feed_far_r7(fseq++, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 190U); }
            Step(tm, false);
            for (int i = 0; i < 2; ++i) {
                M2006[i].angle += M2006[i].omega * 0.001f;
                M2006[i].omega += 40.0f * M2006[i].torque * 0.001f;
            }
        }
        M2006[0].omega = M2006[1].omega = 0.0f;
        for (int k = 0; k < 300 && Rescue_Mission.Get_State() != MISSION_INSPECT_CORRAL; ++k) {
            ++tm;
            if ((tm % 30U) == 0U) { feed_far_r7(fseq++, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 190U); }
            Step(tm, false);
        }
        for (int k = 0; k < 1200 && !Pitch_Servo.Is_Settled(); ++k) {
            ++tm;
            if ((tm % 30U) == 0U) { feed_near_r7(fseq++, 1U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR); }
            Step(tm, false);
        }
        feed_near_r7(fseq++, 0U, 1U, 0U);
        Step(++tm, false);
        assert(Rescue_Mission.Get_State() == MISSION_BACK_OUT_SEPARATE);
        feed_far_r7(fseq++, TARGET_NONE, VIS_FLAG_REAR_CLEAR, 500U);
        Step(++tm, false);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_DISTANCE);

        auto drive_no_can = [&](uint32_t t_now) {
            now_ms = t_now;
            Battery.Update(24.0f, t_now);
            Attitude_Sample_Ms = t_now;
            Drive_Control();
        };
        // Case A: Abrupt reverse abort with pre-stop CAN IRQs firing right after initial snapshot while still in DISTANCE!
        for (int k = 0; k < 20; ++k) { drive_no_can(++tm); }
        feed_far_r7(fseq++, TARGET_NONE, 0U, 500U);
        Heading_Rad += 0.2f; // abrupt clearance loss!
        irq_after_unmask = [] {
            assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_DISTANCE);
            for (unsigned i = 0; i < 2U; ++i) {
                ++M2006_Feedback_Seq[i];
                M2006_Last_Feedback_Ms[i] = now_ms;
                M2006[i].omega = 0.0f;
            }
        };
        drive_no_can(++tm);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        // Next tick with NO post-stop CAN samples -> MUST stay IDLE (NOT release to CHASSIS_MODE_TURN!).
        drive_no_can(++tm);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        // Fresh post-stop standstill samples from BOTH motors -> NOW releases to CHASSIS_MODE_TURN!
        for (unsigned i = 0; i < 2U; ++i) {
            ++M2006_Feedback_Seq[i];
            M2006_Last_Feedback_Ms[i] = tm + 1U;
            M2006[i].omega = 0.0f;
        }
        drive_no_can(++tm);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_TURN);

        // Case B: Normal reverse completion (chassis_motion_done) with pre-stop CAN IRQs firing before stop applied!
        // Finish turn -> SEARCH -> APPROACH -> INSPECT -> cyan -> BACK_OUT_SEPARATE -> complete reverse distance normally!
        for (int k = 0; k < 2000 && Rescue_Mission.Get_State() == MISSION_BACK_OUT_SEPARATE; ++k) {
            ++tm;
            if ((tm % 40U) == 0U) { feed_far_r7(fseq++, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 190U); }
            Heading_Rad += 0.002f;
            Step(tm, false);
        }
        M2006[0].omega = M2006[1].omega = 0.0f;
        // Returning from the previous NEAR inspection can outlast a short turn.
        for (int k = 0; k < 1300 && Rescue_Mission.Get_State() != MISSION_INSPECT_CORRAL; ++k) {
            ++tm;
            if ((tm % 30U) == 0U) { feed_far_r7(fseq++, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 190U); }
            Step(tm, false);
        }
        assert(Rescue_Mission.Get_State() == MISSION_INSPECT_CORRAL);
        for (int k = 0; k < 1200 && !Pitch_Servo.Is_Settled(); ++k) {
            ++tm;
            if ((tm % 30U) == 0U) { feed_near_r7(fseq++, 1U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR); }
            Step(tm, false);
        }
        feed_near_r7(fseq++, 0U, 1U, 0U);
        Step(++tm, false);
        assert(Rescue_Mission.Get_State() == MISSION_BACK_OUT_SEPARATE);
        feed_far_r7(fseq++, TARGET_NONE, VIS_FLAG_REAR_CLEAR, 500U);
        Step(++tm, false);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_DISTANCE);
        // Move wheels the full reverse distance so Chassis_Drive completes normally on next tick!
        const float rev_rad = -0.25f / Drive_Wheel_Radius_M;
        M2006[0].angle += M2006_Direction[0] * rev_rad;
        M2006[1].angle += M2006_Direction[1] * rev_rad;
        M2006[0].omega = M2006[1].omega = 0.0f;
        Step(++tm, false); // Chassis_Drive hits Is_Motion_Done() on this tick; Mission handles completion on next tick!
        // On the mission completion tick, inject pre-stop CAN IRQs right after initial snapshot!
        irq_after_unmask = [] {
            for (unsigned i = 0; i < 2U; ++i) {
                ++M2006_Feedback_Seq[i];
                M2006_Last_Feedback_Ms[i] = now_ms;
                M2006[i].omega = 0.0f;
            }
        };
        drive_no_can(++tm);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        // Next tick with NO post-stop CAN sample -> MUST stay IDLE (NOT start turn)!
        drive_no_can(++tm);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        // Post-stop CAN samples from BOTH motors -> cleanly starts turn!
        for (unsigned i = 0; i < 2U; ++i) {
            ++M2006_Feedback_Seq[i];
            M2006_Last_Feedback_Ms[i] = tm + 1U;
            M2006[i].omega = 0.0f;
        }
        drive_no_can(++tm);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_TURN);
        std::puts("PASS: same-tick UART RX race suppressed and post-stop CAN boundary enforced for both reverse abort and normal completion");
        return 0;
    }

    const bool uart_atomic = argc > 1 && std::strcmp(argv[1], "uart_atomic") == 0;
    if (uart_atomic) {
        // Finding 1 (R8): Inject UART RX fault at EVERY epoch-read boundary (frame commit AND mission/output commit).
        // Case 1: Fault at frame commit MUST NOT apply SET_CONFIG!
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        huart1.inject_fault_at_epoch_read = 2U; // 1 = pre-drain check, 2 = atomic frame-commit check
        Step(0U, false);
        assert(!huart1.rx_healthy);
        assert(Rescue_Mission.Get_Team() == RESCUE_TEAM_UNSET);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        Stopped();

        // Case 2: Fault at atomic mission+actuator+CAN commit MUST NOT lock match, start chassis,
        // submit nonzero CAN commands, or publish VISION_FRESH!
        huart1.rx_healthy = true;
        Step(5U, false);
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        uint16_t aseq = 1U;
        uint32_t at = 10U;
        for (; at < 190U; ++at) {
            if ((at % 40U) == 0U) { Feed_Vision(aseq++); }
            Step(at, false);
        }
        assert(Gate_Servo.Is_Settled() && Pitch_Servo.Is_Settled());
        Step(at += 10U, true);
        static unsigned nonzero_after_uart_fault = 0U;
        nonzero_after_uart_fault = 0U;
        on_can_tx = [](FDCAN_HandleTypeDef *) {
            if (!huart1.rx_healthy && (M2006[0].torque != 0.0f || M2006[1].torque != 0.0f)) {
                ++nonzero_after_uart_fault;
            }
        };
        // 1 = pre-drain check (no frames in ring), 2 = atomic mission+actuator+CAN commit check!
        huart1.inject_fault_at_epoch_read = 2U;
        Step(at += 30U, true);
        assert(!huart1.rx_healthy);
        assert(nonzero_after_uart_fault == 0U);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert(!Rescue_Mission.Is_Config_Locked());
        assert(!Chassis_Drive.Is_Active());
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        Stopped();

        // Case 3 (Finding 1, R9): UART error IRQ deferred until unmask of the atomic commit section!
        // Because BOTH CAN submissions and telemetry publication happen INSIDE the critical section,
        // ZERO nonzero CAN commands may ever be enqueued after the UART error ISR executes, telemetry
        // for the committed tick stays internally consistent, and the very next tick immediately stops!
        huart1.rx_healthy = true;
        Step(at += 10U, false);
        Step(at += 30U, false);
        Feed_Vision(aseq++);
        Step(at += 10U, false);
        Step(at += 10U, true);
        each_unmask = [] {
            if (M2006[0].torque != 0.0f || M2006[1].torque != 0.0f) {
                huart1.rx_healthy = false;
                ++huart1.rx_epoch;
                each_unmask = nullptr;
            }
        };
        Step(at += 30U, true);
        assert(!huart1.rx_healthy);
        assert(nonzero_after_uart_fault == 0U);
        assert(Rescue_Mission.Is_Config_Locked());
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) != 0U);
        on_can_tx = nullptr;
        // Very next tick observes the deferred UART fault immediately, clears VISION_FRESH, and stops chassis!
        Step(++at, false);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_STOPPING || Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        uint32_t t_stop = at;
        for (int k = 0; k < 100 && Chassis_Drive.Is_Active(); ++k) {
            Step(++t_stop, false);
        }
        Stopped();
        std::puts("PASS: atomic UART RX validation covers frame commit, match lock, CAN TX submissions, and deferred unmask ISR");
        return 0;
    }

    const bool uart_overflow = argc > 1 && std::strcmp(argv[1], "uart_overflow") == 0;
    if (uart_overflow) {
        // Finding 2 (R12): UART RX ring overflow dropping bytes/frames MUST flush ring & parser,
        // invalidate vision, expose FAULT_FLAG_UART_RX, refuse launch, and require a fresh post-overflow frame!
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        Feed_Vision(1U);
        for (uint32_t t = 0U; t < 310U; ++t) {
            if (t == 200U) { Feed_Vision(2U); }
            Step(t, false);
        }
        Step(310U, true);
        // Fill the 256-byte ring with a clean frame + padding, then overflow with an opponent-zone warning frame.
        Feed_Vision(3U);
        uint8_t pad[227] = {};
        Vision_Uart_RxCallback(pad, sizeof(pad));
        Feed_Vision(4U, VIS_FLAG_OPPONENT_ZONE_NEAR);
        assert(Vision_Rx_Overflow_Count > 0U);
        Step(340U, true);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        Stopped();

        // Next tick with NO new frame -> vision MUST remain invalidated and launch MUST remain refused!
        Step(350U, false);
        Step(380U, false);
        Step(390U, true);
        Step(420U, true);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        Stopped();

        // Brand-new post-overflow FAR frame cleanly restores VISION_FRESH, while FAULT_FLAG_UART_RX
        // remains latched across ticks until USART1 DMA TX completes!
        Feed_Vision(5U);
        Step(430U, false);
        Step(460U, false);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) != 0U);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        assert(Telemetry_Service_Tx());
        assert((Decode_Last_Telemetry().fault_flags & FAULT_FLAG_UART_RX) != 0U);
        huart1.complete_tx();
        Step(465U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) == 0U);
        Step(470U, true);
        Step(500U, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);

        // Finding 2 (R13 P2-1): Transient RX ring overflow DURING active competition MUST invalidate
        // vision, inhibit motion, keep FAULT_FLAG_UART_RX latched until 50 ms telemetry TX completes, and MUST NOT
        // permanently latch MISSION_FAULT_STOP — allowing clean recovery once a fresh frame arrives!
        uint32_t ot = 500U;
        uint16_t oseq = 6U;
        for (int k = 0; k < 20; ++k) {
            Step(++ot, false);
        }
        Feed_Vision(oseq++);
        Vision_Uart_RxCallback(pad, sizeof(pad));
        Feed_Vision(oseq++);
        Step(++ot, false);
        assert(Rescue_Mission.Get_State() != MISSION_FAULT_STOP);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_STOPPING || Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        for (int k = 0; k < 15; ++k) {
            Step(++ot, false);
            assert(Rescue_Mission.Get_State() != MISSION_FAULT_STOP);
            // FAULT_FLAG_UART_RX MUST survive 15+ ms until Telemetry_Service_Tx() completes!
            assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
        }
        assert(Telemetry_Service_Tx());
        assert((Decode_Last_Telemetry().fault_flags & FAULT_FLAG_UART_RX) != 0U);
        huart1.complete_tx();
        Feed_Vision(oseq++);
        Step(++ot, false);
        assert(Rescue_Mission.Get_State() != MISSION_FAULT_STOP);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) != 0U);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) == 0U);
        std::puts("PASS: UART RX ring overflow flushes ring/parser, preserves sticky fault telemetry until TX, and recovers mid-match without permanent fault latch");
        return 0;
    }

    const bool bench_exit_settle = argc > 1 && std::strcmp(argv[1], "bench_exit_settle") == 0;
    if (bench_exit_settle) {
        // First settle in competition (gen 1) before entering bench mode so we verify bench-exit advances to gen 2.
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        uint32_t bt = 0U;
        for (; bt < 200U; ++bt) {
            Step(bt, false);
        }
        const uint16_t gen1_mask = static_cast<uint16_t>(Telemetry_Snapshot.status_flags & TEL_FLAG_PRE_MATCH_GEN_MASK);
        assert(gen1_mask == (1U << TEL_FLAG_PRE_MATCH_GEN_SHIFT));

        // Enter bench mode with the gate closed and the camera facing forward.
        Feed_Config(RESCUE_TEAM_UNSET, 0U, RESCUE_MODE_BENCH_STRAIGHT);
        Feed_Bench_Cmd(BENCH_SERVO_POS_B, BENCH_SERVO_POS_A);
        for (; bt < 950U; ++bt) {
            Step(bt, false);
        }
        assert(Gate_Servo.Get_Current_Us() == Gate_Closed_Us && Gate_Servo.Is_Settled());
        assert(Pitch_Servo.Get_Current_Us() == Pitch_Far_Us && Pitch_Servo.Is_Settled());
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_PRE_MATCH_GEN_MASK) == 0U);

        // Same drain: switch to competition + deliver FAR frame, with debounced button rising edge!
        Step(bt += 10U, true);
        uint16_t bseq = 1U;
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        Feed_Vision_Raw(bseq++, VIS_FLAG_TARGET_VALID | gen1_mask);
        Step(bt += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert(!Rescue_Mission.Is_Config_Locked());
        assert(Gate_Servo.Get_Target_Us() == Gate_Open_Us);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_GATE_SETTLED) == 0U);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_PRE_MATCH_GEN_MASK) == 0U);
        Stopped();

        // Inject a partial FAR frame when the gate reaches its open pulse but has yet to settle.
        for (int k = 0; k < 650 && Gate_Servo.Get_Current_Us() != Gate_Open_Us; ++k) {
            ++bt;
            Step(bt, false);
        }
        assert(!Gate_Servo.Is_Settled() && Gate_Servo.Get_Current_Us() == Gate_Open_Us);
        uint8_t partial_pkt[RESCUE_PROTO_MAX_FRAME]{};
        Struct_Vision_State pre_frame{};
        pre_frame.frame_seq = ++bseq;
        pre_frame.camera_view = CAMERA_VIEW_FAR;
        pre_frame.target_type = TARGET_GREEN_MATERIAL;
        pre_frame.flags = VIS_FLAG_TARGET_VALID | (2U << VIS_FLAG_PRE_MATCH_GEN_SHIFT);
        pre_frame.confidence = 90U;
        const size_t plen = Rescue_Encode_Vision_State(99U, pre_frame, partial_pkt, sizeof(partial_pkt));
        assert(plen > 1U);
        Vision_Uart_RxCallback(partial_pkt, static_cast<uint16_t>(plen - 1U));

        // Finish settle hold while holding button -> first tick observing settled MUST fence parser & advance gen to 2!
        for (int k = 0; k < 150 && !Gate_Servo.Is_Settled(); ++k) {
            ++bt;
            Step(bt, false);
        }
        assert(Gate_Servo.Is_Settled());
        Step(++bt, false); // First tick observing open/FAR settled -> RX fence clears partial_pkt & publishes gen=2!
        const uint16_t gen2_mask = static_cast<uint16_t>(Telemetry_Snapshot.status_flags & TEL_FLAG_PRE_MATCH_GEN_MASK);
        assert(gen2_mask == (2U << TEL_FLAG_PRE_MATCH_GEN_SHIFT));

        // Deliver the lone trailing CRC byte after the first settled tick -> MUST NOT complete pre-settle frame or launch!
        Vision_Uart_RxCallback(partial_pkt + plen - 1U, 1U);
        Step(bt += 10U, true);
        Step(bt += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert(!Rescue_Mission.Is_Config_Locked());
        Stopped();

        // Deliver complete FAR frames with unacked gen=0 or stale pre-bench gen=1 -> MUST STILL refuse launch!
        Step(bt += 10U, false);
        Step(bt += 30U, false);
        Feed_Vision_Raw(++bseq, VIS_FLAG_TARGET_VALID);
        Step(bt += 10U, true);
        Step(bt += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert(!Rescue_Mission.Is_Config_Locked());
        Stopped();

        Step(bt += 10U, false);
        Step(bt += 30U, false);
        Feed_Vision_Raw(++bseq, VIS_FLAG_TARGET_VALID | gen1_mask);
        Step(bt += 10U, true);
        Step(bt += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert(!Rescue_Mission.Is_Config_Locked());
        Stopped();

        // Release the button and deliver a newer post-settle FAR frame echoing gen=2.
        Step(bt += 10U, false);
        Step(bt += 30U, false);
        Feed_Vision(++bseq);
        Step(bt += 10U, true);
        Step(bt += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(Gate_Servo.Get_Current_Us() == Gate_Open_Us && Gate_Servo.Is_Settled());
        assert(M2006[0].torque < 0.0f && M2006[1].torque > 0.0f);
        std::puts("PASS: bench exit fences partial/buffered RX and launches with gate open after post-settle gen echo");
        return 0;
    }

    const bool adc_race = argc > 1 && std::strcmp(argv[1], "adc_race") == 0;
    if (adc_race) {
        // Finding 1 (R14 P1-1) & Finding 6 (R13 P1-6):
        // (1) A healthy 24 V ADC sample arriving at tick t+1 between initial snapshot (tick t) and final
        //     commit MUST NOT be treated as expired!
        // (2) Battery ADC fault (Battery.Stop()) firing between initial snapshot and final commit MUST
        //     immediately cut power rails & servos, zero torque, latch fault, and clear TEL_FLAG_BATTERY_OK!
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        uint16_t aseq = 1U;
        uint32_t at = 0U;
        for (; at < 200U; ++at) {
            if ((at % 30U) == 0U) { Feed_Vision(aseq++); }
            Step(at, false);
        }
        assert(BSP_Power.dc24_0 && BSP_Power.dc24_1);
        assert(Gate_Servo.Is_Settled() && Pitch_Servo.Is_Settled());

        // Part A: Mid-tick healthy 24 V ADC sample at ++now_ms during pre-match -> MUST stay healthy & launch!
        Step(at += 10U, true);
        irq_after_unmask = [] { Battery.Update(24.0f, ++now_ms); };
        Step(at += 30U, true);
        assert(Battery.Can_Run() && !Battery.Is_Fault_Latched());
        assert(BSP_Power.dc24_0 && BSP_Power.dc24_1 && Gate_Servo.Is_Enabled());
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);

        // Part B: Mid-tick healthy 24 V ADC sample at ++now_ms DURING active competition -> MUST keep running!
        at = now_ms;
        irq_after_unmask = [] { Battery.Update(24.0f, ++now_ms); };
        Step(++at, false);
        assert(Battery.Can_Run() && !Battery.Is_Fault_Latched());
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(BSP_Power.dc24_0 && BSP_Power.dc24_1 && Gate_Servo.Is_Enabled());
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_BATTERY_OK) != 0U);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_BATTERY) == 0U);

        // Part C: Mid-tick Battery.Stop() ADC error -> immediately faults, cuts rails/servos, zeroes torque!
        at = now_ms;
        irq_after_unmask = [] { Battery.Stop(); };
        Step(++at, false);
        assert(Rescue_Mission.Get_State() == MISSION_FAULT_STOP);
        Stopped();
        assert(!BSP_Power.dc24_0 && !BSP_Power.dc24_1 && !BSP_Power.dc5);
        assert(!Gate_Servo.Is_Enabled() && !Pitch_Servo.Is_Enabled());
        assert(Servos_Fault_Latched);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_BATTERY_OK) == 0U);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_BATTERY) != 0U);
        std::puts("PASS: mid-tick healthy ADC sample at t+1 stays healthy, while Battery.Stop() fault race immediately cuts rails/servos and zeroes torque");
        return 0;
    }

    const bool can_bus_off = argc > 1 && std::strcmp(argv[1], "can_bus_off") == 0;
    if (can_bus_off) {
        // Finding 7 (R13 P1-7), Finding 2 (R14 P1-2), & Finding 4 (R14 P2-4):
        // (1) Pending hardware FDCAN Bus-Off (PSR.BO/IR.BO while IRQs are masked!) MUST block launch,
        //     prevent config lock, and submit ZERO launch torque to the healthy peer bus!
        // (2) Fault telemetry (FAULT_FLAG_CAN_TX) MUST NOT clear when DMA merely accepts the buffer;
        //     a DMA error/abort after acceptance retains FAULT_FLAG_CAN_TX for the next completed frame!
        // (3) Active competition Bus-Off immediately forces zero torque and latches MISSION_FAULT_STOP!
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        uint16_t bseq = 1U;
        uint32_t ct = 0U;
        for (; ct < 200U; ++ct) {
            if ((ct % 30U) == 0U) { Feed_Vision(bseq++); }
            Step(ct, false);
        }
        assert(Gate_Servo.Is_Settled() && Pitch_Servo.Is_Settled());

        // Part A (R14 P1-2): Pending hardware Bus-Off while IRQs masked at final commit!
        Step(ct += 10U, true);
        static bool healthy_peer_saw_torque = false;
        static unsigned bo_masks = 0U;
        healthy_peer_saw_torque = false;
        bo_masks = 0U;
        on_can_tx = [](FDCAN_HandleTypeDef *can) {
            if (can == &hfdcan2 && CAN_Is_Bus_Off_Active(&hfdcan1) && M2006[1].torque != 0.0f) {
                healthy_peer_saw_torque = true;
            }
        };
        each_mask = [] {
            // 1: initial snapshot, 2: RX state check, 3: drain tail, 4: final commit!
            if (++bo_masks == 4U) {
                hfdcan1.inject_hw_bus_off_pending();
                each_mask = nullptr;
            }
        };
        Step(ct += 30U, true);
        on_can_tx = nullptr;
        assert(!healthy_peer_saw_torque);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert(!Rescue_Mission.Is_Config_Locked());
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_CAN_TX) != 0U);
        Stopped();
        // Service ISR recovery -> clears live PSR.BO/IR.BO and sets software latch; consume cleanly.
        hfdcan1.inject_bus_off();
        Step(ct += 10U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_CAN_TX) != 0U);

        // Part B (R14 P2-4 & R15 P2-3): Arming + DMA submission is atomic under __disable_irq(),
        // so an RX error cannot fire in between while gState==READY to erase Telemetry_Tx_In_Flight;
        // a genuine DMA failure retains FAULT_FLAG_CAN_TX, and ONLY complete_tx() clears it!
        static bool saw_unmasked_ready_window = false;
        saw_unmasked_ready_window = false;
        each_unmask = [] {
            if (Telemetry_Tx_In_Flight && huart1.gState == HAL_UART_STATE_READY) {
                saw_unmasked_ready_window = true;
                huart1.tx_cb(false);
            }
        };
        assert(Telemetry_Service_Tx());
        each_unmask = nullptr;
        assert(!saw_unmasked_ready_window);
        assert(huart1.gState == HAL_UART_STATE_BUSY_TX);
        assert((Decode_Last_Telemetry().fault_flags & FAULT_FLAG_CAN_TX) != 0U);
        // Simulate DMA transfer error after HAL accepted the buffer!
        huart1.fail_tx();
        Step(ct += 10U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_CAN_TX) != 0U);
        // Next telemetry submission STILL carries FAULT_FLAG_CAN_TX, and clears ONLY after complete_tx()!
        assert(Telemetry_Service_Tx());
        assert((Decode_Last_Telemetry().fault_flags & FAULT_FLAG_CAN_TX) != 0U);
        Step(ct += 10U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_CAN_TX) != 0U); // Still BUSY_TX!
        huart1.complete_tx();
        assert(Can_Tx_Fault_Reported_Seq == Can_Tx_Fault_Event_Seq);
        Step(ct += 10U, false);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_CAN_TX) == 0U);

        // Part C0 (R16 P1-1): Bus-Off first appearing AT the pre-TX recheck (after torque calculation,
        // BEFORE the first CAN_Transmit_Data call) on EITHER bus MUST NOT submit nonzero torque to the
        // healthy peer; it must regenerate zero-torque payloads first, roll back launch, and zero the peer!
        for (int fbus = 1; fbus <= 2; ++fbus) {
            Step(ct += 10U, false);
            Step(ct += 30U, false);
            Feed_Vision(bseq++);
            Step(ct += 10U, true);
            static int pre_tx_fbus = 0;
            static unsigned pre_tx_can1_reads = 0U;
            static float pre_tx_peer_nonzero = 0.0f;
            pre_tx_fbus = fbus;
            pre_tx_can1_reads = 0U;
            pre_tx_peer_nonzero = 0.0f;
            on_can_consume_bus_off = [](FDCAN_HandleTypeDef *can) {
                // 1st CAN1 read: top of final commit; 2nd CAN1 read: pre-TX recheck right after torque calc!
                if (can == &hfdcan1 && ++pre_tx_can1_reads == 2U) {
                    (pre_tx_fbus == 1 ? hfdcan1 : hfdcan2).inject_hw_bus_off_pending();
                }
            };
            on_can_tx = [](FDCAN_HandleTypeDef *can) {
                if (pre_tx_fbus == 1 && can == &hfdcan2 && M2006[1].torque != 0.0f) {
                    pre_tx_peer_nonzero = M2006[1].torque;
                }
                if (pre_tx_fbus == 2 && can == &hfdcan1 && M2006[0].torque != 0.0f) {
                    pre_tx_peer_nonzero = M2006[0].torque;
                }
            };
            Step(ct += 30U, true);
            on_can_consume_bus_off = nullptr;
            on_can_tx = nullptr;
            assert(pre_tx_can1_reads >= 2U);
            assert(pre_tx_peer_nonzero == 0.0f);
            assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
            assert(!Rescue_Mission.Is_Config_Locked());
            assert((Telemetry_Snapshot.status_flags & TEL_FLAG_CONFIG_LOCKED) == 0U);
            assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_CAN_TX) != 0U);
            Stopped();
            (fbus == 1 ? hfdcan1 : hfdcan2).inject_bus_off();
            Step(ct += 10U, false);
            assert(Telemetry_Service_Tx());
            huart1.complete_tx();
            Step(ct += 10U, false);
        }

        // Part C (R15 P1-1a): Bus-Off asserted on CAN1 right BETWEEN CAN1 TX and CAN2 TX MUST prevent
        // ANY nonzero torque submission to CAN2, roll back launch (no Config_Locked), and zero CAN2!
        Step(ct += 10U, false);
        Step(ct += 30U, false);
        Feed_Vision(bseq++);
        Step(ct += 10U, true);
        static bool peer_saw_nonzero_between = false;
        static bool can1_fired = false;
        peer_saw_nonzero_between = false;
        can1_fired = false;
        on_can_tx = [](FDCAN_HandleTypeDef *can) {
            if (can == &hfdcan1 && !can1_fired) {
                can1_fired = true;
                hfdcan1.inject_hw_bus_off_pending();
            } else if (can == &hfdcan2 && M2006[1].torque != 0.0f) {
                peer_saw_nonzero_between = true;
            }
        };
        Step(ct += 30U, true);
        on_can_tx = nullptr;
        assert(can1_fired && !peer_saw_nonzero_between);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        assert(!Rescue_Mission.Is_Config_Locked());
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_CONFIG_LOCKED) == 0U);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_CAN_TX) != 0U);
        Stopped();
        hfdcan1.inject_bus_off();
        Step(ct += 10U, false);
        assert(Telemetry_Service_Tx());
        huart1.complete_tx();
        Step(ct += 10U, false);

        // Part D (R15 P1-1b): Bus-Off asserted on CAN1 DURING CAN2 TX MUST cancel pending torque,
        // immediately transmit zero torque on healthy CAN2, suppress Config_Locked, and fault-stop!
        Step(ct += 10U, false);
        Step(ct += 30U, false);
        Feed_Vision(bseq++);
        Step(ct += 10U, true);
        static int can2_zero_override_calls = 0;
        static bool injected_during_can2 = false;
        can2_zero_override_calls = 0;
        injected_during_can2 = false;
        on_can_tx = [](FDCAN_HandleTypeDef *can) {
            if (can == &hfdcan2) {
                if (!injected_during_can2) {
                    injected_during_can2 = true;
                    hfdcan1.inject_hw_bus_off_pending();
                } else if (M2006[1].torque == 0.0f) {
                    ++can2_zero_override_calls;
                }
            }
        };
        Step(ct += 30U, true);
        on_can_tx = nullptr;
        assert(injected_during_can2 && can2_zero_override_calls >= 1);
        assert(Rescue_Mission.Get_State() == MISSION_FAULT_STOP);
        assert(!Rescue_Mission.Is_Config_Locked());
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_CONFIG_LOCKED) == 0U);
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_CAN_TX) != 0U);
        Stopped();
        std::puts("PASS: FDCAN hardware/ISR/inter-TX Bus-Off suppresses launch lock & zeroes peer bus, and atomic DMA TX ack survives RX errors");
        return 0;
    }

    const bool resync_drain = argc > 1 && std::strcmp(argv[1], "resync_drain") == 0;
    if (resync_drain) {
        // Finding 4 (R9): Bad-CRC outer candidate embedding valid SET_CONFIG + VISION_STATE must
        // commit BOTH frames in the exact same Drive_Control tick with ZERO trailing UART bytes!
        uint8_t inner[64] = {};
        const size_t first = Rescue_Encode_Set_Config(
            1U, {RESCUE_TEAM_RED, 2U, RESCUE_MODE_COMPETITION, 1U}, inner, sizeof(inner));
        Struct_Vision_State vis{};
        vis.frame_seq = 7U;
        vis.camera_view = CAMERA_VIEW_FAR;
        vis.target_type = TARGET_GREEN_MATERIAL;
        vis.flags = VIS_FLAG_TARGET_VALID;
        vis.target_dist_mm = 500U;
        vis.confidence = 95U;
        const size_t second = Rescue_Encode_Vision_State(2U, vis, inner + first, sizeof(inner) - first);
        assert(first == 12U && second == 28U);
        uint8_t wire[RESCUE_PROTO_MAX_FRAME] = {};
        const size_t total = Rescue_Build_Frame(0x99U, 0U, inner, sizeof(inner), wire, sizeof(wire));
        assert(total == RESCUE_PROTO_MAX_FRAME);
        wire[total - 1U] ^= 0x01U;
        Vision_Uart_RxCallback(wire, static_cast<uint16_t>(total));
        Step(0U, false);
        assert(Rescue_Mission.Get_Team() == RESCUE_TEAM_RED);
        assert(Rescue_Mission.Get_Start_Zone() == 2U);
        assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) != 0U);
        std::puts("PASS: Vision_Drain_Rx drains all buffered resynchronized frames without extra UART bytes");
        return 0;
    }

    const bool gate_blind_abort = argc > 1 && std::strcmp(argv[1], "gate_blind_abort") == 0;
    if (gate_blind_abort) {
        // Vision/UART loss while Gate_Servo is actively closing (!Is_Settled) in MISSION_CLOSE_GATE_VERIFY
        // MUST immediately abort blind gate closure, retract back to Gate_Open_Us, and NEVER close while blind!
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        uint16_t fseq = 0U;
        auto feed_gate = [&](uint8_t view, uint16_t flags, uint8_t green) {
            uint8_t wire[RESCUE_PROTO_MAX_FRAME]{};
            Struct_Vision_State vis{};
            vis.frame_seq = ++fseq;
            vis.camera_view = view;
            vis.target_type = TARGET_GREEN_MATERIAL;
            vis.target_dist_mm = 190U;
            vis.flags = flags;
            if (view == CAMERA_VIEW_FAR) {
                vis.flags |= static_cast<uint16_t>(Telemetry_Snapshot.status_flags & TEL_FLAG_PRE_MATCH_GEN_MASK);
            }
            vis.corral_green_cnt = green;
            vis.confidence = 95U;
            const auto n = Rescue_Encode_Vision_State(1U, vis, wire, sizeof(wire));
            Vision_Uart_RxCallback(wire, static_cast<uint16_t>(n));
        };
        uint32_t tm = 0U;
        for (; tm < 200U; ++tm) {
            if ((tm % 25U) == 0U) { feed_gate(CAMERA_VIEW_FAR, VIS_FLAG_TARGET_VALID, 0U); }
            Step(tm, false);
        }
        Step(tm += 10U, true);
        Step(tm += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        for (int k = 0; k < 8000 && Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS; ++k) {
            ++tm;
            if ((tm % 40U) == 0U) { feed_gate(CAMERA_VIEW_FAR, VIS_FLAG_TARGET_VALID, 0U); }
            Step(tm, false);
            for (int i = 0; i < 2; ++i) {
                M2006[i].angle += M2006[i].omega * 0.001f;
                M2006[i].omega += 40.0f * M2006[i].torque * 0.001f;
            }
        }
        M2006[0].omega = M2006[1].omega = 0.0f;
        for (int k = 0; k < 300 && Rescue_Mission.Get_State() != MISSION_INSPECT_CORRAL; ++k) {
            ++tm;
            if ((tm % 25U) == 0U) { feed_gate(CAMERA_VIEW_FAR, VIS_FLAG_TARGET_VALID, 0U); }
            Step(tm, false);
        }
        assert(Rescue_Mission.Get_State() == MISSION_INSPECT_CORRAL);
        for (int k = 0; k < 1300 && Rescue_Mission.Get_State() == MISSION_INSPECT_CORRAL; ++k) {
            ++tm;
            if ((tm % 25U) == 0U) { feed_gate(CAMERA_VIEW_NEAR, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR, 1U); }
            Step(tm, false);
        }
        assert(Rescue_Mission.Get_State() == MISSION_CLOSE_GATE_VERIFY);
        const uint16_t before_us = Gate_Servo.Get_Current_Us();
        assert(before_us > Gate_Closed_Us && !Gate_Servo.Is_Settled());

        // Inject UART RX fault mid-close -> Gate_Servo MUST abort closing and retract to Gate_Open_Us!
        huart1.rx_healthy = false;
        ++huart1.rx_epoch;
        for (unsigned elapsed = 0U; elapsed < 650U; ++elapsed) {
            Step(++tm, false);
            assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) == 0U);
            assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_UART_RX) != 0U);
            assert(!Rescue_Mission.Is_Gate_Closed_Cmd());
            assert(Gate_Servo.Get_Current_Us() >= before_us);
        }
        assert(Gate_Servo.Get_Current_Us() == Gate_Open_Us && Gate_Servo.Is_Settled());
        assert(Rescue_Mission.Get_State() == MISSION_INSPECT_CORRAL);

        // Finding 1 (R10c): Recover UART, re-enter MISSION_CLOSE_GATE_VERIFY, and feed healthy advancing
        // FAR frames for 600 ms while gate is still closing (!Is_Settled) -> MUST IMMEDIATELY abort
        // closure on the first wrong-view frame and retract gate back to Gate_Open_Us!
        huart1.rx_healthy = true;
        Step(++tm, false);
        for (int k = 0; k < 1300 && Rescue_Mission.Get_State() == MISSION_INSPECT_CORRAL; ++k) {
            ++tm;
            if ((tm % 25U) == 0U) { feed_gate(CAMERA_VIEW_NEAR, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR, 1U); }
            Step(tm, false);
        }
        assert(Rescue_Mission.Get_State() == MISSION_CLOSE_GATE_VERIFY);
        const uint16_t before_wrong_view_us = Gate_Servo.Get_Current_Us();
        assert(before_wrong_view_us > Gate_Closed_Us && !Gate_Servo.Is_Settled());
        for (unsigned elapsed = 0U; elapsed < 600U; ++elapsed) {
            if ((elapsed % 25U) == 0U) { feed_gate(CAMERA_VIEW_FAR, VIS_FLAG_TARGET_VALID, 0U); }
            Step(++tm, false);
            assert((Telemetry_Snapshot.status_flags & TEL_FLAG_VISION_FRESH) != 0U);
            assert(!Rescue_Mission.Is_Gate_Closed_Cmd());
            assert(Gate_Servo.Get_Current_Us() >= before_wrong_view_us);
        }
        assert(Gate_Servo.Get_Current_Us() == Gate_Open_Us && Gate_Servo.Is_Settled());
        assert(Rescue_Mission.Get_State() == MISSION_INSPECT_CORRAL);

        // Finding 1 (R11): Re-enter MISSION_CLOSE_GATE_VERIFY, then deliver FAR followed by NEAR
        // in the SAME UART drain while gate is still closing (!Is_Settled) -> MUST abort closure
        // immediately on that tick and retract the gate back to Gate_Open_Us!
        for (int k = 0; k < 1300 && Rescue_Mission.Get_State() == MISSION_INSPECT_CORRAL; ++k) {
            ++tm;
            if ((tm % 25U) == 0U) { feed_gate(CAMERA_VIEW_NEAR, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR, 1U); }
            Step(tm, false);
        }
        assert(Rescue_Mission.Get_State() == MISSION_CLOSE_GATE_VERIFY);
        const uint16_t before_same_drain_us = Gate_Servo.Get_Current_Us();
        assert(before_same_drain_us > Gate_Closed_Us && !Gate_Servo.Is_Settled());
        feed_gate(CAMERA_VIEW_FAR, VIS_FLAG_TARGET_VALID, 0U);
        feed_gate(CAMERA_VIEW_NEAR, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR, 1U);
        Step(++tm, false);
        assert(!Rescue_Mission.Is_Gate_Closed_Cmd());
        assert(Rescue_Mission.Get_State() == MISSION_INSPECT_CORRAL);
        assert(Gate_Servo.Get_Current_Us() >= before_same_drain_us);
        for (unsigned elapsed = 0U; elapsed < 200U && !Gate_Servo.Is_Settled(); ++elapsed) {
            if ((elapsed % 25U) == 0U) { feed_gate(CAMERA_VIEW_NEAR, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR, 0U); }
            Step(++tm, false);
            assert(Gate_Servo.Get_Current_Us() >= before_same_drain_us);
        }
        assert(Gate_Servo.Get_Current_Us() == Gate_Open_Us && Gate_Servo.Is_Settled());
        std::puts("PASS: UART RX fault, wrong-view frames, and same-drain FAR->NEAR mid-gate-close abort blind closure and retract gate to open");
        return 0;
    }

    const bool can_tx_complete = argc > 1 && std::strcmp(argv[1], "can_tx_complete") == 0;
    const bool can_standstill_hw = argc > 1 && std::strcmp(argv[1], "can_standstill_hw") == 0;
    if (can_tx_complete || can_standstill_hw) {
        // Finding 2 (R8): Feedback received AFTER zero-torque CAN enqueue but BEFORE zero-torque TX completion
        // MUST NOT release the reverse standstill gate! Only feedback arriving AFTER BOTH zero-torque frames
        // complete transmission may release the gate!
        auto feed_far_c = [&](uint16_t s, uint8_t target, uint16_t flags, uint16_t dist_mm) {
            uint8_t buf[RESCUE_PROTO_MAX_FRAME];
            static uint8_t pseq = 40U;
            Struct_Vision_State vis{};
            vis.frame_seq = s;
            vis.camera_view = CAMERA_VIEW_FAR;
            vis.target_type = target;
            vis.flags = flags | static_cast<uint16_t>(Telemetry_Snapshot.status_flags & TEL_FLAG_PRE_MATCH_GEN_MASK);
            vis.target_dist_mm = dist_mm;
            vis.confidence = 95U;
            const size_t n = Rescue_Encode_Vision_State(pseq++, vis, buf, sizeof(buf));
            Vision_Uart_RxCallback(buf, static_cast<uint16_t>(n));
        };
        auto feed_near_c = [&](uint16_t s, uint8_t g, uint8_t c, uint16_t flags) {
            uint8_t buf[RESCUE_PROTO_MAX_FRAME];
            static uint8_t pseq = 120U;
            Struct_Vision_State vis{};
            vis.frame_seq = s;
            vis.camera_view = CAMERA_VIEW_NEAR;
            vis.flags = flags;
            vis.corral_green_cnt = g;
            vis.corral_cyan_cnt = c;
            vis.confidence = 95U;
            const size_t n = Rescue_Encode_Vision_State(pseq++, vis, buf, sizeof(buf));
            Vision_Uart_RxCallback(buf, static_cast<uint16_t>(n));
        };
        auto drive_no_can = [&](uint32_t t_now) {
            now_ms = t_now;
            Battery.Update(24.0f, t_now);
            Attitude_Sample_Ms = t_now;
            Drive_Control();
        };

        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        uint16_t fseq = 1U;
        uint32_t tm = 0U;
        for (; tm < 200U; ++tm) {
            if ((tm % 30U) == 0U) { feed_far_c(fseq++, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 190U); }
            Step(tm, false);
        }
        Step(tm += 10U, true);
        Step(tm += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        for (int k = 0; k < 8000 && Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS; ++k) {
            ++tm;
            if ((tm % 40U) == 0U) { feed_far_c(fseq++, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 190U); }
            Step(tm, false);
            for (int i = 0; i < 2; ++i) {
                M2006[i].angle += M2006[i].omega * 0.001f;
                M2006[i].omega += 40.0f * M2006[i].torque * 0.001f;
            }
        }
        M2006[0].omega = M2006[1].omega = 0.0f;
        for (int k = 0; k < 300 && Rescue_Mission.Get_State() != MISSION_INSPECT_CORRAL; ++k) {
            ++tm;
            if ((tm % 30U) == 0U) { feed_far_c(fseq++, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 190U); }
            Step(tm, false);
        }
        for (int k = 0; k < 1200 && !Pitch_Servo.Is_Settled(); ++k) {
            ++tm;
            if ((tm % 30U) == 0U) { feed_near_c(fseq++, 1U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR); }
            Step(tm, false);
        }
        feed_near_c(fseq++, 0U, 1U, 0U);
        Step(++tm, false);
        assert(Rescue_Mission.Get_State() == MISSION_BACK_OUT_SEPARATE);
        feed_far_c(fseq++, TARGET_NONE, VIS_FLAG_REAR_CLEAR, 500U);
        Step(++tm, false);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_DISTANCE);

        for (int k = 0; k < 20; ++k) { drive_no_can(++tm); }
        feed_far_c(fseq++, TARGET_NONE, 0U, 500U);
        Heading_Rad += 0.2f;
        // Enqueue both zero-torque commands as pending (NOT yet transmitted on the wire!).
        hfdcan1.hold_tx = hfdcan2.hold_tx = true;
        drive_no_can(++tm);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        assert(hfdcan1.txbrp != 0U && hfdcan2.txbrp != 0U);

        if (can_standstill_hw) {
            // Finding 2 (R9):
            // 1) Cancellation (TXBRP cleared via TXBCF with TXBTO == 0) MUST NEVER count as TX completion!
            hfdcan1.cancel_tx(hfdcan1.latest_tx_buf);
            hfdcan2.cancel_tx(hfdcan2.latest_tx_buf);
            assert(hfdcan1.txbrp == 0U && hfdcan2.txbrp == 0U);
            assert(!CAN_Is_Tx_Buffer_Occurred(&hfdcan1, hfdcan1.latest_tx_buf));
            assert(!CAN_Is_Tx_Buffer_Occurred(&hfdcan2, hfdcan2.latest_tx_buf));
            // Pre-stop feedback arrives after cancellation while replacement zero-torque TX stays pending!
            for (unsigned i = 0; i < 2U; ++i) {
                ++M2006_Feedback_Seq[i];
                M2006_Last_Feedback_Ms[i] = tm + 1U;
                M2006[i].omega = 0.0f;
            }
            drive_no_can(++tm);
            assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
            assert(Rescue_Mission.Is_Standstill_Gate_Pending_Boundary());
            // New stop TX is now armed and pending in hardware.
            assert(hfdcan1.txbrp != 0U && hfdcan2.txbrp != 0U);

            // 2) Pre-completion feedback arrives in hardware RX FIFO0 BEFORE TX completes, with its
            //    RX ISR deferred until PRIMASK restore -> FIFO fence MUST exclude it so no wire
            //    feedback after TX completion NEVER releases into CHASSIS_MODE_TURN!
            hfdcan1.rx_fifo0_level = 1U;
            hfdcan2.rx_fifo0_level = 1U;
            hfdcan1.complete_tx();
            hfdcan2.complete_tx();
            hfdcan1.hold_tx = hfdcan2.hold_tx = false;
            irq_after_unmask = [] {
                // Deferred FDCAN RX FIFO0 ISR runs upon PRIMASK restore and drains the pre-completion frames.
                hfdcan1.rx_fifo0_level = 0U;
                hfdcan2.rx_fifo0_level = 0U;
                for (unsigned i = 0; i < 2U; ++i) {
                    M2006_Feedback_Seq[i] = M2006_Feedback_Seq[i] + 1U;
                    M2006_Last_Feedback_Ms[i] = now_ms;
                    M2006[i].omega = 0.0f;
                }
            };
            drive_no_can(++tm);
            assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
            assert(hfdcan1.rx_fifo0_level == 0U && hfdcan2.rx_fifo0_level == 0U);

            // Next tick with ZERO post-completion wire feedback -> MUST STILL stay CHASSIS_MODE_IDLE!
            drive_no_can(++tm);
            assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);

            // Genuine post-completion standstill feedback from BOTH motors -> cleanly enters CHASSIS_MODE_TURN!
            for (unsigned i = 0; i < 2U; ++i) {
                M2006_Feedback_Seq[i] = M2006_Feedback_Seq[i] + 1U;
                M2006_Last_Feedback_Ms[i] = tm + 1U;
                M2006[i].omega = 0.0f;
            }
            drive_no_can(++tm);
            assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_TURN);
            std::puts("PASS: CAN standstill gate requires positive TXBTO and excludes buffered pre-completion RX FIFO0 frames");
            return 0;
        }

        // In-flight zero-speed feedback finishes on BOTH buses BEFORE either zero-torque TX completes!
        for (unsigned i = 0; i < 2U; ++i) {
            ++M2006_Feedback_Seq[i];
            M2006_Last_Feedback_Ms[i] = tm;
            M2006[i].omega = 0.0f;
        }
        // Now BOTH zero-torque commands complete transmission (no feedback arrives AFTER completion!).
        hfdcan1.hold_tx = hfdcan2.hold_tx = false;
        hfdcan1.complete_tx();
        hfdcan2.complete_tx();

        // Tick after TX completion with NO post-TX-completion feedback -> MUST stay IDLE (NOT start turn!).
        drive_no_can(++tm);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);

        // Only motor 0 delivers a post-TX-completion standstill sample -> STILL MUST stay IDLE!
        ++M2006_Feedback_Seq[0];
        M2006_Last_Feedback_Ms[0] = tm + 1U;
        M2006[0].omega = 0.0f;
        drive_no_can(++tm);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);

        // Motor 1 also delivers a post-TX-completion standstill sample -> NOW releases cleanly to CHASSIS_MODE_TURN!
        ++M2006_Feedback_Seq[1];
        M2006_Last_Feedback_Ms[1] = tm + 1U;
        M2006[1].omega = 0.0f;
        drive_no_can(++tm);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_TURN);
        std::puts("PASS: reverse standstill gate stays closed until BOTH zero-torque CAN frames complete TX and post-TX standstill arrives from EACH motor");
        return 0;
    }

    if (reverse_abort) {
        // Coupled Drive_Control + Rescue_Mission + Chassis_Drive probe:
        // Active reverse losing rear clearance MUST cancel immediately to CHASSIS_MODE_IDLE
        // with ZERO torque (never entering CHASSIS_MODE_STOPPING with nonzero reverse torque).
        auto feed_near = [&](uint16_t fseq, uint8_t g, uint8_t c, uint16_t flags) {
            uint8_t buf[RESCUE_PROTO_MAX_FRAME];
            static uint8_t seq = 100U;
            Struct_Vision_State vis{};
            vis.frame_seq = fseq;
            vis.camera_view = CAMERA_VIEW_NEAR;
            vis.flags = flags;
            vis.corral_green_cnt = g;
            vis.corral_cyan_cnt = c;
            vis.confidence = 95U;
            const size_t n = Rescue_Encode_Vision_State(seq++, vis, buf, sizeof(buf));
            Vision_Uart_RxCallback(buf, static_cast<uint16_t>(n));
        };
        auto feed_far = [&](uint16_t fseq, uint8_t target, uint16_t flags, uint16_t dist_mm) {
            uint8_t buf[RESCUE_PROTO_MAX_FRAME];
            static uint8_t seq = 200U;
            Struct_Vision_State vis{};
            vis.frame_seq = fseq;
            vis.camera_view = CAMERA_VIEW_FAR;
            vis.target_type = target;
            vis.flags = flags | static_cast<uint16_t>(Telemetry_Snapshot.status_flags & TEL_FLAG_PRE_MATCH_GEN_MASK);
            vis.target_dist_mm = dist_mm;
            vis.home_dist_mm = dist_mm;
            vis.confidence = 95U;
            const size_t n = Rescue_Encode_Vision_State(seq++, vis, buf, sizeof(buf));
            Vision_Uart_RxCallback(buf, static_cast<uint16_t>(n));
        };

        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        uint16_t fseq = 1U;
        uint32_t t = 0U;
        // Cold boot -> settle both servos.
        for (; t < 200U; ++t) {
            if ((t % 40U) == 0U) { feed_far(fseq++, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 500U); }
            Step(t, false);
        }
        // Launch LAUNCH_CROSS_BUMPS and physically integrate straight forward motion to build proven corridor.
        Step(t += 10U, true);
        Step(t += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        for (int step = 0; step < 8000 && Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS; ++step) {
            ++t;
            if ((t % 40U) == 0U) { feed_far(fseq++, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 190U); }
            Step(t, false);
            for (int i = 0; i < 2; ++i) {
                M2006[i].angle += M2006[i].omega * 0.001f;
                M2006[i].omega += 40.0f * M2006[i].torque * 0.001f;
            }
        }
        assert(Rescue_Mission.Get_State() == MISSION_SEARCH_TARGET);
        // Settle wheels to standstill and transition SEARCH -> APPROACH -> INSPECT -> cyan -> BACK_OUT_SEPARATE.
        M2006[0].omega = M2006[1].omega = 0.0f;
        for (int step = 0; step < 300; ++step) {
            ++t;
            if ((t % 30U) == 0U) { feed_far(fseq++, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 190U); }
            Step(t, false);
            if (Rescue_Mission.Get_State() == MISSION_INSPECT_CORRAL) { break; }
        }
        assert(Rescue_Mission.Get_State() == MISSION_INSPECT_CORRAL);
        // Wait for pitch servo to settle near, then inject cyan to trigger margin-bounded reverse!
        for (int step = 0; step < 1200 && !Pitch_Servo.Is_Settled(); ++step) {
            ++t;
            if ((t % 30U) == 0U) { feed_near(fseq++, 1U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR); }
            Step(t, false);
        }
        assert(Rescue_Mission.Get_Proven_Rear_Clear_M() >= 0.15f);
        feed_near(fseq++, 0U, 1U, 0U);
        Step(++t, false);
        assert(Rescue_Mission.Get_State() == MISSION_BACK_OUT_SEPARATE);

        // Advance active reverse until wheels are visibly reversing (nonzero reverse speed & torque).
        bool saw_active_reverse = false;
        for (int step = 0; step < 300; ++step) {
            ++t;
            if ((t % 30U) == 0U) { feed_far(fseq++, TARGET_NONE, 0U, 500U); }
            Step(t, false);
            for (int i = 0; i < 2; ++i) {
                M2006[i].angle += M2006[i].omega * 0.001f;
                M2006[i].omega += 40.0f * M2006[i].torque * 0.001f;
            }
            if (Chassis_Drive.Get_Mode() == CHASSIS_MODE_DISTANCE &&
                M2006_Direction[0] * M2006[0].omega < -0.5f) {
                saw_active_reverse = true;
                break;
            }
        }
        assert(saw_active_reverse);

        // Abruptly lose rear clearance via yaw jump >= 0.10 rad -> MUST cancel IMMEDIATELY to IDLE with ZERO torque!
        Heading_Rad += 0.15f;
        Step(++t, false);
        assert(Rescue_Mission.Get_Proven_Rear_Clear_M() == 0.0f);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        assert(M2006[0].torque == 0.0f && M2006[1].torque == 0.0f);
        // While wheels still spin, MUST stay IDLE with zero torque (NOT jump directly into CHASSIS_MODE_TURN!).
        Step(++t, false);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_IDLE);
        assert(M2006[0].torque == 0.0f && M2006[1].torque == 0.0f);
        // Once wheels reach standstill, separation cleanly enters CHASSIS_MODE_TURN!
        M2006[0].omega = M2006[1].omega = 0.0f;
        Step(++t, false);
        assert(Chassis_Drive.Get_Mode() == CHASSIS_MODE_TURN);
        std::puts("PASS: coupled active-reverse abrupt clearance loss cancels to IDLE zero-torque and confirms standstill before turn");
        return 0;
    }

    if (cold_boot) {
        // Normal cold-boot sequence: first control ticks arrive BEFORE the first ADC DMA callback.
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        Feed_Vision(1U);
        for (uint32_t t = 0U; t < 5U; ++t) {
            Step(t, false, true, /*update_battery=*/false);
            assert(!Gate_Servo.Is_Enabled() && !Pitch_Servo.Is_Enabled());
            assert(!Servos_Started && !Servos_Fault_Latched);
            assert(!BSP_Power.dc5);
            Stopped();
        }
        // First valid 24 V ADC sample arrives -> both servos MUST enable cleanly and settle!
        for (uint32_t t = 5U; t <= 200U; ++t) {
            if ((t % 40U) == 0U) {
                Feed_Vision(static_cast<uint16_t>(t));
            }
            Step(t, false, true, /*update_battery=*/true);
        }
        assert(Servos_Started && !Servos_Fault_Latched);
        assert(BSP_Power.dc5);
        assert(Gate_Servo.Is_Enabled() && Pitch_Servo.Is_Enabled());
        assert(Gate_Servo.Is_Settled() && Pitch_Servo.Is_Settled());

        // Competition launch now succeeds cleanly.
        Step(210U, true);
        Step(240U, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(M2006[0].torque < 0 && M2006[1].torque > 0);

        // Actual battery undervoltage fault must disable servos and remain latched forever.
        Battery.Update(19.0f, 250U);
        now_ms = 250U;
        Drive_Control();
        Stopped();
        assert(!Gate_Servo.Is_Enabled() && !Pitch_Servo.Is_Enabled());
        assert(Servos_Fault_Latched);
        // Even if voltage bounces back, battery & servos MUST remain latched off!
        assert(!BSP_Power.dc5);
        Step(260U, false, true, /*update_battery=*/true);
        assert(!BSP_Power.dc5);
        assert(!Gate_Servo.Is_Enabled() && !Pitch_Servo.Is_Enabled());
        assert(Servos_Fault_Latched);
        Stopped();
        std::puts("PASS: cold-boot deferred servo PWM startup, settling, launch, and latched battery fault");
        return 0;
    }

    if (servo_fail) {
        // If either servo fails to start PWM, both servos stay disabled, FAULT_FLAG_SERVO is exposed,
        // and competition launch is blocked.
        Pitch_Servo.fail_enable = true;
        Feed_Config(RESCUE_TEAM_BLUE, 3U, RESCUE_MODE_COMPETITION);
        Feed_Vision(1U);
        Step(0U, false);
        assert(Servos_Fault_Latched && !Servos_Started);
        assert(!BSP_Power.dc5);
        assert(!Gate_Servo.Is_Enabled() && !Pitch_Servo.Is_Enabled());
        assert((Telemetry_Snapshot.fault_flags & FAULT_FLAG_SERVO) != 0U);
        Step(30U, false);
        Step(40U, true);
        Step(70U, true);
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);
        Stopped();
        std::puts("PASS: servo PWM start failure latches fault, exposes FAULT_FLAG_SERVO, and blocks competition launch");
        return 0;
    }

    if (can_fault) {
        Feed_Config(RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION);
        uint16_t cfseq = 1U;
        uint32_t cft = 0U;
        for (; cft < 190U; ++cft) {
            if ((cft % 40U) == 0U) { Feed_Vision(cfseq++); }
            Step(cft, false);
        }
        assert(Gate_Servo.Is_Settled() && Pitch_Servo.Is_Settled());
        Step(cft += 10U, true); Step(cft += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(M2006[0].torque < 0 && M2006[1].torque > 0);

        hfdcan1.fail = true;
        Feed_Vision(cfseq++);
        Step(cft += 10U, false);
        assert(Rescue_Mission.Get_State() == MISSION_FAULT_STOP);
        Stopped();

        hfdcan1.fail = false;
        Feed_Vision(cfseq++);
        Step(cft += 10U, false);
        assert(Rescue_Mission.Get_State() == MISSION_FAULT_STOP);
        Stopped();
        std::puts("PASS: competition CAN TX failure latches MISSION_FAULT_STOP with zero torque");
        return 0;
    }

    if (frozen) {
        Feed_Config(RESCUE_TEAM_BLUE, 2U, RESCUE_MODE_COMPETITION);
        uint16_t fseq = 1U;
        uint32_t ft = 0U;
        for (; ft < 190U; ++ft) {
            if ((ft % 40U) == 0U) { Feed_Vision(fseq++); }
            Step(ft, false);
        }
        assert(Gate_Servo.Is_Settled() && Pitch_Servo.Is_Settled());
        Step(ft += 10U, true); Step(ft += 30U, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);

        uint32_t fault_at_ms = 0U;
        const uint32_t launch_ms = ft;
        for (uint32_t t = launch_ms + 1U; t <= launch_ms + 12000U; ++t) {
            if ((t % 50U) == 0U) {
                Feed_Vision(fseq++);
            }
            Step(t, false);
            if (Rescue_Mission.Get_State() == MISSION_FAULT_STOP) {
                fault_at_ms = t - launch_ms;
                break;
            }
        }
        assert(fault_at_ms > 0U && fault_at_ms < 11000U);
        Stopped();
        std::puts("PASS: frozen wheel/IMU exhausts recovery budget and faults well under 15 s");
        return 0;
    }

    if (comp) {
        sbus_input.valid = true;
        sbus_input.left_switch = 200U;  // This bench stop selector has no authority in competition.
        sbus_input.right_stick_y = 1400U;
        Step(0, false, true);
        sbus_input.left_switch = 1000U;
        Step(30, false, true);
        Step(40, true, true);
        Step(70, true, true);
        Stopped();
        assert(Rescue_Mission.Get_State() == MISSION_PRE_MATCH);

        Feed_Config(RESCUE_TEAM_BLUE, 2U, RESCUE_MODE_COMPETITION);
        uint16_t cseq = 1U;
        uint32_t ct = 80U;
        for (; ct < 260U; ++ct) {
            if ((ct % 40U) == 0U) { Feed_Vision(cseq++); }
            Step(ct, false, true);
        }
        assert(Gate_Servo.Is_Settled() && Pitch_Servo.Is_Settled());
        assert(Status_LED_Color.Blue > 200U && Status_LED_Color.Red == 0U);
        assert(Telemetry_Snapshot.team == RESCUE_TEAM_BLUE && Telemetry_Snapshot.start_zone == 2U);

        Step(ct += 10U, true, true);
        Step(ct += 30U, true, true);
        assert(Rescue_Mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(Rescue_Mission.Is_Config_Locked());
        assert(M2006[0].torque < 0 && M2006[1].torque > 0);
        Feed_Config(RESCUE_TEAM_RED, 4U, RESCUE_MODE_COMPETITION);
        Step(ct += 10U, false, true);
        assert(Rescue_Mission.Get_Team() == RESCUE_TEAM_BLUE);
        Battery.Update(19.0f, ct + 10U);
        now_ms = ct + 10U;
        Drive_Control();
        Stopped();
        assert(!Gate_Servo.Is_Enabled() && !Pitch_Servo.Is_Enabled());
        assert(Status_LED_Color.Red == 255U && Status_LED_Color.Green == 0U && Status_LED_Color.Blue == 0U);
        std::puts("PASS: competition UART config, LED echo, launch lock, servo fault cutoff");
        return 0;
    }

    // Bench straight-drive regression mode (preserves all original interlock checks).
    Feed_Config(RESCUE_TEAM_UNSET, 0U, RESCUE_MODE_BENCH_STRAIGHT);
    Step(0, held, false);
    Step(30, held, false);
    if (held) {
        Step(100, true);
        Stopped();
        Step(110, false);
        Step(140, false);
    } else {
        Step(40, true, false);
        Step(70, true, false);
        Step(100, true);
        Stopped();
        Step(110, false);
        Step(140, false);
    }
    Step(150, true);
    Step(180, true);
    assert(Straight_Drive.Is_Running());
    assert(M2006[0].torque < 0 && M2006[1].torque > 0);
    now_ms = 211;
    M2006_Last_Feedback_Ms[0] = M2006_Last_Feedback_Ms[1] = now_ms;
    Drive_Control();
    Stopped();
    Step(220, true);
    Stopped();
    Step(230, false); Step(260, false); Step(270, true); Step(300, true);
    assert(Straight_Drive.Is_Running());
    hfdcan2.txbrp = hfdcan2.latest_tx_buf;
    hfdcan2.txbto &= ~hfdcan2.latest_tx_buf;
    Step(301, true);
    assert(hfdcan2.txbrp == 0U);
    assert((hfdcan2.txbcf & hfdcan2.latest_tx_buf) != 0U);
    Stopped();
    Step(310, false); Step(340, false); Step(350, true); Step(380, true);
    assert(Straight_Drive.Is_Running());
    hfdcan1.fail = true;
    Step(381, true);
    assert(!Straight_Drive.Is_Running());
    hfdcan1.fail = false;
    Step(382, true);
    Stopped();
    Step(390, false); Step(420, false); Step(430, true); Step(460, true);
    assert(Straight_Drive.Is_Running());
    M2006_Feedback_Received[1] = false;
    now_ms = 461;
    Drive_Control();
    Stopped();
    Step(470, false); Step(500, false); Step(510, true); Step(540, true);
    assert(Straight_Drive.Is_Running());
    Battery.Update(19.0f, 541);
    now_ms = 541; Drive_Control();
    Stopped();
    Step(550, false); Step(580, false); Step(590, true); Step(620, true);
    Stopped();
    std::puts("PASS: early/held key, forward signs, IMU/CAN/feedback faults, low-voltage latch");
    return 0;
}
'''
source = out / "test_rtos_drive.cpp"
source.write_text(stub + globals_text + functions + checks, encoding="utf-8")
exe = out / ("test_rtos_drive.exe" if os.name == "nt" else "test_rtos_drive")
cmd = ["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-unused-variable",
       "-I", str(repo / "User_File"), str(source),
       str(repo / "User_File/1_Middleware/Protocol/rescue_protocol.cpp"),
       str(repo / "User_File/2_Device/Servo/dvc_servo.cpp"),
       str(repo / "User_File/3_Robot/Drive/straight_drive.cpp"),
       str(repo / "User_File/3_Robot/Drive/chassis_drive.cpp"),
       str(repo / "User_File/3_Robot/Mission/rescue_mission.cpp"),
       str(repo / "User_File/3_Robot/Mission/remote_drive.cpp"),
       "-o", str(exe)]
if os.name == "nt":
    cmd.append("-static")
subprocess.run(cmd, check=True)
for mode in ([], ["held"], ["comp"], ["can_fault"], ["frozen"], ["cold_boot"], ["servo_fail"], ["reverse_abort"], ["uart_unhealthy"], ["usb_dual"], ["standstill_can"], ["irq_races"], ["uart_atomic"], ["uart_overflow"], ["resync_drain"], ["gate_blind_abort"], ["can_tx_complete"], ["can_standstill_hw"], ["bench_exit_settle"], ["adc_race"], ["can_bus_off"], ["remote_ctrl"]):
    subprocess.run([str(exe), *mode], check=True)
