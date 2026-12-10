#include "rescue_mission.h"

#include <algorithm>
#include <cmath>

static constexpr float Millirad_To_Rad = 0.001f;
static constexpr uint32_t Proven_Corridor_Expiry_Ms = 3000U;
static constexpr float Proven_Corridor_Max_Yaw_Rad = 0.10f; // ~5.7 deg cumulative turn invalidates straight corridor
static constexpr uint32_t Restart_Quiet_Ms = 150U; // Three nominal 20 Hz vision periods
static constexpr uint32_t Restart_Min_Receive_Gap_Ms = 20U; // Reject near-contiguous UART drains as evidence
static constexpr uint16_t Restart_Startup_Seq_Max = 5U;
static constexpr uint16_t Restart_Delayed_Seq_Max = 32U;
static constexpr uint16_t Restart_Max_Seq_Step = 4U; // Captures can be skipped between UART sends
static constexpr uint8_t Restart_Confirm_Frames = 3U;

void Class_Rescue_Mission::On_Heartbeat(const Struct_Vision_Heartbeat &hb, uint32_t now_ms)
{
    // A backwards uptime (other than a normal uint32 wrap) fences the old session.
    // The heartbeat itself never refreshes vision.
    const uint32_t uptime_step = hb.vision_uptime_ms - Last_Heartbeat_Vision_Uptime_Ms;
    if (Heartbeat_Received && hb.vision_uptime_ms < Last_Heartbeat_Vision_Uptime_Ms &&
        uptime_step > Config.heartbeat_timeout_ms)
    {
        Awaiting_Vision_Sequence_Base = true;
        Invalidate_Vision_Session();
    }
    Heartbeat_Received = true;
    Last_Heartbeat_Ms = now_ms;
    Last_Heartbeat_Vision_Uptime_Ms = hb.vision_uptime_ms;
}

bool Class_Rescue_Mission::On_Set_Config(const Struct_Match_Config_Cmd &cfg)
{
    // Configuration is frozen once the one-button competition launch occurs.
    if (Config_Locked || State != MISSION_PRE_MATCH)
    {
        return false;
    }
    if (cfg.team > RESCUE_TEAM_BLUE || cfg.start_zone > 4U || cfg.run_mode > RESCUE_MODE_BENCH_STRAIGHT)
    {
        return false;
    }
    const uint8_t prev_mode = Run_Mode;
    Team = cfg.team;
    Start_Zone = cfg.start_zone;
    Run_Mode = cfg.run_mode;
    Max_Materials_Per_Trip = std::clamp<uint8_t>(cfg.max_materials_per_trip, 1U, 3U);
    if (Run_Mode != RESCUE_MODE_BENCH_STRAIGHT &&
        (prev_mode == RESCUE_MODE_BENCH_STRAIGHT || Gate_Closed_Cmd || Camera_Near_Cmd))
    {
        // Clear any bench actuator overrides when entering/leaving into competition mode:
        // first apply open/FAR targets on a control tick, wait for those targets to settle,
        // and then require a strictly newer post-settle FAR frame before competition launch.
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        Pre_Match_Wait_Servo_Apply = true;
        Pre_Match_Settled_Latched = false;
        Pre_Match_Need_Post_Settle_Far = true;
        Pre_Match_Settle_Gen = 0U;
        Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
    }
    return true;
}

bool Class_Rescue_Mission::Accept_Vision_Sequence(uint16_t seq, uint32_t now_ms)
{
    if (!Vision_Received || Awaiting_Vision_Sequence_Base)
    {
        return true;
    }

    const uint16_t delta = static_cast<uint16_t>(seq - Last_Vision_Frame_Seq);
    if (delta == 0U)
    {
        return false;
    }

    // Without uptime evidence, a lone rollback is ambiguous. Require an advancing startup run
    // across separate receive ticks; a buffered burst never supplies all the evidence.
    const uint32_t candidate_gap_ms = now_ms - Restart_Candidate_Ms;
    if (Restart_Candidate_Count != 0U && candidate_gap_ms < Config.vision_timeout_ms)
    {
        const uint16_t step = static_cast<uint16_t>(seq - Restart_Candidate_Seq);
        if (step == 0U)
        {
            return false;
        }
        if (step <= Restart_Max_Seq_Step)
        {
            Restart_Candidate_Seq = seq;
            if (candidate_gap_ms < Restart_Min_Receive_Gap_Ms)
            {
                return false;
            }
            Restart_Candidate_Ms = now_ms;
            if (++Restart_Candidate_Count < Restart_Confirm_Frames)
            {
                return false;
            }
            Invalidate_Vision_Session();
            return true;
        }
    }
    Restart_Candidate_Count = 0U;

    const uint32_t quiet_ms = now_ms - Last_Vision_Ms;
    // A rollback to startup can look forward modulo uint16. Only a short-gap, small wrap
    // bypasses startup confirmation; a long outage fences even an otherwise plausible wrap.
    const bool startup_rollback = quiet_ms >= Restart_Quiet_Ms && seq <= Restart_Startup_Seq_Max &&
                                  delta > Restart_Max_Seq_Step;
    const bool delayed_rollback = quiet_ms >= Config.camera_restart_resync_ms && seq <= Restart_Delayed_Seq_Max;
    if (seq < Last_Vision_Frame_Seq && (startup_rollback || delayed_rollback))
    {
        Restart_Candidate_Seq = seq;
        Restart_Candidate_Ms = now_ms;
        Restart_Candidate_Count = 1U;
        return false;
    }
    return delta < 0x8000U;
}

bool Class_Rescue_Mission::On_Vision_State(const Struct_Vision_State &vis, uint32_t now_ms)
{
    if (vis.camera_view > CAMERA_VIEW_NEAR || vis.target_type > TARGET_CYAN_HAZARD || vis.confidence > 100U ||
        !Accept_Vision_Sequence(vis.frame_seq, now_ms))
    {
        return false;
    }

    Latest_Vision = vis;
    Last_Vision_Frame_Seq = vis.frame_seq;
    Last_Vision_Ms = now_ms;
    ++Vision_Accept_Counter;
    Vision_Received = true;
    Vision_Invalidated_By_Rx_Fault = false;
    Awaiting_Vision_Sequence_Base = false;
    if ((vis.flags & (VIS_FLAG_OPPONENT_NEAR | VIS_FLAG_OPPONENT_ZONE_NEAR)) != 0U)
    {
        Pending_Opponent_Alert_Event = true;
    }
    if ((vis.flags & VIS_FLAG_REAR_CLEAR) == 0U)
    {
        Pending_Rear_Clear_Lost_Event = true;
    }
    if (vis.camera_view != CAMERA_VIEW_FAR)
    {
        Pending_Non_Far_View_Event = true;
    }
    if (vis.camera_view != CAMERA_VIEW_NEAR)
    {
        // Latch any accepted non-NEAR frame so a later NEAR frame in the same UART drain
        // cannot hide a wrong-view interruption during unsettled gate closure or NEAR confirmations.
        Pending_Non_Near_View_Event = true;
    }
    else
    {
        const Enum_Corral_Verdict v = Validate_Corral(vis);
        if (v == CORRAL_ILLEGAL_HAZARD_OR_EXCESS)
        {
            // Latch any accepted NEAR hazard frame so a subsequent clean frame in the same drain
            // cannot hide an illegal corral/sweep hazard.
            Pending_Near_Hazard_Event = true;
        }
        if (v != CORRAL_VALID_MATERIALS && v != CORRAL_VALID_CASUALTY)
        {
            Pending_Near_Non_Valid_Corral_Event = true;
        }
        if (State == MISSION_CLOSE_GATE_VERIFY)
        {
            const uint8_t vis_close_gen = static_cast<uint8_t>(
                (vis.flags & VIS_FLAG_SETTLE_GEN_MASK) >> VIS_FLAG_SETTLE_GEN_SHIFT);
            if (Gate_Close_Settle_Gen == 0U ||
                vis_close_gen != Gate_Close_Settle_Gen ||
                (vis.flags & VIS_FLAG_GATE_OPEN_SETTLED_ACK) != 0U)
            {
                Pending_Near_Non_Valid_Corral_Event = true;
            }
        }
        if ((vis.flags & VIS_FLAG_DROP_PATH_CLEAR) == 0U)
        {
            Pending_Drop_Path_Blocked_Event = true;
        }
        if ((vis.flags & VIS_FLAG_DROP_BASELINE_READY) == 0U)
        {
            Pending_Drop_Baseline_Not_Ready_Event = true;
        }
        if ((vis.flags & VIS_FLAG_HOME_HALF_MATCH) == 0U)
        {
            Pending_Home_Half_Mismatch_Event = true;
        }
        if (State == MISSION_DROP_OPEN_AND_PUSH && Sub_Phase <= 1U)
        {
            const bool cargo_ok = (Cargo_Is_Casualty && v == CORRAL_VALID_CASUALTY) ||
                                  (!Cargo_Is_Casualty && v == CORRAL_VALID_MATERIALS);
            const bool exact_ok = (Sub_Phase == 0U) ||
                                  (vis.corral_green_cnt == Cargo_Green &&
                                   vis.corral_black_cnt == Cargo_Black &&
                                   vis.corral_orange_cnt == Cargo_Orange);
            if (!cargo_ok || !exact_ok)
            {
                Pending_Near_Cargo_Mismatch_Event = true;
            }
        }
    }
    if (vis.camera_view != CAMERA_VIEW_NEAR || (vis.flags & VIS_FLAG_DROP_CONFIRMED) == 0U)
    {
        Pending_Drop_Unconfirmed_Event = true;
    }
    return true;
}

void Class_Rescue_Mission::On_Uart_Rx_Fault()
{
    Vision_Invalidated_By_Rx_Fault = true;
    Restart_Candidate_Count = 0U;
}

void Class_Rescue_Mission::Latch_Standstill_Boundary(const uint32_t motor_seq[2], const uint32_t motor_ms[2])
{
    if (!Require_Standstill_Gate || motor_seq == nullptr || motor_ms == nullptr)
    {
        return;
    }
    Standstill_Gate_Motor_Seq[0] = motor_seq[0];
    Standstill_Gate_Motor_Seq[1] = motor_seq[1];
    Standstill_Gate_Motor_Ms[0] = motor_ms[0];
    Standstill_Gate_Motor_Ms[1] = motor_ms[1];
    Standstill_Boundary_Pending = false;
}

bool Class_Rescue_Mission::On_Bench_Actuator(const Struct_Bench_Actuator_Cmd &cmd)
{
    // Actuator bench overrides are strictly limited to pre-match bench mode.
    if (Config_Locked || State != MISSION_PRE_MATCH || Run_Mode != RESCUE_MODE_BENCH_STRAIGHT)
    {
        return false;
    }
    if (cmd.gate_cmd == BENCH_SERVO_POS_A)
    {
        Gate_Closed_Cmd = false;
    }
    else if (cmd.gate_cmd == BENCH_SERVO_POS_B)
    {
        Gate_Closed_Cmd = true;
    }

    if (cmd.pitch_cmd == BENCH_SERVO_POS_A)
    {
        Camera_Near_Cmd = false;
    }
    else if (cmd.pitch_cmd == BENCH_SERVO_POS_B)
    {
        Camera_Near_Cmd = true;
    }
    return true;
}

void Class_Rescue_Mission::Fault_Stop(uint32_t now_ms)
{
    const bool is_competition_active =
        State >= MISSION_LAUNCH_CROSS_BUMPS && State <= MISSION_ESCAPE_RECOVERY;
    Clear_Cargo();
    Proven_Rear_Clear_M = 0.0f;
    Proven_Rear_Yaw_Accum_Rad = 0.0f;
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    Pending_Non_Near_View_Event = false;
    Pending_Non_Far_View_Event = false;
    Pending_Near_Hazard_Event = false;
    Pending_Near_Non_Valid_Corral_Event = false;
    Pending_Opponent_Alert_Event = false;
    Pending_Rear_Clear_Lost_Event = false;
    Pending_Drop_Path_Blocked_Event = false;
    Pending_Drop_Baseline_Not_Ready_Event = false;
    Pending_Home_Half_Mismatch_Event = false;
    Pending_Near_Cargo_Mismatch_Event = false;
    Pending_Drop_Unconfirmed_Event = false;
    if (is_competition_active)
    {
        Match_Final_Elapsed_Ms = now_ms - Match_Start_Ms;
        Reverse_Motion_In_Flight = false;
        Require_Standstill_Gate = false;
        Standstill_Boundary_Pending = false;
        Enter_State(MISSION_FAULT_STOP, now_ms);
    }
    else if (State == MISSION_BENCH_STRAIGHT)
    {
        Reverse_Motion_In_Flight = false;
        Require_Standstill_Gate = false;
        Standstill_Boundary_Pending = false;
        Enter_State(MISSION_PRE_MATCH, now_ms);
    }
}

void Class_Rescue_Mission::Abort_Failed_Launch(uint32_t now_ms, bool enter_fault_stop)
{
    Config_Locked = false;
    Match_Start_Ms = 0U;
    Match_Final_Elapsed_Ms = 0U;
    Clear_Cargo();
    Proven_Rear_Clear_M = 0.0f;
    Proven_Rear_Yaw_Accum_Rad = 0.0f;
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    Reverse_Motion_In_Flight = false;
    Require_Standstill_Gate = false;
    Standstill_Boundary_Pending = false;
    Pre_Match_Settle_Gen = 0U;
    Pre_Match_Settled_Latched = false;
    Pre_Match_Need_Post_Settle_Far = true;
    Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
    Enter_State(enter_fault_stop ? MISSION_FAULT_STOP : MISSION_PRE_MATCH, now_ms);
}

bool Class_Rescue_Mission::Consume_Pre_Match_Rx_Fence()
{
    const bool pending = Pre_Match_Rx_Fence_Pending;
    Pre_Match_Rx_Fence_Pending = false;
    return pending;
}

bool Class_Rescue_Mission::Is_Vision_Fresh(uint32_t now_ms) const
{
    return Vision_Received && !Vision_Invalidated_By_Rx_Fault && !Awaiting_Vision_Sequence_Base &&
           (uint32_t)(now_ms - Last_Vision_Ms) < Config.vision_timeout_ms;
}

bool Class_Rescue_Mission::Is_Link_Alive(uint32_t now_ms) const
{
    const bool hb_fresh = Heartbeat_Received && (uint32_t)(now_ms - Last_Heartbeat_Ms) < Config.heartbeat_timeout_ms;
    return hb_fresh || Is_Vision_Fresh(now_ms);
}

uint32_t Class_Rescue_Mission::Get_Match_Elapsed_Ms(uint32_t now_ms) const
{
    if (!Config_Locked)
    {
        return 0U;
    }
    if (State == MISSION_MATCH_FINISHED || State == MISSION_FAULT_STOP)
    {
        return Match_Final_Elapsed_Ms;
    }
    return now_ms - Match_Start_Ms;
}

bool Class_Rescue_Mission::Is_Target_Eligible(uint8_t target_type) const
{
    if (target_type == TARGET_NONE || target_type == TARGET_CYAN_HAZARD)
    {
        return false;
    }
    if (!First_Green_Unlocked)
    {
        return target_type == TARGET_GREEN_MATERIAL;
    }
    return target_type == TARGET_GREEN_MATERIAL ||
           target_type == TARGET_BLACK_CORE ||
           target_type == TARGET_ORANGE_CASUALTY;
}

Enum_Corral_Verdict Class_Rescue_Mission::Validate_Corral(const Struct_Vision_State &vis) const
{
    if (vis.corral_cyan_cnt > 0U)
    {
        return CORRAL_ILLEGAL_HAZARD_OR_EXCESS;
    }

    const uint16_t total = static_cast<uint16_t>(vis.corral_green_cnt) +
                           static_cast<uint16_t>(vis.corral_black_cnt) +
                           static_cast<uint16_t>(vis.corral_orange_cnt);
    if (total == 0U)
    {
        return CORRAL_EMPTY;
    }

    // Rule redline: first valid delivery must be exactly 1 green ordinary material.
    if (!First_Green_Unlocked)
    {
        if (vis.corral_green_cnt == 1U && vis.corral_black_cnt == 0U && vis.corral_orange_cnt == 0U)
        {
            return CORRAL_VALID_MATERIALS;
        }
        return CORRAL_ILLEGAL_HAZARD_OR_EXCESS;
    }

    // Rule redline: orange casualty must always be transported alone (count == 1).
    if (vis.corral_orange_cnt > 0U)
    {
        if (vis.corral_orange_cnt == 1U && vis.corral_green_cnt == 0U && vis.corral_black_cnt == 0U)
        {
            return CORRAL_VALID_CASUALTY;
        }
        return CORRAL_ILLEGAL_HAZARD_OR_EXCESS;
    }

    // Materials (green/black) may be mixed up to configured trip limit (hard max 3).
    const uint8_t limit = std::min<uint8_t>(Max_Materials_Per_Trip, 3U);
    if (total <= limit)
    {
        return CORRAL_VALID_MATERIALS;
    }
    return CORRAL_ILLEGAL_HAZARD_OR_EXCESS;
}

void Class_Rescue_Mission::Reset_Confirm_Streak()
{
    Confirm_Count = 0U;
    // Anchor confirmation boundary at the current accepted vision counter so any post-interruption
    // or post-settle confirmation MUST come from strictly newer accepted frames.
    Confirm_Boundary_Accept_Id = Vision_Accept_Counter;
}

void Class_Rescue_Mission::Invalidate_Vision_Session()
{
    Restart_Candidate_Count = 0U;
    Reset_Confirm_Streak();

    // Even settled servos must re-advertise a new generation and wait for the camera to drain.
    Pre_Match_Settled_Latched = false;
    Pre_Match_Need_Post_Settle_Far = true;
    Pre_Match_Settle_Gen = 0U;
    Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
    Gate_Close_Settled_Latched = false;
    Gate_Close_Settle_Gen = 0U;
    Gate_Open_Settled_Latched = false;
    Gate_Open_Settle_Gen = 0U;
    // Preserve continuity breaks even when a new frame arrives in the same UART drain.
    Pending_Non_Near_View_Event = true;
    Pending_Non_Far_View_Event = true;
    Pending_Drop_Unconfirmed_Event = true;
}

void Class_Rescue_Mission::Enter_State(Enum_Mission_State next, uint32_t now_ms)
{
    State = next;
    State_Enter_Ms = now_ms;
    Sub_Phase = 0U;
    Reset_Confirm_Streak();
    Visual_Stall_Counter_Ms = 0U;
    Pending_Escape_Reverse_M = 0.0f;
    Standstill_Abrupt_Stop = false;
    Gate_Close_Settled_Latched = false;
    Gate_Close_Settle_Gen = 0U;
    Gate_Open_Settled_Latched = false;
    Gate_Open_Settle_Gen = 0U;
    Pre_Match_Settled_Latched = false;
    if (next == MISSION_APPROACH_TARGET)
    {
        Pitch_Track_Active = true;
        Pitch_Track_Us = static_cast<float>(Config.pitch_track_init_us);
        Pitch_Track_Target_Us = Config.pitch_track_init_us;
        Last_Pitch_Track_Accept_Id = 0U;
    }
    else
    {
        Pitch_Track_Active = false;
        Pitch_Track_Us = static_cast<float>(Config.pitch_track_init_us);
        Pitch_Track_Target_Us = Config.pitch_track_init_us;
    }
    if (next == MISSION_PRE_MATCH || next == MISSION_MATCH_FINISHED || next == MISSION_FAULT_STOP)
    {
        Has_Last_Target_Err = false;
        Last_Target_Err_Rad = 0.0f;
    }
    if (next != MISSION_PRE_MATCH)
    {
        Pre_Match_Settle_Gen = 0U;
        Pre_Match_Rx_Fence_Pending = false;
    }
    Pending_Non_Near_View_Event = false;
    Pending_Non_Far_View_Event = false;
    Pending_Near_Hazard_Event = false;
    Pending_Near_Non_Valid_Corral_Event = false;
    Pending_Opponent_Alert_Event = false;
    Pending_Rear_Clear_Lost_Event = false;
    Pending_Drop_Path_Blocked_Event = false;
    Pending_Drop_Baseline_Not_Ready_Event = false;
    Pending_Home_Half_Mismatch_Event = false;
    Pending_Near_Cargo_Mismatch_Event = false;
    Pending_Drop_Unconfirmed_Event = false;
}

void Class_Rescue_Mission::Clear_Cargo()
{
    Cargo_Already_Confirmed = false;
    Cargo_Is_Casualty = false;
    Cargo_Green = 0U;
    Cargo_Black = 0U;
    Cargo_Orange = 0U;
}

void Class_Rescue_Mission::Record_Progress(uint32_t now_ms, bool reset_escapes)
{
    Last_Progress_Ms = now_ms;
    Progress_Dist_Accum_M = 0.0f;
    Progress_Yaw_Accum_Rad = 0.0f;
    if (reset_escapes)
    {
        Consecutive_Escapes = 0U;
    }
}

float Class_Rescue_Mission::Available_Reverse_M(bool vision_fresh, bool rear_sensor_clear,
                                                bool opponent_alert, float requested_abs_m) const
{
    (void)vision_fresh;
    (void)rear_sensor_clear;
    (void)opponent_alert;
    return (requested_abs_m > 0.0f) ? requested_abs_m : 0.0f;
}

bool Class_Rescue_Mission::Is_Reverse_Clearance_Lost(bool rear_sensor_clear) const
{
    (void)rear_sensor_clear;
    return false;
}

bool Class_Rescue_Mission::Is_Active_Reverse_State() const
{
    return Reverse_Motion_In_Flight ||
           (State == MISSION_BACK_OUT_SEPARATE && (Sub_Phase == 1U || Sub_Phase == 2U)) ||
           (State == MISSION_DROP_BACKOUT_VERIFY && Sub_Phase == 1U) ||
           (State == MISSION_ESCAPE_RECOVERY && (Sub_Phase == 0U || Sub_Phase == 1U));
}

bool Class_Rescue_Mission::Is_Fresh_Standstill(const Struct_Mission_Inputs &in) const
{
    if (in.chassis_active || !in.wheels_still)
    {
        return false;
    }
    if (!in.use_motor_feedback_seq)
    {
        return true;
    }
    if (Standstill_Boundary_Pending)
    {
        return false;
    }
    const bool m0_fresh = ((uint32_t)(in.motor_feedback_seq[0] - Standstill_Gate_Motor_Seq[0]) != 0U) ||
                          ((uint32_t)(in.motor_feedback_ms[0] - Standstill_Gate_Motor_Ms[0]) != 0U);
    const bool m1_fresh = ((uint32_t)(in.motor_feedback_seq[1] - Standstill_Gate_Motor_Seq[1]) != 0U) ||
                          ((uint32_t)(in.motor_feedback_ms[1] - Standstill_Gate_Motor_Ms[1]) != 0U);
    return m0_fresh && m1_fresh;
}

void Class_Rescue_Mission::Engage_Standstill_Gate(uint32_t now_ms, const Struct_Mission_Inputs &in)
{
    if (!Require_Standstill_Gate)
    {
        Require_Standstill_Gate = true;
        Standstill_Gate_Start_Ms = now_ms;
        Standstill_Gate_Motor_Seq[0] = in.motor_feedback_seq[0];
        Standstill_Gate_Motor_Seq[1] = in.motor_feedback_seq[1];
        Standstill_Gate_Motor_Ms[0] = in.motor_feedback_ms[0];
        Standstill_Gate_Motor_Ms[1] = in.motor_feedback_ms[1];
        // When motor CAN feedback sequence tracking is active, require the control task to latch
        // the post-stop feedback boundary AFTER applying Emergency_Stop and transmitting zero torque.
        Standstill_Boundary_Pending = in.use_motor_feedback_seq;
    }
}

void Class_Rescue_Mission::Start_Escape(const Struct_Mission_Inputs &in, float reverse_abs_m,
                                        Struct_Mission_Output &out)
{
    if (Consecutive_Escapes < 255U)
    {
        ++Consecutive_Escapes;
    }

    const bool was_reversing = Is_Active_Reverse_State();
    Enter_State(MISSION_ESCAPE_RECOVERY, in.now_ms);
    Pending_Escape_Reverse_M = (reverse_abs_m >= Config.min_proven_reverse_m) ? reverse_abs_m : 0.0f;
    if (was_reversing || in.chassis_active || !in.wheels_still ||
        (in.chassis_motion_aborted && in.use_motor_feedback_seq))
    {
        // Cancel active motion immediately and confirm fresh standstill before reversing or turning.
        if (was_reversing || in.use_motor_feedback_seq)
        {
            Engage_Standstill_Gate(in.now_ms, in);
        }
        Sub_Phase = (Pending_Escape_Reverse_M > 0.0f) ? 3U : 1U;
        Standstill_Abrupt_Stop = true;
        out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
        return;
    }
    if (Pending_Escape_Reverse_M >= Config.min_proven_reverse_m)
    {
        Sub_Phase = 0U;
        out.drive_action = DRIVE_ACTION_START_DISTANCE;
        out.distance_m = -Pending_Escape_Reverse_M;
        out.speed_mps = Config.drop_backout_speed_mps;
        out.motion_timeout_ms = 3500U;
    }
    else
    {
        Sub_Phase = 2U;
        out.drive_action = DRIVE_ACTION_START_TURN;
        out.delta_yaw_rad = Escape_Sign * Config.escape_turn_rad;
        out.angular_rad_s = Config.align_max_omega_rad_s;
        out.motion_timeout_ms = 4000U;
        Escape_Sign = -Escape_Sign;
    }
}

Struct_Mission_Output Class_Rescue_Mission::Update(const Struct_Mission_Inputs &in)
{
    Struct_Mission_Output out{};
    out.gate_closed = Gate_Closed_Cmd;
    out.camera_near = Camera_Near_Cmd;
    out.pitch_track_active = Pitch_Track_Active;
    out.pitch_track_us = Pitch_Track_Target_Us;

    const bool is_competition_active =
        State >= MISSION_LAUNCH_CROSS_BUMPS && State <= MISSION_ESCAPE_RECOVERY;

    // Hard safety: hardware fault stops immediately and never auto-restarts.
    if (!in.hardware_ready)
    {
        Fault_Stop(in.now_ms);
        out.gate_closed = Gate_Closed_Cmd;
        out.camera_near = Camera_Near_Cmd;
        out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
        return out;
    }

    // Match 3-minute timer enforcement.
    if (is_competition_active && (uint32_t)(in.now_ms - Match_Start_Ms) >= Config.match_duration_ms)
    {
        const bool was_reversing = Is_Active_Reverse_State() || Require_Standstill_Gate;
        Match_Final_Elapsed_Ms = Config.match_duration_ms;
        Clear_Cargo();
        Reverse_Motion_In_Flight = false;
        Require_Standstill_Gate = false;
        Standstill_Boundary_Pending = false;
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        Enter_State(MISSION_MATCH_FINISHED, in.now_ms);
        out.gate_closed = Gate_Closed_Cmd;
        out.camera_near = Camera_Near_Cmd;
        out.drive_action = was_reversing ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
        return out;
    }

    // Manual button press while running cleanly aborts the run (immediate emergency stop if reversing).
    if (in.button_pressed && is_competition_active)
    {
        const bool was_reversing = Is_Active_Reverse_State() || Require_Standstill_Gate;
        Match_Final_Elapsed_Ms = in.now_ms - Match_Start_Ms;
        Clear_Cargo();
        Reverse_Motion_In_Flight = false;
        Require_Standstill_Gate = false;
        Standstill_Boundary_Pending = false;
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        Enter_State(MISSION_MATCH_FINISHED, in.now_ms);
        out.gate_closed = Gate_Closed_Cmd;
        out.camera_near = Camera_Near_Cmd;
        out.drive_action = was_reversing ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
        return out;
    }

    // Any UART RX fault/unhealthy observation invalidates cached pre-fault vision so rearming
    // the UART can never resume motion or VISION_FRESH until a newly accepted frame arrives.
    if (!in.uart_rx_healthy)
    {
        On_Uart_Rx_Fault();
    }

    if (Reverse_Motion_In_Flight && !Require_Standstill_Gate && !in.use_motor_feedback_seq &&
        !in.chassis_active && in.wheels_still)
    {
        Reverse_Motion_In_Flight = false;
    }

    const bool vision_fresh = Is_Vision_Fresh(in.now_ms) && in.uart_rx_healthy;
    const bool non_near_view_event = Pending_Non_Near_View_Event;
    const bool near_hazard_event = Pending_Near_Hazard_Event;
    const bool near_non_valid_corral_event = Pending_Near_Non_Valid_Corral_Event;
    const bool opponent_alert_event = Pending_Opponent_Alert_Event;
    const bool rear_clear_lost_event = Pending_Rear_Clear_Lost_Event;
    Pending_Non_Near_View_Event = false;
    Pending_Non_Far_View_Event = false;
    Pending_Near_Hazard_Event = false;
    Pending_Near_Non_Valid_Corral_Event = false;
    Pending_Opponent_Alert_Event = false;
    Pending_Rear_Clear_Lost_Event = false;
    Pending_Drop_Path_Blocked_Event = false;
    Pending_Drop_Baseline_Not_Ready_Event = false;
    Pending_Home_Half_Mismatch_Event = false;
    Pending_Near_Cargo_Mismatch_Event = false;
    Pending_Drop_Unconfirmed_Event = false;

    // Global standstill interlock after any cancelled/interrupted/completed reverse or push-abort transition:
    // inhibit ALL motion across ALL states until fresh post-stop feedback from EACH motor confirms
    // standstill, or latch a fault. Always reset & anchor confirmation streak while blocked AND at release
    // so no frame accepted before standstill release can ever count toward confirmation.
    if (Require_Standstill_Gate && is_competition_active)
    {
        Reset_Confirm_Streak();
        if (Is_Fresh_Standstill(in))
        {
            Require_Standstill_Gate = false;
            Standstill_Boundary_Pending = false;
            Reverse_Motion_In_Flight = false;
        }
        else
        {
            const bool near_view_ok = vision_fresh && !non_near_view_event && !near_hazard_event &&
                                      in.camera_settled && (Latest_Vision.camera_view == CAMERA_VIEW_NEAR);
            if (!near_view_ok || !in.wheels_still || in.chassis_active)
            {
                if (Gate_Closed_Cmd && !in.gate_settled)
                {
                    Clear_Cargo();
                    Gate_Closed_Cmd = false;
                    if (State == MISSION_CLOSE_GATE_VERIFY)
                    {
                        Camera_Near_Cmd = false;
                        Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
                    }
                }
            }
            if ((uint32_t)(in.now_ms - Standstill_Gate_Start_Ms) >= 1500U)
            {
                Fault_Stop(in.now_ms);
            }
            out.gate_closed = Gate_Closed_Cmd;
            out.camera_near = Camera_Near_Cmd;
            out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
            return out;
        }
    }

    const bool rear_sensor_clear =
        vision_fresh && !rear_clear_lost_event && ((Latest_Vision.flags & VIS_FLAG_REAR_CLEAR) != 0U);
    const bool opponent_alert =
        vision_fresh && (opponent_alert_event ||
                         ((Latest_Vision.flags & (VIS_FLAG_OPPONENT_NEAR | VIS_FLAG_OPPONENT_ZONE_NEAR)) != 0U));

    // Update proven rear swept corridor and cumulative progress watchdog during active competition.
    if (is_competition_active)
    {
        const float fwd_d = std::isfinite(in.forward_delta_m) ? in.forward_delta_m : 0.0f;
        const float yaw_d = std::isfinite(in.yaw_delta_rad) ? in.yaw_delta_rad : 0.0f;

        if (!vision_fresh || opponent_alert || in.chassis_stalled)
        {
            Proven_Rear_Clear_M = 0.0f;
            Proven_Rear_Yaw_Accum_Rad = 0.0f;
        }
        else
        {
            if (Proven_Rear_Clear_M > 0.0f || fwd_d > 0.0f)
            {
                Proven_Rear_Yaw_Accum_Rad += std::fabs(yaw_d);
            }
            if (Proven_Rear_Yaw_Accum_Rad >= Proven_Corridor_Max_Yaw_Rad)
            {
                // Any cumulative heading change >= ~5.7 deg invalidates the previous straight corridor.
                Proven_Rear_Clear_M = 0.0f;
                Proven_Rear_Yaw_Accum_Rad = 0.0f;
            }
            else if (fwd_d > 0.0f)
            {
                if (Proven_Rear_Clear_M == 0.0f)
                {
                    Proven_Rear_Yaw_Accum_Rad = std::fabs(yaw_d);
                }
                Proven_Rear_Clear_M = std::min(Config.max_proven_reverse_m, Proven_Rear_Clear_M + fwd_d);
                Last_Forward_Clear_Ms = in.now_ms;
            }
            else if (fwd_d < 0.0f)
            {
                Proven_Rear_Clear_M = std::max(0.0f, Proven_Rear_Clear_M + fwd_d);
                if (Proven_Rear_Clear_M == 0.0f)
                {
                    Proven_Rear_Yaw_Accum_Rad = 0.0f;
                }
            }
            else if (Proven_Rear_Clear_M > 0.0f &&
                     (uint32_t)(in.now_ms - Last_Forward_Clear_Ms) >= Proven_Corridor_Expiry_Ms)
            {
                Proven_Rear_Clear_M = 0.0f;
                Proven_Rear_Yaw_Accum_Rad = 0.0f;
            }
        }

        if (vision_fresh && !in.chassis_stalled && State != MISSION_ESCAPE_RECOVERY)
        {
            Progress_Dist_Accum_M += std::fabs(fwd_d);
            Progress_Yaw_Accum_Rad += std::fabs(yaw_d);
            if (Progress_Dist_Accum_M >= 0.08f || Progress_Yaw_Accum_Rad >= 0.25f)
            {
                Record_Progress(in.now_ms, false);
            }
        }

        // Unified vision freshness interlock across ALL active competition states:
        // never continue blind open-loop chassis motion or blind gate closure on stale/faulted vision.
        if (!vision_fresh)
        {
            if (!Vision_Outage_Active)
            {
                Vision_Outage_Active = true;
                Vision_Outage_Start_Ms = in.now_ms;
            }
            Interrupted_By_Stale_Vision = true;
            Reset_Confirm_Streak();
            if ((uint32_t)(in.now_ms - Vision_Outage_Start_Ms) >= Config.vision_abort_ms)
            {
                Fault_Stop(in.now_ms);
                out.gate_closed = Gate_Closed_Cmd;
                out.camera_near = Camera_Near_Cmd;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                return out;
            }
            // Never keep sweeping the corral arm closed while vision is stale or UART is faulted!
            if (Gate_Closed_Cmd && !in.gate_settled)
            {
                Clear_Cargo();
                Gate_Closed_Cmd = false;
                if (State == MISSION_CLOSE_GATE_VERIFY)
                {
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
                }
            }
            const bool in_active_reverse = Is_Active_Reverse_State();
            if (in_active_reverse)
            {
                Engage_Standstill_Gate(in.now_ms, in);
            }
            out.gate_closed = Gate_Closed_Cmd;
            out.camera_near = Camera_Near_Cmd;
            out.drive_action = in_active_reverse ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
            return out;
        }

        Vision_Outage_Active = false;
        if (Interrupted_By_Stale_Vision)
        {
            Interrupted_By_Stale_Vision = false;
            const bool need_standstill = Is_Active_Reverse_State() || in.chassis_active || !in.wheels_still;
            // After pausing an open-loop motion due to stale vision, re-evaluate safely instead of resuming blind,
            // and retain the global standstill interlock until fresh post-stop feedback confirms wheels have stopped.
            if (State == MISSION_BACK_OUT_SEPARATE || State == MISSION_ESCAPE_RECOVERY)
            {
                if (need_standstill)
                {
                    Engage_Standstill_Gate(in.now_ms, in);
                }
                if (Gate_Closed_Cmd)
                {
                    Camera_Near_Cmd = true;
                    Enter_State(MISSION_CLOSE_GATE_VERIFY, in.now_ms);
                }
                else
                {
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
                }
                out.gate_closed = Gate_Closed_Cmd;
                out.camera_near = Camera_Near_Cmd;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                return out;
            }
            if (State == MISSION_DROP_OPEN_AND_PUSH && Sub_Phase == 2U)
            {
                if (need_standstill)
                {
                    Engage_Standstill_Gate(in.now_ms, in);
                }
                // Verify in place after interrupted push without blind reversing.
                Enter_State(MISSION_DROP_BACKOUT_VERIFY, in.now_ms);
                Sub_Phase = 2U;
                Standstill_Abrupt_Stop = true;
                out.gate_closed = Gate_Closed_Cmd;
                out.camera_near = Camera_Near_Cmd;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                return out;
            }
            if (State == MISSION_DROP_BACKOUT_VERIFY && (Sub_Phase == 0U || Sub_Phase == 1U || need_standstill))
            {
                if (need_standstill)
                {
                    Engage_Standstill_Gate(in.now_ms, in);
                }
                Sub_Phase = 2U;
                State_Enter_Ms = in.now_ms;
                Standstill_Abrupt_Stop = true;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                return out;
            }
        }

        // Only trigger escape on actual motor stall during forward motion; ignore visual slip and false opponent alerts.
        const bool forward_motion_state =
            State == MISSION_LAUNCH_CROSS_BUMPS || State == MISSION_SEARCH_TARGET ||
            State == MISSION_APPROACH_TARGET || State == MISSION_FIND_HOME ||
            State == MISSION_APPROACH_HOME || State == MISSION_DROP_OPEN_AND_PUSH;
        if (forward_motion_state && in.chassis_stalled)
        {
            const float rev_m = Available_Reverse_M(
                vision_fresh, rear_sensor_clear, opponent_alert, std::fabs(Config.escape_backout_m));
            Start_Escape(in, rev_m, out);
            out.gate_closed = Gate_Closed_Cmd;
            out.camera_near = Camera_Near_Cmd;
            return out;
        }
    }

    switch (State)
    {
    case MISSION_PRE_MATCH:
        out.drive_action = DRIVE_ACTION_IDLE;
        if (Run_Mode != RESCUE_MODE_BENCH_STRAIGHT)
        {
            Gate_Closed_Cmd = false;
            Camera_Near_Cmd = false;
            const uint8_t vis_pre_match_gen = static_cast<uint8_t>(
                (Latest_Vision.flags & VIS_FLAG_PRE_MATCH_GEN_MASK) >> VIS_FLAG_PRE_MATCH_GEN_SHIFT);
            if (Pre_Match_Wait_Servo_Apply)
            {
                // This tick's settled bits still belong to the previous (bench) servo targets;
                // command open/FAR first and require settled observation + post-settle capture ack.
                Pre_Match_Wait_Servo_Apply = false;
                Pre_Match_Settled_Latched = false;
                Pre_Match_Need_Post_Settle_Far = true;
                Pre_Match_Settle_Gen = 0U;
                Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
            }
            else if (!in.gate_settled || !in.camera_settled)
            {
                Pre_Match_Settled_Latched = false;
                Pre_Match_Need_Post_Settle_Far = true;
                Pre_Match_Settle_Gen = 0U;
                Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
            }
            else if (!Pre_Match_Settled_Latched)
            {
                // First tick observing BOTH open and FAR targets settled: advance the 2-bit non-zero
                // settle generation (1..3), fence any buffered/partial UART RX bytes, and refuse launch
                // on this boundary tick when waiting for post-settle vision so only a genuinely new FAR
                // frame acknowledging this transition's generation can authorize launch.
                Pre_Match_Settled_Latched = true;
                Pre_Match_Last_Gen = static_cast<uint8_t>((Pre_Match_Last_Gen % 3U) + 1U);
                Pre_Match_Settle_Gen = Pre_Match_Last_Gen;
                if (Pre_Match_Need_Post_Settle_Far || !vision_fresh)
                {
                    Pre_Match_Need_Post_Settle_Far = true;
                    Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
                    Pre_Match_Rx_Fence_Pending = true;
                }
            }
            else if (!vision_fresh)
            {
                Pre_Match_Need_Post_Settle_Far = true;
                Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
            }
            else if (Pre_Match_Need_Post_Settle_Far &&
                     Latest_Vision.camera_view == CAMERA_VIEW_FAR &&
                     Vision_Accept_Counter != Pre_Match_Settle_Accept_Id &&
                     Pre_Match_Settle_Gen != 0U &&
                     vis_pre_match_gen == Pre_Match_Settle_Gen)
            {
                Pre_Match_Need_Post_Settle_Far = false;
            }
        }
        else
        {
            Pre_Match_Settle_Gen = 0U;
            Pre_Match_Settled_Latched = false;
        }
        if (in.button_pressed && in.can_launch)
        {
            if (Run_Mode == RESCUE_MODE_BENCH_STRAIGHT)
            {
                Enter_State(MISSION_BENCH_STRAIGHT, in.now_ms);
                out.drive_action = DRIVE_ACTION_BENCH_STRAIGHT;
            }
            else if ((Team == RESCUE_TEAM_RED || Team == RESCUE_TEAM_BLUE) &&
                     vision_fresh &&
                     !Gate_Closed_Cmd && !Camera_Near_Cmd &&
                     in.gate_settled && in.camera_settled)
            {
                Config_Locked = true;
                Match_Start_Ms = in.now_ms;
                Vision_Outage_Active = false;
                Interrupted_By_Stale_Vision = false;
                Proven_Rear_Clear_M = 0.0f;
                Proven_Rear_Yaw_Accum_Rad = 0.0f;
                Last_Forward_Clear_Ms = in.now_ms;
                Record_Progress(in.now_ms, true);
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_LAUNCH_CROSS_BUMPS, in.now_ms);
                out.gate_closed = Gate_Closed_Cmd;
                out.camera_near = Camera_Near_Cmd;
                out.drive_action = DRIVE_ACTION_START_DISTANCE;
                out.distance_m = Config.bump_cross_distance_m;
                out.speed_mps = Config.bump_cross_speed_mps;
                out.motion_timeout_ms = 10000U;
            }
            else
            {
                // Refuse blind competition launch if team not selected, MaixCAM offline, or servos/FAR view not settled.
                out.launch_rejected_cue = true;
            }
        }
        break;

    case MISSION_BENCH_STRAIGHT:
        out.drive_action = DRIVE_ACTION_BENCH_STRAIGHT;
        if (!in.chassis_active && (uint32_t)(in.now_ms - State_Enter_Ms) > 20U)
        {
            Enter_State(MISSION_PRE_MATCH, in.now_ms);
            out.drive_action = DRIVE_ACTION_IDLE;
        }
        break;

    case MISSION_LAUNCH_CROSS_BUMPS:
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        if (in.chassis_motion_done)
        {
            Record_Progress(in.now_ms, true);
            Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
        }
        else if (in.chassis_motion_aborted || (!in.chassis_active && (uint32_t)(in.now_ms - State_Enter_Ms) > 20U))
        {
            Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
        }
        else
        {
            out.drive_action = DRIVE_ACTION_KEEP;
        }
        break;

    case MISSION_SEARCH_TARGET:
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        if (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
        {
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
            break;
        }
        if ((Latest_Vision.flags & VIS_FLAG_TARGET_VALID) != 0U &&
            Is_Target_Eligible(Latest_Vision.target_type))
        {
            const float err_rad =
                Config.target_yaw_sign * static_cast<float>(Latest_Vision.target_err_x_mrad) * Millirad_To_Rad;
            Last_Target_Seen_Ms = in.now_ms;
            Last_Target_Err_Rad = err_rad;
            Has_Last_Target_Err = true;
            Enter_State(MISSION_APPROACH_TARGET, in.now_ms);
            // 发现目标立即按误差方向平滑施加居中角速度（从死区外连续线性起步，防过冲摇摆）。
            float omega = 0.0f;
            const float abs_err = std::fabs(err_rad);
            if (abs_err > Config.align_deadband_rad)
            {
                const float raw_mag =
                    Config.align_min_omega_rad_s + Config.align_kp_omega * (abs_err - Config.align_deadband_rad);
                const float mag = std::min(raw_mag, Config.align_max_omega_rad_s);
                omega = (err_rad >= 0.0f) ? mag : -mag;
            }
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = 0.0f;
            out.angular_rad_s = omega;
        }
        else
        {
            // 若刚刚追丢目标，优先朝目标最后消失的一侧转回寻找；否则按队别默认方向慢速巡扫。
            float search_omega = (Team == RESCUE_TEAM_BLUE) ? -Config.search_omega_rad_s : Config.search_omega_rad_s;
            if (Has_Last_Target_Err && std::fabs(Last_Target_Err_Rad) > Config.align_deadband_rad)
            {
                search_omega = (Last_Target_Err_Rad >= 0.0f) ? Config.search_omega_rad_s : -Config.search_omega_rad_s;
            }
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = 0.0f;
            out.angular_rad_s = search_omega;
        }
        break;

    case MISSION_APPROACH_TARGET:
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        if (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
        {
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
            break;
        }
        if ((Latest_Vision.flags & VIS_FLAG_TARGET_VALID) == 0U ||
            !Is_Target_Eligible(Latest_Vision.target_type))
        {
            // 允许短暂丢帧保持锁定（target_lost_hold_ms 内先稳停等待下一帧，不盲转超调）。
            if (Has_Last_Target_Err && (uint32_t)(in.now_ms - Last_Target_Seen_Ms) < Config.target_lost_hold_ms)
            {
                out.drive_action = DRIVE_ACTION_VELOCITY;
                out.linear_mps = 0.0f;
                out.angular_rad_s = 0.0f;
            }
            else
            {
                Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            break;
        }
        {
            const float err_rad =
                Config.target_yaw_sign * static_cast<float>(Latest_Vision.target_err_x_mrad) * Millirad_To_Rad;
            const float abs_err = std::fabs(err_rad);
            Last_Target_Seen_Ms = in.now_ms;
            Last_Target_Err_Rad = err_rad;
            Has_Last_Target_Err = true;

            // 每收到新的一帧视觉数据，根据 target_dist_mm 反算物块在画面中的垂直位置 bottom_y，
            // 平滑调节俯仰舵机在 [pitch_track_min_us, pitch_track_max_us] (1150..1550 us) 内上下追踪。
            if (Latest_Vision.target_dist_mm > 0U && Vision_Accept_Counter != Last_Pitch_Track_Accept_Id)
            {
                Last_Pitch_Track_Accept_Id = Vision_Accept_Counter;
                const float bottom_y = 40.0f + 30000.0f / static_cast<float>(Latest_Vision.target_dist_mm);
                const float err_y = Config.pitch_track_sign * (Config.pitch_target_bottom_y - bottom_y);
                const float abs_err_y = std::fabs(err_y);
                if (abs_err_y > Config.pitch_deadband_px)
                {
                    const float step_us = std::clamp(
                        Config.pitch_kp_us_per_px * (abs_err_y - Config.pitch_deadband_px),
                        1.0f, Config.pitch_max_step_us);
                    Pitch_Track_Us += (err_y >= 0.0f) ? step_us : -step_us;
                    Pitch_Track_Us = std::clamp(
                        Pitch_Track_Us,
                        static_cast<float>(Config.pitch_track_min_us),
                        static_cast<float>(Config.pitch_track_max_us));
                    Pitch_Track_Target_Us = static_cast<uint16_t>(std::lround(Pitch_Track_Us));
                }
            }

            // 只有俯仰已经追低到下限附近（<= 1165 us）且物块贴近画面底边（<= 175 mm）并水平居中，
            // 先开杆补走一段进框距离，再停稳放杆并低头确认。
            const bool pitch_at_low_limit =
                Pitch_Track_Target_Us <= static_cast<uint16_t>(Config.pitch_track_min_us + 15U);
            if (pitch_at_low_limit &&
                Latest_Vision.target_dist_mm > 0U && Latest_Vision.target_dist_mm <= Config.target_capture_dist_mm &&
                abs_err <= Config.approach_forward_err_rad)
            {
                Has_Last_Target_Err = false;
                Enter_State(MISSION_INSPECT_CORRAL, in.now_ms);
                if (Config.capture_creep_distance_m > 0.01f)
                {
                    Sub_Phase = 0U;
                    Gate_Closed_Cmd = false;
                    Camera_Near_Cmd = false;
                    out.drive_action = DRIVE_ACTION_START_DISTANCE;
                    out.distance_m = Config.capture_creep_distance_m;
                    out.speed_mps = Config.capture_creep_speed_mps;
                    out.motion_timeout_ms = 2500U;
                }
                else
                {
                    Sub_Phase = 1U;
                    Gate_Closed_Cmd = true;
                    Camera_Near_Cmd = true;
                    out.drive_action = DRIVE_ACTION_SOFT_STOP;
                }
                break;
            }

            // 动态居中视觉伺服（平滑连续增益，消除死区边界阶跃过冲）：
            // 1. ±4° 死区内不转向；超出死区后角速度从 0.05 rad/s 平滑线性增大，靠近中心自动减速停稳；
            // 2. 进入中央 ±10° 后边平稳微调边前进。
            float omega = 0.0f;
            if (abs_err > Config.align_deadband_rad)
            {
                const float raw_mag =
                    Config.align_min_omega_rad_s + Config.align_kp_omega * (abs_err - Config.align_deadband_rad);
                const float mag = std::min(raw_mag, Config.align_max_omega_rad_s);
                omega = (err_rad >= 0.0f) ? mag : -mag;
            }
            float linear = 0.0f;
            if (abs_err <= Config.approach_forward_err_rad)
            {
                const float align_scale =
                    std::clamp(1.0f - abs_err / std::max(0.01f, Config.approach_forward_err_rad), 0.0f, 1.0f);
                linear = Config.approach_min_speed_mps +
                         align_scale * (Config.approach_max_speed_mps - Config.approach_min_speed_mps);
            }
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = linear;
            out.angular_rad_s = omega;
        }
        break;

    case MISSION_INSPECT_CORRAL:
        if (Sub_Phase == 0U)
        {
            // 开杆最后补走一小段，把物块彻底吞进围框后再放平前杆。
            Gate_Closed_Cmd = false;
            Camera_Near_Cmd = false;
            if (in.chassis_motion_done || in.chassis_motion_aborted ||
                (!in.chassis_active && (uint32_t)(in.now_ms - State_Enter_Ms) > 20U) ||
                (uint32_t)(in.now_ms - State_Enter_Ms) >= 2500U)
            {
                Sub_Phase = 1U;
                State_Enter_Ms = in.now_ms;
                Reset_Confirm_Streak();
                Gate_Closed_Cmd = true;
                Camera_Near_Cmd = true;
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            else
            {
                out.drive_action = DRIVE_ACTION_KEEP;
            }
            break;
        }
        Gate_Closed_Cmd = true;
        Camera_Near_Cmd = true;
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
        if (in.chassis_active || !in.wheels_still || !in.gate_settled || !in.camera_settled)
        {
            Reset_Confirm_Streak();
            break;
        }
        if ((uint32_t)(in.now_ms - State_Enter_Ms) >= Config.inspect_timeout_ms)
        {
            Gate_Closed_Cmd = false;
            Camera_Near_Cmd = false;
            Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
            break;
        }
        if (near_hazard_event)
        {
            Gate_Closed_Cmd = false;
            Camera_Near_Cmd = false;
            Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
            break;
        }
        if (non_near_view_event || Latest_Vision.camera_view != CAMERA_VIEW_NEAR)
        {
            Reset_Confirm_Streak();
            break;
        }
        if (Vision_Accept_Counter == Confirm_Boundary_Accept_Id)
        {
            break;
        }
        Confirm_Boundary_Accept_Id = Vision_Accept_Counter;
        {
            const Enum_Corral_Verdict verdict = Validate_Corral(Latest_Vision);
            if (verdict == CORRAL_VALID_MATERIALS || verdict == CORRAL_VALID_CASUALTY)
            {
                if (near_non_valid_corral_event)
                {
                    Confirm_Count = 0U;
                }
                if (++Confirm_Count >= Config.confirm_frames_required)
                {
                    Cargo_Is_Casualty = (verdict == CORRAL_VALID_CASUALTY);
                    Cargo_Green = Latest_Vision.corral_green_cnt;
                    Cargo_Black = Latest_Vision.corral_black_cnt;
                    Cargo_Orange = Latest_Vision.corral_orange_cnt;
                    if (!Cargo_Already_Confirmed)
                    {
                        Cargo_Already_Confirmed = true;
                        Record_Progress(in.now_ms, true);
                    }
                    // 前杆已放平锁货，直接抬头平视进入寻找安全区。
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_FIND_HOME, in.now_ms);
                }
            }
            else if (verdict == CORRAL_ILLEGAL_HAZARD_OR_EXCESS)
            {
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
            }
            else
            {
                Confirm_Count = 0U;
            }
        }
        break;

    case MISSION_BACK_OUT_SEPARATE:
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        if (Sub_Phase == 0U)
        {
            if (in.chassis_active || !in.wheels_still)
            {
                if ((uint32_t)(in.now_ms - State_Enter_Ms) >= 1500U)
                {
                    Fault_Stop(in.now_ms);
                }
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                break;
            }
            const float rev_m = Available_Reverse_M(
                vision_fresh, rear_sensor_clear, opponent_alert, std::fabs(Config.separate_backout_m));
            if (rev_m >= Config.min_proven_reverse_m)
            {
                Sub_Phase = 1U;
                State_Enter_Ms = in.now_ms;
                out.drive_action = DRIVE_ACTION_START_DISTANCE;
                out.distance_m = -rev_m;
                out.speed_mps = Config.drop_backout_speed_mps;
                out.motion_timeout_ms = 4000U;
            }
            else
            {
                Sub_Phase = 3U;
                State_Enter_Ms = in.now_ms;
                out.drive_action = DRIVE_ACTION_START_TURN;
                out.delta_yaw_rad = Escape_Sign * Config.separate_turn_rad;
                out.angular_rad_s = Config.align_max_omega_rad_s;
                out.motion_timeout_ms = 4000U;
                Escape_Sign = -Escape_Sign;
            }
        }
        else if (Sub_Phase == 1U)
        {
            const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(rear_sensor_clear);
            if (in.chassis_stalled || in.chassis_motion_aborted || reverse_clearance_lost)
            {
                // Cancel reverse immediately (zero torque) and engage global standstill gate before turning.
                Sub_Phase = 2U;
                State_Enter_Ms = in.now_ms;
                Standstill_Abrupt_Stop = true;
                Engage_Standstill_Gate(in.now_ms, in);
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
            }
            else if (in.chassis_motion_done)
            {
                if (!in.use_motor_feedback_seq && !in.chassis_active && in.wheels_still)
                {
                    Reverse_Motion_In_Flight = false;
                    Sub_Phase = 3U;
                    State_Enter_Ms = in.now_ms;
                    out.drive_action = DRIVE_ACTION_START_TURN;
                    out.delta_yaw_rad = Escape_Sign * Config.separate_turn_rad;
                    out.angular_rad_s = Config.align_max_omega_rad_s;
                    out.motion_timeout_ms = 4000U;
                    Escape_Sign = -Escape_Sign;
                }
                else
                {
                    Sub_Phase = 2U;
                    State_Enter_Ms = in.now_ms;
                    Standstill_Abrupt_Stop = false;
                    if (in.use_motor_feedback_seq)
                    {
                        Engage_Standstill_Gate(in.now_ms, in);
                    }
                    out.drive_action = in.use_motor_feedback_seq ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
                }
            }
            else if (!in.chassis_active)
            {
                Start_Escape(in, 0.0f, out);
            }
            else
            {
                out.drive_action = DRIVE_ACTION_KEEP;
            }
        }
        else if (Sub_Phase == 2U)
        {
            const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(rear_sensor_clear);
            if (in.chassis_active || !in.wheels_still)
            {
                if ((uint32_t)(in.now_ms - State_Enter_Ms) >= 1500U)
                {
                    Fault_Stop(in.now_ms);
                    out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                }
                else
                {
                    const bool hard_stop =
                        Standstill_Abrupt_Stop || reverse_clearance_lost || opponent_alert || in.chassis_stalled;
                    out.drive_action = hard_stop ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
                }
            }
            else
            {
                Sub_Phase = 3U;
                State_Enter_Ms = in.now_ms;
                out.drive_action = DRIVE_ACTION_START_TURN;
                out.delta_yaw_rad = Escape_Sign * Config.separate_turn_rad;
                out.angular_rad_s = Config.align_max_omega_rad_s;
                out.motion_timeout_ms = 4000U;
                Escape_Sign = -Escape_Sign;
            }
        }
        else
        {
            if (in.chassis_motion_done)
            {
                Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            else if (in.chassis_stalled || in.chassis_motion_aborted || !in.chassis_active)
            {
                Start_Escape(in, 0.0f, out);
            }
            else
            {
                out.drive_action = DRIVE_ACTION_KEEP;
            }
        }
        break;

    case MISSION_CLOSE_GATE_VERIFY:
        Gate_Closed_Cmd = true;
        Camera_Near_Cmd = true;
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
        if ((uint32_t)(in.now_ms - State_Enter_Ms) >= Config.inspect_timeout_ms)
        {
            Clear_Cargo();
            Gate_Closed_Cmd = false;
            Camera_Near_Cmd = false;
            Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
            break;
        }
        if (near_hazard_event)
        {
            Clear_Cargo();
            Gate_Closed_Cmd = false;
            Camera_Near_Cmd = false;
            Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
            break;
        }
        if (in.chassis_active || !in.wheels_still ||
            non_near_view_event || !in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_NEAR)
        {
            Reset_Confirm_Streak();
            // Require continuous standstill and a settled NEAR view throughout an unsettled gate
            // closure; retract immediately if wheels move or NEAR view is interrupted.
            if (!in.gate_settled)
            {
                Clear_Cargo();
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = true;
                Enter_State(MISSION_INSPECT_CORRAL, in.now_ms);
            }
            break;
        }
        {
            const Enum_Corral_Verdict live_verdict = Validate_Corral(Latest_Vision);
            // Continuously inspect hazards EVEN WHILE gate is still moving, at the settle boundary, or draining!
            if (live_verdict == CORRAL_ILLEGAL_HAZARD_OR_EXCESS)
            {
                Clear_Cargo();
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
                break;
            }
            if (!in.gate_settled)
            {
                Gate_Close_Settled_Latched = false;
                Gate_Close_Settle_Gen = 0U;
                Reset_Confirm_Streak();
                break;
            }
            if (!Gate_Close_Settled_Latched)
            {
                // First tick observing gate closed & settled in THIS close cycle: advance the shared
                // 2-bit non-zero gate generation (1..3) so neither an earlier close cycle nor an
                // open-gate cycle can ever share or reuse this ACK.
                Gate_Close_Settled_Latched = true;
                Gate_Settle_Last_Gen = static_cast<uint8_t>((Gate_Settle_Last_Gen % 3U) + 1U);
                Gate_Close_Settle_Gen = Gate_Settle_Last_Gen;
                Reset_Confirm_Streak();
                break;
            }
            if (Vision_Accept_Counter == Confirm_Boundary_Accept_Id)
            {
                break;
            }
            Confirm_Boundary_Accept_Id = Vision_Accept_Counter;
            // Only count confirmation frames (or declare post-close cargo loss) after MaixCAM echoes
            // THIS close cycle's non-zero generation WITHOUT the open-gate ACK bit set.
            const uint8_t vis_close_gen = static_cast<uint8_t>(
                (Latest_Vision.flags & VIS_FLAG_SETTLE_GEN_MASK) >> VIS_FLAG_SETTLE_GEN_SHIFT);
            const bool open_ack_set = (Latest_Vision.flags & VIS_FLAG_GATE_OPEN_SETTLED_ACK) != 0U;
            if (Gate_Close_Settle_Gen == 0U || vis_close_gen != Gate_Close_Settle_Gen || open_ack_set)
            {
                Reset_Confirm_Streak();
                break;
            }
            if (live_verdict == CORRAL_VALID_MATERIALS || live_verdict == CORRAL_VALID_CASUALTY)
            {
                if (near_non_valid_corral_event)
                {
                    Confirm_Count = 0U;
                }
                if (++Confirm_Count >= Config.confirm_frames_required)
                {
                    Cargo_Is_Casualty = (live_verdict == CORRAL_VALID_CASUALTY);
                    Cargo_Green = Latest_Vision.corral_green_cnt;
                    Cargo_Black = Latest_Vision.corral_black_cnt;
                    Cargo_Orange = Latest_Vision.corral_orange_cnt;
                    // Only count initial pickup as new progress; re-verifying the same cargo after
                    // an escape must NEVER reset the escape budget or progress watchdog!
                    if (!Cargo_Already_Confirmed)
                    {
                        Cargo_Already_Confirmed = true;
                        Record_Progress(in.now_ms, true);
                    }
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_FIND_HOME, in.now_ms);
                }
            }
            else
            {
                // Cargo lost while closing gate: open gate and back out.
                Clear_Cargo();
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
            }
        }
        break;

    case MISSION_FIND_HOME:
        Gate_Closed_Cmd = true;
        Camera_Near_Cmd = false;
        if (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
        {
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
            break;
        }
        if ((Latest_Vision.flags & VIS_FLAG_HOME_VALID) != 0U)
        {
            const float err_rad =
                Config.target_yaw_sign * static_cast<float>(Latest_Vision.home_err_x_mrad) * Millirad_To_Rad;
            Last_Target_Seen_Ms = in.now_ms;
            Last_Target_Err_Rad = err_rad;
            Has_Last_Target_Err = true;
            Enter_State(MISSION_APPROACH_HOME, in.now_ms);
            float omega = 0.0f;
            const float abs_err = std::fabs(err_rad);
            if (abs_err > Config.align_deadband_rad)
            {
                const float raw_mag =
                    Config.align_min_omega_rad_s + Config.align_kp_omega * (abs_err - Config.align_deadband_rad);
                const float mag = std::min(raw_mag, Config.align_max_omega_rad_s);
                omega = (err_rad >= 0.0f) ? mag : -mag;
            }
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = 0.0f;
            out.angular_rad_s = omega;
        }
        else
        {
            float search_omega = Config.search_omega_rad_s;
            if (Has_Last_Target_Err && std::fabs(Last_Target_Err_Rad) > Config.align_deadband_rad)
            {
                search_omega = (Last_Target_Err_Rad >= 0.0f) ? Config.search_omega_rad_s : -Config.search_omega_rad_s;
            }
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = 0.0f;
            out.angular_rad_s = search_omega;
        }
        break;

    case MISSION_APPROACH_HOME:
        Gate_Closed_Cmd = true;
        Camera_Near_Cmd = false;
        if (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
        {
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
            break;
        }
        if ((Latest_Vision.flags & VIS_FLAG_HOME_VALID) == 0U)
        {
            if (Has_Last_Target_Err && (uint32_t)(in.now_ms - Last_Target_Seen_Ms) < Config.target_lost_hold_ms)
            {
                out.drive_action = DRIVE_ACTION_VELOCITY;
                out.linear_mps = 0.0f;
                out.angular_rad_s = 0.0f;
            }
            else
            {
                Enter_State(MISSION_FIND_HOME, in.now_ms);
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            break;
        }
        {
            const float err_rad =
                Config.target_yaw_sign * static_cast<float>(Latest_Vision.home_err_x_mrad) * Millirad_To_Rad;
            const float abs_err = std::fabs(err_rad);
            Last_Target_Seen_Ms = in.now_ms;
            Last_Target_Err_Rad = err_rad;
            Has_Last_Target_Err = true;

            // 只要对准己方安全区目标半区中心（±10°）且到达坡前距离（<= 230 mm），立即进入停稳抬杆推货。
            if (Latest_Vision.home_dist_mm > 0U && Latest_Vision.home_dist_mm <= Config.home_drop_dist_mm &&
                abs_err <= Config.approach_forward_err_rad)
            {
                Has_Last_Target_Err = false;
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_DROP_OPEN_AND_PUSH, in.now_ms);
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
                break;
            }
            float omega = 0.0f;
            if (abs_err > Config.align_deadband_rad)
            {
                const float raw_mag =
                    Config.align_min_omega_rad_s + Config.align_kp_omega * (abs_err - Config.align_deadband_rad);
                const float mag = std::min(raw_mag, Config.align_max_omega_rad_s);
                omega = (err_rad >= 0.0f) ? mag : -mag;
            }
            float linear = 0.0f;
            if (abs_err <= Config.approach_forward_err_rad)
            {
                const float align_scale =
                    std::clamp(1.0f - abs_err / std::max(0.01f, Config.approach_forward_err_rad), 0.0f, 1.0f);
                linear = Config.approach_min_speed_mps +
                         align_scale * (Config.approach_max_speed_mps - Config.approach_min_speed_mps);
            }
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = linear;
            out.angular_rad_s = omega;
        }
        break;

    case MISSION_DROP_OPEN_AND_PUSH:
        // 直接平视抬杆推货入安全区，去掉低头等 baseline/assoc_ramp/half_ok 导致的外部死循环。
        Camera_Near_Cmd = false;
        Gate_Closed_Cmd = false;
        if (Sub_Phase == 0U)
        {
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
            if (!in.chassis_active && in.wheels_still && in.camera_settled && in.gate_settled)
            {
                Sub_Phase = 2U;
                State_Enter_Ms = in.now_ms;
                out.drive_action = DRIVE_ACTION_START_DISTANCE;
                out.distance_m = Config.drop_push_distance_m;
                out.speed_mps = Config.drop_push_speed_mps;
                out.motion_timeout_ms = 5000U;
            }
        }
        else
        {
            if (in.chassis_motion_done || in.chassis_motion_aborted ||
                (!in.chassis_active && (uint32_t)(in.now_ms - State_Enter_Ms) > 20U))
            {
                Enter_State(MISSION_DROP_BACKOUT_VERIFY, in.now_ms);
                Sub_Phase = 0U;
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            else
            {
                out.drive_action = DRIVE_ACTION_KEEP;
            }
        }
        break;

    case MISSION_DROP_BACKOUT_VERIFY:
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        if (Sub_Phase == 0U)
        {
            if (in.chassis_active || !in.wheels_still)
            {
                if ((uint32_t)(in.now_ms - State_Enter_Ms) >= 1500U)
                {
                    Fault_Stop(in.now_ms);
                    out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                }
                else
                {
                    out.drive_action = (opponent_alert || in.chassis_stalled)
                                           ? DRIVE_ACTION_EMERGENCY_STOP
                                           : DRIVE_ACTION_SOFT_STOP;
                }
            }
            else
            {
                const float rev_m = Available_Reverse_M(
                    vision_fresh, rear_sensor_clear, opponent_alert, std::fabs(Config.drop_backout_distance_m));
                if (rev_m >= Config.min_proven_reverse_m)
                {
                    Sub_Phase = 1U;
                    State_Enter_Ms = in.now_ms;
                    out.drive_action = DRIVE_ACTION_START_DISTANCE;
                    out.distance_m = -rev_m;
                    out.speed_mps = Config.drop_backout_speed_mps;
                    out.motion_timeout_ms = 5000U;
                }
                else
                {
                    Sub_Phase = 2U;
                    State_Enter_Ms = in.now_ms;
                    out.drive_action = DRIVE_ACTION_SOFT_STOP;
                }
            }
        }
        else if (Sub_Phase == 1U)
        {
            const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(rear_sensor_clear);
            if (in.chassis_stalled || in.chassis_motion_aborted || reverse_clearance_lost)
            {
                // Immediate zero-torque stop on abrupt clearance loss + global standstill gate.
                Sub_Phase = 2U;
                State_Enter_Ms = in.now_ms;
                Standstill_Abrupt_Stop = true;
                Reset_Confirm_Streak();
                Engage_Standstill_Gate(in.now_ms, in);
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
            }
            else if (in.chassis_motion_done || !in.chassis_active)
            {
                Sub_Phase = 2U;
                State_Enter_Ms = in.now_ms;
                Standstill_Abrupt_Stop = false;
                Reset_Confirm_Streak();
                if (in.use_motor_feedback_seq)
                {
                    Engage_Standstill_Gate(in.now_ms, in);
                }
                out.drive_action = in.use_motor_feedback_seq ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
            }
            else
            {
                out.drive_action = DRIVE_ACTION_KEEP;
            }
        }
        else
        {
            const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(rear_sensor_clear);
            const bool hard_stop =
                Standstill_Abrupt_Stop || reverse_clearance_lost || opponent_alert || in.chassis_stalled;
            if (in.chassis_active || !in.wheels_still)
            {
                if ((uint32_t)(in.now_ms - State_Enter_Ms) >= 1500U)
                {
                    Fault_Stop(in.now_ms);
                    out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                }
                else
                {
                    out.drive_action = hard_stop ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
                }
                break;
            }
            // 开杆平视倒车完成，计入已送达并开启下一趟搜索。
            if (!First_Green_Unlocked && !Cargo_Is_Casualty &&
                Cargo_Green == 1U && Cargo_Black == 0U && Cargo_Orange == 0U)
            {
                First_Green_Unlocked = true;
            }
            Delivered_Green = static_cast<uint8_t>(Delivered_Green + Cargo_Green);
            Delivered_Black = static_cast<uint8_t>(Delivered_Black + Cargo_Black);
            Delivered_Orange = static_cast<uint8_t>(Delivered_Orange + Cargo_Orange);
            Clear_Cargo();
            Record_Progress(in.now_ms, true);
            Camera_Near_Cmd = false;
            Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
        }
        break;

    case MISSION_ESCAPE_RECOVERY:
        if (Sub_Phase == 3U)
        {
            if (in.chassis_active || !in.wheels_still)
            {
                if ((uint32_t)(in.now_ms - State_Enter_Ms) >= 1500U)
                {
                    Fault_Stop(in.now_ms);
                    out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                }
                else
                {
                    out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                }
            }
            else
            {
                const float rev_m = Available_Reverse_M(
                    vision_fresh, rear_sensor_clear, opponent_alert, Pending_Escape_Reverse_M);
                if (rev_m >= Config.min_proven_reverse_m)
                {
                    Sub_Phase = 0U;
                    State_Enter_Ms = in.now_ms;
                    out.drive_action = DRIVE_ACTION_START_DISTANCE;
                    out.distance_m = -rev_m;
                    out.speed_mps = Config.drop_backout_speed_mps;
                    out.motion_timeout_ms = 3500U;
                }
                else
                {
                    Sub_Phase = 2U;
                    State_Enter_Ms = in.now_ms;
                    out.drive_action = DRIVE_ACTION_START_TURN;
                    out.delta_yaw_rad = Escape_Sign * Config.escape_turn_rad;
                    out.angular_rad_s = Config.align_max_omega_rad_s;
                    out.motion_timeout_ms = 4000U;
                    Escape_Sign = -Escape_Sign;
                }
            }
        }
        else if (Sub_Phase == 0U)
        {
            const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(rear_sensor_clear);
            if (opponent_alert || in.chassis_stalled || in.chassis_motion_aborted || reverse_clearance_lost)
            {
                // Cancel reverse immediately and engage global standstill gate before turning.
                Sub_Phase = 1U;
                State_Enter_Ms = in.now_ms;
                Standstill_Abrupt_Stop = true;
                Engage_Standstill_Gate(in.now_ms, in);
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
            }
            else if (in.chassis_motion_done || !in.chassis_active)
            {
                if (!in.use_motor_feedback_seq && !in.chassis_active && in.wheels_still)
                {
                    Reverse_Motion_In_Flight = false;
                    Sub_Phase = 2U;
                    State_Enter_Ms = in.now_ms;
                    out.drive_action = DRIVE_ACTION_START_TURN;
                    out.delta_yaw_rad = Escape_Sign * Config.escape_turn_rad;
                    out.angular_rad_s = Config.align_max_omega_rad_s;
                    out.motion_timeout_ms = 4000U;
                    Escape_Sign = -Escape_Sign;
                }
                else
                {
                    Sub_Phase = 1U;
                    State_Enter_Ms = in.now_ms;
                    Standstill_Abrupt_Stop = false;
                    if (in.use_motor_feedback_seq)
                    {
                        Engage_Standstill_Gate(in.now_ms, in);
                    }
                    out.drive_action = in.use_motor_feedback_seq ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
                }
            }
            else
            {
                out.drive_action = DRIVE_ACTION_KEEP;
            }
        }
        else if (Sub_Phase == 1U)
        {
            const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(rear_sensor_clear);
            if (in.chassis_active || !in.wheels_still)
            {
                if ((uint32_t)(in.now_ms - State_Enter_Ms) >= 1500U)
                {
                    Fault_Stop(in.now_ms);
                    out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                }
                else
                {
                    const bool hard_stop =
                        Standstill_Abrupt_Stop || reverse_clearance_lost || opponent_alert || in.chassis_stalled;
                    out.drive_action = hard_stop ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
                }
            }
            else
            {
                Sub_Phase = 2U;
                State_Enter_Ms = in.now_ms;
                out.drive_action = DRIVE_ACTION_START_TURN;
                out.delta_yaw_rad = Escape_Sign * Config.escape_turn_rad;
                out.angular_rad_s = Config.align_max_omega_rad_s;
                out.motion_timeout_ms = 4000U;
                Escape_Sign = -Escape_Sign;
            }
        }
        else
        {
            if (in.chassis_motion_done)
            {
                if (Gate_Closed_Cmd)
                {
                    Camera_Near_Cmd = true;
                    Enter_State(MISSION_CLOSE_GATE_VERIFY, in.now_ms);
                }
                else
                {
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
                }
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            else if (in.chassis_stalled || in.chassis_motion_aborted || !in.chassis_active)
            {
                // Turn failed/stalled/timed out: consume escape budget rather than treating as success.
                Start_Escape(in, 0.0f, out);
            }
            else
            {
                out.drive_action = DRIVE_ACTION_KEEP;
            }
        }
        break;

    case MISSION_MATCH_FINISHED:
    case MISSION_FAULT_STOP:
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        out.drive_action = DRIVE_ACTION_IDLE;
        // 停稳且硬件正常时，再按一次 PA15 即可回到待机重新发车，无需每次按复位键。
        if (in.button_pressed && in.hardware_ready && in.wheels_still && !in.chassis_active)
        {
            Config_Locked = false;
            First_Green_Unlocked = false;
            Delivered_Green = 0U;
            Delivered_Black = 0U;
            Delivered_Orange = 0U;
            Consecutive_Escapes = 0U;
            Match_Start_Ms = 0U;
            Match_Final_Elapsed_Ms = 0U;
            Vision_Outage_Active = false;
            Interrupted_By_Stale_Vision = false;
            Clear_Cargo();
            Pre_Match_Wait_Servo_Apply = true;
            Enter_State(MISSION_PRE_MATCH, in.now_ms);
        }
        break;

    default:
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        out.drive_action = DRIVE_ACTION_IDLE;
        break;
    }

    if (out.drive_action == DRIVE_ACTION_START_DISTANCE && out.distance_m < 0.0f)
    {
        Reverse_Motion_In_Flight = true;
    }
    out.gate_closed = Gate_Closed_Cmd;
    out.camera_near = Camera_Near_Cmd;
    out.pitch_track_active = Pitch_Track_Active;
    out.pitch_track_us = Pitch_Track_Target_Us;
    return out;
}
