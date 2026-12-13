#pragma once
#include <stdint.h>

// GDZ proprietary CAN V3.10b2. SI values refer to the motor shaft.
// Transport callback matches the existing SRT CAN code; return 0 on success.
using SRT_GDZ_CanSend = int (*)(uint16_t can_id, uint8_t len, uint8_t* data, bool rtr);

enum class SRT_GDZ_Result : int {
    success = 0, not_this_node = -1, invalid_data_length = 1,
    invalid_frame = 2, input_out_of_range = 3, transmit_failed = 4,
    not_configured = 5, unsupported_operation = 6
};

struct SRT_GDZ_Values {
    float position_rad = 0.0f;         // Multi-turn position when available
    float single_turn_rad = 0.0f;
    float velocity_rad_s = 0.0f;
    float iq_amp = 0.0f;
    float temperature_c = 0.0f;
    float bus_voltage_v = 0.0f;
    float bus_current_a = 0.0f;
    float torque_constant_nm_a = 0.0f;
    uint8_t fault_code = 0;
    uint8_t operating_mode = 0;
    bool has_position = false;
    bool has_single_turn_position = false;
    bool has_velocity = false;
    bool has_current = false;
    bool has_temperature = false;
    bool has_status = false;
    bool has_torque_constant = false;
};

class SRT_CAN_GIMs_GDZ {
public:
    // Device address 1..254. Sends on 0x100 | address; receives on address.
    SRT_CAN_GIMs_GDZ(SRT_GDZ_CanSend send_func, uint8_t dev_addr);
    void begin(); // Reset cached feedback only; TWAI is owned by the application.
    SRT_GDZ_Result process_msg(uint16_t can_id, uint8_t len, const uint8_t* data);

    SRT_GDZ_Result set_ip_pos(float position_rad);        // 0xC2 absolute
    SRT_GDZ_Result set_relative_pos(float delta_rad);     // 0xC3 relative
    SRT_GDZ_Result set_ip_vel(float velocity_rad_s);      // 0xC1
    SRT_GDZ_Result set_ip_torq(float torque_nm);          // 0xC0; requires 0xB0 feedback
    SRT_GDZ_Result set_traj_accel_limits(float accel_rad_s2, float decel_rad_s2); // 0xD0/0xD1
    SRT_GDZ_Result set_traj_pos(float position_rad);      // 0xDA absolute
    SRT_GDZ_Result set_speed_accel(float accel_rad_s2);   // 0xB5

    // Driver-side limits. These settings are volatile (reset after power loss).
    SRT_GDZ_Result set_max_position_velocity(float rad_s); // 0xB2
    SRT_GDZ_Result set_max_q_current(float amp);           // 0xB3
    SRT_GDZ_Result set_traj_limits(float velocity_rad_s, float accel_rad_s2,
                                   float decel_rad_s2);    // 0xB2, D0, D1
    // Software stop latch: CAN velocity-zero request, NOT a safety-rated E-stop.
    SRT_GDZ_Result rapid_stop();
    void reset_stop_latch(); // Call only after external safety conditions are checked.
    bool is_stop_latched() const;


    SRT_GDZ_Result req_position();       // 0xA3
    SRT_GDZ_Result req_velocity();       // 0xA2
    SRT_GDZ_Result req_current();        // 0xA1
    SRT_GDZ_Result req_telemetry();      // 0xA4
    SRT_GDZ_Result req_status();         // 0xAE
    SRT_GDZ_Result req_torque_constant();// 0xB0
    SRT_GDZ_Result clear_errors();       // 0xAF
    SRT_GDZ_Result disable_output();     // 0xCF, free/uncontrolled state
    SRT_GDZ_Result stop();               // Intentionally unsupported pending stop policy

    uint8_t node_id() const;
    const SRT_GDZ_Values& last_mtr_values() const;

private:
    SRT_GDZ_Result send_command(uint8_t command);
    SRT_GDZ_Result send_i32(uint8_t command, int32_t value);
    SRT_GDZ_Result send_u32(uint8_t command, uint32_t value);
    SRT_GDZ_Result send_frame(uint8_t len, uint8_t* data);
    SRT_GDZ_CanSend can_send_msg_;
    uint8_t dev_addr_;
    SRT_GDZ_Values values_;
    bool stop_latched_ = false;
};
