#include "SRT_CAN_GIMs_GDZ.h"
#include <cmath>
#include <cstring>
#include <limits>

namespace {
constexpr double kTwoPi = 6.2831853071795864769;
constexpr double kCountsPerTurn = 16384.0;
constexpr double kRadPerSecToRpm = 60.0 / kTwoPi;

uint16_t read_u16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}
uint32_t read_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
int16_t read_i16(const uint8_t* p) { const uint16_t x = read_u16(p); return x <= INT16_MAX ? static_cast<int16_t>(x) : static_cast<int16_t>(static_cast<int32_t>(x) - 65536); }
int32_t read_i32(const uint8_t* p) { const uint32_t x = read_u32(p); return x <= INT32_MAX ? static_cast<int32_t>(x) : static_cast<int32_t>(static_cast<int64_t>(x) - 4294967296LL); }
void write_u32(uint8_t* p, uint32_t x) {
    for (unsigned i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>(x >> (8 * i));
}
// Validate BEFORE rounding to avoid overflow or undefined float-to-integer casts.
bool to_i32(double input, int32_t& output) {
    if (!std::isfinite(input) || input <= static_cast<double>(INT32_MIN) - 0.5 ||
        input >= static_cast<double>(INT32_MAX) + 0.5) return false;
    output = static_cast<int32_t>(std::round(input)); return true;
}
bool to_u32(double input, uint32_t& output) {
    if (!std::isfinite(input) || input < 0.0 || input >= static_cast<double>(UINT32_MAX) + 0.5) return false;
    output = static_cast<uint32_t>(std::round(input)); return true;
}
}

SRT_CAN_GIMs_GDZ::SRT_CAN_GIMs_GDZ(SRT_GDZ_CanSend send_func, uint8_t dev_addr)
    : can_send_msg_(send_func), dev_addr_(dev_addr) {}

void SRT_CAN_GIMs_GDZ::begin() { values_ = SRT_GDZ_Values{}; }
uint8_t SRT_CAN_GIMs_GDZ::node_id() const { return dev_addr_; }
const SRT_GDZ_Values& SRT_CAN_GIMs_GDZ::last_mtr_values() const { return values_; }

SRT_GDZ_Result SRT_CAN_GIMs_GDZ::send_frame(uint8_t len, uint8_t* data) {
    if (!can_send_msg_ || dev_addr_ == 0 || dev_addr_ == 255) return SRT_GDZ_Result::not_configured;
    if (!data || len == 0 || len > 8) return SRT_GDZ_Result::invalid_data_length;
    return can_send_msg_(static_cast<uint16_t>(0x100u | dev_addr_), len, data, false) == 0
        ? SRT_GDZ_Result::success : SRT_GDZ_Result::transmit_failed;
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::send_command(uint8_t command) {
    uint8_t frame[] = {command}; return send_frame(1, frame);
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::send_u32(uint8_t command, uint32_t value) {
    uint8_t frame[5] = {command, 0, 0, 0, 0}; write_u32(frame + 1, value); return send_frame(5, frame);
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::send_i32(uint8_t command, int32_t value) {
    return send_u32(command, static_cast<uint32_t>(value));
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::set_ip_pos(float rad) {
    if (stop_latched_) return SRT_GDZ_Result::unsupported_operation;
    int32_t x; if (!to_i32(static_cast<double>(rad) * kCountsPerTurn / kTwoPi, x)) return SRT_GDZ_Result::input_out_of_range;
    return send_i32(0xC2, x);
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::set_relative_pos(float rad) {
    if (stop_latched_) return SRT_GDZ_Result::unsupported_operation;
    int32_t x; if (!to_i32(static_cast<double>(rad) * kCountsPerTurn / kTwoPi, x)) return SRT_GDZ_Result::input_out_of_range;
    return send_i32(0xC3, x);
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::set_ip_vel(float rad_s) {
    if (stop_latched_) return SRT_GDZ_Result::unsupported_operation;
    int32_t x; if (!to_i32(static_cast<double>(rad_s) * kRadPerSecToRpm * 100.0, x)) return SRT_GDZ_Result::input_out_of_range;
    return send_i32(0xC1, x);
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::set_ip_torq(float nm) {
    if (stop_latched_) return SRT_GDZ_Result::unsupported_operation;
    if (!values_.has_torque_constant || !std::isfinite(values_.torque_constant_nm_a) || values_.torque_constant_nm_a <= 0)
        return SRT_GDZ_Result::not_configured;
    int32_t x; if (!to_i32(static_cast<double>(nm) / values_.torque_constant_nm_a * 1000.0, x)) return SRT_GDZ_Result::input_out_of_range;
    return send_i32(0xC0, x);
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::set_speed_accel(float rad_s2) {
    uint32_t x; if (!to_u32(static_cast<double>(rad_s2) * kRadPerSecToRpm * 100.0, x)) return SRT_GDZ_Result::input_out_of_range;
    return send_u32(0xB5, x);
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::set_traj_accel_limits(float accel, float decel) {
    uint32_t a, d;
    if (!to_u32(static_cast<double>(accel) * kRadPerSecToRpm * 100.0, a) ||
        !to_u32(static_cast<double>(decel) * kRadPerSecToRpm * 100.0, d)) return SRT_GDZ_Result::input_out_of_range;
    auto result = send_u32(0xD0, a);
    return result == SRT_GDZ_Result::success ? send_u32(0xD1, d) : result;
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::set_traj_pos(float rad) {
    if (stop_latched_) return SRT_GDZ_Result::unsupported_operation;
    int32_t x; if (!to_i32(static_cast<double>(rad) * kCountsPerTurn / kTwoPi, x)) return SRT_GDZ_Result::input_out_of_range;
    uint8_t frame[6] = {0xDA, 0, 0, 0, 0, 0}; // 0 = absolute
    write_u32(frame + 2, static_cast<uint32_t>(x)); return send_frame(6, frame);
}

bool SRT_CAN_GIMs_GDZ::is_stop_latched() const
{
    return stop_latched_;
}

void SRT_CAN_GIMs_GDZ::reset_stop_latch()
{
    stop_latched_ = false;
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::rapid_stop()
{
    stop_latched_ = true;

    return send_i32(0xC1, 0);
}
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::set_traj_limits(
    float velocity_rad_s,
    float accel_rad_s2,
    float decel_rad_s2)
{
    if (!std::isfinite(velocity_rad_s) ||
        !std::isfinite(accel_rad_s2) ||
        !std::isfinite(decel_rad_s2) ||
        velocity_rad_s <= 0 ||
        accel_rad_s2 <= 0 ||
        decel_rad_s2 <= 0)
    {
        return SRT_GDZ_Result::input_out_of_range;
    }

    SRT_GDZ_Result result =
        set_max_position_velocity(velocity_rad_s);

    if (result != SRT_GDZ_Result::success)
    {
        return result;
    }

    return set_traj_accel_limits(
        accel_rad_s2,
        decel_rad_s2
    );
}
// TEMPORARY: Maximum position velocity
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::set_max_position_velocity(
    float rad_s)
{
    return SRT_GDZ_Result::unsupported_operation;
}

// TEMPORARY: Maximum Q-axis current
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::set_max_q_current(
    float amp)
{
    return SRT_GDZ_Result::unsupported_operation;
}

// TEMPORARY: CAN feedback processing
SRT_GDZ_Result SRT_CAN_GIMs_GDZ::process_msg(
    uint16_t can_id,
    uint8_t len,
    const uint8_t* data)
{
    if (can_id != dev_addr_)
    {
        return SRT_GDZ_Result::not_this_node;
    }

    if (data == nullptr || len == 0 || len > 8)
    {
        return SRT_GDZ_Result::invalid_data_length;
    }

    return SRT_GDZ_Result::unsupported_operation;
}