#include <Arduino.h>
#include <driver/twai.h>
#include "SRT_CAN_GIMs_GDZ.h"

// Waveshare ESP32-S3-ETH + Adafruit CAN Pal; verify actual pin wiring.
#define CAN_TX GPIO_NUM_18
#define CAN_RX GPIO_NUM_16
constexpr uint8_t MOTOR_ID = 6;
constexpr unsigned long INTERVAL_MS = 5000;
constexpr float COUNTS_PER_REV = 16384.0f;
constexpr float MOTOR_TWO_PI = 6.28318530718f;

// Illustrative LOW test values; adjust only after checking motor specifications.
constexpr float MAX_VELOCITY_RPM = 20.0f;
constexpr float MAX_ACCEL_RPM_S = 30.0f;
constexpr float MAX_DECEL_RPM_S = 30.0f;
// Current limit is intentionally NOT configured without a verified motor rating.

bool canReady = false;
bool stopRequested = false;
bool target10000 = true;
unsigned long lastMove = 0;

int send_can(uint16_t id, uint8_t len, uint8_t* data, bool rtr) {
    if (len > 8 || (!rtr && len && !data)) return -1;
    twai_message_t msg = {};
    msg.identifier = id;
    msg.extd = 0;
    msg.rtr = rtr;
    msg.data_length_code = len;
    if (!rtr) for (uint8_t i = 0; i < len; ++i) msg.data[i] = data[i];
    return twai_transmit(&msg, pdMS_TO_TICKS(100)) == ESP_OK ? 0 : -1;
}

SRT_CAN_GIMs_GDZ motor(send_can, MOTOR_ID);

void requestRapidStop() {
    stopRequested = true;
    auto result = motor.rapid_stop();
    Serial.printf("Rapid stop request result: %d\n", (int)result);
    // Never auto-reset the latch or resume movement here.
}

void commandPosition(int32_t counts) {
    if (stopRequested) return;
    const float radians = counts * MOTOR_TWO_PI / COUNTS_PER_REV;
    auto result = motor.set_traj_pos(radians);
    Serial.printf("T-profile target %ld counts; result %d\n", (long)counts, (int)result);
    if (result != SRT_GDZ_Result::success) requestRapidStop();
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("GDZ T-profile position test");

    auto general = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);
    auto timing = TWAI_TIMING_CONFIG_500KBITS();
    auto filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&general, &timing, &filter) != ESP_OK) {
        Serial.println("TWAI install failed"); return;
    }
    if (twai_start() != ESP_OK) {
        Serial.println("TWAI start failed"); twai_driver_uninstall(); return;
    }
    canReady = true;
    motor.begin();

    // GDZ protocol expects rad/s and rad/s^2 in the library API.
    const float rpm_to_rad_s = MOTOR_TWO_PI / 60.0f;
    auto result = motor.set_traj_limits(
        MAX_VELOCITY_RPM * rpm_to_rad_s,
        MAX_ACCEL_RPM_S * rpm_to_rad_s,
        MAX_DECEL_RPM_S * rpm_to_rad_s
    );
    if (result != SRT_GDZ_Result::success) {
        Serial.printf("Limit configuration failed: %d\n", (int)result);
        requestRapidStop(); return;
    }

    // Optional after confirming safe rated current for your specific driver:
    // motor.set_max_q_current(1.0f); // example ONLY, do not enable blindly
    commandPosition(0);
    lastMove = millis();
    Serial.println("Send 's' via Serial Monitor to request a latched rapid stop.");
}

void loop() {
    if (!canReady) { delay(1000); return; }
    while (Serial.available()) {
        if (Serial.read() == 's') requestRapidStop();
    }
    if (!stopRequested && millis() - lastMove >= INTERVAL_MS) {
        lastMove = millis();
        commandPosition(target10000 ? 10000 : 0);
        target10000 = !target10000;
    }
    twai_message_t rx = {};
    for (int i = 0; i < 10 && twai_receive(&rx, 0) == ESP_OK; ++i) {
        if (!rx.extd && !rx.rtr && rx.data_length_code <= 8)
            motor.process_msg(static_cast<uint16_t>(rx.identifier), rx.data_length_code, rx.data);
    }
    delay(10);
}