#include <Arduino.h>
#include <driver/twai.h>
#include <cstring>
#include "SRT_CAN_GIMs_GDZ.h"

// ==================================================
// USER CONFIGURATION
// ==================================================

constexpr uint8_t MOTOR_ID = 6;

constexpr gpio_num_t CAN_TX = GPIO_NUM_18;
constexpr gpio_num_t CAN_RX = GPIO_NUM_16;

constexpr float TARGET_POSITION = 3.14159f; // rad
constexpr float MAX_VELOCITY    = 1.0f;     // rad/s
constexpr float ACCELERATION    = 2.0f;     // rad/s^2
constexpr float DECELERATION    = 2.0f;     // rad/s^2
constexpr float MAX_CURRENT     = 1.0f;     // A

bool canReady = false;

// ==================================================
// CAN TRANSMIT CALLBACK
// ==================================================

int send_can(uint16_t id, uint8_t len,
             uint8_t* data, bool rtr)
{
    if (!canReady || len > 8 || id > 0x7FF)
        return -1;

    if (!rtr && len > 0 && data == nullptr)
        return -1;

    twai_message_t msg = {};

    msg.identifier = id;
    msg.data_length_code = len;
    msg.extd = 0;
    msg.rtr = rtr;

    if (!rtr && len > 0)
        memcpy(msg.data, data, len);

    esp_err_t result = twai_transmit(
        &msg, pdMS_TO_TICKS(100)
    );

    if (result != ESP_OK)
    {
        Serial.print("CAN TX Error: ");
        Serial.println(esp_err_to_name(result));
        return -1;
    }

    return 0;
}

// ==================================================
// MOTOR OBJECT
// ==================================================

SRT_CAN_GIMs_GDZ motor(send_can, MOTOR_ID);

// ==================================================
// INITIALISE CAN
// ==================================================

bool initialiseCAN()
{
    twai_general_config_t general =
        TWAI_GENERAL_CONFIG_DEFAULT(
            CAN_TX, CAN_RX, TWAI_MODE_NORMAL
        );

    twai_timing_config_t timing =
        TWAI_TIMING_CONFIG_500KBITS();

    twai_filter_config_t filter =
        TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(
        &general, &timing, &filter
    ) != ESP_OK)
    {
        Serial.println("CAN installation failed");
        return false;
    }

    if (twai_start() != ESP_OK)
    {
        Serial.println("CAN start failed");
        twai_driver_uninstall();
        return false;
    }

    Serial.println("CAN started");
    return true;
}

// ==================================================
// CHECK COMMAND RESULT
// ==================================================

bool checkResult(const char* name,
                 SRT_GDZ_Result result)
{
    Serial.print(name);
    Serial.print(": ");

    if (result == SRT_GDZ_Result::success)
    {
        Serial.println("Queued");
        return true;
    }

    Serial.print("Failed - Error ");
    Serial.println(static_cast<int>(result));

    return false;
}

// ==================================================
// SETUP
// ==================================================

void setup()
{
    Serial.begin(115200);
    delay(2000);

    Serial.println("GIM GDZ Absolute Position Test");

    canReady = initialiseCAN();

    if (!canReady)
        return;

    motor.begin();

    // Set maximum current
    if (!checkResult(
        "Current limit",
        motor.set_max_q_current(MAX_CURRENT)))
        return;

    delay(100);

    // Set velocity, acceleration and deceleration
    if (!checkResult(
        "Trajectory limits",
        motor.set_traj_limits(
            MAX_VELOCITY,
            ACCELERATION,
            DECELERATION
        )))
        return;

    delay(100);

    // Allow queued CAN messages to finish transmitting
    if (twai_wait_for_tx_idle(
        pdMS_TO_TICKS(500)) != ESP_OK)
    {
        Serial.println("CAN transmission timeout");
        return;
    }

    // Move to absolute position
    checkResult(
        "Absolute position",
        motor.set_traj_pos(TARGET_POSITION)
    );

    Serial.println("Setup complete");
}

// ==================================================
// MAIN LOOP
// ==================================================

void loop()
{
    if (!canReady)
    {
        delay(100);
        return;
    }

    twai_message_t rx;

    // Process incoming CAN messages
    while (twai_receive(&rx, 0) == ESP_OK)
    {
        if (!rx.extd && !rx.rtr)
        {
            motor.process_msg(
                static_cast<uint16_t>(rx.identifier),
                rx.data_length_code,
                rx.data
            );
        }
    }

    delay(1);
}