
#include <Arduino.h>
#include <driver/twai.h>
#include <cstring>
#include <cmath>
#include "SRT_CAN_GIMs_GDZ.h"

// ==================================================
// Configuration
// ==================================================

constexpr uint8_t MOTOR_ID = 6;

constexpr gpio_num_t CAN_TX = GPIO_NUM_18;
constexpr gpio_num_t CAN_RX = GPIO_NUM_16;

constexpr uint32_t SERIAL_BAUD = 115200;

// Default trajectory limits
constexpr float MAX_VELOCITY = 2.0f; // rad/s
constexpr float ACCELERATION = 5.0f; // rad/s^2
constexpr float DECELERATION = 5.0f; // rad/s^2

bool canReady = false;
String serialBuffer;

// ==================================================
// CAN transmit callback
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

    return twai_transmit(
        &msg, pdMS_TO_TICKS(20)
    ) == ESP_OK ? 0 : -1;
}

// ==================================================
// Motor object
// ==================================================

SRT_CAN_GIMs_GDZ motor(send_can, MOTOR_ID);

// ==================================================
// Initialise CAN
// ==================================================

bool initialiseCAN()
{
    twai_general_config_t general =
        TWAI_GENERAL_CONFIG_DEFAULT(
            CAN_TX,
            CAN_RX,
            TWAI_MODE_NORMAL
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

    Serial.println("CAN started at 500 kbit/s");
    return true;
}

// ==================================================
// Receive CAN messages
// ==================================================

void receiveCAN()
{
    twai_message_t rx;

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
}

// ==================================================
// Print command result
// ==================================================

void printResult(SRT_GDZ_Result result)
{
    if (result == SRT_GDZ_Result::success)
    {
        Serial.println("Command sent");
    }
    else
    {
        Serial.print("Command failed. Error: ");
        Serial.println(static_cast<int>(result));
    }
}

// ==================================================
// Serial help menu
// ==================================================

void printHelp()
{
    Serial.println();
    Serial.println("===== GIM GDZ SERIAL CONTROL =====");
    Serial.println("pos <rad>");
    Serial.println("rel <rad>");
    Serial.println("vel <rad/s>");
    Serial.println("torq <Nm>");
    Serial.println("traj <rad>");
    Serial.println("limits <vel> <accel> <decel>");
    Serial.println("current <amps>");
    Serial.println("stop");
    Serial.println("reset");
    Serial.println("help");
    Serial.println("==================================");
    Serial.println();
}

// ==================================================
// Process serial commands
// ==================================================

void processCommand(String command)
{
    command.trim();
    command.toLowerCase();

    if (command.length() == 0)
        return;

    if (command == "help")
    {
        printHelp();
        return;
    }

    if (!canReady)
    {
        Serial.println("CAN is not ready");
        return;
    }

    // Rapid stop
    if (command == "stop" || command == "s")
    {
        printResult(motor.rapid_stop());
        Serial.println("STOP LATCH ACTIVE");
        return;
    }

    // Reset stop latch
    if (command == "reset")
    {
        motor.reset_stop_latch();
        Serial.println("Stop latch cleared");
        return;
    }

    // Prevent movement while stopped
    if (motor.is_stop_latched())
    {
        Serial.println("Motor stopped. Enter reset.");
        return;
    }

    char operation[16] = {};
    char extra;

    float value1 = 0.0f;
    float value2 = 0.0f;
    float value3 = 0.0f;

    // Read command name
    if (sscanf(command.c_str(), "%15s", operation) != 1)
        return;

    // Trajectory configuration
    if (strcmp(operation, "limits") == 0)
    {
        int count = sscanf(
            command.c_str(),
            "%15s %f %f %f %c",
            operation,
            &value1,
            &value2,
            &value3,
            &extra
        );

        if (count != 4 ||
            !isfinite(value1) ||
            !isfinite(value2) ||
            !isfinite(value3) ||
            value1 <= 0 ||
            value2 <= 0 ||
            value3 <= 0)
        {
            Serial.println("Usage: limits <vel> <accel> <decel>");
            return;
        }

        printResult(
            motor.set_traj_limits(
                value1, value2, value3
            )
        );

        return;
    }

    // Parse single-value commands
    int count = sscanf(
        command.c_str(),
        "%15s %f %c",
        operation,
        &value1,
        &extra
    );

    if (count != 2 || !isfinite(value1))
    {
        Serial.println("Invalid command. Enter help.");
        return;
    }

    // Absolute position
    if (strcmp(operation, "pos") == 0)
    {
        printResult(motor.set_ip_pos(value1));
    }

    // Relative position
    else if (strcmp(operation, "rel") == 0)
    {
        printResult(motor.set_relative_pos(value1));
    }

    // Velocity control
    else if (strcmp(operation, "vel") == 0)
    {
        printResult(motor.set_ip_vel(value1));
    }

    // Torque control
    else if (strcmp(operation, "torq") == 0)
    {
        printResult(motor.set_ip_torq(value1));
    }

    // Trapezoidal trajectory control
    else if (strcmp(operation, "traj") == 0)
    {
        printResult(motor.set_traj_pos(value1));
    }

    // Maximum Q-axis current
    else if (strcmp(operation, "current") == 0)
    {
        if (value1 <= 0)
        {
            Serial.println("Current must be positive");
            return;
        }

        printResult(motor.set_max_q_current(value1));
    }

    else
    {
        Serial.println("Unknown command. Enter help.");
    }
}

// ==================================================
// Read serial input without blocking
// ==================================================

void receiveSerial()
{
    static bool overflow = false;

    while (Serial.available() > 0)
    {
        char character = Serial.read();

        if (character == '\n' || character == '\r')
        {
            if (!overflow && serialBuffer.length() > 0)
            {
                processCommand(serialBuffer);
            }

            serialBuffer = "";
            overflow = false;
        }
        else if (!overflow)
        {
            if (serialBuffer.length() < 128)
            {
                serialBuffer += character;
            }
            else
            {
                serialBuffer = "";
                overflow = true;
                Serial.println("Command too long");
            }
        }
    }
}

// ==================================================
// Setup
// ==================================================

void setup()
{
    Serial.begin(SERIAL_BAUD);
    delay(1000);

    Serial.println("Starting GIM GDZ Controller");

    canReady = initialiseCAN();

    if (!canReady)
        return;

    motor.begin();

    printResult(
        motor.set_traj_limits(
            MAX_VELOCITY,
            ACCELERATION,
            DECELERATION
        )
    );

    printHelp();
}

// ==================================================
// Main loop
// ==================================================

void loop()
{
    if (canReady)
    {
        receiveCAN();
    }


    motor.set_ip_pos(0.0f);

    delay(2000);


    motor.set_ip_pos(3.14f);

    delay(2000);
}
