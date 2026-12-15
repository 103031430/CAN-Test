#include <Arduino.h>
#include <driver/twai.h>
#include <cstring>
#include <cmath>
#include <SRT_CAN_GIMs_GDZ.h>

// ==================================================
// Configuration
// ==================================================

constexpr uint8_t GDZ_MOTOR_IDS[] = {2, 3, 4, 6};
constexpr size_t  NUM_GDZ_MOTORS   = sizeof(GDZ_MOTOR_IDS) / sizeof(GDZ_MOTOR_IDS[0]);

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

SRT_CAN_GIMs_GDZ gdz[NUM_GDZ_MOTORS] {
    SRT_CAN_GIMs_GDZ(send_can, GDZ_MOTOR_IDS[0]),
    SRT_CAN_GIMs_GDZ(send_can, GDZ_MOTOR_IDS[1]),
    SRT_CAN_GIMs_GDZ(send_can, GDZ_MOTOR_IDS[2]),
    SRT_CAN_GIMs_GDZ(send_can, GDZ_MOTOR_IDS[3])

};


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

            for (size_t i = 0; i < NUM_GDZ_MOTORS; i++)
            {
                gdz[i].process_msg(
                    static_cast<uint16_t>(rx.identifier),
                    rx.data_length_code,
                    rx.data
                );
            };
        }
    }
}

void setup()
{
    Serial.begin(SERIAL_BAUD);
    delay(1000);

    Serial.println("Starting GIM GDZ Controller");

    canReady = initialiseCAN();

    if (!canReady)
        return;

    for (size_t i = 0; i < NUM_GDZ_MOTORS; i++)
    {
        gdz[i].begin();
    };
    


}

void loop()
{
    if (canReady)
    {
        receiveCAN();
    }

    float oneRevol = 2 * PI;

    for (size_t i = 0; i < NUM_GDZ_MOTORS; i++)
    {
        gdz[i].set_ip_pos(0.0f);
    };
    


}