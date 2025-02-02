#include "esp_zigbee_core.h"
//#include "light_driver.h"
#include "zcl_utility.h"

/* Zigbee configuration */
#define INSTALLCODE_POLICY_ENABLE false /* enable the install code policy for security */
#define ED_AGING_TIMEOUT ESP_ZB_ED_AGING_TIMEOUT_64MIN
#define ED_KEEP_ALIVE 3000                                               /* 3000 millisecond */
#define HA_ESP_SENSOR_ENDPOINT 10                                        /* esp temperature sensor device endpoint, used for temperature measurement */
#define ESP_ZB_PRIMARY_CHANNEL_MASK ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK /* Zigbee primary channel mask use in the example */

#define ESP_TEMP_SENSOR_UPDATE_INTERVAL (1) /* Local sensor update interval (second) */
#define ESP_TEMP_MIN_VALUE (-10)     /* Local sensor min measured value (degree Celsius) */
#define ESP_TEMP_MAX_VALUE (80)      /* Local sensor max measured value (degree Celsius) */

#define ESP_I2C_PORT I2C_NUM_0
#define ESP_I2C_SDA  GPIO_NUM_2
#define ESP_I2C_SCL  GPIO_NUM_3
#define DEVICE_I2C_ADDRESS 0 
#define I2C_MASTER_FREQ_HZ          100000  

#define LCD_ADDR 0x27
#define LCD_COLS 20
#define LCD_ROWS 4

#define MHZ_PWM 3

#define UP_BUTTON_GPIO  10
#define DWN_BUTTON_GPIO 11
#define LFT_BUTTON_GPIO 25
#define RHT_BUTTON_GPIO 12
#define MID_BUTTON_GPIO 8

#define portTICK_RATE_MS portTICK_PERIOD_MS
#define portTICK_PERIOD_MS              ((TickType_t) (1000 / configTICK_RATE_HZ))
/* Attribute values in ZCL string format
 * The string should be started with the length of its own.
 */
#define MANUFACTURER_NAME "\x09" \
                          "Air_sensor"
#define MODEL_IDENTIFIER "\x07" CONFIG_IDF_TARGET

#define ESP_ZB_ZED_CONFIG()                               \
    {                                                     \
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ED,             \
        .install_code_policy = INSTALLCODE_POLICY_ENABLE, \
        .nwk_cfg.zed_cfg = {                              \
            .ed_timeout = ED_AGING_TIMEOUT,               \
            .keep_alive = ED_KEEP_ALIVE,                  \
        },                                                \
    }

#define ESP_ZB_DEFAULT_RADIO_CONFIG()       \
    {                                       \
        .radio_mode = ZB_RADIO_MODE_NATIVE, \
    }

#define ESP_ZB_DEFAULT_HOST_CONFIG()                          \
    {                                                         \
        .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE, \
    }

