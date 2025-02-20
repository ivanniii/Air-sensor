#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

// [DEPRECATED] #include "freertos/event_groups.h" // DO NOT DELETE THIS COMMENT!
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/timers.h"

#include "nvs_flash.h"

#include "esp_attr.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "driver/spi_master.h"
#include "driver/temperature_sensor.h"
#include "driver/uart.h"

#include "led_strip.h"

#include "zcl/esp_zigbee_zcl_common.h"
#include "zcl_utility.h"
#include "ha/esp_zigbee_ha_standard.h"

#include "esp_zigbee_core.h"
// #include "esp_zb_light.h"
// #include "esp_zb_temperature_sensor.h"
#include "esp_zigbee_trace.h"

// #include "light_driver.h"
#include "switch_driver.h"
#include "temp_sensor_driver.h"

#include "air_sensor.h"
#include "charcter.h"

#include "driver/i2c_master.h"
#include "rtci2c/rtci2c.h"
#include "esp_event.h"
#include "nvs_flash.h"

#include "sdkconfig.h"
#include "HD44780.h"
#include "rtc.h"

#include "bmx280.h"
#include "driver/i2c_types.h"

#include "iot_button.h"

#define RTCI2C_LIBRARY_I2C_BUS_INIT 0

static const char *TAG_K_ZIGBEE_ED = "K_ZIGBEE_ED";

#if !defined ZB_ED_ROLE
#error Define ZB_ED_ROLE in idf.py menuconfig to compile sensor (End Device) source code.
#endif

static const char *TAG = "ESP_ZB_TEMP_SENSOR";
static i2c_master_bus_handle_t i2c_bus;
i2c_lowlevel_config HW_84_config = {0};
bmx280_t *bmx280 = NULL;
int raw;
bool zigb = 0;
struct indications
{
    int CO2_value;
    float tempurature, pressure, humidity;
    int Hour;
    int minute;
};
struct flags
{
    bool MenuMod;
    bool MenuUPD;
    bool LcdValue;
    bool Co2Flag;
    bool PTHFlag;
    bool LCDStatus;
    bool Start;
    bool TimeUPD;
    bool cul;
};

typedef struct
{
    char name[30];
    int value;
    int min;
    int max;
    int step;
    bool upd;
} MenuItem;

MenuItem menu_items[8];
int menu_items_count = 0;

struct indications meanings;
struct flags Flags;

int StartTime, EndTime, freqZigbee, freqDisp, freqCooler, WorkNight, NightDispOn, cooler;
bool Button_Single_Click[5];
bool Button_Longe_Click[5];
#define TXD_PIN (GPIO_NUM_5)
#define RXD_PIN (GPIO_NUM_4)
static const int RX_BUF_SIZE = 1024;
char CO2req[] = {0xFF, 0x01, 0x86, 0x00, 0x00, 0x00, 0x00, 0x0, 0x79};
// char CO2req[] = {0xFF, 0x01, 0x79, 0xA0, 0x00, 0x00, 0x00, 0x0, 0x79};

#define NUM_TASKS 8
StaticTask_t xTaskBuffer_Zigbee;
StaticTask_t xTaskBuffer_LCDTime;
StaticTask_t xTaskBuffer_LCDMenu;
StaticTask_t xTaskBuffer_LCDValue;
StaticTask_t xTaskBuffer_HW84;
StaticTask_t xTaskBuffer_BMP280;
StaticTask_t xTaskBuffer_TxMHZ;
StaticTask_t xTaskBuffer_RxMHZ;
StaticTask_t xTaskBuffer_UpdateAttr;
StaticTask_t xTaskBuffer_CULLER;

// Выделяем память под стеки для каждой задачи
StackType_t xStack_Zigbee[8192]; // Для Zigbee (больше памяти)
StackType_t xStack_LCDTime[2048];
StackType_t xStack_LCDMenu[2048];
StackType_t xStack_LCDValue[2048];
StackType_t xStack_HW84[4096];
StackType_t xStack_BMP280[4096];
StackType_t xStack_TxMHZ[4096];
StackType_t xStack_RxMHZ[4096];
StackType_t xStack_UpdateAttr[4096];
StackType_t xStack_CULLER[2048];


static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask)
{
    ESP_RETURN_ON_FALSE(esp_zb_bdb_start_top_level_commissioning(mode_mask) == ESP_OK, ,
                        TAG, "Failed to start Zigbee bdb commissioning");
}

static int16_t zb_temperature_to_s16(float temp)
{
    return (int16_t)(temp * 100);
}

static int16_t zb_pressure_to_s16(float pres)
{
    return (int16_t)(pres * 10);
}

static uint16_t zb_humidity_to_s16(float humidity)
{

    if (humidity < 0.0f || humidity > 100.0f)
    {
        return 0xffff;
    }

    uint16_t measured_value = (uint16_t)roundf(humidity * 100);

    if (measured_value > 10000)
    {
        measured_value = 10000;
    }

    return (uint16_t)(measured_value);
}

static float zb_co2_to_s16(int co2)
{
    float float_value = 0;

    // 1. Преобразование int -> float
    float_value = (float)co2;

    // 2. Деление на 1000 (в float)
    float_value = float_value / 1000000.0f;

    // 3. Преобразование float -> double

    // 4. Деление на 1000 (в double)

    ESP_LOGI(TAG, "CO2___: %.10f  ", float_value);
    return (float_value);
}

void write_nvs_int(const char *key, int value)
{
    nvs_handle_t my_handle;
    esp_err_t err;

    // Открываем раздел NVS для записи
    err = nvs_open("nvs", NVS_READWRITE, &my_handle);
    if (err != ESP_OK)
    {
        printf("Error (%s) opening NVS handle!\n", esp_err_to_name(err));
        return;
    }

    // Записываем целочисленное значение
    err = nvs_set_i32(my_handle, key, value);
    if (err != ESP_OK)
    {
        printf("Error (%s) writing value to NVS!\n", esp_err_to_name(err));
    }

    // Коммит изменений в NVS
    err = nvs_commit(my_handle);
    if (err != ESP_OK)
    {
        printf("Error (%s) committing changes to NVS!\n", esp_err_to_name(err));
    }
    // Закрываем NVS
    nvs_close(my_handle);
}

int read_nvs_int(const char *key)
{
    nvs_handle_t my_handle;
    int value; // Инициализируем значение по умолчанию
    esp_err_t err;

    // Открываем раздел NVS для чтения
    err = nvs_open("nvs", NVS_READONLY, &my_handle);
    if (err != ESP_OK)
    {
        printf("Error (%s) opening NVS handle!\n", esp_err_to_name(err));
        return value;
    }

    // Читаем целочисленное значение
    err = nvs_get_i32(my_handle, key, &value);
    if (err == ESP_OK)
    {
        printf("Read from NVS: %d\n", value);
    }
    else if (err == ESP_ERR_NVS_NOT_FOUND)
    {
        printf("The value is not initialized yet!\n");
    }
    else
    {
        printf("Error (%s) reading!\n", esp_err_to_name(err));
    }

    // Закрываем NVS
    nvs_close(my_handle);

    return value;
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p = signal_struct->p_app_signal;
    esp_err_t err_status = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig_type = *p_sg_p;
    switch (sig_type)
    {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Initialize Zigbee stack");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK)
        {

            ESP_LOGI(TAG, "Device started up in %s factory-reset mode", esp_zb_bdb_is_factory_new() ? "" : "non");
            if (esp_zb_bdb_is_factory_new())
            {
                ESP_LOGI(TAG, "Start network steering");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            }
            else
            {
                ESP_LOGI(TAG, "Device rebooted");
            }
        }
        else
        {
            ESP_LOGW(TAG, "Failed to initialize Zigbee stack (status: %s)", esp_err_to_name(err_status));
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK)
        {
            esp_zb_ieee_addr_t extended_pan_id;
            esp_zb_get_extended_pan_id(extended_pan_id);
            ESP_LOGI(TAG, "Joined network successfully (Extended PAN ID: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x, PAN ID: 0x%04hx, Channel:%d, Short Address: 0x%04hx)",
                     extended_pan_id[7], extended_pan_id[6], extended_pan_id[5], extended_pan_id[4],
                     extended_pan_id[3], extended_pan_id[2], extended_pan_id[1], extended_pan_id[0],
                     esp_zb_get_pan_id(), esp_zb_get_current_channel(), esp_zb_get_short_address());
        }
        else
        {
            ESP_LOGI(TAG, "Network steering was not successful (status: %s)", esp_err_to_name(err_status));
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb, ESP_ZB_BDB_MODE_NETWORK_STEERING, 1000);
        }
        break;
    default:

        ESP_LOGI(TAG, "ZDO signal: %s (0x%x), status: %s", esp_zb_zdo_signal_to_string(sig_type), sig_type,
                 esp_err_to_name(err_status));
        break;
    }
}

static esp_zb_cluster_list_t *custom_claster_list_create()
{
    int16_t temp_ = zb_temperature_to_s16(meanings.tempurature);
    int16_t pres_ = zb_pressure_to_s16(meanings.pressure);
    uint16_t hum_ = zb_humidity_to_s16(meanings.humidity);
    float co2_ = zb_co2_to_s16(meanings.CO2_value);

    // esp_zb_basic_cluster_cfg_t basic_cluster_cfg = {
    //     .zcl_version= ,                      /*!<  ZCL version */
    //     .power_source=,                      /*!<  The sources of power available to the device */
    // }

    esp_zb_cluster_list_t *cluster_list = esp_zb_zcl_cluster_list_create();
    esp_zb_attribute_list_t *esp_zb_basic_cluster = esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_BASIC);
    ESP_ERROR_CHECK(esp_zb_basic_cluster_add_attr(esp_zb_basic_cluster, ESP_ZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, MANUFACTURER_NAME));
    ESP_ERROR_CHECK(esp_zb_basic_cluster_add_attr(esp_zb_basic_cluster, ESP_ZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID, MODEL_IDENTIFIER));

    esp_zb_humidity_meas_cluster_cfg_t humidity_cluster_cfg = {
        .measured_value = hum_,
        .min_value = ESP_ZB_ZCL_REL_HUMIDITY_MEASUREMENT_MIN_MEASURED_VALUE_MINIMUM,
        .max_value = ESP_ZB_ZCL_REL_HUMIDITY_MEASUREMENT_MAX_MEASURED_VALUE_MAXIMUM,
    };
    esp_zb_attribute_list_t *humid_cluster = esp_zb_humidity_meas_cluster_create(&humidity_cluster_cfg);

    esp_zb_temperature_meas_cluster_cfg_t temperature_cluster_cfg = {
        .measured_value = temp_,
        .min_value = ESP_ZB_ZCL_TEMP_MEASUREMENT_MIN_MEASURED_VALUE_MINIMUM,
        .max_value = ESP_ZB_ZCL_TEMP_MEASUREMENT_MAX_MEASURED_VALUE_MAXIMUM,
    };
    esp_zb_attribute_list_t *temp_cluster = esp_zb_temperature_meas_cluster_create(&temperature_cluster_cfg);

    esp_zb_pressure_meas_cluster_cfg_t pressure_cluster_cfg = {
        .measured_value = pres_,
        .min_value = ESP_ZB_ZCL_ATTR_PRESSURE_MEASUREMENT_MIN_VALUE_MIN_VALUE,
        .max_value = ESP_ZB_ZCL_ATTR_PRESSURE_MEASUREMENT_MAX_VALUE_MAX_VALUE,
    };
    esp_zb_attribute_list_t *pressure_cluster = esp_zb_pressure_meas_cluster_create(&pressure_cluster_cfg);

    esp_zb_carbon_dioxide_measurement_cluster_cfg_t carbon_dioxide_cluster_cfg = {
        .measured_value = co2_,
        .min_measured_value = ESP_ZB_ZCL_CARBON_DIOXIDE_MEASUREMENT_MIN_MEASURED_VALUE_MINIMUM,
        .max_measured_value = ESP_ZB_ZCL_CARBON_DIOXIDE_MEASUREMENT_MAX_MEASURED_VALUE_MAXIMUM,
    };
    esp_zb_attribute_list_t *carbon_dioxide_cluster = esp_zb_carbon_dioxide_measurement_cluster_create(&carbon_dioxide_cluster_cfg);

    ESP_ERROR_CHECK(esp_zb_cluster_list_add_basic_cluster(cluster_list, esp_zb_basic_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_temperature_meas_cluster(cluster_list, temp_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_humidity_meas_cluster(cluster_list, humid_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_pressure_meas_cluster(cluster_list, pressure_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_carbon_dioxide_measurement_cluster(cluster_list, carbon_dioxide_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    return cluster_list;
}

static esp_zb_ep_list_t *custom_ep_list_()
{
    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t endpoint_config = {
        .endpoint = HA_ESP_SENSOR_ENDPOINT,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_CUSTOM_ATTR_DEVICE_ID,

        .app_device_version = 0};
    ESP_ERROR_CHECK(esp_zb_ep_list_add_ep(ep_list, custom_claster_list_create(), endpoint_config));
    return ep_list;
}

void zigbee_main()
{
    esp_zb_cfg_t zb_nwk_cfg = ESP_ZB_ZED_CONFIG();
    esp_err_t err;
    esp_zb_init(&zb_nwk_cfg);
    esp_zb_ep_list_t *esp_zb_sensor_ep = custom_ep_list_();
    if (!esp_zb_sensor_ep)
    {
        ESP_LOGE(TAG, "Endpoint creation failed");
        return;
    }

    err = esp_zb_device_register(esp_zb_sensor_ep);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Device registration failed: %s", esp_err_to_name(err));
        return;
    }
    // esp_zb_zcl_reporting_info_t reporting_info = {
    //     .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
    //     .ep = HA_ESP_SENSOR_ENDPOINT,
    //     .cluster_id = ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT,
    //     .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
    //     .dst.profile_id = ESP_ZB_AF_HA_PROFILE_ID,
    //     .u.send_info.min_interval = 1,
    //     .u.send_info.max_interval = 60,
    //     .attr_id = ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID
    // };
    // esp_zb_zcl_update_reporting_info(&reporting_info);
    esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK);

    ESP_ERROR_CHECK(esp_zb_start(true));
    esp_zb_stack_main_loop();
}

void HW_84()
{

    rtci2c_context *ctx = rtci2c_init(RTCI2C_DEVICE_DS3231, DEVICE_I2C_ADDRESS, &HW_84_config);
    if (NULL == ctx)
    {
        ESP_LOGE("RTCI2C", "Initialization failed");
    }
    else
    {

        struct tm t;
        while (1)
        {

            if (!rtci2c_get_datetime(ctx, &t))
            {
                ESP_LOGE(TAG, "Date/tate query failed");
            }
            else
            {
                // ESP_LOGI(TAG, "Current: %02u/%02u/%u %u:%02u:%02u",
                //    t.tm_mday, t.tm_mon, t.tm_year, t.tm_hour, t.tm_min, t.tm_sec);
                meanings.Hour = t.tm_hour;
                meanings.minute = t.tm_min;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

void print_data()
{
    while (1)
    {

        ESP_LOGI(TAG, "HOUR: %u  ", meanings.Hour);
        ESP_LOGI(TAG, "MINUTE: %02u ", meanings.minute);
        ESP_LOGI(TAG, "Tempurature: %f ", meanings.tempurature);
        ESP_LOGI(TAG, "Pressure: %f ", meanings.pressure);
        ESP_LOGI(TAG, "Humitidy: %f ", meanings.humidity);
        ESP_LOGI(TAG, "CO2: %u ", meanings.CO2_value);
        // sensair_get_info();
        vTaskDelay(100);
    }
}

void write_lcd(int numbery, int columny, int liney)
{
    LCD_setCursor(columny, liney);
    LCD_writeCustomChar(numbery);
}

void print_0(int x)
{
    write_lcd(0, x, 0); // 0
    write_lcd(2, x + 1, 0);
    write_lcd(1, x + 2, 0);
    write_lcd(6, x, 1);
    write_lcd(6, x + 2, 1);
    write_lcd(6, x, 2);
    write_lcd(6, x + 2, 2);
    write_lcd(3, x, 3);
    write_lcd(5, x + 1, 3);
    write_lcd(4, x + 2, 3);
}

void print_1(int x)
{
    write_lcd(4, x, 0); // 1
    write_lcd(6, x + 1, 0);
    write_lcd(6, x + 1, 1);
    write_lcd(6, x + 1, 2);
    write_lcd(6, x + 1, 3);
    write_lcd(5, x, 3);
    write_lcd(5, x + 2, 3);
}

void print_2(int x)
{
    write_lcd(0, x, 0); // 2
    write_lcd(2, x + 1, 0);
    write_lcd(1, x + 2, 0);
    write_lcd(5, x + 1, 1);
    write_lcd(4, x + 2, 1);
    write_lcd(0, x, 2);
    write_lcd(3, x, 3);
    write_lcd(5, x + 1, 3);
    write_lcd(7, x + 2, 3);
}

void print_3(int x)
{
    write_lcd(0, x, 0); // 3
    write_lcd(2, x + 1, 0);
    write_lcd(1, x + 2, 0);
    write_lcd(5, x + 1, 1);
    write_lcd(4, x + 2, 1);
    write_lcd(1, x + 2, 2);
    write_lcd(3, x, 3);
    write_lcd(5, x + 1, 3);
    write_lcd(4, x + 2, 3);
}

void print_4(int x)
{
    write_lcd(6, x, 0); // 4
    write_lcd(6, x + 2, 0);
    write_lcd(3, x, 1);
    write_lcd(5, x + 1, 1);
    write_lcd(6, x + 2, 1);
    write_lcd(6, x + 2, 2);
    write_lcd(6, x + 2, 3);
}

void print_5(int x)
{
    write_lcd(0, x, 0); // 5
    write_lcd(2, x + 1, 0);
    write_lcd(2, x + 2, 0);
    write_lcd(6, x, 1);
    write_lcd(2, x, 2);
    write_lcd(2, x + 1, 2);
    write_lcd(1, x + 2, 2);
    write_lcd(5, x, 3);
    write_lcd(5, x + 1, 3);
    write_lcd(4, x + 2, 3);
}

void print_6(int x)
{
    write_lcd(0, x, 0); // 6
    write_lcd(2, x + 1, 0);
    write_lcd(2, x + 2, 0);
    write_lcd(6, x, 1);
    write_lcd(6, x, 2);
    write_lcd(2, x + 1, 2);
    write_lcd(1, x + 2, 2);
    write_lcd(3, x, 3);
    write_lcd(5, x + 1, 3);
    write_lcd(4, x + 2, 3);
}

void print_7(int x)
{
    write_lcd(4, x, 0); // 7
    write_lcd(2, x + 1, 0);
    write_lcd(1, x + 2, 0);
    write_lcd(6, x + 2, 1);
    write_lcd(6, x + 2, 2);
    write_lcd(6, x + 2, 3);
}

void print_8(int x)
{
    write_lcd(0, x, 0); // 8
    write_lcd(2, x + 1, 0);
    write_lcd(1, x + 2, 0);
    write_lcd(3, x, 1);
    write_lcd(5, x + 1, 1);
    write_lcd(4, x + 2, 1);
    write_lcd(0, x, 2);
    write_lcd(2, x + 1, 2);
    write_lcd(1, x + 2, 2);
    write_lcd(3, x, 3);
    write_lcd(5, x + 1, 3);
    write_lcd(4, x + 2, 3);
}

void print_9(int x)
{
    write_lcd(0, x, 0); // 9
    write_lcd(2, x + 1, 0);
    write_lcd(1, x + 2, 0);
    write_lcd(3, x, 1);
    write_lcd(5, x + 1, 1);
    write_lcd(6, x + 2, 1);
    write_lcd(6, x + 2, 2);
    write_lcd(3, x, 3);
    write_lcd(5, x + 1, 3);
    write_lcd(4, x + 2, 3);
}

void print_number(int number, int column, int line)
{
    int _column = column;
    int _line = line;
    int _number = number;
    int ui[10];
    int z = 0;
    if (_number == 0)
    {
        print_0(_column - 3);
    }
    while (_number > 0)
    {
        ui[z] = _number % 10;
        _number /= 10;
        z++;
    }

    for (int i = z - 1; i >= 0; i--)
    {

        switch (ui[i])
        {
        case 0:
            print_0(_column - i * 3);
            break;
        case 1:
            print_1(_column - i * 3);
            break;
        case 2:
            print_2(_column - i * 3);
            break;
        case 3:
            print_3(_column - i * 3);
            break;
        case 4:
            print_4(_column - i * 3);
            break;
        case 5:
            print_5(_column - i * 3);
            break;
        case 6:
            print_6(_column - i * 3);
            break;
        case 7:
            print_7(_column - i * 3);
            break;
        case 8:
            print_8(_column - i * 3);
            break;
        case 9:
            print_9(_column - i * 3);
            break;
        }
    }
}

void LCD_MenuTask(void *param)
{
    Flags.MenuMod = 0;
    int page = 0;
    char buf[256];
    static int current_selection = 0; // Добавлено

    while (true)
    {

        if (Flags.MenuMod == 0 && Button_Longe_Click[5] == 1 && Flags.LcdValue == 0)
        {
            Flags.MenuMod = 1;
            Flags.MenuUPD = 1;
            page = 0; // Сброс страницы при переключении режима
            Button_Longe_Click[5] = 0;
            if (Flags.LCDStatus == 0)
            {
                LCD_backlightOn();
                LCD_toggleBacklight();
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        if (Flags.MenuMod == 1 && Button_Longe_Click[5] == 1)
        {
            for (int i = 0; i <= menu_items_count; i++)
            {
                if (menu_items[i].upd == 1)
                {
                    write_nvs_int(menu_items[i].name, menu_items[i].value);
                    menu_items[i].upd = 0;
                }
            }
            LCD_clearScreen();
            LCD_setCursor(0, 2);
            LCD_writeStr("----SETING SAVE!----");
            vTaskDelay(pdMS_TO_TICKS(2000));
            LCD_clearScreen();
            if (Flags.LCDStatus == 0 && menu_items[3].value == 0)
            {
                LCD_backlightOff();
                LCD_toggleBacklight();
            }
            if (Flags.LCDStatus == 0 && menu_items[3].value == 1)
            {
                Flags.LCDStatus = 1;
            }
            Flags.TimeUPD = 1;
            Button_Longe_Click[5] = 0;
            Flags.MenuMod = 0;
            page = 0;
            current_selection = 0;
        }
        if (Flags.MenuMod == 1 && Flags.MenuUPD == 1)
        {
            LCD_clearScreen();
            for (int i = page * 4; i < (page * 4 + 4) && i < menu_items_count; i++)
            {
                LCD_setCursor(1, i - (page * 4));
                snprintf(buf, sizeof(buf), "%s:", menu_items[i].name);
                ESP_LOGI(TAG, "DIDIDIIDIDID: %s  ", buf);
                ESP_LOGI(TAG, "DIDIDIIDIDID: %d  ", menu_items[i].value);
                LCD_writeStr(buf);
                LCD_setCursor(17, i - (page * 4));
                LCD_writeInt(menu_items[i].value);
                if (i - (page * 4) == current_selection)
                {
                    LCD_setCursor(0, i - (page * 4));
                    LCD_writeChar('>');
                }
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            Flags.MenuUPD = 0;
        }
        if (Button_Single_Click[1] == 1)
        {
            current_selection = current_selection - 1;
            if (current_selection < 0)
            {
                current_selection = 3;
                page = page - 1;
                if (page < 0)
                {
                    page = floor((menu_items_count - 1) / 4);
                }
            }
            Flags.MenuUPD = 1;
            Button_Single_Click[1] = 0;
        }

        if (Button_Single_Click[2] == 1)
        {
            current_selection = current_selection + 1;
            if (current_selection > 3)
            {
                current_selection = 0;
                page = page + 1;
                if (page > floor((menu_items_count - 1) / 4))
                {
                    page = 0;
                }
            }
            Flags.MenuUPD = 1;
            Button_Single_Click[2] = 0;
        }
        if (Button_Single_Click[3] == 1)
        {
            if ((menu_items[current_selection + page * 4].value - menu_items[current_selection + page * 4].step) <= menu_items[current_selection + page * 4].min - 1 && Button_Single_Click[3] == 1)
            {
                menu_items[current_selection + page * 4].value = menu_items[current_selection + page * 4].max;
                Button_Single_Click[3] = 0;
                Flags.MenuUPD = 1;
                menu_items[current_selection + page * 4].upd = 1;
            }

            if ((menu_items[current_selection + page * 4].value - menu_items[current_selection + page * 4].step) >= menu_items[current_selection + page * 4].min && Button_Single_Click[3] == 1)
            {
                menu_items[current_selection + page * 4].value = menu_items[current_selection + page * 4].value - menu_items[current_selection + page * 4].step;
                Button_Single_Click[3] = 0;
                Flags.MenuUPD = 1;
                menu_items[current_selection + page * 4].upd = 1;
            }
        }
        if (Button_Single_Click[4] == 1)
        {
            if ((menu_items[current_selection + page * 4].value + menu_items[current_selection + page * 4].step) >= menu_items[current_selection + page * 4].max + 1 && Button_Single_Click[4] == 1)
            {
                menu_items[current_selection + page * 4].value = menu_items[current_selection + page * 4].min;
                Button_Single_Click[4] = 0;
                Flags.MenuUPD = 1;
                menu_items[current_selection + page * 4].upd = 1;
            }
            if ((menu_items[current_selection + page * 4].value + menu_items[current_selection + page * 4].step) <= menu_items[current_selection + page * 4].max && Button_Single_Click[4] == 1)
            {
                menu_items[current_selection + page * 4].value = menu_items[current_selection + page * 4].value + menu_items[current_selection + page * 4].step;
                Button_Single_Click[4] = 0;
                Flags.MenuUPD = 1;
                menu_items[current_selection + page * 4].upd = 1;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100)); // Добавить задержку для снижения нагрузки
    }
}

void LCD_ValueTask()
{
    int temp, hum, pres, co2__;
    int start = 1;
    while (1)
    {
        if (zigb == 0)
        {
            LCD_setCursor(0, 1);
            LCD_writeStr("-WAIT ZIGBEE START-");
            start = 0;
        }
        if (zigb == 1 && start == 0)
        {
            LCD_clearScreen();
            LCD_setCursor(0, 1);
            LCD_writeStr("----ZIGBEE START----");
            start = 1;
            vTaskDelay(pdMS_TO_TICKS(2000));
            LCD_clearScreen();
        }
        if ((zigb == 1 && menu_items[0].value <= meanings.Hour && menu_items[1].value >= meanings.Hour && Flags.MenuMod == 0) || (menu_items[2].value == 1 && menu_items[3].value == 1 && Flags.MenuMod == 0 && zigb == 1))
        {
            Flags.LcdValue = 1;
            temp = meanings.tempurature;
            hum = meanings.humidity;
            pres = meanings.pressure;
            co2__ = meanings.CO2_value;
            LCD_clearScreen();
            print_number(co2__, 10, 0);
            LCD_setCursor(14, 0);
            LCD_writeStr("CO2");
            LCD_setCursor(14, 1);
            LCD_writeStr("in PPM");
            if (co2__ > 1500)
            {
                for (int i = 0; i < 6; i++)
                {
                    LCD_backlightOff();
                    LCD_toggleBacklight();
                    vTaskDelay(pdMS_TO_TICKS(500));
                    LCD_backlightOn();
                    LCD_toggleBacklight();
                    vTaskDelay(pdMS_TO_TICKS(500));
                }
            }
            vTaskDelay(pdMS_TO_TICKS(5000));

            LCD_clearScreen();
            print_number(temp, 4, 0);
            LCD_setCursor(8, 0);
            LCD_writeStr("temperature");
            LCD_setCursor(8, 1);
            LCD_writeStr("in Celsius");
            vTaskDelay(pdMS_TO_TICKS(5000));

            LCD_clearScreen();
            print_number(hum, 4, 0);
            LCD_setCursor(8, 0);
            LCD_writeStr("humidity");
            LCD_setCursor(8, 1);
            LCD_writeStr("in percentag");
            vTaskDelay(pdMS_TO_TICKS(5000));

            LCD_clearScreen();
            print_number((int)(pres * 7.501), 7, 0);
            LCD_setCursor(11, 0);
            LCD_writeStr("pressure");
            LCD_setCursor(11, 1);
            LCD_writeStr("in mm mer");
            vTaskDelay(pdMS_TO_TICKS(5000));
            LCD_clearScreen();
            Flags.LcdValue = 0;
            Flags.TimeUPD = 1;
            vTaskDelay(pdMS_TO_TICKS(menu_items[5].value * 1000 - 100));
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void LCD_TimeTask()
{
    vTaskDelay(pdMS_TO_TICKS(60000));
    vTaskDelay(pdMS_TO_TICKS(10000));
    int hour_old = 0, minute_old = 0;
    while (1)
    {
        if ((menu_items[0].value <= meanings.Hour && menu_items[1].value >= meanings.Hour && Flags.LCDStatus == 0 && Flags.MenuMod == 0) || (menu_items[3].value == 1 && Flags.LCDStatus == 0 && Flags.MenuMod == 0))
        {
            vTaskDelay(pdMS_TO_TICKS(500));
            LCD_backlightOn();
            LCD_toggleBacklight();
            vTaskDelay(pdMS_TO_TICKS(500));
            Flags.LCDStatus = 1;
            ESP_LOGI(TAG, "LCD_ON");
            Flags.TimeUPD = 1;
        }
        if (((menu_items[0].value > meanings.Hour) || (menu_items[1].value < meanings.Hour)) && (Flags.LCDStatus == 1 && menu_items[3].value == 0 && Flags.MenuMod == 0))
        {
            vTaskDelay(pdMS_TO_TICKS(500));
            LCD_backlightOff();
            LCD_toggleBacklight();
            vTaskDelay(pdMS_TO_TICKS(500));
            Flags.LCDStatus = 0;
            ESP_LOGI(TAG, "LCD_off");
            Flags.TimeUPD = 0;
        }
        if (zigb == 1 && Flags.LCDStatus == 1 && Flags.MenuMod == 0 && Flags.LcdValue == 0)
        {
            if ((hour_old != meanings.Hour) || (minute_old != meanings.minute) || (Flags.TimeUPD == 1))
            {
                LCD_clearScreen();
                if (meanings.Hour < 10)
                {
                    print_number(0, 6, 0);
                    print_number(meanings.Hour, 9, 0);
                }
                else
                {
                    print_number(meanings.Hour, 9, 0);
                }

                if (meanings.minute < 10)
                {
                    print_number(0, 14, 0);
                    print_number(meanings.minute, 14, 0);
                }
                else
                {
                    print_number(meanings.minute, 14, 0);
                }
                hour_old = meanings.Hour;
                minute_old = meanings.minute;
                Flags.TimeUPD = 0;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void CULLER_TASK()
{
    while (1)
    {
        if ( menu_items[6].value == 1)
        {
            Flags.cul = ! Flags.cul;
            gpio_set_level(CULER_GPIO, Flags.cul);
        }


        if (menu_items[6].value == 0 && Flags.cul == 1)
        {
            Flags.cul = 0;
            gpio_set_level(CULER_GPIO, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(menu_items[7].value*1000));
    }
}

esp_err_t bmx280_dev_init(bmx280_t **bmx280, i2c_master_bus_handle_t bus_handle)
{
    *bmx280 = bmx280_create_master(bus_handle);
    if (!*bmx280)
    {
        ESP_LOGE("test", "Could not create bmx280 driver.");
        return ESP_FAIL;
    }

    ESP_ERROR_CHECK(bmx280_init(*bmx280));
    bmx280_config_t bmx_cfg = BMX280_DEFAULT_CONFIG;
    ESP_ERROR_CHECK(bmx280_configure(*bmx280, &bmx_cfg));
    return ESP_OK;
}

void bmp280()
{
    float temp, pres, hum;
    while (1)
    {
        do
        {
            vTaskDelay(pdMS_TO_TICKS(1));
        } while (bmx280_isSampling(bmx280) != false);
        ESP_ERROR_CHECK(bmx280_readoutFloat(bmx280, &temp, &pres, &hum));
        if (temp > 0 && pres > 0 && hum > 0)
        {
            pres = pres / 1000;
            meanings.humidity = hum;
            meanings.pressure = pres;
            meanings.tempurature = temp;
            Flags.PTHFlag = 1;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void mhz_init()
{
    int ret;
    const uart_config_t uart_config = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ret = uart_param_config(UART_NUM_1, &uart_config);
    ESP_LOGI(TAG, "art_param_config: %u  ", ret);
    ret = uart_set_pin(UART_NUM_1, TXD_PIN, RXD_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    ESP_LOGI(TAG, "uart_set_pin: %u  ", ret);
    ret = uart_driver_install(UART_NUM_1, RX_BUF_SIZE * 2, RX_BUF_SIZE * 2, 0, NULL, 0);
    ESP_LOGI(TAG, "uart_driver_install: %u  ", ret);
}

void tx_mhz()
{
    vTaskDelay(pdMS_TO_TICKS(60000));
    while (1)
    {
        int ret;
        ret = uart_write_bytes(UART_NUM_1, CO2req, sizeof(CO2req));
        ESP_LOGI(TAG, "uart_write_bytes: %u  ", ret);
        vTaskDelay(5000 / portTICK_PERIOD_MS);
    }
}
void rx_mhz()
{
    uint8_t buf[9];
    while (1)
    {
        int ret = uart_read_bytes(UART_NUM_1, buf, sizeof(buf), 500);
        if (ret == sizeof(buf))
        {
            uint8_t checksum = 0;
            for (int i = 1; i < 8; i++)
            {
                checksum += buf[i];
            }
            checksum = 0xFF - checksum + 1;
            if (checksum == buf[8])
            {
                int raw_co2 = (buf[2] << 8) | buf[3];
                if (raw_co2 > 1 && raw_co2 < 5000 && raw_co2 != 500)
                {
                    meanings.CO2_value = (buf[2] << 8) | buf[3];
                    ESP_LOGI(TAG, "CO2: %u ppm", meanings.CO2_value);
                    Flags.Co2Flag = 1;
                }
            }
            else
            {
                ESP_LOGE(TAG, "CO2 checksum error");
            }
        }
        else if (ret > 0)
        {
            ESP_LOGE(TAG, "Incomplete CO2 data: %d bytes", ret);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void button_single_click_cb(void *arg, void *usr_data)
{
    int i;
    i = usr_data;
    ESP_LOGI(TAG, "BUTTON_SINGLE_CLICK %u", i);
    Button_Single_Click[i] = 1;
}

static void BUTTON_LONG_PRESS_HOLD_cb(void *arg, void *usr_data)
{
    int i;
    i = usr_data;
    ESP_LOGI(TAG, "BUTTON_LONG_PRESS_HOLD %u", i);
    Button_Longe_Click[i] = 1;
}

void update_attribute()
{

    while (1)
    {
        while (zigb == 0 && Flags.PTHFlag == 1 && Flags.Co2Flag == 1)
        {
            xTaskCreateStatic(zigbee_main, "Zigbee_main", sizeof(xStack_Zigbee), NULL, 9, xStack_Zigbee, &xTaskBuffer_Zigbee);
            zigb = 1;
        }
        if (zigb == 1)
        {
            int16_t temp_ = zb_temperature_to_s16(meanings.tempurature);
            int16_t pres_ = zb_pressure_to_s16(meanings.pressure);
            uint16_t hum_ = zb_humidity_to_s16(meanings.humidity);
            float co2_ = zb_co2_to_s16(meanings.CO2_value);
            ESP_LOGI(TAG, "CO2: %.10f  ", co2_);
            ESP_LOGI(TAG, "HUMIDITY: %u  ", hum_);
            if (Flags.PTHFlag == 1 && ((menu_items[2].value == 1) || (menu_items[0].value <= meanings.Hour && menu_items[1].value >= meanings.Hour)))
            {
                esp_zb_zcl_status_t state_tmp = esp_zb_zcl_set_attribute_val(HA_ESP_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, &temp_, false);
                ESP_LOGI(TAG, "Temp status: 0x%X", state_tmp);

                esp_zb_zcl_status_t state_hum = esp_zb_zcl_set_attribute_val(HA_ESP_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID, &hum_, false);
                ESP_LOGI(TAG, "Hum status: 0x%X", state_hum);

                esp_zb_zcl_status_t state_press = esp_zb_zcl_set_attribute_val(HA_ESP_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_PRESSURE_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_PRESSURE_MEASUREMENT_VALUE_ID, &pres_, false);
                ESP_LOGI(TAG, "Press status: 0x%X", state_press);
                Flags.PTHFlag = 0;
            }

            if (Flags.Co2Flag == 1 && ((menu_items[2].value == 1) || (menu_items[0].value <= meanings.Hour && menu_items[1].value >= meanings.Hour)))
            {
                esp_zb_zcl_status_t state_CO2 = esp_zb_zcl_set_attribute_val(HA_ESP_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_CARBON_DIOXIDE_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_CARBON_DIOXIDE_MEASUREMENT_MEASURED_VALUE_ID, &co2_, false);
                ESP_LOGI(TAG, "CO2 status: 0x%X", state_CO2);
                Flags.Co2Flag = 0;
            }

            vTaskDelay(pdMS_TO_TICKS(freqZigbee * 1000 - 100));
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void app_main(void)
{
    esp_zb_platform_config_t config = {
        .radio_config = ESP_ZB_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_ZB_DEFAULT_HOST_CONFIG(),
    };
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));
    ESP_ERROR_CHECK(esp_event_loop_create_default());
#if RTCI2C_LIBRARY_I2C_BUS_INIT
    /* Allow the rtci2c library to initialize the i2c bus */
    config.port = ESP_I2C_PORT;
    config.pin_sda = ESP_I2C_SDA;
    config.pin_scl = ESP_I2C_SCL;

#else
    /* Initialize the i2c bus the way we want. Optionally keep the "bus"
       pointer to allow the use of the same bus instance for other i2c
       device communication. */
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = ESP_I2C_PORT,
        .sda_io_num = ESP_I2C_SDA,
        .scl_io_num = ESP_I2C_SCL,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&bus_cfg, &i2c_bus) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize I2C bus");
    }
    HW_84_config.bus = &i2c_bus;
#endif
    LCD_init(LCD_ADDR, ESP_I2C_SDA, ESP_I2C_SCL, LCD_COLS, LCD_ROWS, i2c_bus);

    ESP_ERROR_CHECK(bmx280_dev_init(&bmx280, i2c_bus));
    ESP_ERROR_CHECK(bmx280_setMode(bmx280, BMX280_MODE_CYCLE));

    mhz_init();
    Flags.LCDStatus = 1;
    Flags.MenuMod = 0;
    button_config_t gpio_btn_UP_cfg = {
        .type = BUTTON_TYPE_GPIO,
        .long_press_time = CONFIG_BUTTON_LONG_PRESS_TIME_MS,
        .short_press_time = CONFIG_BUTTON_SHORT_PRESS_TIME_MS,
        .gpio_button_config = {
            .gpio_num = UP_BUTTON_GPIO,
            .active_level = 0,
        },
    };

    button_config_t gpio_btn_DWN_cfg = {
        .type = BUTTON_TYPE_GPIO,
        .long_press_time = CONFIG_BUTTON_LONG_PRESS_TIME_MS,
        .short_press_time = CONFIG_BUTTON_SHORT_PRESS_TIME_MS,
        .gpio_button_config = {
            .gpio_num = DWN_BUTTON_GPIO,
            .active_level = 0,
        },
    };

    button_config_t gpio_btn_LFT_cfg = {
        .type = BUTTON_TYPE_GPIO,
        .long_press_time = CONFIG_BUTTON_LONG_PRESS_TIME_MS,
        .short_press_time = CONFIG_BUTTON_SHORT_PRESS_TIME_MS,
        .gpio_button_config = {
            .gpio_num = LFT_BUTTON_GPIO,
            .active_level = 0,
        },
    };

    button_config_t gpio_btn_RHT_cfg = {
        .type = BUTTON_TYPE_GPIO,
        .long_press_time = CONFIG_BUTTON_LONG_PRESS_TIME_MS,
        .short_press_time = CONFIG_BUTTON_SHORT_PRESS_TIME_MS,
        .gpio_button_config = {
            .gpio_num = RHT_BUTTON_GPIO,
            .active_level = 0,
        },
    };

    button_config_t gpio_btn_MID_cfg = {
        .type = BUTTON_TYPE_GPIO,
        .long_press_time = CONFIG_BUTTON_LONG_PRESS_TIME_MS,
        .short_press_time = CONFIG_BUTTON_SHORT_PRESS_TIME_MS,
        .gpio_button_config = {
            .gpio_num = MID_BUTTON_GPIO,
            .active_level = 0,
        },
    };

    button_event_config_t cfg = {
        .event = BUTTON_LONG_PRESS_START,
        .event_data.long_press.press_time = 2000,
    };
    button_handle_t gpio_btn_UP = iot_button_create(&gpio_btn_UP_cfg);
    button_handle_t gpio_btn_DWN = iot_button_create(&gpio_btn_DWN_cfg);
    button_handle_t gpio_btn_LFT = iot_button_create(&gpio_btn_LFT_cfg);
    button_handle_t gpio_btn_RHT = iot_button_create(&gpio_btn_RHT_cfg);
    button_handle_t gpio_btn_MID = iot_button_create(&gpio_btn_MID_cfg);
    iot_button_register_cb(gpio_btn_UP, BUTTON_SINGLE_CLICK, button_single_click_cb, 1);
    iot_button_register_cb(gpio_btn_DWN, BUTTON_SINGLE_CLICK, button_single_click_cb, 2);
    iot_button_register_cb(gpio_btn_LFT, BUTTON_SINGLE_CLICK, button_single_click_cb, 3);
    iot_button_register_cb(gpio_btn_RHT, BUTTON_SINGLE_CLICK, button_single_click_cb, 4);
    iot_button_register_cb(gpio_btn_MID, BUTTON_SINGLE_CLICK, button_single_click_cb, 5);

    iot_button_register_cb(gpio_btn_UP, BUTTON_LONG_PRESS_HOLD, BUTTON_LONG_PRESS_HOLD_cb, 1);
    iot_button_register_cb(gpio_btn_DWN, BUTTON_LONG_PRESS_HOLD, BUTTON_LONG_PRESS_HOLD_cb, 2);
    iot_button_register_cb(gpio_btn_LFT, BUTTON_LONG_PRESS_HOLD, BUTTON_LONG_PRESS_HOLD_cb, 3);
    iot_button_register_cb(gpio_btn_RHT, BUTTON_LONG_PRESS_HOLD, BUTTON_LONG_PRESS_HOLD_cb, 4);
    iot_button_register_cb(gpio_btn_MID, BUTTON_LONG_PRESS_START, BUTTON_LONG_PRESS_HOLD_cb, 5);

     gpio_set_direction(CULER_GPIO, GPIO_MODE_OUTPUT);

    StartTime = read_nvs_int("StartTime");
    EndTime = read_nvs_int("EndTime");
    WorkNight = read_nvs_int("WorkNight");
    NightDispOn = read_nvs_int("NightDispOn");
    freqZigbee = read_nvs_int("freqZigbee");
    freqDisp = read_nvs_int("freqDisp");
    cooler = read_nvs_int("cooler");
    freqCooler = read_nvs_int("freqCooler");
    // Инициализация массива элементов меню
    MenuItem items[] = {
        {"StartTime", StartTime, 0, 24, 1, 0},
        {"EndTime", EndTime, 0, 24, 1, 0},
        {"WorkNight", WorkNight, 0, 1, 1, 0},
        {"NightDispOn", NightDispOn, 0, 1, 1, 0},
        {"freqZigbee", freqZigbee, 0, 180, 1, 0},
        {"freqDisp", freqDisp, 0, 180, 1, 0},
        {"cooler", cooler, 0, 1, 1, 0},
        {"freqCooler", freqCooler, 0, 180, 1, 0},
    };

    menu_items_count = sizeof(items) / sizeof(MenuItem);

    // Копируем данные из локального массива в глобальный
    for (int i = 0; i < menu_items_count; i++)
    {
        menu_items[i] = items[i];
    }
    esp_zb_set_trace_level_mask(ESP_ZB_TRACE_LEVEL_DEBUG, ESP_ZB_TRACE_SUBSYSTEM_ZBDIRECT);

    LCD_createCustomChar(0, customChar0);
    LCD_createCustomChar(1, customChar1);
    LCD_createCustomChar(2, customChar2);
    LCD_createCustomChar(3, customChar3);
    LCD_createCustomChar(4, customChar4);
    LCD_createCustomChar(5, customChar5);
    LCD_createCustomChar(6, customChar6);
    LCD_createCustomChar(7, customChar7);

     xTaskCreateStatic(CULLER_TASK, "Culler", sizeof(xStack_CULLER) / sizeof(StackType_t), NULL, 1, xStack_CULLER, &xTaskBuffer_CULLER);
    xTaskCreateStatic(LCD_TimeTask, "LCDTime", sizeof(xStack_LCDTime) / sizeof(StackType_t), NULL, 3, xStack_LCDTime, &xTaskBuffer_LCDTime);
    xTaskCreateStatic(LCD_MenuTask, "LCDMenu", sizeof(xStack_LCDMenu) / sizeof(StackType_t), NULL, 2, xStack_LCDMenu, &xTaskBuffer_LCDMenu);
    xTaskCreateStatic(LCD_ValueTask, "LCDValue", sizeof(xStack_LCDValue) / sizeof(StackType_t), NULL, 2, xStack_LCDValue, &xTaskBuffer_LCDValue);
    xTaskCreateStatic(HW_84, "HW_84", sizeof(xStack_HW84) / sizeof(StackType_t), NULL, 3, xStack_HW84, &xTaskBuffer_HW84);
    xTaskCreateStatic(bmp280, "BME280", sizeof(xStack_BMP280) / sizeof(StackType_t), NULL, 4, xStack_BMP280, &xTaskBuffer_BMP280);
    xTaskCreateStatic(tx_mhz, "tx_mhz", sizeof(xStack_TxMHZ) / sizeof(StackType_t), NULL, 5, xStack_TxMHZ, &xTaskBuffer_TxMHZ);
    xTaskCreateStatic(rx_mhz, "rx_mhz", sizeof(xStack_RxMHZ) / sizeof(StackType_t), NULL, 6, xStack_RxMHZ, &xTaskBuffer_RxMHZ);
    xTaskCreateStatic(update_attribute, "Update_attribute", sizeof(xStack_UpdateAttr) / sizeof(StackType_t), NULL, 8, xStack_UpdateAttr, &xTaskBuffer_UpdateAttr);
}
