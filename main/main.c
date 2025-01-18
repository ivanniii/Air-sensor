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

//#include "light_driver.h"
#include "switch_driver.h"
#include "temp_sensor_driver.h"

#include "air_sensor.h"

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
bmx280_t* bmx280 = NULL;
uint16_t CO2_value = 0, raw;

#define TXD_PIN (GPIO_NUM_5)
#define RXD_PIN (GPIO_NUM_4)
static const int RX_BUF_SIZE = 1024;
char CO2req[] = {0xFF, 0x01, 0x86, 0x00, 0x00, 0x00, 0x00, 0x0, 0x79}; 

QueueHandle_t xQueue_hour,xQueue_minute,xQueue_tempurature,xQueue_co2,xQueue_pressure,xQueue_humitidy;

static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask)
{
    ESP_RETURN_ON_FALSE(esp_zb_bdb_start_top_level_commissioning(mode_mask) == ESP_OK, ,
                        TAG, "Failed to start Zigbee bdb commissioning");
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
    uint16_t undefined_value;
    undefined_value = 0x8000;
    esp_zb_cluster_list_t *cluster_list = esp_zb_zcl_cluster_list_create();
    esp_zb_attribute_list_t *esp_zb_basic_cluster = esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_BASIC);
    ESP_ERROR_CHECK(esp_zb_basic_cluster_add_attr(esp_zb_basic_cluster, ESP_ZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, MANUFACTURER_NAME));
    ESP_ERROR_CHECK(esp_zb_basic_cluster_add_attr(esp_zb_basic_cluster, ESP_ZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID,MODEL_IDENTIFIER));

    esp_zb_attribute_list_t *temp_cluster = esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT);
   ESP_ERROR_CHECK( esp_zb_temperature_meas_cluster_add_attr(temp_cluster,ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_MIN_VALUE_ID,  &undefined_value ));
   ESP_ERROR_CHECK( esp_zb_temperature_meas_cluster_add_attr(temp_cluster,ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_MAX_VALUE_ID,  &undefined_value ));
   ESP_ERROR_CHECK( esp_zb_temperature_meas_cluster_add_attr(temp_cluster,ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID,  &undefined_value ));

    esp_zb_attribute_list_t *humid_cluster = esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT);
   ESP_ERROR_CHECK( esp_zb_humidity_meas_cluster_add_attr(humid_cluster,ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_MIN_VALUE_ID,&undefined_value  ));
    ESP_ERROR_CHECK(esp_zb_humidity_meas_cluster_add_attr(humid_cluster,ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_MAX_VALUE_ID,&undefined_value  ));
    ESP_ERROR_CHECK(esp_zb_humidity_meas_cluster_add_attr(humid_cluster,ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID,&undefined_value  ));

    esp_zb_attribute_list_t *pressure_cluster = esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_PRESSURE_MEASUREMENT);
    ESP_ERROR_CHECK(esp_zb_pressure_meas_cluster_add_attr(pressure_cluster,ESP_ZB_ZCL_ATTR_PRESSURE_MEASUREMENT_MIN_VALUE_ID,&undefined_value  ));
    ESP_ERROR_CHECK(esp_zb_pressure_meas_cluster_add_attr(pressure_cluster,ESP_ZB_ZCL_ATTR_PRESSURE_MEASUREMENT_MAX_VALUE_ID,&undefined_value  ));
    ESP_ERROR_CHECK(esp_zb_pressure_meas_cluster_add_attr(pressure_cluster, ESP_ZB_ZCL_ATTR_PRESSURE_MEASUREMENT_VALUE_ID,&undefined_value  ));

    esp_zb_attribute_list_t *carbon_dioxide_cluster = esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_CARBON_DIOXIDE_MEASUREMENT);
    ESP_ERROR_CHECK(esp_zb_carbon_dioxide_measurement_cluster_add_attr(carbon_dioxide_cluster,ESP_ZB_ZCL_ATTR_CARBON_DIOXIDE_MEASUREMENT_MIN_MEASURED_VALUE_ID,&undefined_value  ));
    ESP_ERROR_CHECK(esp_zb_carbon_dioxide_measurement_cluster_add_attr(carbon_dioxide_cluster,ESP_ZB_ZCL_ATTR_CARBON_DIOXIDE_MEASUREMENT_MAX_MEASURED_VALUE_ID,&undefined_value  ));
    ESP_ERROR_CHECK(esp_zb_carbon_dioxide_measurement_cluster_add_attr(carbon_dioxide_cluster,ESP_ZB_ZCL_ATTR_CARBON_DIOXIDE_MEASUREMENT_MEASURED_VALUE_ID,&undefined_value  ));


    esp_zb_cluster_list_add_basic_cluster(cluster_list, esp_zb_basic_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE); 
    esp_zb_cluster_list_add_temperature_meas_cluster(cluster_list,temp_cluster,ESP_ZB_ZCL_CLUSTER_SERVER_ROLE  );
    esp_zb_cluster_list_add_humidity_meas_cluster(cluster_list,humid_cluster,ESP_ZB_ZCL_CLUSTER_SERVER_ROLE );
    esp_zb_cluster_list_add_pressure_meas_cluster(cluster_list,pressure_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_cluster_list_add_carbon_dioxide_measurement_cluster(cluster_list,carbon_dioxide_cluster,ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    return cluster_list;
}

static esp_zb_ep_list_t *custom_ep_list_()
{
    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t endpoint_config = {
        .endpoint =  HA_ESP_SENSOR_ENDPOINT,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID,
        .app_device_version = 0};
    esp_zb_ep_list_add_ep(ep_list, custom_claster_list_create(), endpoint_config);
    return ep_list;
}





void zigbee_main()
{
  while(1){
    esp_zb_cfg_t zb_nwk_cfg = ESP_ZB_ZED_CONFIG();
    esp_zb_init(&zb_nwk_cfg);
    esp_zb_ep_list_t *esp_zb_sensor_ep=custom_ep_list_();
    esp_zb_device_register(esp_zb_sensor_ep);
esp_zb_zcl_reporting_info_t reporting_info = {
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
        .ep = HA_ESP_SENSOR_ENDPOINT,
        .cluster_id = ESP_ZB_HA_CUSTOM_ATTR_DEVICE_ID,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .dst.profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .u.send_info.min_interval = 1,
        .u.send_info.max_interval = 0,
        .u.send_info.def_min_interval = 1,
        .u.send_info.def_max_interval = 0,
        .u.send_info.delta.u16 = 100,
        .attr_id = ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID,
        .manuf_code = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC,
    };

    esp_zb_zcl_update_reporting_info(&reporting_info);

    esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK);
    ESP_ERROR_CHECK(esp_zb_start(false));

    esp_zb_stack_main_loop();
}
}


void HW_84(){
    
    
rtci2c_context *ctx = rtci2c_init(RTCI2C_DEVICE_DS3231, DEVICE_I2C_ADDRESS, &HW_84_config);
   if(NULL == ctx)
   {
      ESP_LOGE("RTCI2C", "Initialization failed");
   }
   else
   {
    
      struct tm t;
while(1){
     
      
         if(!rtci2c_get_datetime(ctx, &t))
         {
            ESP_LOGE(TAG, "Date/tate query failed");
         }
         else
         {
            // ESP_LOGI(TAG, "Current: %02u/%02u/%u %u:%02u:%02u",
            //    t.tm_mday, t.tm_mon, t.tm_year, t.tm_hour, t.tm_min, t.tm_sec);   
               xQueueSend(xQueue_hour,&t.tm_hour,0);
               xQueueSend(xQueue_minute,&t.tm_min,0);

         }
         vTaskDelay(pdMS_TO_TICKS(100));
   }
   }


}


void print_data(){
  while(1){
     int hour,minute, co;
     float temp, pres, hum;
     xQueueReceive(xQueue_hour,&hour,10);
     xQueueReceive(xQueue_minute,&minute,10);
     xQueueReceive(xQueue_co2,&co,10);
     xQueueReceive(xQueue_tempurature,&temp,10);
     xQueueReceive(xQueue_pressure,&pres,10);
     xQueueReceive(xQueue_humitidy,&hum,10);
     ESP_LOGI(TAG,"HOUR: %u  ",hour );
     ESP_LOGI(TAG,"MINUTE: %02u ",minute );
     ESP_LOGI(TAG,"Tempurature: %f ",temp );
     ESP_LOGI(TAG,"Pressure: %f ",pres );
     ESP_LOGI(TAG,"Humitidy: %f ",hum );  
     ESP_LOGI(TAG,"CO2: %u ",co );  
    //sensair_get_info();
    vTaskDelay(100);
  }
}




void LCD_DemoTask(void *param)
{
  char txtBuf[8];
  while (true)
  {
    int row = 0, col = 0;
    LCD_home();
    LCD_clearScreen();
    LCD_writeStr("----- 20x4 LCD -----");
    LCD_setCursor(0, 1);
    LCD_writeStr("LCD Library Demo");
    LCD_setCursor(12, 3);
    LCD_writeStr("Time: ");
    for (int i = 10; i >= 0; i--)
    {
      LCD_setCursor(18, 3);
      sprintf(txtBuf, "%02d", i);
      printf(txtBuf);
      LCD_writeStr(txtBuf);
      vTaskDelay(1000 / portTICK_RATE_MS);
    }

    for (int i = 0; i < 80; i++)
    {
      LCD_clearScreen();
      LCD_setCursor(col, row);
      LCD_writeChar('*');

      if (i >= 19)
      {
        row = (i + 1) / 20;
      }
      if (col++ >= 19)
      {
        col = 0;
      }

      vTaskDelay(50 / portTICK_RATE_MS);
    }
  }
}



esp_err_t bmx280_dev_init(bmx280_t** bmx280,i2c_master_bus_handle_t bus_handle)
{
    *bmx280 = bmx280_create_master(bus_handle);
    if (!*bmx280) { 
        ESP_LOGE("test", "Could not create bmx280 driver.");
        return ESP_FAIL;
    }
    
    ESP_ERROR_CHECK(bmx280_init(*bmx280));
    bmx280_config_t bmx_cfg = BMX280_DEFAULT_CONFIG;
    ESP_ERROR_CHECK(bmx280_configure(*bmx280, &bmx_cfg));
    return ESP_OK;
}



void bmp280(){
  float temp, pres, hum;
  while(1){
    do {
      vTaskDelay(pdMS_TO_TICKS(1));
    } while(bmx280_isSampling(bmx280)!=false);

    ESP_ERROR_CHECK( bmx280_readoutFloat(bmx280, &temp, &pres, &hum));
    pres=pres/133.3224;
    xQueueSend(xQueue_tempurature,&temp,10);
    xQueueSend(xQueue_pressure,&pres,10);
    xQueueSend(xQueue_humitidy,&hum,10);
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
   ret= uart_param_config(UART_NUM_1, &uart_config);
   ESP_LOGI(TAG,"art_param_config: %u  ", ret );
   ret=  uart_set_pin(UART_NUM_1, TXD_PIN, RXD_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE); 
   ESP_LOGI(TAG,"uart_set_pin: %u  ", ret );  
   ret=  uart_driver_install(UART_NUM_1, RX_BUF_SIZE * 2, 0, 0, NULL, 0);
 ESP_LOGI(TAG,"uart_driver_install: %u  ", ret );
}

void tx_mhz(){
  while(1){
int ret;
ret=uart_write_bytes(UART_NUM_1,CO2req,sizeof(CO2req) );
ESP_LOGI(TAG,"uart_write_bytes: %u  ", ret );
vTaskDelay(5000 / portTICK_PERIOD_MS);
}



}
void rx_mhz(){

int ret;
char buf[16];
char check;
while(1){

  ret=uart_read_bytes(UART_NUM_1,&buf,15,500);
  ESP_LOGI(TAG,"uart_read_bytes: %u  ", ret );
  ESP_LOGI(TAG,"uart_read_bytes: %c  ", (uint16_t)buf );
  if(ret>0){
    //buf[ret]=0;
    if( buf[2] * 256 +  buf[3] < 5001 && buf[2] * 256 +  buf[3]>0){
      for(int i = 1; i < 9; i++)
      {
        check += buf[i];
      }
      check= 0xFF - check;
      check+=1;
      ESP_LOGI(TAG,"CHECKSUM: %u  ", (uint16_t)check );
      //if(check==0x79){
        CO2_value =  buf[2] * 256 +  buf[3] ;
        xQueueSend(xQueue_co2,&CO2_value,0);
     // }
    }
  }
}
}



static void button_single_click_cb(void *arg,void *usr_data)
{
    ESP_LOGI(TAG, "BUTTON_SINGLE_CLICK");
}

static void UTTON_LONG_PRESS_HOLD_cb(void *arg,void *usr_data)
{
    ESP_LOGI(TAG, "UTTON_LONG_PRESS_HOLD");
}

void update_attribute()
{
    while(1)
    {
    int hour,minute, co;
     float temp, pres, hum;
     xQueueReceive(xQueue_hour,&hour,10);
     xQueueReceive(xQueue_minute,&minute,10);
     xQueueReceive(xQueue_co2,&co,10);
     xQueueReceive(xQueue_tempurature,&temp,10);
     xQueueReceive(xQueue_pressure,&pres,10);
     xQueueReceive(xQueue_humitidy,&hum,10);
            /* Write new temperature value */
            esp_zb_zcl_status_t state_tmp = esp_zb_zcl_set_attribute_val(HA_ESP_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, &temp, false);
            
            /* Check for error */
            if(state_tmp != ESP_ZB_ZCL_STATUS_SUCCESS)
            {
                ESP_LOGE(TAG, "Setting temperature attribute failed!");
            }
            
            /* Write new humidity value */
            esp_zb_zcl_status_t state_hum = esp_zb_zcl_set_attribute_val(HA_ESP_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID, &hum, false);
            
            /* Check for error */
            if(state_hum != ESP_ZB_ZCL_STATUS_SUCCESS)
            {
                ESP_LOGE(TAG, "Setting humidity attribute failed!");
            }

            /* Write new pressure value */
            esp_zb_zcl_status_t state_press = esp_zb_zcl_set_attribute_val(HA_ESP_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_PRESSURE_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_PRESSURE_MEASUREMENT_VALUE_ID, &pres, false);
            
            /* Check for error */
            if(state_press != ESP_ZB_ZCL_STATUS_SUCCESS)
            {
                ESP_LOGE(TAG, "Setting pressure attribute failed!");
        }

         esp_zb_zcl_status_t state_CO2 = esp_zb_zcl_set_attribute_val(HA_ESP_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_CARBON_DIOXIDE_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,ESP_ZB_ZCL_ATTR_CARBON_DIOXIDE_MEASUREMENT_MEASURED_VALUE_ID, &pres, false);
            
            /* Check for error */
            if(state_CO2 != ESP_ZB_ZCL_STATUS_SUCCESS)
            {
                ESP_LOGE(TAG, "Setting CO2 attribute failed!");
        }
        vTaskDelay(5000 / portTICK_PERIOD_MS);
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
    ESP_ERROR_CHECK(esp_event_loop_create_default() );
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
 if(i2c_new_master_bus(&bus_cfg, &i2c_bus) != ESP_OK)
   {
      ESP_LOGE(TAG, "Failed to initialize I2C bus");
   }
   HW_84_config.bus = &i2c_bus;
   #endif
LCD_init(LCD_ADDR, ESP_I2C_SDA, ESP_I2C_SCL, LCD_COLS, LCD_ROWS,i2c_bus);

ESP_ERROR_CHECK(bmx280_dev_init(&bmx280,i2c_bus));
ESP_ERROR_CHECK(bmx280_setMode(bmx280, BMX280_MODE_CYCLE));

xQueue_co2=xQueueCreate(1, sizeof( int));
xQueue_hour = xQueueCreate(1, sizeof( int));
xQueue_minute = xQueueCreate(1,sizeof( int));
xQueue_tempurature=xQueueCreate(1, sizeof( float));
xQueue_pressure=xQueueCreate(1, sizeof( float));
xQueue_humitidy=xQueueCreate(1, sizeof(float));
mhz_init();

button_config_t gpio_btn_cfg = {
    .type = BUTTON_TYPE_GPIO,
    .long_press_time = CONFIG_BUTTON_LONG_PRESS_TIME_MS,
    .short_press_time = CONFIG_BUTTON_SHORT_PRESS_TIME_MS,
    .gpio_button_config = {
        .gpio_num = 1,
        .active_level = 0,
    },
};

button_event_config_t cfg = {
    .event = BUTTON_LONG_PRESS_START,
    .event_data.long_press.press_time = 2000,
};
button_handle_t gpio_btn = iot_button_create(&gpio_btn_cfg);
iot_button_register_cb(gpio_btn, BUTTON_SINGLE_CLICK, button_single_click_cb,NULL);
iot_button_register_event_cb(gpio_btn,  cfg, UTTON_LONG_PRESS_HOLD_cb,NULL);




xTaskCreate(&LCD_DemoTask, "LCD", 2048, NULL, 1, NULL);
xTaskCreate(HW_84, "HW_84", 8192, NULL, 2, NULL);
xTaskCreate(bmp280, "BME280", 2048, NULL, 3, NULL);
xTaskCreate(tx_mhz, "tx_mhz", 8192, NULL, 4, NULL);
xTaskCreate(rx_mhz, "rx_mhz", 8192, NULL,4, NULL);
xTaskCreate(print_data, "data", 8192, NULL, 5, NULL);
xTaskCreate(update_attribute, "Update_attribute_value", 4096, NULL, 6, NULL);
 xTaskCreate(zigbee_main, "Zigbee_main", 8192, NULL,7, NULL);
}


