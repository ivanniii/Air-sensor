idf_component_register(
    SRC_DIRS  "." "library/esp-zigbee-sdk-main/examples/common/zcl_utility/src"
                #   "library/esp-zigbee-sdk-main/examples/common/light_driver/src"
                   "library/esp-zigbee-sdk-main/examples/common/switch_driver/src"
                   "library/esp-zigbee-sdk-main/examples/common/temp_sensor_driver/src"
                   "library/esp-idf-bmx280-master"
                   "library/esp-idf-bmx280-master/include"
                   "library/esp32-idf-hd44780-main"
                   "library/rtci2c/lib"
              
    INCLUDE_DIRS "." "library/esp-zigbee-sdk-main/examples/common/zcl_utility/include"
                    # "library/esp-zigbee-sdk-main/examples/common/light_driver/include"
                    "library/esp-zigbee-sdk-main/examples/common/switch_driver/include"
                    "library/esp-zigbee-sdk-main/examples/common/temp_sensor_driver/include"
                    "library/esp-idf-bmx280-master/include"
                   "library/esp-idf-bmx280-master"
                    "library/rtci2c/include"
                    "library/rtci2c/lib"
                    "library/esp32-idf-hd44780-main/include"
    
)