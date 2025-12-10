idf_component_register(
                        SRCS main.c
                        REQUIRES micro_ros_espidf_component esp32s2_usbcdc_logging esp32s2_usbcdc_transport tinyusb 
                        PRIV_REQUIRES driver
                        INCLUDE_DIRS "."
)
