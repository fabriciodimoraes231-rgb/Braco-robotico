idf_component_register(
    SRCS "main.c" "pca9685.c" "joints.c" "calib.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_i2c esp_driver_gpio freertos log micro_ros_espidf_component
)
