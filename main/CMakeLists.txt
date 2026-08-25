 set(srcs "main.c" "my_platform.c" "stepper_motor_encoder.c")
   set(requires "bluepad32" "btstack" "esp_driver_rmt" "esp_driver_gpio")
   idf_component_register(SRCS "${srcs}"
                       INCLUDE_DIRS "."
                       REQUIRES "${requires}")
