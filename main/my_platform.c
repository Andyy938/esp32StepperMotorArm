// Example file - Public Domain
// Need help? https://tinyurl.com/bluepad32-help

//working
#include <string.h>
#include "driver/rmt_tx.h"
#include "driver/gpio.h"
#include "stepper_motor_encoder.h"
#include <uni.h>
#include "stepper_motor_encoder.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdio.h>
//#include "vars.h"


//DEFINE GENERAL STEPPER MOTOR VARS
#define STEP_MOTOR_SPIN_DIR_CLOCKWISE 0
#define STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE !STEP_MOTOR_SPIN_DIR_CLOCKWISE
#define STEP_MOTOR_RESOLUTION_HZ 1000000


//NEMA 23 DEFINITIONS
//turn table stepper motor
#define STEP_MOTOR_GPIO_TTABLE_DIR      18
#define STEP_MOTOR_GPIO_TTABLE_STEP     5

#define STEP_MOTOR_GPIO_FIRST_DRIVE_DIR 21
#define STEP_MOTOR_GPIO_FIRST_DRIVE_STEP 19

#define STEP_MOTOR_GPIO_SECOND_DRIVE_DIR 23
#define STEP_MOTOR_GPIO_SECOND_DRIVE_STEP 22

/*
//NEMA 17 DEFINITIONS
#define STEP_MOTOR_GPIO_LDIFF_DIR 27
#define STEP_MOTOR_GPIO_LDIFF_STEP 14

#define STEP_MOTOR_GPIO_RDIFF_DIR 25
#define STEP_MOTOR_GPIO_RDIFF_STEP 26

#define STEP_MOTOR_GPIO_END_DIR 32
#define STEP_MOTOR_GPIO_END_STEP 33
*/


// Custom "instance"
typedef struct my_platform_instance_s {
    uni_gamepad_seat_t gamepad_seat;  // which "seat" is being used
} my_platform_instance_t;

// Declarations
static volatile int32_t desired_axis_x = 0;
static void trigger_event_on_gamepad(uni_hid_device_t* d);
static my_platform_instance_t* get_my_platform_instance(uni_hid_device_t* d);
static rmt_channel_handle_t motor_chan = NULL;
static rmt_encoder_handle_t uniform_motor_encoder = NULL;

//DEFINE MOTORS
typedef struct {
    rmt_channel_handle_t chan;        
    rmt_encoder_handle_t encoder;     
    gpio_num_t dir_gpio;              
    volatile int desired_direction;   
} stepper_motor_t;

//NEMA 23 MOTORS
static stepper_motor_t turn_table_motor = {.dir_gpio = STEP_MOTOR_GPIO_TTABLE_DIR};
static stepper_motor_t first_drive_motor = {.dir_gpio = STEP_MOTOR_GPIO_FIRST_DRIVE_DIR};
static stepper_motor_t second_drive_motor = {.dir_gpio = STEP_MOTOR_GPIO_SECOND_DRIVE_DIR};

/*
//NEMA 17 MOTORS
static stepper_motor_t left_diff_gear_motor = {STEP_MOTOR_GPIO_LDIFF_DIR};
static stepper_motor_t right_diff_gear_motor = {STEP_MOTOR_GPIO_RDIFF_DIR};
static stepper_motor_t end_effector_motor = {STEP_MOTOR_GPIO_END_DIR};
*/


//Continously Updating Program
//stepper motor task (no need to change)
static void stepper_task(void* arg) {
    stepper_motor_t* motor = (stepper_motor_t*)arg;

    while (1) {
        int dir = motor->desired_direction;

        if (dir != 0) {
            gpio_set_level(motor->dir_gpio, dir == 1 ? STEP_MOTOR_SPIN_DIR_CLOCKWISE : STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE);
            uint32_t speed_hz = 800;
            rmt_transmit_config_t tx_config = { .loop_count = 0 };
            rmt_transmit(motor->chan, motor->encoder, &speed_hz, sizeof(speed_hz), &tx_config);
        } else {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

//intialize the all stepper motors (no need to change)
void stepper_init_motor(stepper_motor_t* motor, gpio_num_t dir_pin, gpio_num_t step_pin) {
    motor->dir_gpio = dir_pin;

    gpio_config_t dir_gpio_config = {
        .mode = GPIO_MODE_OUTPUT,
        .intr_type = GPIO_INTR_DISABLE,
        .pin_bit_mask = 1ULL << dir_pin
    };
    ESP_ERROR_CHECK(gpio_config(&dir_gpio_config));

    rmt_tx_channel_config_t tx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = step_pin,
        .mem_block_symbols = 64,
        .resolution_hz = STEP_MOTOR_RESOLUTION_HZ,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config, &motor->chan));

    stepper_motor_uniform_encoder_config_t uniform_encoder_config = {
        .resolution = STEP_MOTOR_RESOLUTION_HZ,
    };
    ESP_ERROR_CHECK(rmt_new_stepper_motor_uniform_encoder(&uniform_encoder_config, &motor->encoder));

    ESP_ERROR_CHECK(rmt_enable(motor->chan));
}


//intialize stepperMotors, change
void stepper_init(void) {

    //Nema 23 Declarations
    stepper_init_motor(&turn_table_motor, STEP_MOTOR_GPIO_TTABLE_DIR, STEP_MOTOR_GPIO_TTABLE_STEP);
    stepper_init_motor(&first_drive_motor, STEP_MOTOR_GPIO_FIRST_DRIVE_DIR, STEP_MOTOR_GPIO_FIRST_DRIVE_STEP);
    stepper_init_motor(&second_drive_motor, STEP_MOTOR_GPIO_SECOND_DRIVE_DIR, STEP_MOTOR_GPIO_SECOND_DRIVE_STEP);


    xTaskCreate(stepper_task, "stepper_TTable", 4096, &turn_table_motor, 5, NULL);
    xTaskCreate(stepper_task, "stepper_FDrive", 4096, &first_drive_motor, 5, NULL);
    xTaskCreate(stepper_task, "stepper_SDrive", 4096, &second_drive_motor, 5, NULL);

    /*
    //Nema 17 Declarations
    stepper_init_motor(&left_diff_gear_motor, STEP_MOTOR_GPIO_LDIFF_DIR, STEP_MOTOR_GPIO_LDIFF_STEP);
    stepper_init_motor(&right_diff_gear_motor, STEP_MOTOR_GPIO_RDIFF_DIR, STEP_MOTOR_GPIO_RDIFF_STEP);
    stepper_init_motor(&end_effector_motor, STEP_MOTOR_GPIO_END_DIR, STEP_MOTOR_GPIO_END_STEP);
    */
}

//initialize platform (no need to change)
static void my_platform_init(int argc, const char** argv) {
    stepper_init();
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    logi("custom: init()\n");

#if 0
    uni_gamepad_mappings_t mappings = GAMEPAD_DEFAULT_MAPPINGS;

    // Inverted axis with inverted Y in RY.
    mappings.axis_x = UNI_GAMEPAD_MAPPINGS_AXIS_RX;
    mappings.axis_y = UNI_GAMEPAD_MAPPINGS_AXIS_RY;
    mappings.axis_ry_inverted = true;
    mappings.axis_rx = UNI_GAMEPAD_MAPPINGS_AXIS_X;
    mappings.axis_ry = UNI_GAMEPAD_MAPPINGS_AXIS_Y;

    // Invert A & B
    mappings.button_a = UNI_GAMEPAD_MAPPINGS_BUTTON_B;
    mappings.button_b = UNI_GAMEPAD_MAPPINGS_BUTTON_A;

    uni_gamepad_set_mappings(&mappings);
#endif
    //    uni_bt_service_set_enabled(true);
}

//BLUETOOTH (no need to change)
static void my_platform_on_init_complete(void) {
    logi("custom: on_init_complete()\n");

    // Safe to call "unsafe" functions since they are called from BT thread

    // Start scanning
    uni_bt_start_scanning_and_autoconnect_unsafe();
    uni_bt_allow_incoming_connections(true);

    // Based on runtime condition, you can delete or list the stored BT keys.
    if (1)
        uni_bt_del_keys_unsafe();
    else
        uni_bt_list_keys_unsafe();
}

static uni_error_t my_platform_on_device_discovered(bd_addr_t addr, const char* name, uint16_t cod, uint8_t rssi) {
    // You can filter discovered devices here.
    // Just return any value different from UNI_ERROR_SUCCESS;
    // @param addr: the Bluetooth address
    // @param name: could be NULL, could be zero-length, or might contain the name.
    // @param cod: Class of Device. See "uni_bt_defines.h" for possible values.
    // @param rssi: Received Signal Strength Indicator (RSSI) measured in dBms. The higher (255) the better.

    // As an example, if you want to filter out keyboards, do:
    if (((cod & UNI_BT_COD_MINOR_MASK) & UNI_BT_COD_MINOR_KEYBOARD) == UNI_BT_COD_MINOR_KEYBOARD) {
        logi("Ignoring keyboard\n");
        return UNI_ERROR_IGNORE_DEVICE;
    }

    return UNI_ERROR_SUCCESS;
}

static void my_platform_on_device_connected(uni_hid_device_t* d) {
    logi("custom: device connected: %p\n", d);
}

static void my_platform_on_device_disconnected(uni_hid_device_t* d) {
    logi("custom: device disconnected: %p\n", d);
}

static uni_error_t my_platform_on_device_ready(uni_hid_device_t* d) {
    logi("custom: device ready: %p\n", d);
    my_platform_instance_t* ins = get_my_platform_instance(d);
    ins->gamepad_seat = GAMEPAD_SEAT_A;

    trigger_event_on_gamepad(d);
    return UNI_ERROR_SUCCESS;
}
//END BLUETOOTH (no need to change)

/*STEPPERMOTOR FUNCTONS
//
//
*/

//stepper motor move command (no need to change unless joystick)
void stepper_move(int direction, uint32_t speed_hz, uint32_t step_count) {
    gpio_set_level(STEP_MOTOR_GPIO_TTABLE_DIR, direction);
    gpio_set_level(STEP_MOTOR_GPIO_FIRST_DRIVE_DIR, direction);
    gpio_set_level(STEP_MOTOR_GPIO_SECOND_DRIVE_DIR, direction);

    rmt_transmit_config_t tx_config = { .loop_count = 0 };
    for (uint32_t i = 0; i < step_count; i++) {
        ESP_ERROR_CHECK(rmt_transmit(motor_chan, uniform_motor_encoder,
                                      &speed_hz, sizeof(speed_hz), &tx_config));
    }
    rmt_tx_wait_all_done(motor_chan, -1);
}



//RUN CONTROLLERS //MAP CONTROLS
static void my_platform_on_controller_data(uni_hid_device_t* d, uni_controller_t* ctl) {
    // static uint8_t leds = 0;
    static uint8_t enabled = true;
    static uni_controller_t prev = {0};
    uni_gamepad_t* gp;

    // Optimization to avoid processing the previous data so that the console
    // does not get spammed with a lot of logs, but remove it from your project.
    if (memcmp(&prev, ctl, sizeof(*ctl)) == 0) {
        return;
    }
    prev = *ctl;


    switch (ctl->klass) {
        case UNI_CONTROLLER_CLASS_GAMEPAD:
            gp = &ctl->gamepad;

            // Toggle Bluetooth connections
            if ((gp->buttons & BUTTON_SHOULDER_L) && enabled) {
                logi("*** Stop scanning\n");
                uni_bt_stop_scanning_safe();
                enabled = false;
            }
            if ((gp->buttons & BUTTON_SHOULDER_R) && !enabled) {
                logi("*** Start scanning\n");
                uni_bt_start_scanning_and_autoconnect_safe();
                enabled = true;
            }

            //stepperMotorControl
            //joyStick
            desired_axis_x = gp->axis_x;
            logi("axis_x = %d\n", gp->axis_x);
            
            
            // Joystick
            if (gp->axis_x > 50) {
                turn_table_motor.desired_direction = 1;
            } else if (gp->axis_x < -50) {
                turn_table_motor.desired_direction = -1;
            } else {
                turn_table_motor.desired_direction = 0;
            }
            
            
            // Button
            if (gp->buttons & BUTTON_A) {
                second_drive_motor.desired_direction = 1;
            } else if (gp->buttons & BUTTON_B) {
                second_drive_motor.desired_direction = -1;
            } else {
                second_drive_motor.desired_direction = 0;
            }
            




            break;
        default:
            break;
    
    }

    
}


//Controller Set Up (no need to change)
static const uni_property_t* my_platform_get_property(uni_property_idx_t idx) {
    ARG_UNUSED(idx);
    return NULL;
}

static void my_platform_on_oob_event(uni_platform_oob_event_t event, void* data) {
    switch (event) {
        case UNI_PLATFORM_OOB_GAMEPAD_SYSTEM_BUTTON: {
            uni_hid_device_t* d = data;

            if (d == NULL) {
                loge("ERROR: my_platform_on_oob_event: Invalid NULL device\n");
                return;
            }
            logi("custom: on_device_oob_event(): %d\n", event);

            my_platform_instance_t* ins = get_my_platform_instance(d);
            ins->gamepad_seat = ins->gamepad_seat == GAMEPAD_SEAT_A ? GAMEPAD_SEAT_B : GAMEPAD_SEAT_A;

            trigger_event_on_gamepad(d);
            break;
        }

        case UNI_PLATFORM_OOB_BLUETOOTH_ENABLED:
            logi("custom: Bluetooth enabled: %d\n", (bool)(data));
            break;

        default:
            logi("my_platform_on_oob_event: unsupported event: 0x%04x\n", event);
            break;
    }
}
//End Controller Set Up (no need to change)


//Helpers (dont change this)
static my_platform_instance_t* get_my_platform_instance(uni_hid_device_t* d) {
    return (my_platform_instance_t*)&d->platform_data[0];
}

static void trigger_event_on_gamepad(uni_hid_device_t* d) {
    my_platform_instance_t* ins = get_my_platform_instance(d);

    if (d->report_parser.play_dual_rumble != NULL) {
        d->report_parser.play_dual_rumble(d, 0 /* delayed start ms */, 150 /* duration ms */, 128 /* weak magnitude */,
                                          40 /* strong magnitude */);
    }

    if (d->report_parser.set_player_leds != NULL) {
        d->report_parser.set_player_leds(d, ins->gamepad_seat);
    }

    if (d->report_parser.set_lightbar_color != NULL) {
        uint8_t red = (ins->gamepad_seat & 0x01) ? 0xff : 0;
        uint8_t green = (ins->gamepad_seat & 0x02) ? 0xff : 0;
        uint8_t blue = (ins->gamepad_seat & 0x04) ? 0xff : 0;
        d->report_parser.set_lightbar_color(d, red, green, blue);
    }
}

//Entry Point (DO NOT CHANGE THIS)
struct uni_platform* get_my_platform(void) {

    static struct uni_platform plat = {
        .name = "custom",
        .init = my_platform_init,
        .on_init_complete = my_platform_on_init_complete,
        .on_device_discovered = my_platform_on_device_discovered,
        .on_device_connected = my_platform_on_device_connected,
        .on_device_disconnected = my_platform_on_device_disconnected,
        .on_device_ready = my_platform_on_device_ready,
        .on_oob_event = my_platform_on_oob_event,
        .on_controller_data = my_platform_on_controller_data,
        .get_property = my_platform_get_property,
    };

    return &plat;
}


