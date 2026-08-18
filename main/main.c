#include <string.h>
#include <stdio.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "driver/uart.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <uxr/client/transport.h>
#include <micro_ros_utilities/string_utilities.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/string.h>

// TODO: once the lift drive type (DC motor+H-bridge vs. positional servo) and
// GPIO wiring for lift servo, camera-tilt servo, up/down endstops and the
// vacuum relay/pressure switch are decided, split the actual peripheral
// drivers out into their own components (analogous to motor/, encoder/,
// beep/ in ybMecanumWheelMicroRosBot) and call them from the callbacks below.

// Custom UART transport for micro-ROS (identical to ybMecanumWheelMicroRosBot,
// reuses the same ../extra_components micro-ROS build)
#define UART_BUFFER_SIZE 512

static bool transport_serial_open(struct uxrCustomTransport *transport)
{
    size_t *uart_port = (size_t *)transport->args;
    uart_config_t uart_config = {
        .baud_rate  = CONFIG_MICRO_ROS_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
    };
    if (uart_param_config(*uart_port, &uart_config) != ESP_OK) return false;
    if (uart_set_pin(*uart_port, CONFIG_MICRO_ROS_UART_TXD, CONFIG_MICRO_ROS_UART_RXD,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) return false;
    if (uart_driver_install(*uart_port, UART_BUFFER_SIZE * 2, 0, 0, NULL, 0) != ESP_OK) return false;
    return true;
}

static bool transport_serial_close(struct uxrCustomTransport *transport)
{
    size_t *uart_port = (size_t *)transport->args;
    return uart_driver_delete(*uart_port) == ESP_OK;
}

static size_t transport_serial_write(struct uxrCustomTransport *transport,
                                     const uint8_t *buf, size_t len, uint8_t *err)
{
    size_t *uart_port = (size_t *)transport->args;
    return uart_write_bytes(*uart_port, (const char *)buf, len);
}

static size_t transport_serial_read(struct uxrCustomTransport *transport,
                                    uint8_t *buf, size_t len, int timeout, uint8_t *err)
{
    size_t *uart_port = (size_t *)transport->args;
    return uart_read_bytes(*uart_port, buf, len, timeout / portTICK_PERIOD_MS);
}


// NOTE: this board's micro-ROS transport shares the physical UART0/USB line
// with the console (see transport_serial_* below + uart_driver_delete(UART_NUM_0)
// in micro_ros_task). printf() bypasses the ESP_LOG level filter and always
// writes straight to that console UART, so it must never be used here once
// the transport is up -- it would corrupt the XRCE-DDS byte stream and drop
// the agent session. Keep these macros silent.
#define RCCHECK(fn)                  \
    {                                \
        rcl_ret_t temp_rc = fn;      \
        if ((temp_rc != RCL_RET_OK)) \
        {                            \
            vTaskDelete(NULL);       \
        }                            \
    }
#define RCSOFTCHECK(fn)          \
    {                            \
        rcl_ret_t temp_rc = fn;  \
        (void)temp_rc;           \
    }


#define ROS_NAMESPACE      CONFIG_MICRO_ROS_NAMESPACE
#define ROS_DOMAIN_ID      CONFIG_MICRO_ROS_DOMAIN_ID


static const char *TAG = "MAIN";

// Subscribers (commands in)
rcl_subscription_t lift_cmd_subscriber;
std_msgs__msg__Float32 msg_lift_cmd;

rcl_subscription_t camera_tilt_subscriber;
std_msgs__msg__Float32 msg_camera_tilt;

rcl_subscription_t vacuum_cmd_subscriber;
std_msgs__msg__Bool msg_vacuum_cmd;

// Publishers (status out)
rcl_publisher_t publisher_lift_state;
std_msgs__msg__String msg_lift_state;

rcl_publisher_t publisher_lift_endstop;
std_msgs__msg__Bool msg_lift_endstop;

rcl_publisher_t publisher_vacuum_pressure_ok;
std_msgs__msg__Bool msg_vacuum_pressure_ok;

rcl_timer_t timer_status;


// Subscriber callbacks -- TODO: wire up to real lift/servo/vacuum drivers
void lift_cmd_callback(const void *msgin)
{
    const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgin;
    ESP_LOGI(TAG, "lift/cmd: %.2f", msg->data);
}

void camera_tilt_callback(const void *msgin)
{
    const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgin;
    ESP_LOGI(TAG, "camera/tilt: %.2f", msg->data);
}

void vacuum_cmd_callback(const void *msgin)
{
    const std_msgs__msg__Bool *msg = (const std_msgs__msg__Bool *)msgin;
    ESP_LOGI(TAG, "vacuum/cmd: %d", (int)msg->data);
}

// Periodic status publisher -- TODO: replace placeholder values with real
// lift state machine / endstop GPIO reads / vacuum pressure switch reads
void timer_status_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    RCLC_UNUSED(last_call_time);
    if (timer == NULL) return;

    msg_lift_state.data = micro_ros_string_utilities_set(msg_lift_state.data, "UNKNOWN");
    RCSOFTCHECK(rcl_publish(&publisher_lift_state, &msg_lift_state, NULL));

    msg_lift_endstop.data = false;
    RCSOFTCHECK(rcl_publish(&publisher_lift_endstop, &msg_lift_endstop, NULL));

    msg_vacuum_pressure_ok.data = false;
    RCSOFTCHECK(rcl_publish(&publisher_vacuum_pressure_ok, &msg_vacuum_pressure_ok, NULL));
}

// micro ros processes tasks
void micro_ros_task(void *arg)
{
    // Disable logging and release UART0 so micro-ROS can take it exclusively
    esp_log_level_set("*", ESP_LOG_NONE);
    uart_driver_delete(UART_NUM_0);

    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;

    // Create init_options.
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));
    // change ros domain id
    RCCHECK(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));

    // Initialize the rmw options
    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);

    // Register custom serial transport
    static size_t uart_port = CONFIG_MICRO_ROS_UART_NUM;
    RCCHECK(rmw_uros_options_set_custom_transport(
        true, (void *) &uart_port,
        transport_serial_open, transport_serial_close,
        transport_serial_write, transport_serial_read,
        rmw_options));

    // Try to connect to the agent. If the connection succeeds, go to the next step.
    rcl_ret_t state_agent = RCL_RET_ERROR;
    while (1)
    {
        ESP_LOGI(TAG, "Connecting agent over UART transport");
        state_agent = rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
        if (state_agent == RCL_RET_OK)
        {
            ESP_LOGI(TAG, "Connected agent over UART transport");
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    // create ROS2 node
    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "ScheerenLift_Node", ROS_NAMESPACE, &support));

    // Subscriber /lift/cmd (std_msgs/Float32, 0.0-1.0)
    RCCHECK(rclc_subscription_init_default(
        &lift_cmd_subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "lift/cmd"));

    // Subscriber /camera/tilt (std_msgs/Float32, 0-90 deg)
    RCCHECK(rclc_subscription_init_default(
        &camera_tilt_subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "camera/tilt"));

    // Subscriber /vacuum/cmd (std_msgs/Bool)
    RCCHECK(rclc_subscription_init_default(
        &vacuum_cmd_subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "vacuum/cmd"));

    // Publisher /lift/state (std_msgs/String: UP/DOWN/MOVING/ERROR)
    RCCHECK(rclc_publisher_init_default(
        &publisher_lift_state,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
        "lift/state"));

    // Publisher /lift/endstop (std_msgs/Bool)
    RCCHECK(rclc_publisher_init_default(
        &publisher_lift_endstop,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "lift/endstop"));

    // Publisher /vacuum/pressure_ok (std_msgs/Bool)
    RCCHECK(rclc_publisher_init_default(
        &publisher_vacuum_pressure_ok,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "vacuum/pressure_ok"));

    // create timer. Publishes status topics at 10Hz
    const unsigned int status_timer_timeout = 100;
    RCCHECK(rclc_timer_init_default2(
        &timer_status,
        &support,
        RCL_MS_TO_NS(status_timer_timeout),
        timer_status_callback, true));

    // create executor. Handle count must cover 3 subscriptions + 1 timer.
    rclc_executor_t executor;
    int handle_num = 4;
    RCCHECK(rclc_executor_init(&executor, &support.context, handle_num, &allocator));

    RCCHECK(rclc_executor_add_timer(&executor, &timer_status));

    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &lift_cmd_subscriber,
        &msg_lift_cmd,
        &lift_cmd_callback,
        ON_NEW_DATA));

    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &camera_tilt_subscriber,
        &msg_camera_tilt,
        &camera_tilt_callback,
        ON_NEW_DATA));

    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &vacuum_cmd_subscriber,
        &msg_vacuum_cmd,
        &vacuum_cmd_callback,
        ON_NEW_DATA));

    // Loop the microROS task
    while (1)
    {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
        usleep(1000);
    }

    // free resources
    RCCHECK(rcl_subscription_fini(&lift_cmd_subscriber, &node));
    RCCHECK(rcl_subscription_fini(&camera_tilt_subscriber, &node));
    RCCHECK(rcl_subscription_fini(&vacuum_cmd_subscriber, &node));
    RCCHECK(rcl_publisher_fini(&publisher_lift_state, &node));
    RCCHECK(rcl_publisher_fini(&publisher_lift_endstop, &node));
    RCCHECK(rcl_publisher_fini(&publisher_vacuum_pressure_ok, &node));
    RCCHECK(rcl_node_fini(&node));

    vTaskDelete(NULL);
}

void app_main(void)
{
    // TODO: init lift drive, camera-tilt servo, endstop GPIOs and vacuum
    // relay/pressure switch here once their components exist.

    msg_lift_state.data = micro_ros_string_utilities_init("");

    // Start microROS task
    xTaskCreate(micro_ros_task,
                "micro_ros_task",
                CONFIG_MICRO_ROS_APP_STACK,
                NULL,
                CONFIG_MICRO_ROS_APP_TASK_PRIO,
                NULL);
}
