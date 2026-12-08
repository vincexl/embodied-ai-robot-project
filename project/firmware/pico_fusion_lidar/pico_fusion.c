// Module 8 firmware: wheel encoders + full BNO055 IMU data for sensor fusion.
//
// Publishes   /pico/wheel_ticks   std_msgs/Int32MultiArray  [left, right] counts, 50 Hz
//             /pico/imu/data      sensor_msgs/Imu           orientation, gyro, accel, 50 Hz
//             /pico/drive/status  std_msgs/Int32MultiArray
//                                 [status, battery_mV, pen_state, pen_position, pen_sensor], on change
//                                 and every 1 s; status: 0 stopped, 1 driving, 2 timeout;
//                                 pen_state: PEN_STATE_* in pen_stage.h. (The battery and
//                                 the pen ride along because the micro-ROS library allows
//                                 only 3 publishers.)
// Subscribes  /pico/cmd_vel       geometry_msgs/Twist       drive command
//             /pico/imu/std       std_msgs/Float32MultiArray
//                                 [orientation_deg, gyro_rad_s, accel_m_s2] uncertainty
//             /pico/pen/cmd       std_msgs/Int32            0 up, 1 down, 2 home (reliable)

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

#include "geometry_msgs/msg/twist.h"
#include "rcl/error_handling.h"
#include "rcl/rcl.h"
#include "rclc/executor.h"
#include "rclc/rclc.h"
#include "rmw_microros/rmw_microros.h"
#include "sensor_msgs/msg/imu.h"
#include "std_msgs/msg/float32_multi_array.h"
#include "std_msgs/msg/int32.h"
#include "std_msgs/msg/int32_multi_array.h"

#include "battery.h"         // battery voltage sensor on GP26
#include "bno055.h"
#include "wheel_control.h"   // wheel-speed PID (from Module 7 pico_pid)
#include "encoders.h"
#include "lidar_bridge.h"
#include "net_diag.h"         // console and radio status over Wi-Fi (TCP port 20109)
#include "pen_stage.h"        // pen-lift stage on motor driver no. 2
#include "picow_udp_transport.h"
#include "tb6612.h"
#include "wifi_config.h"

// ===== Measurement uncertainty (1 standard deviation) =====
// The EKF uses these to decide how much to trust the IMU. They are starting
// values: tune them live with /pico/imu/std, then copy your final values here.
#define DEFAULT_ORIENTATION_STD_DEG 2.0f
#define DEFAULT_GYRO_STD_RAD_S 0.005f   // 10 x the measured standstill noise (0.00054), 2026-11-22
#define DEFAULT_ACCEL_STD_M_S2 0.30f
// While the gyroscope is not fully calibrated, report 10x the uncertainty
// (100x the variance) so the EKF trusts the IMU much less.
#define UNCALIBRATED_VARIANCE_SCALE 100.0
// Re-synchronize the Pico clock with the agent this often.
#define TIME_SYNC_PERIOD_MS 60000

// ===== Yaw scale calibration (added for this car, not in the guide) =====
// True turn / BNO055 turn, from 5 hand turns against a taped line
// (imu_scale_calibration.csv, Oct 28): CCW 1.0077 and 1.0078 on two boots,
// CW 1.0061. The mean corrects the BNO055's 0.7 % under-read. 1.0 turns it off.
#define YAW_SCALE 1.0069f

#define PUBLISH_PERIOD_MS 20   // 50 Hz for wheel ticks and IMU
#define STATUS_PERIOD_MS 200   // 5 Hz for the drive status (also sent at once on a change)

static rcl_publisher_t wheel_ticks_publisher;
static rcl_publisher_t imu_publisher;
static rcl_publisher_t drive_status_publisher;
static geometry_msgs__msg__Twist cmd_vel_message;
static std_msgs__msg__Int32MultiArray wheel_ticks_message;
static int32_t wheel_ticks_buffer[2];
static sensor_msgs__msg__Imu imu_message;
static char imu_frame_id[] = "imu_link";
static std_msgs__msg__Float32MultiArray imu_std_message;
static float imu_std_buffer[8];   // 3 = IMU noise, 8 = wheel tuning (see imu_std_callback)
static std_msgs__msg__Int32MultiArray drive_status_message;
// [status, battery_mV, pen_state, pen_position, pen_sensor, pen_up_error, pen_up_count]
static int32_t drive_status_buffer[7];
static std_msgs__msg__Int32 pen_cmd_message;
static uint32_t commands_received;

static float orientation_std_deg = DEFAULT_ORIENTATION_STD_DEG;
static float gyro_std_rad_s = DEFAULT_GYRO_STD_RAD_S;
static float accel_std_m_s2 = DEFAULT_ACCEL_STD_M_S2;

static uint32_t now_ms(void) {
    return to_ms_since_boot(get_absolute_time());
}

// ===== Wi-Fi keepalive (Claude, 2026-11-27) =====
// The board used to join Wi-Fi only at boot: when the router dropped it (a channel
// change did, twice), the car went silent until someone power-cycled it. This checks
// the link every WIFI_CHECK_MS and, once it is gone, rejoins in the background
// (connect_async does not block, so the pen watchdog and the wheel timeout keep
// running). The green LED blinks fast while the link is down, so a reconnecting car
// (blinking) can be told apart from a crashed one (LED frozen) without a USB cable.
#define WIFI_CHECK_MS 500
#define WIFI_REJOIN_MS 10000   // a join plus DHCP takes a few seconds; do not restart it sooner

static void wifi_keepalive(void) {
    static absolute_time_t next_check;
    static absolute_time_t next_rejoin;
    static bool down = false;
    static bool led = false;
    static uint32_t drops = 0;
    if (!time_reached(next_check)) {
        return;
    }
    next_check = make_timeout_time_ms(WIFI_CHECK_MS);
    if (cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_UP) {
        if (down) {
            down = false;
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, true);
            printf("Wi-Fi link back (drop %lu).\n", (unsigned long) drops);
        }
        return;
    }
    if (!down) {
        down = true;
        drops++;
        net_diag.wifi_drops = drops;
        next_rejoin = get_absolute_time();   // rejoin at once
        printf("Wi-Fi link lost (wifi status %d); rejoining.\n",
               cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA));
    }
    led = !led;
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led);
    // Still associated (CYW43_LINK_JOIN) and only waiting for DHCP: leave it be.
    if (time_reached(next_rejoin) &&
        cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_JOIN) {
        next_rejoin = make_timeout_time_ms(WIFI_REJOIN_MS);
        cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);
        int err = cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASSWORD,
                                                CYW43_AUTH_WPA2_AES_PSK);
        if (err) {
            printf("Wi-Fi rejoin could not start (%d).\n", err);
        }
    }
}

static void publish_drive_status(int32_t status) {
    drive_status_buffer[0] = status;
    drive_status_buffer[1] = battery_millivolts();
    drive_status_buffer[2] = pen_stage_state();
    drive_status_buffer[3] = pen_stage_position();
    drive_status_buffer[4] = pen_stage_sensor();   // raw GP19 level (2026-11-22, diagnostics)
    drive_status_buffer[5] = pen_stage_last_up_error();   // steps off at the last pen-up (2026-11-30)
    drive_status_buffer[6] = pen_stage_up_count();
    if (rcl_publish(&drive_status_publisher, &drive_status_message, NULL) !=
        RCL_RET_OK) {
        rcl_reset_error();
    }
}

static void cmd_vel_callback(const void *incoming) {
    const geometry_msgs__msg__Twist *command = incoming;
    // Sets each wheel's target speed; the PID in wheel_control_update() holds it there.
    wheel_control_command(
        (float) command->linear.x, (float) command->angular.z, now_ms());
    commands_received++;
    net_diag.cmd_vel_count = commands_received;
}

// /pico/pen/cmd: 0 up, 1 down, 2 home. Only records the command; the stage's
// step timer does the moving, so this returns at once.
static void pen_cmd_callback(const void *incoming) {
    const std_msgs__msg__Int32 *command = incoming;
    pen_stage_command(command->data);
}

// /pico/imu/std: [orientation_deg, gyro_rad_s, accel_m_s2]. A value of 0 or
// less keeps the current setting, so you can change just one of them.
// The same topic also carries the wheel tuning (2026-11-22): an 8-value message is
// [kp, ki, kd, feed_forward 0/1, ramp 0/1, max_speed_left, max_speed_right, min_duty]
// (gains < 0 or speeds/duty <= 0 keep the current value). The micro-ROS library is built for
// 3 subscriptions, all in use, so this shares /pico/imu/std instead of a new topic.
static void imu_std_callback(const void *incoming) {
    const std_msgs__msg__Float32MultiArray *msg = incoming;
    const float *v = msg->data.data;
    size_t n = msg->data.size;
    if (n == 8) {
        float now[8];
        wheel_control_get_params(now);
        wheel_control_set_gains(v[0] >= 0.0f ? v[0] : now[0], v[1] >= 0.0f ? v[1] : now[1],
                                v[2] >= 0.0f ? v[2] : now[2],
                                v[3] >= 0.0f ? v[3] > 0.5f : now[3] > 0.5f,
                                v[4] >= 0.0f ? v[4] > 0.5f : now[4] > 0.5f);
        wheel_control_set_feed_forward(v[5], v[6], v[7]);
        wheel_control_get_params(now);
        printf("Wheel tuning: kp %.3f ki %.3f kd %.3f ff %d ramp %d max L %.3f R %.3f min duty %.3f\n",
               now[0], now[1], now[2], (int) now[3], (int) now[4], now[5], now[6], now[7]);
        return;
    }
    if (n > 0 && v[0] > 0.0f) {
        orientation_std_deg = v[0];
    }
    if (n > 1 && v[1] > 0.0f) {
        gyro_std_rad_s = v[1];
    }
    if (n > 2 && v[2] > 0.0f) {
        accel_std_m_s2 = v[2];
    }
    printf("IMU uncertainty: orientation %.2f deg, gyro %.4f rad/s, accel %.3f m/s^2\n",
           orientation_std_deg, gyro_std_rad_s, accel_std_m_s2);
}

static void set_diagonal(double covariance[9], double variance) {
    memset(covariance, 0, 9 * sizeof(double));
    covariance[0] = variance;
    covariance[4] = variance;
    covariance[8] = variance;
}

static void fill_imu_message(const bno055_reading_t *r, bool gyro_calibrated) {
    int64_t nanos = rmw_uros_epoch_nanos();
    imu_message.header.stamp.sec = (int32_t) (nanos / 1000000000LL);
    imu_message.header.stamp.nanosec = (uint32_t) (nanos % 1000000000LL);

    // Yaw scale: follow the unwrapped heading so the correction keeps growing
    // past +-180 degrees, then rotate the quaternion about the vertical axis by
    // the difference. Roll and pitch are unchanged.
    static bool have_yaw = false;
    static float last_yaw, unwrapped_yaw;
    float yaw = atan2f(2.0f * (r->qw * r->qz + r->qx * r->qy),
                       1.0f - 2.0f * (r->qy * r->qy + r->qz * r->qz));
    if (have_yaw) {
        float step = yaw - last_yaw;
        if (step > (float) M_PI) {
            step -= 2.0f * (float) M_PI;
        } else if (step < -(float) M_PI) {
            step += 2.0f * (float) M_PI;
        }
        unwrapped_yaw += step;
    } else {
        unwrapped_yaw = yaw;
        have_yaw = true;
    }
    last_yaw = yaw;
    float half = 0.5f * (YAW_SCALE - 1.0f) * unwrapped_yaw;
    float c = cosf(half), s = sinf(half);
    imu_message.orientation.w = c * r->qw - s * r->qz;
    imu_message.orientation.x = c * r->qx - s * r->qy;
    imu_message.orientation.y = c * r->qy + s * r->qx;
    imu_message.orientation.z = c * r->qz + s * r->qw;
    imu_message.angular_velocity.x = r->gx;
    imu_message.angular_velocity.y = r->gy;
    imu_message.angular_velocity.z = YAW_SCALE * r->gz;
    imu_message.linear_acceleration.x = r->ax;
    imu_message.linear_acceleration.y = r->ay;
    imu_message.linear_acceleration.z = r->az;

    double scale = gyro_calibrated ? 1.0 : UNCALIBRATED_VARIANCE_SCALE;
    double orientation_std_rad = orientation_std_deg * M_PI / 180.0;
    set_diagonal(imu_message.orientation_covariance,
                 scale * orientation_std_rad * orientation_std_rad);
    set_diagonal(imu_message.angular_velocity_covariance,
                 scale * gyro_std_rad_s * gyro_std_rad_s);
    set_diagonal(imu_message.linear_acceleration_covariance,
                 accel_std_m_s2 * accel_std_m_s2);
}

static float yaw_degrees(const bno055_reading_t *r) {
    float yaw = atan2f(2.0f * (r->qw * r->qz + r->qx * r->qy),
                       1.0f - 2.0f * (r->qy * r->qy + r->qz * r->qz));
    return yaw * 180.0f / (float) M_PI;
}

static bool check_rcl(rcl_ret_t result, const char *operation) {
    if (result == RCL_RET_OK) {
        return true;
    }
    printf("%s failed: %d\n", operation, (int) result);
    return false;
}

int main(void) {
    stdio_init_all();
    net_diag_init_console();     // from here on, printf output is also kept for the Wi-Fi console
    sleep_ms(1500);
    tb6612_init();
    pen_stage_init();        // starts homing at once, in its timer; nothing here waits for it
    wheel_control_init();
    encoders_init();
    printf("Encoders ready on GP%d/GP%d (left) and GP%d/GP%d (right).\n",
           ENCODER_LEFT_A_PIN, ENCODER_LEFT_B_PIN, ENCODER_RIGHT_A_PIN, ENCODER_RIGHT_B_PIN);
    battery_init();
    printf("Battery sensor on GP%d: %.2f V.\n", BATTERY_ADC_PIN, battery_volts());

    // micro-ROS needs all message memory set up in advance.
    drive_status_message.data.data = drive_status_buffer;
    drive_status_message.data.size = 7;
    drive_status_message.data.capacity = 7;
    drive_status_message.layout.dim.data = NULL;
    drive_status_message.layout.dim.size = 0;
    drive_status_message.layout.dim.capacity = 0;
    drive_status_message.layout.data_offset = 0;
    wheel_ticks_message.data.data = wheel_ticks_buffer;
    wheel_ticks_message.data.size = 2;
    wheel_ticks_message.data.capacity = 2;
    wheel_ticks_message.layout.dim.data = NULL;
    wheel_ticks_message.layout.dim.size = 0;
    wheel_ticks_message.layout.dim.capacity = 0;
    wheel_ticks_message.layout.data_offset = 0;

    imu_std_message.data.data = imu_std_buffer;
    imu_std_message.data.size = 0;
    imu_std_message.data.capacity = 8;
    imu_std_message.layout.dim.data = NULL;
    imu_std_message.layout.dim.size = 0;
    imu_std_message.layout.dim.capacity = 0;
    imu_std_message.layout.data_offset = 0;

    imu_message.header.frame_id.data = imu_frame_id;
    imu_message.header.frame_id.size = strlen(imu_frame_id);
    imu_message.header.frame_id.capacity = sizeof(imu_frame_id);

    // US channel rules (the router is a US gateway) instead of the worldwide default.
    if (cyw43_arch_init_with_country(CYW43_COUNTRY_USA)) {
        printf("Wi-Fi initialization failed.\n");
        return 1;
    }
    cyw43_arch_enable_sta_mode();
    printf("Connecting to %s...\n", WIFI_SSID);

    // Keep trying: on battery power the first attempt can fail (bench lesson), and
    // giving up would leave the car unreachable until someone power-cycles it.
    while (cyw43_arch_wifi_connect_timeout_ms(
            WIFI_SSID,
            WIFI_PASSWORD,
            CYW43_AUTH_WPA2_AES_PSK,
            30000)) {
        printf("Wi-Fi connection failed; trying again in 5 s.\n");
        pen_stage_poll();
        sleep_ms(5000);
    }

    uint8_t *ip_address = (uint8_t *) &cyw43_state.netif[0].ip_addr.addr;
    printf("Connected. IP address: %d.%d.%d.%d\n",
           ip_address[0], ip_address[1], ip_address[2], ip_address[3]);

    // Lidar bridge (from project/pico2w_lidar_bridge). Keep the radio awake:
    // power saving delays incoming packets, which slows the lidar's replies.
    cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);
    bool lidar_ready = lidar_bridge_init();
    if (!lidar_ready) {
        printf("Lidar bridge: could not open TCP port %d.\n", LIDAR_BRIDGE_PORT);
    }
    // Console and radio status over Wi-Fi (net_diag.h). The Wi-Fi chip's events (link up and
    // down, and more on request) are printed too, as "ASYNC(...)" lines.
    if (!net_diag_init_server()) {
        printf("net_diag: could not open TCP port %d.\n", NET_DIAG_PORT);
    }
    cyw43_state.trace_flags |= CYW43_TRACE_ASYNC_EV;

    // The robot can still drive without the IMU, but it will not publish IMU data.
    bool imu_ready = bno055_init();
    if (imu_ready) {
        printf("BNO055 ready in IMU mode. Keep the robot still while the gyro calibrates.\n");
    } else {
        printf("BNO055 not found; /pico/imu/data will not be published.\n");
    }

    static picow_udp_transport_context_t transport_context = {
        .agent_ip = ROS_AGENT_IP,
        .agent_port = ROS_AGENT_PORT,
        .pcb = NULL,
        .receive_head = 0,
        .receive_tail = 0,
        .receive_count = 0,
    };
    if (rmw_uros_set_custom_transport(
            false,
            &transport_context,
            picow_udp_transport_open,
            picow_udp_transport_close,
            picow_udp_transport_write,
            picow_udp_transport_read) != RMW_RET_OK) {
        printf("Could not configure the micro-ROS UDP transport.\n");
        return 1;
    }

    printf("Pinging micro-ROS Agent at %s:%u...\n",
           ROS_AGENT_IP,
           (unsigned int) ROS_AGENT_PORT);
    // Green LED: blinks while waiting for the agent, solid once connected, so the
    // state shows without a USB cable.
    bool led = false;
    while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK) {
        printf("Waiting for micro-ROS Agent...\n");
        net_diag_poll();
        led = !led;
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led);
        pen_stage_poll();
        wifi_keepalive();
        sleep_ms(1000);
    }
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, true);
    printf("micro-ROS Agent connected.\n");

    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_subscription_t cmd_vel_subscription = rcl_get_zero_initialized_subscription();
    rcl_subscription_t imu_std_subscription = rcl_get_zero_initialized_subscription();
    rcl_subscription_t pen_cmd_subscription = rcl_get_zero_initialized_subscription();
    wheel_ticks_publisher = rcl_get_zero_initialized_publisher();
    imu_publisher = rcl_get_zero_initialized_publisher();
    drive_status_publisher = rcl_get_zero_initialized_publisher();
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();

    // 3 publishers and 3 subscriptions: the library must be rebuilt with
    // RMW_UXRCE_MAX_SUBSCRIPTIONS=3 (micro-ros-builder/colcon.meta).
    if (!check_rcl(
            rclc_support_init(&support, 0, NULL, &allocator),
            "rclc_support_init") ||
        !check_rcl(
            rclc_node_init_default(&node, "pico_fusion", "", &support),
            "rclc_node_init_default") ||
        !check_rcl(
            rclc_publisher_init_best_effort(
                &wheel_ticks_publisher,
                &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
                "/pico/wheel_ticks"),
            "wheel ticks publisher") ||
        !check_rcl(
            // Best effort, like all sensor streams: a lost reading is replaced
            // 20 ms later by a newer one, so waiting for a resend is pointless.
            rclc_publisher_init_best_effort(
                &imu_publisher,
                &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
                "/pico/imu/data"),
            "IMU publisher") ||
        !check_rcl(
            // Best effort (2026-11-29). A reliable publish waits up to 1000 ms for the agent's
            // confirmation, and nothing else in the loop runs meanwhile: every lost Wi-Fi
            // packet froze the lidar stream, the IMU, the wheel PID and the 500 ms command
            // timeout. Not waiting is no way out: this library resends only inside that wait,
            // so four lost messages would fill its buffer for good. It is repeated at
            // STATUS_PERIOD_MS instead, and the host subscribes best effort.
            rclc_publisher_init_best_effort(
                &drive_status_publisher,
                &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
                "/pico/drive/status"),
            "drive status publisher") ||
        !check_rcl(
            rclc_subscription_init_best_effort(
                &cmd_vel_subscription,
                &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
                "/pico/cmd_vel"),
            "cmd_vel subscription") ||
        !check_rcl(
            rclc_subscription_init_default(
                &imu_std_subscription,
                &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
                "/pico/imu/std"),
            "IMU uncertainty subscription") ||
        !check_rcl(
            // Reliable (default QoS): a pen command is sent once, so a lost one
            // must be resent. cmd_vel can be best effort; this cannot.
            rclc_subscription_init_default(
                &pen_cmd_subscription,
                &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
                "/pico/pen/cmd"),
            "pen command subscription") ||
        !check_rcl(
            rclc_executor_init(&executor, &support.context, 3, &allocator),
            "rclc_executor_init") ||
        !check_rcl(
            rclc_executor_add_subscription(
                &executor,
                &cmd_vel_subscription,
                &cmd_vel_message,
                cmd_vel_callback,
                ON_NEW_DATA),
            "cmd_vel executor subscription") ||
        !check_rcl(
            rclc_executor_add_subscription(
                &executor,
                &imu_std_subscription,
                &imu_std_message,
                imu_std_callback,
                ON_NEW_DATA),
            "IMU uncertainty executor subscription") ||
        !check_rcl(
            rclc_executor_add_subscription(
                &executor,
                &pen_cmd_subscription,
                &pen_cmd_message,
                pen_cmd_callback,
                ON_NEW_DATA),
            "pen command executor subscription")) {
        wheel_control_stop();
        return 1;
    }

    // Every IMU message carries the time it was measured. The Pico only knows
    // the time since it booted, so it asks the agent for the real clock time.
    while (!rmw_uros_epoch_synchronized()) {
        printf("Synchronizing clock with the micro-ROS Agent...\n");
        net_diag_poll();
        wifi_keepalive();
        rmw_uros_sync_session(1000);
    }
    printf("Clock synchronized.\n");

    printf("micro-ROS node ready. Publishing /pico/wheel_ticks and /pico/imu/data, "
           "listening on /pico/cmd_vel.\n");
    int32_t last_status = WHEEL_STATUS_STOPPED;
    int32_t status = WHEEL_STATUS_STOPPED;
    int32_t last_pen_state = -1;
    int32_t last_pen_sensor = -1;
    bool gyro_was_calibrated = false;
    bno055_reading_t reading = {0};
    bool reading_valid = false;
    bno055_calibration_t calibration = {0};
    absolute_time_t next_publish = make_timeout_time_ms(PUBLISH_PERIOD_MS);
    absolute_time_t next_status_publish = make_timeout_time_ms(STATUS_PERIOD_MS);
    absolute_time_t next_log = make_timeout_time_ms(1000);
    absolute_time_t next_time_sync = make_timeout_time_ms(TIME_SYNC_PERIOD_MS);

    uint32_t loop_start = time_us_32();
    while (true) {
        // net_diag: how long one pass takes, and its two network parts
        uint32_t pass_start = time_us_32();
        net_diag_max(&net_diag.loop_max_us, pass_start - loop_start);
        loop_start = pass_start;
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
        uint32_t spin_end = time_us_32();
        net_diag_max(&net_diag.spin_max_us, spin_end - pass_start);
        lidar_bridge_poll();
        net_diag_max(&net_diag.bridge_max_us, time_us_32() - spin_end);
        net_diag_poll();
        pen_stage_poll();            // pen messages; never steps (the watchdog is in its timer)
        wifi_keepalive();
        int32_t pen_state = pen_stage_state();

        // 50 Hz: encoder counts, one wheel-speed PID step, and IMU data
        if (time_reached(next_publish)) {
            uint32_t publish_start = time_us_32();
            encoders_read(&wheel_ticks_buffer[0], &wheel_ticks_buffer[1]);
            battery_update();    // one smoothed battery sample per 20 ms step
            // PID step: measure each wheel's speed from its encoder, ramp the setpoint
            // (0.5 m/s^2), correct the motor power. PUBLISH_PERIOD_MS equals
            // WHEEL_CONTROL_PERIOD_MS (20 ms), so it runs at the rate it was tuned at.
            status = wheel_control_update(now_ms(), wheel_ticks_buffer[0], wheel_ticks_buffer[1]);
            net_diag.wheel_status = status;
            if (net_diag_telemetry) {
                // Diagnostic port, "tel 1" (Claude, 2026-11-29): one line per control step.
                // #T, Pico time ms, left counts, right counts, then per wheel (left, right):
                // setpoint and measured speed in 0.1 mm/s, effort in 1/1000.
                float tel[TEL_COUNT];
                wheel_control_telemetry(tel);
                printf("#T,%lu,%ld,%ld,%d,%d,%d,%d,%d,%d\n", (unsigned long) now_ms(),
                       (long) wheel_ticks_buffer[0], (long) wheel_ticks_buffer[1],
                       (int) (tel[TEL_LEFT_SETPOINT] * 10000.0f), (int) (tel[TEL_LEFT_MEASURED] * 10000.0f),
                       (int) (tel[TEL_LEFT_EFFORT] * 1000.0f),
                       (int) (tel[TEL_RIGHT_SETPOINT] * 10000.0f), (int) (tel[TEL_RIGHT_MEASURED] * 10000.0f),
                       (int) (tel[TEL_RIGHT_EFFORT] * 1000.0f));
            }
            if (rcl_publish(&wheel_ticks_publisher, &wheel_ticks_message, NULL) !=
                RCL_RET_OK) {
                rcl_reset_error();
            }

            if (imu_ready) {
                reading_valid = bno055_read(&reading);
                bool gyro_calibrated = calibration.gyro == 3;
                if (gyro_calibrated && !gyro_was_calibrated) {
                    printf("Gyroscope calibrated. Publishing /pico/imu/data.\n");
                    gyro_was_calibrated = true;
                }
                // Wait for the first full gyro calibration before publishing,
                // so the EKF never starts from an uncalibrated heading.
                if (reading_valid && gyro_was_calibrated) {
                    fill_imu_message(&reading, gyro_calibrated);
                    if (rcl_publish(&imu_publisher, &imu_message, NULL) != RCL_RET_OK) {
                        rcl_reset_error();
                    }
                }
            }

            net_diag_max(&net_diag.publish_max_us, time_us_32() - publish_start);
            next_publish = delayed_by_ms(next_publish, PUBLISH_PERIOD_MS);
            if (time_reached(next_publish)) {
                next_publish = make_timeout_time_ms(PUBLISH_PERIOD_MS);
            }
        }

        // Also publish at once when the pen state changes, so the host learns
        // within one loop pass that the pen is down (or up, or faulted).
        // ... and when the pen sensor changes: each message then carries the position at
        // which the beam was blocked or cleared.
        int32_t pen_sensor = pen_stage_sensor();
        if (status != last_status || pen_state != last_pen_state || pen_sensor != last_pen_sensor ||
            time_reached(next_status_publish)) {
            if (status == WHEEL_STATUS_TIMEOUT_STOP &&
                last_status != WHEEL_STATUS_TIMEOUT_STOP) {
                printf("No /pico/cmd_vel for 500 ms; wheels ramped to a stop.\n");
            }
            publish_drive_status(status);
            last_status = status;
            last_pen_state = pen_state;
            last_pen_sensor = pen_sensor;
            next_status_publish = make_timeout_time_ms(STATUS_PERIOD_MS);
        }

        if (time_reached(next_time_sync)) {
            rmw_uros_sync_session(50);
            next_time_sync = make_timeout_time_ms(TIME_SYNC_PERIOD_MS);
        }

        if (time_reached(next_log)) {
            if (imu_ready) {
                bno055_read_calibration(&calibration);
            }
            int32_t left = 0, right = 0;
            encoders_read(&left, &right);
            printf("Ticks L %ld  R %ld  (errors %lu) | yaw %.1f deg  gyro z %+.3f rad/s | "
                   "cal sys %u gyro %u accel %u | drive %ld | pen %ld at %ld | %lu commands\n",
                   (long) left, (long) right, (unsigned long) encoders_error_count(),
                   reading_valid ? yaw_degrees(&reading) : 0.0f,
                   reading_valid ? reading.gz : 0.0f,
                   calibration.system, calibration.gyro, calibration.accel,
                   (long) status, (long) pen_state, (long) pen_stage_position(),
                   (unsigned long) commands_received);
            float pid[TEL_COUNT];
            wheel_control_telemetry(pid);
            printf("Battery %.2f V\n", battery_volts());
            {
                // Encoder decoder health (Claude, 2026-11-29): how often the repair rules of
                // encoder_decode.h applied. A few per cent of the counts is normal for these
                // encoders; a fast-growing number means the hall signals got worse.
                uint32_t enc_edges[4];
                uint32_t enc_repairs[4];
                int32_t enc_quad[2];
                int enc_mode_left, enc_mode_right;
                encoders_debug(enc_edges, enc_quad, enc_repairs);
                encoders_get_mode(&enc_mode_left, &enc_mode_right);
                printf("Encoders: decoder L %d R %d | plain x4 L %ld R %ld | no-overlap repairs L %lu R %lu | "
                       "missing-pulse repairs L %lu R %lu\n", enc_mode_left, enc_mode_right,
                       (long) enc_quad[0], (long) enc_quad[1],
                       (unsigned long) enc_repairs[0], (unsigned long) enc_repairs[2],
                       (unsigned long) enc_repairs[1], (unsigned long) enc_repairs[3]);
            }
            printf("PID left: target %.3f measured %.3f effort %+.2f | "
                   "right: target %.3f measured %.3f effort %+.2f (m/s)\n",
                   pid[TEL_LEFT_SETPOINT], pid[TEL_LEFT_MEASURED], pid[TEL_LEFT_EFFORT],
                   pid[TEL_RIGHT_SETPOINT], pid[TEL_RIGHT_MEASURED], pid[TEL_RIGHT_EFFORT]);
            lidar_bridge_stats_t ls = lidar_bridge_stats();
            printf("Lidar %s | client %s | to host %lu B, to lidar %lu B | overflows %lu\n",
                   lidar_ready ? "ready" : "OFF", ls.client_connected ? "yes" : "no",
                   (unsigned long) ls.bytes_to_host, (unsigned long) ls.bytes_to_lidar,
                   (unsigned long) ls.rx_overflows);
            next_log = make_timeout_time_ms(1000);
        }
    }
}
