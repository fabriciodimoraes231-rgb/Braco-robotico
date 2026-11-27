/*
 * Firmware do braço robótico — ESP32 + PCA9685 + micro-ROS (ROS 2 Jazzy, Wi-Fi/UDP).
 *
 * Tópicos:
 *   sub  braco/joint_command  std_msgs/Float32MultiArray  [base, ombro, cotovelo, punho_pitch, punho_roll] em rad
 *                                                          + [garra] em m (abertura de cada dedo, 0..0,015)
 *   sub  braco/enable         std_msgs/Bool               true liga o torque dos servos; false solta todos
 *   sub  braco/servo_raw      std_msgs/Int32MultiArray    [canal, pulso_us] para calibração; pulso <= 0 volta ao
 *                                                          controle normal; canal -1 limpa todos
 *   pub  joint_states         sensor_msgs/JointState      posição comandada (com rampa) a 20 Hz, carimbo com o relógio do agente
 *
 * Duas tarefas:
 *   control_task (núcleo 1, 50 Hz): rampa de velocidade + escrita no PCA9685. É a única que usa o I²C.
 *   uros_task: conexão com o agente (com reconexão automática), assinaturas e publicação.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include <uros_network_interfaces.h>
#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/joint_state.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/int32_multi_array.h>

#include "joints.h"
#include "pca9685.h"

static const char *TAG = "braco";

#define RAW_US_MIN 450.0f
#define RAW_US_MAX 2550.0f
#define JS_PERIOD_MS 50

/* ------------------------------------------------------------------ estado */
static SemaphoreHandle_t s_lock;
static joints_t s_joints;
static bool s_enabled;
static float s_raw_us[16];               /* > 0: pulso fixo de calibração no canal */

static void lock(void)   { xSemaphoreTake(s_lock, portMAX_DELAY); }
static void unlock(void) { xSemaphoreGive(s_lock); }

/* -------------------------------------------------------------- LED status */
static void led_set(bool on)
{
#if CONFIG_ARM_STATUS_LED_GPIO >= 0
    gpio_set_level(CONFIG_ARM_STATUS_LED_GPIO, on);
#else
    (void)on;
#endif
}

static void led_init(void)
{
#if CONFIG_ARM_STATUS_LED_GPIO >= 0
    gpio_reset_pin(CONFIG_ARM_STATUS_LED_GPIO);
    gpio_set_direction(CONFIG_ARM_STATUS_LED_GPIO, GPIO_MODE_OUTPUT);
    led_set(false);
#endif
}

/* ---------------------------------------------------------- tarefa controle */
static void control_task(void *arg)
{
    (void)arg;
    pca9685_t pca;
    esp_err_t err = pca9685_init(&pca, I2C_NUM_0, CONFIG_ARM_I2C_SDA, CONFIG_ARM_I2C_SCL,
                                 CONFIG_ARM_PCA9685_ADDR, (float)CONFIG_ARM_PCA9685_OSC_HZ,
                                 (float)CONFIG_ARM_SERVO_FREQ_HZ);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "falha ao iniciar o PCA9685: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }

    const TickType_t period = pdMS_TO_TICKS(1000 / CONFIG_ARM_CONTROL_HZ);
    const float dt = 1.0f / (float)CONFIG_ARM_CONTROL_HZ;
    TickType_t last = xTaskGetTickCount();
    bool was_enabled = false;
    float cur[ARM_NUM_JOINTS];
    float raw[16];

    for (;;) {
        vTaskDelayUntil(&last, period);

        lock();
        joints_step(&s_joints, dt);
        memcpy(cur, s_joints.current, sizeof(cur));
        memcpy(raw, s_raw_us, sizeof(raw));
        bool en = s_enabled;
        unlock();

        if (!en) {
            if (was_enabled) {
                pca9685_all_off(&pca);
                ESP_LOGI(TAG, "torque desligado");
            }
            was_enabled = false;
            continue;
        }
        if (!was_enabled) ESP_LOGI(TAG, "torque ligado");
        was_enabled = true;

        bool used[16] = { false };
        for (int i = 0; i < ARM_NUM_JOINTS; i++) {
            const joint_cal_t *c = &ARM_CALIBRATION[i];
            float us = raw[c->channel] > 0.0f ? raw[c->channel] : joints_to_us(c, cur[i]);
            pca9685_set_pulse_us(&pca, c->channel, us);
            used[c->channel] = true;
        }
        for (int ch = 0; ch < 16; ch++) {            /* canais livres usados na calibração */
            if (!used[ch] && raw[ch] > 0.0f) pca9685_set_pulse_us(&pca, (uint8_t)ch, raw[ch]);
        }
    }
}

/* -------------------------------------------------------------- micro-ROS */
/* ignora o retorno sem aviso de warn_unused_result */
#define IGNORE(fn) do { if ((fn)) { } } while (0)

#define RCCHECK(fn)                                                                  \
    do {                                                                             \
        rcl_ret_t rc_ = (fn);                                                        \
        if (rc_ != RCL_RET_OK) {                                                     \
            ESP_LOGE(TAG, "micro-ROS: falha em %s (linha %d, rc=%d)", #fn, __LINE__, \
                     (int)rc_);                                                      \
            rcl_reset_error();                                                       \
            return false;                                                            \
        }                                                                            \
    } while (0)

static rcl_allocator_t s_alloc;
static rclc_support_t s_support;
static rcl_init_options_t s_init_opts;
static rcl_node_t s_node;
static rcl_subscription_t s_sub_cmd, s_sub_enable, s_sub_raw;
static rcl_publisher_t s_pub_js;
static rcl_timer_t s_timer_js;
static rclc_executor_t s_exec;

static std_msgs__msg__Float32MultiArray s_msg_cmd;
static float s_cmd_data[8];
static std_msgs__msg__MultiArrayDimension s_cmd_dims[2];
static char s_cmd_labels[2][16];

static std_msgs__msg__Int32MultiArray s_msg_raw;
static int32_t s_raw_data[4];
static std_msgs__msg__MultiArrayDimension s_raw_dims[2];
static char s_raw_labels[2][16];

static std_msgs__msg__Bool s_msg_enable;

static sensor_msgs__msg__JointState s_msg_js;
static rosidl_runtime_c__String s_js_names[ARM_NUM_JOINTS];
static double s_js_pos[ARM_NUM_JOINTS];
static char s_js_frame[4];

/* Memória estática das mensagens (micro-ROS não aloca sequências sozinho). */
static void init_messages(void)
{
    memset(&s_msg_cmd, 0, sizeof(s_msg_cmd));
    s_msg_cmd.data.data = s_cmd_data;
    s_msg_cmd.data.capacity = sizeof(s_cmd_data) / sizeof(s_cmd_data[0]);
    s_msg_cmd.layout.dim.data = s_cmd_dims;
    s_msg_cmd.layout.dim.capacity = 2;
    for (int i = 0; i < 2; i++) {
        s_cmd_dims[i].label.data = s_cmd_labels[i];
        s_cmd_dims[i].label.capacity = sizeof(s_cmd_labels[i]);
    }

    memset(&s_msg_raw, 0, sizeof(s_msg_raw));
    s_msg_raw.data.data = s_raw_data;
    s_msg_raw.data.capacity = sizeof(s_raw_data) / sizeof(s_raw_data[0]);
    s_msg_raw.layout.dim.data = s_raw_dims;
    s_msg_raw.layout.dim.capacity = 2;
    for (int i = 0; i < 2; i++) {
        s_raw_dims[i].label.data = s_raw_labels[i];
        s_raw_dims[i].label.capacity = sizeof(s_raw_labels[i]);
    }

    memset(&s_msg_js, 0, sizeof(s_msg_js));
    s_msg_js.header.frame_id.data = s_js_frame;
    s_msg_js.header.frame_id.size = 0;
    s_msg_js.header.frame_id.capacity = sizeof(s_js_frame);
    for (int i = 0; i < ARM_NUM_JOINTS; i++) {
        s_js_names[i].data = (char *)ARM_CALIBRATION[i].name;
        s_js_names[i].size = strlen(ARM_CALIBRATION[i].name);
        s_js_names[i].capacity = s_js_names[i].size + 1;
    }
    s_msg_js.name.data = s_js_names;
    s_msg_js.name.size = s_msg_js.name.capacity = ARM_NUM_JOINTS;
    s_msg_js.position.data = s_js_pos;
    s_msg_js.position.size = s_msg_js.position.capacity = ARM_NUM_JOINTS;
}

static void cmd_cb(const void *msgin)
{
    const std_msgs__msg__Float32MultiArray *m = msgin;
    size_t n = m->data.size < ARM_NUM_JOINTS ? m->data.size : ARM_NUM_JOINTS;
    lock();
    for (size_t i = 0; i < n; i++) joints_set_target(&s_joints, (int)i, m->data.data[i]);
    unlock();
}

static void enable_cb(const void *msgin)
{
    const std_msgs__msg__Bool *m = msgin;
    lock();
    s_enabled = m->data;
    unlock();
}

static void raw_cb(const void *msgin)
{
    const std_msgs__msg__Int32MultiArray *m = msgin;
    if (m->data.size < 2) return;
    int ch = m->data.data[0];
    float us = (float)m->data.data[1];
    lock();
    if (ch < 0) {
        memset(s_raw_us, 0, sizeof(s_raw_us));
    } else if (ch < 16) {
        s_raw_us[ch] = us > 0.0f ? fminf(fmaxf(us, RAW_US_MIN), RAW_US_MAX) : 0.0f;
    }
    unlock();
}

static void js_timer_cb(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)last_call_time;
    if (timer == NULL) return;
    float cur[ARM_NUM_JOINTS];
    lock();
    memcpy(cur, s_joints.current, sizeof(cur));
    unlock();
    for (int i = 0; i < ARM_NUM_JOINTS; i++) s_js_pos[i] = cur[i];
    int64_t ns = rmw_uros_epoch_nanos();
    s_msg_js.header.stamp.sec = (int32_t)(ns / 1000000000LL);
    s_msg_js.header.stamp.nanosec = (uint32_t)(ns % 1000000000LL);
    IGNORE(rcl_publish(&s_pub_js, &s_msg_js, NULL));
}

static void zero_handles(void)
{
    s_node = rcl_get_zero_initialized_node();
    s_sub_cmd = rcl_get_zero_initialized_subscription();
    s_sub_enable = rcl_get_zero_initialized_subscription();
    s_sub_raw = rcl_get_zero_initialized_subscription();
    s_pub_js = rcl_get_zero_initialized_publisher();
    s_timer_js = rcl_get_zero_initialized_timer();
    s_exec = rclc_executor_get_zero_initialized_executor();
}

static bool create_entities(void)
{
    s_alloc = rcl_get_default_allocator();
    s_init_opts = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&s_init_opts, s_alloc));
    rmw_init_options_t *rmw_opts = rcl_init_options_get_rmw_init_options(&s_init_opts);
    RCCHECK(rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_opts));
    RCCHECK(rclc_support_init_with_options(&s_support, 0, NULL, &s_init_opts, &s_alloc));

    RCCHECK(rclc_node_init_default(&s_node, "braco_esp32", "", &s_support));
    RCCHECK(rclc_subscription_init_default(&s_sub_cmd, &s_node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "braco/joint_command"));
    RCCHECK(rclc_subscription_init_default(&s_sub_enable, &s_node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "braco/enable"));
    RCCHECK(rclc_subscription_init_default(&s_sub_raw, &s_node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "braco/servo_raw"));
    /* confiável: compatível tanto com assinantes reliable quanto best-effort */
    RCCHECK(rclc_publisher_init_default(&s_pub_js, &s_node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "joint_states"));
    RCCHECK(rclc_timer_init_default2(&s_timer_js, &s_support, RCL_MS_TO_NS(JS_PERIOD_MS), js_timer_cb, true));

    RCCHECK(rclc_executor_init(&s_exec, &s_support.context, 4, &s_alloc));
    RCCHECK(rclc_executor_add_subscription(&s_exec, &s_sub_cmd, &s_msg_cmd, cmd_cb, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&s_exec, &s_sub_enable, &s_msg_enable, enable_cb, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&s_exec, &s_sub_raw, &s_msg_raw, raw_cb, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_timer(&s_exec, &s_timer_js));

    /* relógio do agente para os timestamps do joint_states */
    if (rmw_uros_sync_session(1000) != RMW_RET_OK) ESP_LOGW(TAG, "não sincronizou o relógio com o agente");
    return true;
}

static void destroy_entities(void)
{
    rmw_context_t *rmw_ctx = rcl_context_get_rmw_context(&s_support.context);
    if (rmw_ctx) IGNORE(rmw_uros_set_context_entity_destroy_session_timeout(rmw_ctx, 0));

    IGNORE(rcl_publisher_fini(&s_pub_js, &s_node));
    IGNORE(rcl_subscription_fini(&s_sub_cmd, &s_node));
    IGNORE(rcl_subscription_fini(&s_sub_enable, &s_node));
    IGNORE(rcl_subscription_fini(&s_sub_raw, &s_node));
    IGNORE(rcl_timer_fini(&s_timer_js));
    IGNORE(rclc_executor_fini(&s_exec));
    IGNORE(rcl_node_fini(&s_node));
    IGNORE(rclc_support_fini(&s_support));
    IGNORE(rcl_init_options_fini(&s_init_opts));
    rcl_reset_error();
    zero_handles();
}

static bool agent_reachable(void)
{
    rcl_init_options_t opts = rcl_get_zero_initialized_init_options();
    if (rcl_init_options_init(&opts, rcl_get_default_allocator()) != RCL_RET_OK) return false;
    rmw_init_options_t *ro = rcl_init_options_get_rmw_init_options(&opts);
    bool ok = rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, ro) == RMW_RET_OK
              && rmw_uros_ping_agent_options(200, 1, ro) == RMW_RET_OK;
    IGNORE(rcl_init_options_fini(&opts));
    return ok;
}

typedef enum { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED } link_state_t;

static void uros_task(void *arg)
{
    (void)arg;
    link_state_t state = WAITING_AGENT;
    TickType_t last_ping = 0;
    bool blink = false;
    zero_handles();

    for (;;) {
        switch (state) {
        case WAITING_AGENT:
            if (agent_reachable()) {
                state = AGENT_AVAILABLE;
            } else {
                led_set(blink = !blink);
                vTaskDelay(pdMS_TO_TICKS(500));
            }
            break;
        case AGENT_AVAILABLE:
            if (create_entities()) {
                ESP_LOGI(TAG, "conectado ao agente %s:%s", CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
                led_set(true);
                last_ping = xTaskGetTickCount();
                state = AGENT_CONNECTED;
            } else {
                destroy_entities();
                state = WAITING_AGENT;
            }
            break;
        case AGENT_CONNECTED:
            if (xTaskGetTickCount() - last_ping > pdMS_TO_TICKS(1000)) {
                last_ping = xTaskGetTickCount();
                if (rmw_uros_ping_agent(100, 3) != RMW_RET_OK) {
                    state = AGENT_DISCONNECTED;
                    break;
                }
                if (!rmw_uros_epoch_synchronized()) IGNORE(rmw_uros_sync_session(100));
            }
            rclc_executor_spin_some(&s_exec, RCL_MS_TO_NS(10));
            break;
        case AGENT_DISCONNECTED:
            ESP_LOGW(TAG, "agente perdido, reconectando...");
#if CONFIG_ARM_DISABLE_ON_DISCONNECT
            lock();
            s_enabled = false;
            unlock();
#endif
            destroy_entities();
            state = WAITING_AGENT;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

/* ------------------------------------------------------------------- main */
void app_main(void)
{
    s_lock = xSemaphoreCreateMutex();
    joints_init(&s_joints, ARM_CALIBRATION);
#if CONFIG_ARM_AUTO_ENABLE
    s_enabled = true;
#else
    s_enabled = false;
#endif
    init_messages();
    led_init();

    xTaskCreatePinnedToCore(control_task, "control", 4096, NULL, 10, NULL, 1);

#if defined(CONFIG_MICRO_ROS_ESP_NETIF_WLAN) || defined(CONFIG_MICRO_ROS_ESP_NETIF_ENET)
    ESP_ERROR_CHECK(uros_network_interface_initialize());
#endif
    xTaskCreate(uros_task, "uros", CONFIG_MICRO_ROS_APP_STACK, NULL, CONFIG_MICRO_ROS_APP_TASK_PRIO, NULL);
}
