// NERD S3 Valve Node - ESP-IDF
// W5500 LAN + HTTP API + STEP/DIR valve control

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_rom_sys.h"

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_eth.h"
#include "esp_eth_mac_spi.h"
#include "esp_eth_phy.h"
#include "esp_http_server.h"
#include "esp_timer.h"

#include "driver/uart.h"

#include "lwip/ip4_addr.h"

#define TMC_STEP_PIN       35
#define TMC_DIR_PIN        36
#define TMC_ENABLE_PIN     37
#define TMC_DIAG_PIN       38

#define TMC_UART_RX_PIN 33
#define TMC_UART_TX_PIN 34

#define TMC_UART_NUM       UART_NUM_1
#define TMC_BAUD_RATE      115200
//#define TMC_NODE_ADDR      0x00
static uint8_t tmc_node_addr = 0x00;
#define TMC_REG_IOIN       0x06


#define STEPS_PER_REV      1600.0f
#define MAX_TURNS          6.5f
#define STEP_DELAY_US      500

#define DIR_OPEN   1
#define DIR_CLOSE  0

#define W5500_MISO_PIN     12
#define W5500_MOSI_PIN     11
#define W5500_SCLK_PIN     13
#define W5500_CS_PIN       14
#define W5500_RST_PIN      9
#define W5500_INT_PIN      10
#define W5500_SPI_HOST     SPI2_HOST

#define TMC_REG_GCONF       0x00
#define TMC_REG_TCOOLTHRS   0x14
#define TMC_REG_SGTHRS      0x40
#define TMC_REG_SG_RESULT   0x41

#define SPEED_LOW_US   1400
#define SPEED_MID_US   1000
#define SPEED_HIGH_US  600
#define SPEED_HOME_US  300

#define HOME_OVERRUN_TURNS  1.0f

/*
 * Only while StallGuard is inhibited by pressure > 20 bar:
 * use slow 0.10-turn opening blocks with a pause between blocks.
 * At <= 20 bar, including normal boot homing, the original continuous
 * homing behavior is preserved.
 */
#define HOME_PRESSURE_STEP_DELAY_US  700U
#define HOME_PRESSURE_BLOCK_STEPS    160L
#define HOME_PRESSURE_BLOCK_PAUSE_MS 1500U

#define STALLGUARD_DISABLE_PRESSURE_BAR  20.0f
#define PRESSURE_REPORT_TIMEOUT_MS       5000U

static const char *TAG = "NERD_VALVE";

static long current_steps = 0;
static long open_zero_steps = 0;
static long closed_zero_steps = (long)(STEPS_PER_REV * MAX_TURNS);
static bool eth_ready = false;

static bool tmc_uart_ok = false;
static uint8_t tmc_version = 0x00;

static uint16_t tmc_sg_result = 0;

static uint16_t current_step_delay_us = SPEED_MID_US;

static float reported_pressure_bar = 0.0f;
static bool reported_pressure_valid = false;
static int64_t reported_pressure_timestamp_us = 0;

static bool valve_homed = false;
static bool valve_moving = false;
static bool valve_homing = false;
static TaskHandle_t valve_homing_task_handle = NULL;

typedef struct
{
    bool closing;
    long steps;
} valve_move_task_args_t;

static TaskHandle_t valve_move_task_handle = NULL;

static bool tmc_read_sg_result(void);
static bool stallguard_allowed(void);
static bool detect_open_stallguard(long i,
                                   int *sg_window,
                                   int *sg_index,
                                   int *sg_samples);

static void driver_enable(bool enable)
{
    gpio_set_level(TMC_ENABLE_PIN, enable ? 0 : 1); // LOW = enabled
}

static bool stallguard_allowed(void)
{
    if(!reported_pressure_valid)
        return true;

    int64_t age_ms =
        (esp_timer_get_time() - reported_pressure_timestamp_us) / 1000;

    if(age_ms > PRESSURE_REPORT_TIMEOUT_MS)
        return true;

    return reported_pressure_bar <= STALLGUARD_DISABLE_PRESSURE_BAR;
}

static void move_steps(bool closing, long steps)
{
    bool open_stall_detected = false;

    int sg_window[5] = {0, 0, 0, 0, 0};
    int sg_index = 0;
    int sg_samples = 0;

    /*
     * Hard software close limit.
     * Do not generate physical STEP pulses beyond closed_zero_steps
     * (6.50 turns).
     */
    if(closing) {
        long remaining_steps = closed_zero_steps - current_steps;

        if(remaining_steps <= 0) {
            ESP_LOGW(
                TAG,
                "MOVE CLOSE rejected: closed software limit reached"
            );
            valve_moving = false;
            return;
        }

        if(steps > remaining_steps) {
            ESP_LOGW(
                TAG,
                "MOVE CLOSE limited: requested %ld, remaining %ld steps",
                steps,
                remaining_steps
            );
            steps = remaining_steps;
        }
    }

    valve_moving = true;
    driver_enable(true);
    gpio_set_level(TMC_DIR_PIN, closing ? DIR_CLOSE : DIR_OPEN);

    for(long i = 0; i < steps; i++) {
        if(closing && current_steps >= closed_zero_steps) {
            ESP_LOGW(TAG, "MOVE CLOSE stopped at closed software limit");
            break;
        }

        gpio_set_level(TMC_STEP_PIN, 1);
        esp_rom_delay_us(current_step_delay_us);
        gpio_set_level(TMC_STEP_PIN, 0);
        esp_rom_delay_us(current_step_delay_us);

        if(closing)
            current_steps++;
        else
            current_steps--;

        if(current_steps < open_zero_steps)
            current_steps = open_zero_steps;

        if(current_steps > closed_zero_steps)
            current_steps = closed_zero_steps;

        /*
         * Manual-open safety/self-recovery:
         * if opening reaches the mechanical open hard stop, StallGuard turns
         * that event into a fresh open reference, then the valve backs off
         * 0.50 turns exactly like startup homing.
         */
        if(!closing) {
            if(!stallguard_allowed()) {
                sg_index = 0;
                sg_samples = 0;
                memset(sg_window, 0, sizeof(sg_window));
            } else if(detect_open_stallguard(
                          i,
                          sg_window,
                          &sg_index,
                          &sg_samples
                      )) {
                open_stall_detected = true;
                break;
            }
        }
    }

    driver_enable(false);

    if(open_stall_detected) {
        ESP_LOGW(TAG, "MANUAL OPEN: open hard stop detected by StallGuard");

        /*
         * Treat a manual-open hard-stop event as a short recalibration.
         * /status remains available because manual moves now run in a task.
         */
        valve_homing = true;

        current_steps = 0;
        open_zero_steps = 0;

        ESP_LOGW(TAG, "MANUAL OPEN: position counter reset to 0.00 turns");

        ESP_LOGW(TAG, "MANUAL OPEN: waiting 1 seconds before closing");
        vTaskDelay(pdMS_TO_TICKS(1000));

        ESP_LOGW(TAG, "MANUAL OPEN: closing 0.50 turns from open stop");
        move_steps(true, (long)(STEPS_PER_REV * 0.50f));

        valve_homed = true;
        valve_homing = false;

        ESP_LOGW(TAG, "MANUAL OPEN: done, valve homed at 0.50 turns");
    }

    valve_moving = false;
}

static void valve_set_speed(uint16_t delay_us)
{
    current_step_delay_us = delay_us;

    ESP_LOGI(TAG, "Valve speed set to %u us", delay_us);
}


static void home_open_move(long max_steps)
{
    bool stall_detected = false;

    int sg_window[5] = {0, 0, 0, 0, 0};
    int sg_index = 0;
    int sg_samples = 0;

    driver_enable(true);
    gpio_set_level(TMC_DIR_PIN, DIR_OPEN);

    for(long i = 0; i < max_steps; i++) {
        bool sg_allowed_now = stallguard_allowed();

        /*
         * Normal/boot homing keeps the original HOME speed.
         * Only high-pressure opening, while StallGuard is inhibited,
         * uses the slower pressure-unloading speed.
         */
        uint16_t home_step_delay_us =
            sg_allowed_now
                ? SPEED_HOME_US
                : HOME_PRESSURE_STEP_DELAY_US;

        gpio_set_level(TMC_STEP_PIN, 1);
        esp_rom_delay_us(home_step_delay_us);
        gpio_set_level(TMC_STEP_PIN, 0);
        esp_rom_delay_us(home_step_delay_us);

        current_steps--;


if(current_steps > closed_zero_steps)
    current_steps = closed_zero_steps;

        if((i % 25) == 0) {
            if(!stallguard_allowed()) {
                sg_index = 0;
                sg_samples = 0;
                memset(sg_window, 0, sizeof(sg_window));

                ESP_LOGI(
                    TAG,
                    "HOME OPEN: StallGuard ignored at %.1f bar",
                    reported_pressure_bar
                );
            } else if(tmc_read_sg_result()) {
                ESP_LOGI(TAG, "HOME OPEN SG step=%ld sg=%u", i, tmc_sg_result);

                bool low_sg = (i > 100 && tmc_sg_result > 0 && tmc_sg_result < 145);

                sg_window[sg_index] = low_sg ? 1 : 0;
                sg_index = (sg_index + 1) % 5;

                if(sg_samples < 5) {
                    sg_samples++;
                }

                int low_count = 0;
                for(int j = 0; j < sg_samples; j++) {
                    low_count += sg_window[j];
                }

                if(low_sg) {
                    ESP_LOGW(TAG, "HOME OPEN STALL CANDIDATE window=%d/5 sg=%u step=%ld",
                             low_count,
                             tmc_sg_result,
                             i);
                }

                if(sg_samples >= 5 && low_count >= 2) {
                    ESP_LOGW(TAG, "HOME OPEN STALL DETECTED window=%d/5 sg=%u step=%ld",
                             low_count,
                             tmc_sg_result,
                             i);
                    stall_detected = true;
                    break;
                }
            }
        }

        /*
         * Step-by-step opening is used only while pressure is above 20 bar.
         * As soon as pressure falls to 20 bar or below, homing immediately
         * returns to the original continuous StallGuard search.
         */
        if(!sg_allowed_now &&
           ((i + 1) % HOME_PRESSURE_BLOCK_STEPS) == 0 &&
           (i + 1) < max_steps) {
            vTaskDelay(pdMS_TO_TICKS(HOME_PRESSURE_BLOCK_PAUSE_MS));
        } else if(((i + 1) % 160L) == 0) {
            /*
             * Brief scheduler yield during normal homing. This does not
             * create visible stepped motion but keeps the HTTP server alive.
             */
            vTaskDelay(1);
        }
    }

    driver_enable(false);

    if(stall_detected) {
        ESP_LOGW(TAG, "HOME OPEN: motor stopped at open hard stop");

        current_steps = 0;
        open_zero_steps = 0;

        ESP_LOGW(TAG, "HOME OPEN: position counter reset to 0.00 turns");

        ESP_LOGW(TAG, "HOME OPEN: waiting 1 seconds before closing");
        vTaskDelay(pdMS_TO_TICKS(1000));

        ESP_LOGW(TAG, "HOME OPEN: closing 0.50 turns from open stop");
        move_steps(true, (long)(STEPS_PER_REV * 0.50f));
		valve_homed = true;

        ESP_LOGW(TAG, "HOME OPEN: done, position should be 0.50 turns");
    } else {
        ESP_LOGW(TAG, "HOME OPEN: failed, no stall detected within max travel");
    }
}

static uint8_t tmc_crc8(uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;

    for(uint8_t i = 0; i < len; i++) {
        uint8_t current_byte = data[i];

        for(uint8_t j = 0; j < 8; j++) {
            if((crc >> 7) ^ (current_byte & 0x01))
                crc = (crc << 1) ^ 0x07;
            else
                crc = (crc << 1);

            current_byte >>= 1;
        }
    }

    return crc;
}

static bool tmc_read_register(uint8_t reg, uint32_t *value)
{
    uint8_t request[4];

    request[0] = 0x05;
    //request[1] = TMC_NODE_ADDR;
	request[1] = tmc_node_addr;
    request[2] = reg & 0x7F;
    request[3] = tmc_crc8(request, 3);

    uart_flush_input(TMC_UART_NUM);
    uart_write_bytes(TMC_UART_NUM, (const char *)request, sizeof(request));
	
	uart_wait_tx_done(TMC_UART_NUM, pdMS_TO_TICKS(20));

uint8_t echo[4] = {0};
uart_read_bytes(TMC_UART_NUM, echo, sizeof(echo), pdMS_TO_TICKS(20));;

//ESP_LOGI(TAG, "TMC echo len=%d: %02X %02X %02X %02X",
         //echo_len, echo[0], echo[1], echo[2], echo[3]);

    uint8_t response[12] = {0};

    int len = uart_read_bytes(
        TMC_UART_NUM,
        response,
        sizeof(response),
        pdMS_TO_TICKS(100)
    );

    if(len < 8)
        return false;

    for(int i = 0; i <= len - 8; i++) {
        if(response[i] == 0x05 && (response[i + 2] & 0x7F) == reg) {
            *value =
                ((uint32_t)response[i + 3] << 24) |
                ((uint32_t)response[i + 4] << 16) |
                ((uint32_t)response[i + 5] << 8) |
                ((uint32_t)response[i + 6]);

            return true;
        }
    }

    return false;
}

static bool tmc_write_register(uint8_t reg, uint32_t value)
{
    uint8_t data[8];

    data[0] = 0x05;
    data[1] = tmc_node_addr;
    data[2] = reg | 0x80;   // write
    data[3] = (value >> 24) & 0xFF;
    data[4] = (value >> 16) & 0xFF;
    data[5] = (value >> 8) & 0xFF;
    data[6] = value & 0xFF;
    data[7] = tmc_crc8(data, 7);

    uart_flush_input(TMC_UART_NUM);
    uart_write_bytes(TMC_UART_NUM, (const char *)data, sizeof(data));
    uart_wait_tx_done(TMC_UART_NUM, pdMS_TO_TICKS(20));

    ESP_LOGI(TAG, "TMC write reg=0x%02X value=0x%08lX", reg, (unsigned long)value);

    return true;
}

static void configure_stallguard_test(void)
{
    if(!tmc_uart_ok) {
        ESP_LOGW(TAG, "Cannot configure StallGuard: TMC UART not OK");
        return;
    }

    // Enable basic UART config / PDN disable style config if needed later.
    // For now: configure StallGuard test values.
    tmc_write_register(TMC_REG_TCOOLTHRS, 0x000FFFFF); // enable StallGuard over wide speed range
    tmc_write_register(TMC_REG_SGTHRS,    80);         // sensitivity test value

    ESP_LOGI(TAG, "StallGuard test configured");
}

static bool tmc_read_sg_result(void)
{
    uint32_t value = 0;

    if(tmc_read_register(TMC_REG_SG_RESULT, &value)) {
        tmc_sg_result = value & 0x03FF;
        ESP_LOGI(TAG, "SG_RESULT=%u", tmc_sg_result);
        return true;
    }

    ESP_LOGW(TAG, "SG_RESULT read failed");
    return false;
}

static bool detect_open_stallguard(long i,
                                   int *sg_window,
                                   int *sg_index,
                                   int *sg_samples)
{
    if((i % 25) != 0)
        return false;

    if(!tmc_read_sg_result())
        return false;

    ESP_LOGI(TAG, "OPEN SG step=%ld sg=%u", i, tmc_sg_result);

    bool low_sg = (i > 100 && tmc_sg_result > 0 && tmc_sg_result < 145);

    sg_window[*sg_index] = low_sg ? 1 : 0;
    *sg_index = (*sg_index + 1) % 5;

    if(*sg_samples < 5)
        (*sg_samples)++;

    int low_count = 0;

    for(int j = 0; j < *sg_samples; j++) {
        low_count += sg_window[j];
    }

    if(low_sg) {
        ESP_LOGW(
            TAG,
            "OPEN STALL CANDIDATE window=%d/5 sg=%u step=%ld",
            low_count,
            tmc_sg_result,
            i
        );
    }

    if(*sg_samples >= 5 && low_count >= 2) {
        ESP_LOGW(
            TAG,
            "OPEN STALL DETECTED window=%d/5 sg=%u step=%ld",
            low_count,
            tmc_sg_result,
            i
        );

        return true;
    }

    return false;
}

static void init_tmc_uart(void)
{
    const uart_config_t uart_config = {
        .baud_rate = TMC_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(TMC_UART_NUM, 1024, 1024, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(TMC_UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_mode(TMC_UART_NUM, UART_MODE_UART));

    ESP_ERROR_CHECK(uart_set_pin(
        TMC_UART_NUM,
        TMC_UART_TX_PIN,
        TMC_UART_RX_PIN,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    ));

    ESP_LOGI(TAG, "TMC UART started RX=%d TX=%d", TMC_UART_RX_PIN, TMC_UART_TX_PIN);
}

static void update_tmc_uart_status(void)
{
    tmc_uart_ok = false;
    tmc_version = 0x00;

    for(uint8_t addr = 0; addr < 4; addr++) {
        tmc_node_addr = addr;

        uint32_t ioin = 0;

        if(tmc_read_register(TMC_REG_IOIN, &ioin)) {
            tmc_version = (ioin >> 24) & 0xFF;
            tmc_uart_ok = (tmc_version != 0x00 && tmc_version != 0xFF);

            ESP_LOGI(TAG, "TMC addr=%u IOIN=0x%08lX VERSION=0x%02X OK=%s",
                     addr,
                     (unsigned long)ioin,
                     tmc_version,
                     tmc_uart_ok ? "true" : "false");

            if(tmc_uart_ok)
                return;
        } else {
            ESP_LOGW(TAG, "TMC addr=%u no response", addr);
        }
    }

    ESP_LOGW(TAG, "TMC UART scan failed");
}

static esp_err_t send_status(httpd_req_t *req)
{
    float turns = current_steps / STEPS_PER_REV;

    char json[400];
snprintf(json, sizeof(json),
    "{"
    "\"node\":\"valve\","
    "\"ok\":true,"
    "\"eth\":%s,"
    "\"tmc_uart\":%s,"
    "\"tmc_version\":\"0x%02X\","
    "\"turns\":%.2f,"
    "\"max_turns\":%.2f,"
    "\"current_steps\":%ld,"
    "\"open_zero\":%ld,"
    "\"closed_zero\":%ld,"
    "\"driver\":\"%s\","
    "\"moving\":%s,"
    "\"homing\":%s,"
    "\"homed\":%s,"
    "\"speed_delay_us\":%u,"
    "\"pressure_bar\":%.1f,"
    "\"pressure_valid\":%s,"
    "\"stallguard_enabled\":%s"
    "}",
    eth_ready ? "true" : "false",
    tmc_uart_ok ? "true" : "false",
    tmc_version,
    turns,
    MAX_TURNS,
    current_steps,
    open_zero_steps,
    closed_zero_steps,
    valve_moving ? "enabled" : "disabled",
    valve_moving ? "true" : "false",
    valve_homing ? "true" : "false",
    valve_homed ? "true" : "false",
    current_step_delay_us,
    reported_pressure_bar,
    reported_pressure_valid ? "true" : "false",
    stallguard_allowed() ? "true" : "false"
);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t status_handler(httpd_req_t *req)
{
    return send_status(req);
}

static esp_err_t pressure_handler(httpd_req_t *req)
{
    char query[64] = {0};
    char value[24] = {0};

    if(httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
       httpd_query_key_value(query, "bar", value, sizeof(value)) != ESP_OK) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"missing bar value\"}"
        );
    }

    char *endptr = NULL;
    float pressure_bar = strtof(value, &endptr);

    if(endptr == value || pressure_bar < 0.0f || pressure_bar > 100.0f) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"bar must be 0..100\"}"
        );
    }

    bool previous_allowed = stallguard_allowed();

    reported_pressure_bar = pressure_bar;
    reported_pressure_valid = true;
    reported_pressure_timestamp_us = esp_timer_get_time();

    bool now_allowed = stallguard_allowed();

    if(previous_allowed != now_allowed) {
        ESP_LOGW(
            TAG,
            "STALLGUARD: %s at %.1f bar (threshold %.1f bar)",
            now_allowed ? "ENABLED" : "IGNORED",
            reported_pressure_bar,
            STALLGUARD_DISABLE_PRESSURE_BAR
        );
    }

    char json[160];
    snprintf(
        json,
        sizeof(json),
        "{\"ok\":true,\"pressure_bar\":%.1f,\"stallguard_enabled\":%s}",
        reported_pressure_bar,
        now_allowed ? "true" : "false"
    );

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t sg_status_handler(httpd_req_t *req)
{
    tmc_read_sg_result();

    char json[128];
    snprintf(json, sizeof(json),
        "{"
        "\"tmc_uart\":%s,"
        "\"tmc_version\":\"0x%02X\","
        "\"sg_result\":%u"
        "}",
        tmc_uart_ok ? "true" : "false",
        tmc_version,
        tmc_sg_result
    );

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static void home_open_task(void *arg)
{
    (void)arg;

    ESP_LOGI(TAG, "HOME OPEN task started");

    home_open_move(
    (long)(STEPS_PER_REV * (MAX_TURNS + HOME_OVERRUN_TURNS))
);

    valve_moving = false;
    valve_homing = false;
    valve_homing_task_handle = NULL;

    if(valve_homed) {
        ESP_LOGI(TAG, "HOME OPEN task completed successfully");
    } else {
        ESP_LOGE(TAG, "HOME OPEN task failed");
    }

    vTaskDelete(NULL);
}

static esp_err_t home_open_handler(httpd_req_t *req)
{
    if(valve_homing || valve_homing_task_handle != NULL) {
        ESP_LOGW(TAG, "HOME OPEN ignored: homing already active");
        return send_status(req);
    }

    /*
     * Set state before creating the task so another HTTP request cannot
     * enter the homing path in the small task-start window.
     */
    valve_homed = false;
    valve_homing = true;
    valve_moving = true;

    BaseType_t result = xTaskCreate(
        home_open_task,
        "valve_home",
        6144,
        NULL,
        4,
        &valve_homing_task_handle
    );

    if(result != pdPASS) {
        valve_homing_task_handle = NULL;
        valve_homing = false;
        valve_moving = false;

        ESP_LOGE(TAG, "HOME OPEN task creation failed");
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"home task creation failed\"}"
        );
    }

    ESP_LOGI(TAG, "HOME OPEN accepted asynchronously");

    /*
     * Return immediately. The HTTP server remains available for /status
     * while StallGuard homing continues in the background.
     */
    return send_status(req);
}

static void valve_move_task(void *arg)
{
    valve_move_task_args_t move_args = *(valve_move_task_args_t *)arg;
    free(arg);

    ESP_LOGI(
        TAG,
        "MOVE task started: %s %ld steps",
        move_args.closing ? "close" : "open",
        move_args.steps
    );

    move_steps(move_args.closing, move_args.steps);

    valve_move_task_handle = NULL;
    valve_moving = false;

    ESP_LOGI(
        TAG,
        "MOVE task completed: position %.2f / %.2f turns",
        current_steps / STEPS_PER_REV,
        MAX_TURNS
    );

    vTaskDelete(NULL);
}

static esp_err_t start_move_task(httpd_req_t *req, bool closing, long steps)
{
    if(valve_homing || valve_homing_task_handle != NULL) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"homing active\"}"
        );
    }

    if(valve_moving || valve_move_task_handle != NULL) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"move active\"}"
        );
    }

    valve_move_task_args_t *args = malloc(sizeof(valve_move_task_args_t));
    if(!args) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"move args allocation failed\"}"
        );
    }

    args->closing = closing;
    args->steps = steps;

    /*
     * Mark moving before creating the task so /status immediately reports
     * the accepted command and the P4 does not see a timeout/offline state.
     */
    valve_moving = true;

    BaseType_t result = xTaskCreate(
        valve_move_task,
        "valve_move",
        6144,
        args,
        6,
        &valve_move_task_handle
    );

    if(result != pdPASS) {
        valve_move_task_handle = NULL;
        valve_moving = false;
        free(args);

        ESP_LOGE(TAG, "MOVE task creation failed");
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"move task creation failed\"}"
        );
    }

    ESP_LOGI(
        TAG,
        "MOVE accepted asynchronously: %s %ld steps",
        closing ? "close" : "open",
        steps
    );

    return send_status(req);
}

static esp_err_t open_handler(httpd_req_t *req)
{
    if(valve_homing) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"homing active\"}"
        );
    }

    ESP_LOGI(TAG, "HTTP open 0.1 turn");
    return start_move_task(req, false, (long)(STEPS_PER_REV * 0.1f));
}

static esp_err_t close_handler(httpd_req_t *req)
{
    if(valve_homing) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"homing active\"}"
        );
    }

    ESP_LOGI(TAG, "HTTP close 0.1 turn");
    return start_move_task(req, true, (long)(STEPS_PER_REV * 0.1f));
}

/*static esp_err_t open_one_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "HTTP open 1 turn");
    move_steps(false, (long)STEPS_PER_REV);
    return send_status(req);
}

static esp_err_t close_one_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "HTTP close 1 turn");
    move_steps(true, (long)STEPS_PER_REV);
    return send_status(req);
}*/


static bool get_steps_query(httpd_req_t *req, long *steps_out)
{
    char query[64] = {0};
    char value[24] = {0};

    if(httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
        return false;

    if(httpd_query_key_value(query, "steps", value, sizeof(value)) != ESP_OK)
        return false;

    long steps = strtol(value, NULL, 10);

    if(steps < 1 || steps > (long)(STEPS_PER_REV * 0.50f))
        return false;

    *steps_out = steps;
    return true;
}

static esp_err_t move_open_handler(httpd_req_t *req)
{
    if(valve_homing) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"homing active\"}"
        );
    }

    long steps = 0;

    if(!get_steps_query(req, &steps)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"steps must be 1..800\"}"
        );
    }

    return start_move_task(req, false, steps);
}

static esp_err_t move_close_handler(httpd_req_t *req)
{
    if(valve_homing) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"homing active\"}"
        );
    }

    long steps = 0;

    if(!get_steps_query(req, &steps)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"steps must be 1..800\"}"
        );
    }

    return start_move_task(req, true, steps);
}

static esp_err_t speed_low_handler(httpd_req_t *req)
{
    if(valve_homing || valve_moving) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"valve busy\"}"
        );
    }

    ESP_LOGI(TAG, "HTTP speed low");
    valve_set_speed(SPEED_LOW_US);
    return send_status(req);
}

static esp_err_t speed_mid_handler(httpd_req_t *req)
{
    if(valve_homing || valve_moving) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"valve busy\"}"
        );
    }

    ESP_LOGI(TAG, "HTTP speed mid");
    valve_set_speed(SPEED_MID_US);
    return send_status(req);
}

static esp_err_t speed_high_handler(httpd_req_t *req)
{
    if(valve_homing || valve_moving) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(
            req,
            "{\"ok\":false,\"error\":\"valve busy\"}"
        );
    }

    ESP_LOGI(TAG, "HTTP speed high");
    valve_set_speed(SPEED_HIGH_US);
    return send_status(req);
}

/*static esp_err_t zero_open_handler(httpd_req_t *req)
{
    open_zero_steps = current_steps;
    ESP_LOGI(TAG, "SET 0 OPEN = %ld", open_zero_steps);
    return send_status(req);
}

static esp_err_t zero_closed_handler(httpd_req_t *req)
{
    closed_zero_steps = current_steps;
    ESP_LOGI(TAG, "SET 0 CLOSED = %ld", closed_zero_steps);
    return send_status(req);
}*/

static void start_http_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
	config.server_port = 80;
	config.max_uri_handlers = 16;

    httpd_handle_t server = NULL;

    ESP_ERROR_CHECK(httpd_start(&server, &config));

    httpd_uri_t status_uri = {
        .uri = "/status",
        .method = HTTP_GET,
        .handler = status_handler,
        .user_ctx = NULL
    };

    httpd_uri_t open_uri = {
        .uri = "/open",
        .method = HTTP_GET,
        .handler = open_handler,
        .user_ctx = NULL
    };

    httpd_uri_t close_uri = {
        .uri = "/close",
        .method = HTTP_GET,
        .handler = close_handler,
        .user_ctx = NULL
    };

    httpd_uri_t move_open_uri = {
        .uri = "/move/open",
        .method = HTTP_GET,
        .handler = move_open_handler,
        .user_ctx = NULL
    };

    httpd_uri_t move_close_uri = {
        .uri = "/move/close",
        .method = HTTP_GET,
        .handler = move_close_handler,
        .user_ctx = NULL
    };

    //httpd_uri_t open_one_uri = {
        //.uri = "/open_one",
        //.method = HTTP_GET,
        //.handler = open_one_handler,
        //.user_ctx = NULL
    //};

    //httpd_uri_t close_one_uri = {
        //.uri = "/close_one",
        //.method = HTTP_GET,
        //.handler = close_one_handler,
        //.user_ctx = NULL
    //};
	
	httpd_uri_t speed_low_uri = {
    .uri = "/speed/low",
    .method = HTTP_GET,
    .handler = speed_low_handler,
    .user_ctx = NULL
};

httpd_uri_t speed_mid_uri = {
    .uri = "/speed/mid",
    .method = HTTP_GET,
    .handler = speed_mid_handler,
    .user_ctx = NULL
};

httpd_uri_t speed_high_uri = {
    .uri = "/speed/high",
    .method = HTTP_GET,
    .handler = speed_high_handler,
    .user_ctx = NULL
};

    //httpd_uri_t zero_open_uri = {
        //.uri = "/set_zero_open",
        //.method = HTTP_GET,
        //.handler = zero_open_handler,
        //.user_ctx = NULL
    //};

    //httpd_uri_t zero_closed_uri = {
        //.uri = "/set_zero_closed",
        //.method = HTTP_GET,
        //.handler = zero_closed_handler,
        //.user_ctx = NULL
    //};
	
	httpd_uri_t pressure_uri = {
    .uri = "/pressure",
    .method = HTTP_GET,
    .handler = pressure_handler,
    .user_ctx = NULL
};

	httpd_uri_t sg_status_uri = {
    .uri = "/sg_status",
    .method = HTTP_GET,
    .handler = sg_status_handler,
    .user_ctx = NULL
	};
	
	httpd_uri_t home_open_uri = {
    .uri = "/home_open",
    .method = HTTP_GET,
    .handler = home_open_handler,
    .user_ctx = NULL
};

    httpd_register_uri_handler(server, &status_uri);
    httpd_register_uri_handler(server, &open_uri);
    httpd_register_uri_handler(server, &close_uri);
    httpd_register_uri_handler(server, &move_open_uri);
    httpd_register_uri_handler(server, &move_close_uri);
    //httpd_register_uri_handler(server, &open_one_uri);
    //httpd_register_uri_handler(server, &close_one_uri);
	httpd_register_uri_handler(server, &speed_low_uri);
	httpd_register_uri_handler(server, &speed_mid_uri);
	httpd_register_uri_handler(server, &speed_high_uri);
    //httpd_register_uri_handler(server, &zero_open_uri);
    //httpd_register_uri_handler(server, &zero_closed_uri);
	httpd_register_uri_handler(server, &pressure_uri);
	httpd_register_uri_handler(server, &sg_status_uri);
	httpd_register_uri_handler(server, &home_open_uri);

    ESP_LOGI(TAG, "HTTP server started");
}

static void eth_event_handler(void *arg, esp_event_base_t event_base,
                              int32_t event_id, void *event_data)
{
    if(event_id == ETHERNET_EVENT_CONNECTED) {
        ESP_LOGI(TAG, "Ethernet connected");
    } else if(event_id == ETHERNET_EVENT_DISCONNECTED) {
        ESP_LOGI(TAG, "Ethernet disconnected");
        eth_ready = false;
    } else if(event_id == ETHERNET_EVENT_START) {
        ESP_LOGI(TAG, "Ethernet started");
    } else if(event_id == ETHERNET_EVENT_STOP) {
        ESP_LOGI(TAG, "Ethernet stopped");
        eth_ready = false;
    }
}

static void got_ip_event_handler(void *arg, esp_event_base_t event_base,
                                 int32_t event_id, void *event_data)
{
    ip_event_got_ip_t *event = (ip_event_got_ip_t *) event_data;
    eth_ready = true;

    ESP_LOGI(TAG, "Ethernet got IP: " IPSTR, IP2STR(&event->ip_info.ip));
    ESP_LOGI(TAG, "Test: http://" IPSTR "/status", IP2STR(&event->ip_info.ip));
}

static void init_w5500_ethernet(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *eth_netif = esp_netif_new(&netif_cfg);

    spi_bus_config_t buscfg = {
        .miso_io_num = W5500_MISO_PIN,
        .mosi_io_num = W5500_MOSI_PIN,
        .sclk_io_num = W5500_SCLK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(W5500_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t devcfg = {
        .mode = 0,
        .clock_speed_hz = 20 * 1000 * 1000,
        .spics_io_num = W5500_CS_PIN,
        .queue_size = 20,
    };

    eth_w5500_config_t w5500_config =
        ETH_W5500_DEFAULT_CONFIG(W5500_SPI_HOST, &devcfg);

    w5500_config.int_gpio_num = W5500_INT_PIN;

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.reset_gpio_num = W5500_RST_PIN;

    esp_eth_mac_t *mac = esp_eth_mac_new_w5500(&w5500_config, &mac_config);
    esp_eth_phy_t *phy = esp_eth_phy_new_w5500(&phy_config);

    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);

    esp_eth_handle_t eth_handle = NULL;
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_config, &eth_handle));

    uint8_t mac_addr[6] = {0x02, 0x23, 0x45, 0x67, 0x89, 0x82};
    ESP_ERROR_CHECK(esp_eth_ioctl(eth_handle, ETH_CMD_S_MAC_ADDR, mac_addr));

    ESP_ERROR_CHECK(esp_netif_attach(
        eth_netif,
        esp_eth_new_netif_glue(eth_handle)));

    esp_netif_ip_info_t ip_info;

    IP4_ADDR(&ip_info.ip,      192, 168, 0, 82);
    IP4_ADDR(&ip_info.gw,      192, 168, 0, 1);
    IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);

    ESP_ERROR_CHECK(esp_netif_dhcpc_stop(eth_netif));
    ESP_ERROR_CHECK(esp_netif_set_ip_info(eth_netif, &ip_info));

    ESP_LOGI(TAG, "Static IP configured: " IPSTR, IP2STR(&ip_info.ip));

    ESP_ERROR_CHECK(esp_event_handler_register(
        ETH_EVENT,
        ESP_EVENT_ANY_ID,
        &eth_event_handler,
        NULL));

    ESP_ERROR_CHECK(esp_event_handler_register(
        IP_EVENT,
        IP_EVENT_ETH_GOT_IP,
        &got_ip_event_handler,
        NULL));

    ESP_ERROR_CHECK(esp_eth_start(eth_handle));
}

static void init_motor_gpio(void)
{
    gpio_set_direction(TMC_ENABLE_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(TMC_STEP_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(TMC_DIR_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(TMC_DIAG_PIN, GPIO_MODE_INPUT);

    driver_enable(false);
    gpio_set_level(TMC_STEP_PIN, 0);
    gpio_set_level(TMC_DIR_PIN, 0);
}

void app_main(void)
{
    printf("\nNERD S3 VALVE NODE - LAN HTTP CONTROL\n");

    init_motor_gpio();
    valve_set_speed(SPEED_MID_US);
    init_tmc_uart();
    update_tmc_uart_status();
    configure_stallguard_test();
    gpio_install_isr_service(0);
    init_w5500_ethernet();
    start_http_server();
    
    while(1) {
        float turns = current_steps / STEPS_PER_REV;
        ESP_LOGI(TAG, "alive position %.2f / %.2f turns", turns, MAX_TURNS);
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
