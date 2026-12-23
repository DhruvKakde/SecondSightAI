#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "nvs.h"
#include "nvs_flash.h"

/* =========================================================
   CONFIGURATION
   ========================================================= */

#define TAG "SECONDSIGHT"

/* GPS: UART1 */
#define GPS_UART           UART_NUM_1
#define GPS_TX_PIN         GPIO_NUM_5
#define GPS_RX_PIN         GPIO_NUM_4
#define GPS_BAUD           9600

/* Shrike: UART0
   USB Serial/JTAG is expected to provide the console. */
#define SHRike_UART        UART_NUM_0
#define SHRike_TX_PIN      GPIO_NUM_21
#define SHRike_RX_PIN      GPIO_NUM_20
#define SHRike_BAUD        115200

/* MPU6050 */
#define I2C_SDA_PIN        GPIO_NUM_6
#define I2C_SCL_PIN        GPIO_NUM_7
#define MPU6050_ADDRESS    0x68

/* Button matrix */
#define ROW_COUNT 2
#define COL_COUNT 3

static const gpio_num_t row_pins[ROW_COUNT] = {
    GPIO_NUM_0,
    GPIO_NUM_1
};

static const gpio_num_t col_pins[COL_COUNT] = {
    GPIO_NUM_3,
    GPIO_NUM_9,
    GPIO_NUM_2
};

/* Navigation */
#define MAX_WAYPOINTS      32
#define RECORD_INTERVAL_M  5.0f
#define ARRIVAL_DISTANCE_M 5.0f
#define GPS_MIN_SPEED_MS   0.8f
#define TURN_THRESHOLD     25.0f

#define GPS_TIMEOUT_MS     3000
#define SHRike_TIMEOUT_MS  3000

/* Packet definitions */
#define NAV_SYNC           0xAA
#define SHRike_SYNC        0x55
#define PROTOCOL_VERSION   1

#define NAV_PACKET_SIZE    13
#define SHRike_PACKET_SIZE 8

/* Modes */
#define MODE_IDLE          0
#define MODE_SELECT        1
#define MODE_RECORDING     2
#define MODE_NAVIGATING    3

/* Directions */
#define DIR_NONE           0
#define DIR_FORWARD        1
#define DIR_LEFT           2
#define DIR_RIGHT          3
#define DIR_UTURN          4
#define DIR_ARRIVED        5
#define DIR_GPS_LOST       6
#define DIR_WAIT           7

/* Flags */
#define FLAG_ARRIVAL       (1 << 0)
#define FLAG_WARNING       (1 << 1)

/* =========================================================
   GLOBAL STATE
   ========================================================= */

static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t mpu_device;

typedef struct {
    double latitude;
    double longitude;
} waypoint_t;

typedef struct {
    uint32_t count;
    waypoint_t points[MAX_WAYPOINTS];
} route_t;

static route_t route;

static bool recording = false;
static bool navigating = false;

static uint8_t current_waypoint = 0;
static uint8_t packet_sequence = 0;

static double gps_latitude = 0.0;
static double gps_longitude = 0.0;
static double gps_course = 0.0;
static double gps_speed = 0.0;

static bool gps_valid = false;
static int64_t gps_last_update_us = 0;

static float gyro_z = 0.0f;

static bool shrike_connected = false;
static int64_t shrike_last_update_us = 0;

static uint8_t shrike_front_state = 0;
static uint8_t shrike_foot_state = 0;
static uint8_t shrike_sensor_status = 0;

static char gps_line[160];
static size_t gps_line_length = 0;

/* =========================================================
   UTILITY FUNCTIONS
   ========================================================= */

static double degrees_to_radians(double degrees)
{
    return degrees * M_PI / 180.0;
}

static double radians_to_degrees(double radians)
{
    return radians * 180.0 / M_PI;
}

static double normalize_angle(double angle)
{
    while (angle > 180.0) angle -= 360.0;
    while (angle < -180.0) angle += 360.0;
    return angle;
}

static double distance_between(
    double lat1,
    double lon1,
    double lat2,
    double lon2)
{
    const double earth_radius = 6371000.0;

    double dlat = degrees_to_radians(lat2 - lat1);
    double dlon = degrees_to_radians(lon2 - lon1);

    double a =
        sin(dlat / 2.0) * sin(dlat / 2.0) +
        cos(degrees_to_radians(lat1)) *
        cos(degrees_to_radians(lat2)) *
        sin(dlon / 2.0) * sin(dlon / 2.0);

    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));

    return earth_radius * c;
}

static double bearing_between(
    double lat1,
    double lon1,
    double lat2,
    double lon2)
{
    double p1 = degrees_to_radians(lat1);
    double p2 = degrees_to_radians(lat2);
    double dl = degrees_to_radians(lon2 - lon1);

    double y = sin(dl) * cos(p2);

    double x =
        cos(p1) * sin(p2) -
        sin(p1) * cos(p2) * cos(dl);

    double bearing = radians_to_degrees(atan2(y, x));

    if (bearing < 0.0) {
        bearing += 360.0;
    }

    return bearing;
}

/* CRC-8, polynomial 0x07, initial value 0. */
static uint8_t crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0;

    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];

        for (int bit = 0; bit < 8; bit++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
        }
    }

    return crc;
}

/* =========================================================
   NVS ROUTE STORAGE
   ========================================================= */

static void save_route(void)
{
    nvs_handle_t handle;

    ESP_ERROR_CHECK(
        nvs_open("secondsight", NVS_READWRITE, &handle)
    );

    esp_err_t err = nvs_set_blob(
        handle,
        "route",
        &route,
        sizeof(route)
    );

    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    nvs_close(handle);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Route saved: %lu waypoints",
                 (unsigned long)route.count);
    } else {
        ESP_LOGE(TAG, "Could not save route: %s",
                 esp_err_to_name(err));
    }
}

static void load_route(void)
{
    nvs_handle_t handle;

    esp_err_t err = nvs_open(
        "secondsight",
        NVS_READONLY,
        &handle
    );

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "No saved route found");
        memset(&route, 0, sizeof(route));
        return;
    }

    size_t required_size = sizeof(route);

    err = nvs_get_blob(
        handle,
        "route",
        &route,
        &required_size
    );

    nvs_close(handle);

    if (err != ESP_OK ||
        required_size != sizeof(route) ||
        route.count > MAX_WAYPOINTS) {

        ESP_LOGW(TAG, "Saved route invalid; starting empty");
        memset(&route, 0, sizeof(route));
        return;
    }

    ESP_LOGI(TAG, "Loaded %lu waypoints",
             (unsigned long)route.count);
}

static void clear_route(void)
{
    memset(&route, 0, sizeof(route));

    current_waypoint = 0;
    recording = false;
    navigating = false;

    save_route();

    ESP_LOGW(TAG, "Route cleared");
}

/* =========================================================
   GPS
   ========================================================= */

static double nmea_coordinate_to_decimal(
    const char *value,
    const char *hemisphere)
{
    if (!value || !hemisphere || value[0] == '\0') {
        return 0.0;
    }

    double raw = atof(value);
    int degrees = (int)(raw / 100.0);
    double minutes = raw - (degrees * 100.0);

    double decimal = degrees + minutes / 60.0;

    if (hemisphere[0] == 'S' || hemisphere[0] == 'W') {
        decimal = -decimal;
    }

    return decimal;
}

/*
   Split a comma-separated NMEA sentence while preserving
   empty fields. The input buffer is modified.
*/
static int split_nmea_fields(char *line, char *fields[], int max_fields)
{
    int count = 0;

    if (max_fields <= 0) {
        return 0;
    }

    fields[count++] = line;

    for (char *p = line; *p && count < max_fields; p++) {
        if (*p == ',') {
            *p = '\0';
            fields[count++] = p + 1;
        } else if (*p == '*') {
            *p = '\0';
            break;
        }
    }

    return count;
}

static void parse_gps_sentence(char *line)
{
    if (strncmp(line, "$GPRMC", 6) != 0 &&
        strncmp(line, "$GNRMC", 6) != 0) {
        return;
    }

    char *fields[20] = {0};

    int count = split_nmea_fields(
        line,
        fields,
        20
    );

    if (count < 9) {
        return;
    }

    /* RMC field 2: A = valid, V = invalid */
    if (fields[2][0] != 'A') {
        gps_valid = false;
        return;
    }

    double latitude = nmea_coordinate_to_decimal(
        fields[3],
        fields[4]
    );

    double longitude = nmea_coordinate_to_decimal(
        fields[5],
        fields[6]
    );

    double speed_knots = atof(fields[7]);
    double course = atof(fields[8]);

    gps_latitude = latitude;
    gps_longitude = longitude;

    gps_speed = speed_knots * 0.514444;
    gps_course = course;

    gps_valid = true;
    gps_last_update_us = esp_timer_get_time();
}

static void gps_task(void *arg)
{
    uint8_t buffer[128];

    while (1) {
        int length = uart_read_bytes(
            GPS_UART,
            buffer,
            sizeof(buffer),
            pdMS_TO_TICKS(100)
        );

        for (int i = 0; i < length; i++) {
            char c = (char)buffer[i];

            if (c == '\n') {
                gps_line[gps_line_length] = '\0';

                if (gps_line_length > 6) {
                    parse_gps_sentence(gps_line);
                }

                gps_line_length = 0;
            } else if (c != '\r') {
                if (gps_line_length < sizeof(gps_line) - 1) {
                    gps_line[gps_line_length++] = c;
                } else {
                    gps_line_length = 0;
                }
            }
        }

        if (gps_last_update_us > 0) {
            int64_t age =
                (esp_timer_get_time() - gps_last_update_us) / 1000;

            if (age > GPS_TIMEOUT_MS) {
                gps_valid = false;
            }
        }
    }
}

/* =========================================================
   MPU6050
   ========================================================= */

static esp_err_t mpu_write_register(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};

    return i2c_master_transmit(
        mpu_device,
        data,
        sizeof(data),
        100
    );
}

static esp_err_t mpu_read_registers(
    uint8_t reg,
    uint8_t *data,
    size_t length)
{
    return i2c_master_transmit_receive(
        mpu_device,
        &reg,
        1,
        data,
        length,
        100
    );
}

static void mpu_init(void)
{
    ESP_ERROR_CHECK(mpu_write_register(0x6B, 0x00)); // Wake up
    ESP_ERROR_CHECK(mpu_write_register(0x1B, 0x00)); // Gyro ±250°/s
    ESP_ERROR_CHECK(mpu_write_register(0x1C, 0x00)); // Accel ±2g

    ESP_LOGI(TAG, "MPU6050 initialised");
}

static void mpu_task(void *arg)
{
    uint8_t data[6];

    while (1) {
        if (mpu_read_registers(0x43, data, 6) == ESP_OK) {
            int16_t gz_raw = (int16_t)(
                (data[4] << 8) | data[5]
            );

            /*
               MPU6050 ±250 degrees/second:
               sensitivity = 131 LSB per degree/second.
            */
            gyro_z = (float)gz_raw / 131.0f;
        } else {
            ESP_LOGW(TAG, "MPU6050 read failed");
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* =========================================================
   BUTTON MATRIX
   ========================================================= */

static bool button_pressed[ROW_COUNT * COL_COUNT];
static int64_t button_change_time[ROW_COUNT * COL_COUNT];

static void buttons_init(void)
{
    gpio_config_t row_config = {
        .pin_bit_mask =
            (1ULL << row_pins[0]) |
            (1ULL << row_pins[1]) |
            (1ULL << row_pins[2]),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&row_config));

    gpio_config_t col_config = {
        .pin_bit_mask =
            (1ULL << col_pins[0]) |
            (1ULL << col_pins[1]),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&col_config));

    for (int i = 0; i < ROW_COUNT; i++) {
        gpio_set_level(row_pins[i], 1);
    }
}

static void handle_button(int button)
{
    ESP_LOGI(TAG, "Button %d pressed", button);

    switch (button) {
        case 0:
            /* Record toggle */
            if (!recording) {
                navigating = false;
                recording = true;
                memset(&route, 0, sizeof(route));

                ESP_LOGI(TAG, "Route recording started");
            } else {
                recording = false;
                save_route();

                ESP_LOGI(TAG, "Route recording stopped");
            }
            break;

        case 1:
            /* Navigation toggle */
            if (!navigating) {
                if (route.count == 0) {
                    ESP_LOGW(TAG, "No saved route");
                    break;
                }

                recording = false;
                navigating = true;
                current_waypoint = 0;

                ESP_LOGI(TAG, "Navigation started");
            } else {
                navigating = false;
                ESP_LOGI(TAG, "Navigation stopped");
            }
            break;

        case 2:
            /* Skip to next waypoint */
            if (navigating &&
                current_waypoint + 1 < route.count) {
                current_waypoint++;
                ESP_LOGI(TAG, "Waypoint advanced");
            }
            break;

        case 4:
            /* Clear route */
            clear_route();
            break;

        default:
            break;
    }
}

static void button_task(void *arg)
{
    buttons_init();

    while (1) {
        int64_t now = esp_timer_get_time() / 1000;

        for (int row = 0; row < ROW_COUNT; row++) {
            for (int r = 0; r < ROW_COUNT; r++) {
                gpio_set_level(row_pins[r], r == row ? 0 : 1);
            }

            vTaskDelay(pdMS_TO_TICKS(1));

            for (int col = 0; col < COL_COUNT; col++) {
                int index = row * COL_COUNT + col;

                bool pressed =
                    gpio_get_level(col_pins[col]) == 0;

                if (pressed != button_pressed[index]) {
                    if (now - button_change_time[index] >= 30) {
                        button_pressed[index] = pressed;
                        button_change_time[index] = now;

                        if (pressed) {
                            handle_button(index);
                        }
                    }
                } else {
                    button_change_time[index] = now;
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* =========================================================
   ROUTE RECORDING
   ========================================================= */

static void route_record_task(void *arg)
{
    while (1) {
        if (recording && gps_valid) {
            if (route.count == 0) {
                route.points[0].latitude = gps_latitude;
                route.points[0].longitude = gps_longitude;
                route.count = 1;

                ESP_LOGI(TAG, "First waypoint recorded");
            } else if (route.count < MAX_WAYPOINTS) {
                waypoint_t *last =
                    &route.points[route.count - 1];

                double distance = distance_between(
                    last->latitude,
                    last->longitude,
                    gps_latitude,
                    gps_longitude
                );

                if (distance >= RECORD_INTERVAL_M) {
                    route.points[route.count].latitude =
                        gps_latitude;

                    route.points[route.count].longitude =
                        gps_longitude;

                    route.count++;

                    ESP_LOGI(
                        TAG,
                        "Waypoint %lu recorded",
                        (unsigned long)route.count
                    );
                }
            } else {
                recording = false;
                save_route();

                ESP_LOGW(TAG, "Maximum route size reached");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* =========================================================
   SHRike UART PROTOCOL
   ========================================================= */

static void shrike_send_navigation(
    uint8_t mode,
    uint8_t direction,
    uint16_t distance_m,
    int16_t turn_angle,
    uint8_t waypoint,
    uint8_t gps_status,
    uint8_t flags)
{
    uint8_t packet[NAV_PACKET_SIZE] = {0};

    packet[0] = NAV_SYNC;
    packet[1] = PROTOCOL_VERSION;
    packet[2] = packet_sequence++;
    packet[3] = mode;
    packet[4] = direction;

    packet[5] = distance_m & 0xFF;
    packet[6] = (distance_m >> 8) & 0xFF;

    packet[7] = turn_angle & 0xFF;
    packet[8] = (turn_angle >> 8) & 0xFF;

    packet[9] = waypoint;
    packet[10] = gps_status;
    packet[11] = flags;

    packet[12] = crc8(&packet[1], 11);

    uart_write_bytes(
        SHRike_UART,
        packet,
        sizeof(packet)
    );
}

static uint8_t shrike_rx_buffer[64];
static size_t shrike_rx_length = 0;

static void parse_shrike_status(void)
{
    while (shrike_rx_length >= SHRike_PACKET_SIZE) {
        if (shrike_rx_buffer[0] != SHRike_SYNC) {
            memmove(
                shrike_rx_buffer,
                shrike_rx_buffer + 1,
                --shrike_rx_length
            );
            continue;
        }

        uint8_t expected_crc =
            crc8(&shrike_rx_buffer[1], 6);

        if (expected_crc != shrike_rx_buffer[7]) {
            memmove(
                shrike_rx_buffer,
                shrike_rx_buffer + 1,
                --shrike_rx_length
            );
            continue;
        }

        if (shrike_rx_buffer[1] == PROTOCOL_VERSION) {
            shrike_front_state = shrike_rx_buffer[3];
            shrike_foot_state = shrike_rx_buffer[4];
            shrike_sensor_status = shrike_rx_buffer[5];

            shrike_connected = true;
            shrike_last_update_us = esp_timer_get_time();
        }

        shrike_rx_length -= SHRike_PACKET_SIZE;

        memmove(
            shrike_rx_buffer,
            shrike_rx_buffer + SHRike_PACKET_SIZE,
            shrike_rx_length
        );
    }
}

static void shrike_rx_task(void *arg)
{
    uint8_t incoming[32];

    while (1) {
        int length = uart_read_bytes(
            SHRike_UART,
            incoming,
            sizeof(incoming),
            pdMS_TO_TICKS(50)
        );

        if (length > 0) {
            for (int i = 0; i < length; i++) {
                if (shrike_rx_length < sizeof(shrike_rx_buffer)) {
                    shrike_rx_buffer[shrike_rx_length++] =
                        incoming[i];
                } else {
                    shrike_rx_length = 0;
                }
            }

            parse_shrike_status();
        }

        if (shrike_last_update_us > 0) {
            int64_t age =
                (esp_timer_get_time() -
                 shrike_last_update_us) / 1000;

            if (age > SHRike_TIMEOUT_MS) {
                shrike_connected = false;
            }
        }
    }
}

/* =========================================================
   NAVIGATION
   ========================================================= */

static void navigation_task(void *arg)
{
    while (1) {
        uint8_t mode = MODE_IDLE;
        uint8_t direction = DIR_NONE;

        uint16_t distance_m = 0;
        int16_t turn_angle = 0;
        uint8_t waypoint = 0;

        uint8_t gps_status = gps_valid ? 1 : 0;
        uint8_t flags = 0;

        if (recording) {
            mode = MODE_RECORDING;
        }

        if (navigating) {
            mode = MODE_NAVIGATING;

            if (!gps_valid) {
                direction = DIR_GPS_LOST;
                flags |= FLAG_WARNING;
            } else if (route.count == 0 ||
                       current_waypoint >= route.count) {
                direction = DIR_ARRIVED;
                flags |= FLAG_ARRIVAL;
                navigating = false;
            } else {
                waypoint_t target =
                    route.points[current_waypoint];

                double distance = distance_between(
                    gps_latitude,
                    gps_longitude,
                    target.latitude,
                    target.longitude
                );

                if (distance <= ARRIVAL_DISTANCE_M) {
                    if (current_waypoint + 1 < route.count) {
                        current_waypoint++;
                        target = route.points[current_waypoint];

                        distance = distance_between(
                            gps_latitude,
                            gps_longitude,
                            target.latitude,
                            target.longitude
                        );
                    } else {
                        direction = DIR_ARRIVED;
                        flags |= FLAG_ARRIVAL;
                        navigating = false;
                    }
                }

                if (navigating) {
                    if (distance > 65535.0) {
                        distance_m = 65535;
                    } else {
                        distance_m = (uint16_t)distance;
                    }

                    waypoint = current_waypoint;

                    /*
                       GPS course is unreliable while stationary.
                       Do not invent a compass heading.
                    */
                    if (gps_speed < GPS_MIN_SPEED_MS) {
                        direction = DIR_WAIT;
                    } else {
                        double target_bearing = bearing_between(
                            gps_latitude,
                            gps_longitude,
                            target.latitude,
                            target.longitude
                        );

                        double difference = normalize_angle(
                            target_bearing - gps_course
                        );

                        turn_angle = (int16_t)difference;

                        if (fabs(difference) <= TURN_THRESHOLD) {
                            direction = DIR_FORWARD;
                        } else if (difference > 0) {
                            direction = DIR_RIGHT;
                        } else {
                            direction = DIR_LEFT;
                        }

                        if (fabs(difference) > 150.0) {
                            direction = DIR_UTURN;
                        }
                    }
                }
            }
        }

        /*
           The Shrike handles obstacle priority locally.
           This warning flag reports a disconnected Shrike;
           it does not replace local obstacle detection.
        */
        if (!shrike_connected) {
            flags |= FLAG_WARNING;
        }

        shrike_send_navigation(
            mode,
            direction,
            distance_m,
            turn_angle,
            waypoint,
            gps_status,
            flags
        );

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* =========================================================
   INITIALISATION
   ========================================================= */

static void gps_init(void)
{
    uart_config_t config = {
        .baud_rate = GPS_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    ESP_ERROR_CHECK(
        uart_driver_install(GPS_UART, 2048, 0, 0, NULL, 0)
    );

    ESP_ERROR_CHECK(uart_param_config(GPS_UART, &config));

    ESP_ERROR_CHECK(
        uart_set_pin(
            GPS_UART,
            GPS_TX_PIN,
            GPS_RX_PIN,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE
        )
    );
}

static void shrike_uart_init(void)
{
    uart_config_t config = {
        .baud_rate = SHRike_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    ESP_ERROR_CHECK(
        uart_driver_install(
            SHRike_UART,
            2048,
            2048,
            0,
            NULL,
            0
        )
    );

    ESP_ERROR_CHECK(uart_param_config(SHRike_UART, &config));

    ESP_ERROR_CHECK(
        uart_set_pin(
            SHRike_UART,
            SHRike_TX_PIN,
            SHRike_RX_PIN,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE
        )
    );
}

static void mpu_i2c_init(void)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_PIN,
        .scl_io_num = I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags.enable_internal_pullup = true
    };

    ESP_ERROR_CHECK(
        i2c_new_master_bus(&bus_config, &i2c_bus)
    );

    i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDRESS,
        .scl_speed_hz = 100000
    };

    ESP_ERROR_CHECK(
        i2c_master_bus_add_device(
            i2c_bus,
            &device_config,
            &mpu_device
        )
    );

    mpu_init();
}

/* =========================================================
   MAIN
   ========================================================= */

void app_main(void)
{
    ESP_LOGI(TAG, "Starting SecondSight navigation processor");

    /* Initialise NVS */
    esp_err_t nvs_err = nvs_flash_init();

    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }

    ESP_ERROR_CHECK(nvs_err);

    load_route();

    /* Initialise hardware */
    gps_init();
    shrike_uart_init();
    mpu_i2c_init();
    buttons_init();

    ESP_LOGI(TAG, "Hardware initialised");

    /* Start tasks */
    xTaskCreate(gps_task, "gps_task", 4096, NULL, 5, NULL);
    xTaskCreate(mpu_task, "mpu_task", 3072, NULL, 4, NULL);
    xTaskCreate(button_task, "button_task", 3072, NULL, 4, NULL);
    xTaskCreate(route_record_task, "route_record_task", 3072, NULL, 3, NULL);
    xTaskCreate(shrike_rx_task, "shrike_rx_task", 3072, NULL, 5, NULL);
    xTaskCreate(navigation_task, "navigation_task", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "SecondSight is running");
}

