#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"

// RS485 UART and Modbus parameters
#define UART_NUM             UART_NUM_1       // UART port number for RS485
#define TXD_PIN              GPIO_NUM_15      // GPIO number for TX pin
#define RXD_PIN              GPIO_NUM_16      // GPIO number for RX pin
#define RTS_PIN              GPIO_NUM_18      // GPIO for RTS pin (controls DE/RE)
#define BAUD_RATE            9600             // Baud rate
#define UART_BUF_SIZE        1024             // Buffer size for UART
const int uart_buffer_size = (1024 * 2);

// Modbus function codes
#define SENSOR_ADDRESS          0x01          
#define MODBUS_FUNC_READ_REG    0x03
#define MODBUS_FUNC_WRITE_REG   0x10

// #define SENSOR_ADDRESS       3                // Modbus address of the XY-MD02 sensor
#define TEMP_HUMIDITY_REG    0x0000           // Register address for humidity and temperature

static const char *TAG = "RS485_MODBUS";

// Initialize UART for RS485
void uart_init() {
    uart_config_t uart_config = {
        .baud_rate = BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };

    /*Configure UART parameters*/ 
    ESP_ERROR_CHECK(uart_param_config(UART_NUM, &uart_config));
    // uart_param_config(UART_NUM, &uart_config);

    /*Set Communication Pins*/
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM, TXD_PIN, RXD_PIN, RTS_PIN, UART_PIN_NO_CHANGE));
    // uart_set_pin(UART_NUM, TXD_PIN, RXD_PIN, RTS_PIN, UART_PIN_NO_CHANGE);

    /*Allocate the required internal resources for the UART driver*/
    // Setup UART buffered IO with event queue
    // const int uart_buffer_size = (1024 * 2);
    QueueHandle_t uart_queue;
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM, UART_BUF_SIZE, UART_BUF_SIZE, 10, &uart_queue, 0));
    // uart_driver_install(UART_NUM, UART_BUF_SIZE, UART_BUF_SIZE, 0, NULL, 0);

    // Enable RS485 half duplex mode
    ESP_ERROR_CHECK(uart_set_mode(UART_NUM, UART_MODE_RS485_HALF_DUPLEX));
    // uart_set_mode(UART_NUM, UART_MODE_RS485_HALF_DUPLEX);
}

// Function to calculate Modbus CRC16
uint16_t modbus_crc16(uint8_t *data, uint16_t length) {
    uint16_t crc = 0xFFFF;
    for (int pos = 0; pos < length; pos++) {
        crc ^= (uint16_t)data[pos];
        for (int i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

// Function to send Modbus request
void modbus_send_request(uint8_t function_code, uint16_t start_address, uint16_t quantity) {
    uint8_t request[8];
    request[0] = SENSOR_ADDRESS;                     // Sensor Modbus address
    request[1] = function_code;                      // Function code (Read Holding Registers)
    request[2] = (start_address >> 8) & 0xFF;        // Start address high byte
    request[3] = start_address & 0xFF;               // Start address low byte
    request[4] = (quantity >> 8) & 0xFF;             // Quantity of registers high byte
    request[5] = quantity & 0xFF;                    // Quantity of registers low byte

    // Calculate CRC
    uint16_t crc = modbus_crc16(request, 6);
    request[6] = crc & 0xFF;                         // CRC low byte
    request[7] = (crc >> 8) & 0xFF;                  // CRC high byte

    // Send the Modbus request over UART
    uart_flush(UART_NUM);  // Clear UART buffer before sending
    uart_write_bytes(UART_NUM, (const char *)request, 8);
    ESP_LOGI(TAG, "Sent request to sensor");
}

// Task to read data from sensor
void modbus_read_task(void *arg) {
    while (1) {
        // Send request to read temperature and humidity registers
        modbus_send_request(MODBUS_FUNC_READ_REG, TEMP_HUMIDITY_REG, 2);

        // Wait for sensor response
        uint8_t response[256];
        int len = uart_read_bytes(UART_NUM, response, sizeof(response), pdMS_TO_TICKS(1500));

        if (len > 0) {
            ESP_LOGI(TAG, "Received %d bytes from sensor", len);

            // Log each byte in the response array
            ESP_LOGI(TAG, "Full Response Data:");
            for (int i = 0; i < len; i++) {
                ESP_LOGI(TAG, "Byte %d: 0x%02X", i, response[i]);
            }

            // Verify the CRC
            uint16_t crc_received = (response[len - 1] << 8) | response[len - 2];
            uint16_t crc_calculated = modbus_crc16(response, len - 2);
            if (crc_received == crc_calculated) {
                // Parse response to extract temperature and humidity without any modification
                int humidity = (response[3] << 8) | response[4];
                int temperature = (response[5] << 8) | response[6];

                ESP_LOGI(TAG, "Temperature: %.1f °C, Humidity: %.1f %%", temperature / 10.0, humidity / 10.0);
            } else {
                ESP_LOGE(TAG, "CRC error in response");
            }
        } else {
            ESP_LOGE(TAG, "No response from sensor");
        }

        vTaskDelay(pdMS_TO_TICKS(4000)); // Delay for a while before the next read
    }
}

// Main application
void app_main() {
    uart_init();
    xTaskCreate(modbus_read_task, "modbus_read_task", 4096, NULL, 10, NULL);
}
