#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"

// ================= Configuración ================= //
#define EX_UART_NUM     UART_NUM_0 // UART por defecto (USB)
#define UART_BAUD_RATE  115200
#define BUF_SIZE        1024

// Configuración de pines hardware
#define ADC_CHANNEL     ADC_CHANNEL_4 // GPIO5 en ESP32-S3
#define PIN_LED         GPIO_NUM_7

// Estructura Union para transformar el flotante a bytes
typedef union {
    float numero;
    uint8_t bytes[4];
} TipoValor;

// ================= Tareas ================= //

// Tarea para ENVIAR (TX) datos a Simulink (lee ADC y manda trama)
void simulink_tx_task(void *pvParameters) {
    TipoValor datoTransmision;
    
    // Muestreo determinista a 10ms (100 transmisiones por segundo)
    const TickType_t xFrequency = pdMS_TO_TICKS(10); 
    TickType_t xLastWakeTime = xTaskGetTickCount();

    // Inicialización de la unidad ADC1
    adc_oneshot_unit_handle_t adc1_handle;
    adc_oneshot_unit_init_cfg_t init_config1 = {
        .unit_id = ADC_UNIT_1,
    };
    adc_oneshot_new_unit(&init_config1, &adc1_handle);

    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12, 
    };
    adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL, &config);

    while (1) {
        int adc_raw;
        adc_oneshot_read(adc1_handle, ADC_CHANNEL, &adc_raw);

        // Convertir a flotante para Simulink
        datoTransmision.numero = (float)adc_raw;

        // Preparar la trama: Cabecera 'V' + 4 bytes + Fin '\n'
        uint8_t tx_buffer[6];
        tx_buffer[0] = 'V';
        memcpy(&tx_buffer[1], datoTransmision.bytes, 4);
        tx_buffer[5] = '\n';
        
        // Enviar por puerto serial
        uart_write_bytes(EX_UART_NUM, (const char*)tx_buffer, 6);

        // Bloquear tarea hasta que se cumplan los ms definidos
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

// Tarea para RECIBIR (RX) datos de Simulink (pulso para LED)
void simulink_rx_task(void *pvParameters) {
    TipoValor datoRecepcion;
    uint8_t rx_buffer[4];

    while (1) {
        // Leemos 4 bytes (Tipo de dato Single en Simulink equivale a un float en C)
        int bytes_leidos = uart_read_bytes(EX_UART_NUM, rx_buffer, 4, pdMS_TO_TICKS(100));
        
        if (bytes_leidos == 4) {
            memcpy(datoRecepcion.bytes, rx_buffer, 4);
            
            // Umbral en 0.5f para detectar el "Pulso" de Simulink (Ej: 1.0f significa encendido)
            if (datoRecepcion.numero > 0.5f) {
                gpio_set_level(PIN_LED, 1);
            } else {
                gpio_set_level(PIN_LED, 0);
            }
        } 
        else if (bytes_leidos > 0) {
            // Si recibimos 1, 2 o 3 bytes, significa que el Stream de Simulink se desfasó 
            // (se perdieron datos en el camino). Limpiamos todo el buffer para recuperar 
            // la alineación en la siguiente iteración.
            uart_flush_input(EX_UART_NUM);
        }
    }
}

// ================= Main ================= //
void app_main(void) {
    // 1. Inicializar la UART (Esta configuración sirve para Tx y Rx simultáneos)
    uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(EX_UART_NUM, &uart_config);
    uart_set_pin(EX_UART_NUM, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    // Configurar ambos buffers (Rx y Tx a BUF_SIZE * 2)
    uart_driver_install(EX_UART_NUM, BUF_SIZE * 2, BUF_SIZE * 2, 0, NULL, 0);

    // 2. Inicializar GPIO del LED
    gpio_config_t io_conf_led = {
        .pin_bit_mask = (1ULL << PIN_LED),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf_led);
    gpio_set_level(PIN_LED, 0); // Empieza apagado

    // 3. Crear las tareas en bucles paralelos
    // Tx (ADC -> PC) corre en paralelo a Rx (PC -> LED)
    xTaskCreatePinnedToCore(simulink_tx_task, "SimulinkTX", 4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(simulink_rx_task, "SimulinkRX", 4096, NULL, 5, NULL, 1);
}