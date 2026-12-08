// ============================ Librerias =========================== //
#include "BMI160.hpp"

// ==================== Definicion de funciones ===================== //
void BMI160_t::init(config_s config)
{
// 1. Configuracion e inicializacion del bus SPI
    spi_bus_config_t bus_cfg =
    {
        .mosi_io_num = config.MOSI_pin,     // Master Output Slave Input
        .miso_io_num = config.MISO_pin,     // Mastes Input Slave Output
        .sclk_io_num = config.SCLK_pin,     // Source Clock
        .quadwp_io_num = -1,                // No se utiliza para SPI estandar
        .quadhd_io_num = -1,                // No se utiliza para SPI estandar
        .max_transfer_sz = 4094             // Tamaño maximo de transferencia en bytes
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_cfg, 0));

// 2. Configuracion del dispositivo SPI
    spi_device_interface_config_t dev_cfg = 
    {
        .mode = 0,                          // Modo SPI 0 (CPOL=0, CPHA=0)
        .clock_speed_hz = 10000000,         // Reloj a 10 MHz
        .spics_io_num = config.CS_pin,      // Pin para Chip Select
        .queue_size = 7,                    // Tamaño de la cola de transacciones (7 bits)
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev_cfg, &spi_handle));

// 3. Configuramos el IMU
    write_SPI(CMD, 0xB6);
    vTaskDelay(pdMS_TO_TICKS(120));

// Emitimos una lectura ficticia para forzar al dispositivo a entrar en modo de comunicación SPI.
    uint8_t dummy;
    read_SPI(0x7F, &dummy, 1);    
    vTaskDelay(pdMS_TO_TICKS(1));         // Espera para que el sensor se estabilize

// Configuramos el acelerometro en modo de energia normal
    write_SPI(CMD, 0b00010001);
    vTaskDelay(pdMS_TO_TICKS(10));          // Espera para que el sensor se estabilize

// Configuramos el giroscopio en modo de energia normal
    write_SPI(CMD, 0b00010101);
    vTaskDelay(pdMS_TO_TICKS(85));         // Espera para que el sensor se estabilize

// Configuramos el acelerometro -> 100 Hz con filtro en modo normal (40 Hz)
    // write_SPI(ACC_CONF, 0b00101010);
    write_SPI(ACC_CONF, 0b00101001);
    vTaskDelay(pdMS_TO_TICKS(10));         // Espera para que el sensor se estabilize

// Configuramos el giroscopio -> 100 Hz con  filtro en modo normal (40 Hz)
    // write_SPI(GYR_CONF, 0b00101010);
    write_SPI(GYR_CONF, 0b00101001);
    vTaskDelay(pdMS_TO_TICKS(10));         // Espera para que el sensor se estabilize

// Configuramos el rango del acelerómetro a ±2g
    write_SPI(ACC_RANGE, 0b00000011);
    vTaskDelay(pdMS_TO_TICKS(10));

// Configurar rango del giroscopio a ±250 dps (PENDIENTE VER SI BAJAR A 125)
    write_SPI(GYR_RANGE, 0b00000011);
    vTaskDelay(pdMS_TO_TICKS(10));

    ESP_LOGI(TAG, "MISO: %d | MOSI: %d | CS: %d, SCLK: %d", config.MISO_pin, config.MOSI_pin, config.CS_pin, config.SCLK_pin);
}

void BMI160_t::get_data()
{
    uint8_t buff[6];        // Buffer para leer datos del MPU6050
    
// 1. Leemos los valores del la memoria del BMI160
    read_SPI(GYR_DATA, buff, 6);

    giros.x = (int16_t) ((buff[1] << 8) | buff[0]); 
    giros.y = (int16_t) ((buff[3] << 8) | buff[2]);
    giros.z = (int16_t) ((buff[5] << 8) | buff[4]);
    
    read_SPI(ACC_DATA, buff, 6);

    accel.x = (int16_t) ((buff[1] << 8) | buff[0]);
    accel.y = (int16_t) ((buff[3] << 8) | buff[2]);
    accel.z = (int16_t) ((buff[5] << 8) | buff[4]);
}

void BMI160_t::write_SPI(uint8_t reg_addr, uint8_t data)
{
    spi_transaction_t t;
    uint8_t tx_data[2] = { (uint8_t) (reg_addr & 0x7F), data};

    memset(&t, 0, sizeof(t));
    t.length = 16;                  // 2 bytes * 8 bits
    t.tx_buffer = tx_data;

    spi_device_polling_transmit(spi_handle, &t);
}

void BMI160_t::read_SPI(uint8_t reg_addr, uint8_t *buff, int len)
{
    if (len <= 0)
        return;

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));

// 1. Crear buffers temporales en el stack.
    //    Necesitamos espacio para el byte de la dirección (TX)
    //    y para el byte basura + los datos (RX).
    uint8_t tx_data[len + 1];
    uint8_t rx_data[len + 1];

// 2. El primer byte a enviar es la dirección con el bit de lectura.
    tx_data[0] = reg_addr | 0x80;

// 3. La longitud TOTAL de la transacción es 1 byte (dirección) + len bytes (datos).
    t.length = (len + 1) * 8;

// 4. Apuntar a nuestros buffers temporales.
    t.tx_buffer = tx_data;
    t.rx_buffer = rx_data;

    ESP_ERROR_CHECK(spi_device_transmit(spi_handle, &t));

// 5. Copiar solo los datos válidos al buffer del usuario
    memcpy(buff, &rx_data[1], len);
}

void BMI160_t::read_CID()
{
    //*/
    uint8_t id;
    read_SPI(0x00, &id, 1);

    ESP_LOGI("DIAGNOSTICO", "El valor del CHIP_ID es: 0x%X", id);

    // 4. Comprueba si el valor es el correcto
    if (id == 0xD1) {
        ESP_LOGI("DIAGNOSTICO", "¡ÉXITO! La comunicación SPI funciona.");
    } else {
        ESP_LOGE("DIAGNOSTICO", "¡FALLO! Revisa el cableado. Se esperaba 0xD1.");
    }
    //*/

    /*
    // --- CÓDIGO PARA LEER EL REGISTRO DE ERRORES ---

    // 1. Variable para guardar el resultado
    uint8_t error_status = 0;

    // 2. Llama a tu función para leer 1 byte del registro 0x02
    read_SPI(0x02, &error_status, 1);

    // 3. Imprime el resultado
    ESP_LOGI("DIAGNOSTICO", "Valor del registro de error (ERR_REG): 0x%X", error_status);

    // 4. Interpreta el resultado
    if (error_status == 0) {
        ESP_LOGI("DIAGNOSTICO", "El sensor no reporta ningún error interno.");
    } else {
        ESP_LOGE("DIAGNOSTICO", "¡El sensor ha reportado un error! Código: 0x%X", error_status);
    }
    */
}