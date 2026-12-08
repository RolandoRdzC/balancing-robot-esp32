#ifndef BMI160_H
#define BMI160_H

// ============================ Librerias =========================== //
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "string.h"

#include "driver/spi_master.h"
#include "driver/gpio.h"

// ====================== Prototipos de Clases ====================== //
class BMI160_t
{
private:    // CONSTANTES
    inline static const char *TAG = "BMI160";   // Etiqueta para el registro de logs

// Direcciones de registros del IMU
    inline static const uint8_t CMD         = 0x7E;
    inline static const uint8_t ACC_CONF    = 0x40;
    inline static const uint8_t ACC_RANGE   = 0x41;
    
    inline static const uint8_t GYR_CONF    = 0x42;
    inline static const uint8_t GYR_RANGE   = 0x43;

    inline static const uint8_t ACC_DATA    = 0X12;
    inline static const uint8_t GYR_DATA    = 0X0C;

public:     // ESTRUCTURAS
    struct config_s
    {
        gpio_num_t MOSI_pin;
        gpio_num_t MISO_pin;
        gpio_num_t SCLK_pin;
        gpio_num_t CS_pin;
    };

    struct measure_s
    {
        int16_t x;
        int16_t y;
        int16_t z;
    };

public:     // CAMPOS
    measure_s accel;            // Aceleracion en X, Y y Z
    measure_s giros;            // Velocidad angular en X, Y y Z

private:
    spi_device_handle_t spi_handle;

public:     // METODOS
    BMI160_t() = default;          // Constructor por defecto
    void init(config_s config);     // Inicializa el MPU6050
    void get_data();                // Lee los datos del MPU6050
    void read_CID();

private:
    void write_SPI(uint8_t reg_addr, uint8_t data);
    void read_SPI(uint8_t reg_addr, uint8_t *buff, int len);
};

#endif