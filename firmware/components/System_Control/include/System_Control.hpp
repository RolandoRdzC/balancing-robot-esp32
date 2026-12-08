#ifndef CTRL_SYST_H
#define CTRL_SYST_H

// ============================ Librerias =========================== //
#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "math.h"

// =========================== Estructuras ========================== //
struct System_Config_s          // Sistema a controlar
{
    struct Encoder_s
    {
        float PPR;      // Pulsos por revolucion
        float NR;       // Relacion de transmision
    } Encoder;

    struct DC_motor_s
    {
        float Ra;           // Resistencia de bobinas [Ohms]
        float k_m;          // Constante de torque-corriente [Nm/A]
    } DC_motor;

    struct Geometry_s
    {
        float R;        // Radio de la rueda [m]
        float b;        // Distancia entre ruedas [m]
    } Geometry;

    struct Max_Values_s
    {
        float tau;              // Torque máximo por rueda [Nm]
        float alpha;            // Ángulo máximo de inclinación [rad]
        float omega;            // Velocidad angular máxima [rad/s]
        uint32_t duty_Cicle;    // Valor maximo del Duty Cicle del PWM
        float uN;               // Voltaje nominal máximo [V]
        float u;                // Voltaje máximo [V]
    } Max_Values;
};

// ====================== Prototipos de clase ======================= //
class SF_Controller_t
{
private:    // CONSTANTES
    inline static const char *TAG = "Control_System";

    static constexpr float pi = 3.141593;       // Valor de PI
    static constexpr float pi_2 = 1.570796;     // Valor de PI/2
    
// Factores de conversion
    static constexpr float deg_2_rad = 0.0174533;
    static constexpr float rad_2_deg = 57.29578;
    static constexpr float accel_div_factor = 16384.0;
    static constexpr float gyro_div_factor = 131.0;
    static constexpr float accel_factor = 0.0000610352;
    static constexpr float gyro_factor = 0.0076336;
 
    static constexpr float c1 = 0.995; //0.993
    static constexpr float c2 = 1.0 - c1;

    static constexpr float calpha  = 0.0;   // Compensación del ángulo del IMU [rad]
    
public:     // ESTRUCTURAS    
    struct Config_s
    {
        float Ts;           // Tiempo de muestreo [s]
        
        struct Gains_s
        {
            float k1, k2, k3, k4;
            float kp, kv;
        } Gains;

        struct References_s
        {
            float V_d;      // Velocidad traslacional deseada [m/s]
            float theta_d;  // Angulo theta deseado
        } References;
    };

    struct Inputs_s
    {
        // MPU6050
        int aX;         // Aceleracion en X [m/s^2]
        int gY;         // Velocidad angular en Y [°/s]
        // TCRT5000
        int sL;         // ADC de seguidor de linea izquierdo [8 bits]
        int sR;         // ADC de seguidor de linea izquierdo [8 bits]
        // Encoder
        int posL;       // Cuenta de enconder de posicion de motor
        int posR;       // Cuenta de enconder de posicion de motor
    };

    struct Outputs_s
    {
        struct Motor_movement_s         // Salida del compensador para el movimiento de los motores
        {
            uint32_t dutyCicle; // Valor del duty cicle para rueda izquierda
            bool direction;     // Direccion de giro de la rueda
        } movL, movR;

        struct Monitor_Data_s           // Variables del compensador para monitoreo
        {
            float vd;        // Velocidad traslacional deseada [m/s]
            float v;         // Velocidad traslacional [m/s]
            float theta;     // Angulo theta [rad]
            float alpha;     // Angulo alpha [rad]
            float omegaL;    // Velocidad angular llanta izquierda [rad/s]
            float uL;        // Voltaje de salida llanta izquierda [V]
            float omegaR;    // Velocidad angular llanta izquierda [rad/s]
            float uR;        // Voltaje de salida llanta izquierda [V]
        } monit_Data;
    };

public:     // CAMPOS
    SemaphoreHandle_t Semaphore_Tmr_Off;                      // Semaforo para indicar que se elimino el controlador
private:
// Conguracion del sistema de control
    inline static System_Config_s Syst;     // Estatica para mantenerla en todos los controladores
    Config_s Config;
    
// Variables para timer de ciclo de control
    esp_timer_handle_t Tmr_handle;
    inline static esp_timer_cb_t Tmr_handle_func;   // Estatica para mantenerla en todos los controladores

// Variables de control
    float angulox_1 = 0.0;      // Valor anterior de angulo x_1
    float alpha_1 = 0.0;        // Valor anterior de alpha
    float intvtil = 0.0;        // Integral de v tilde

public:     // METODOS
    static void init(System_Config_s System_Config, esp_timer_cb_t Tmr_handle_func);    // Inicializa los controladores
    SF_Controller_t(Config_s cfg);              // Constructor
    Outputs_s Loop(Inputs_s Inputs);            // Ciclo de control
    ~SF_Controller_t();                         // Destructor
};
#endif
