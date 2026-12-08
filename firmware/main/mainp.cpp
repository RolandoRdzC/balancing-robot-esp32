// ============================ Librerias =========================== //
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "math.h"
#include "string.h"

// ======================================================================
// FIRMWARE DE ENTREGA: todo el perfil de la corrida 174 va DENTRO del robot.
// El programa de Dev-C++ del profe solo manda las ganancias (0xAA + 8 floats) y recibe 8 floats.
//   - Por defecto: WiFi "TIBIOS" + TCP 4545 (igual que el original).
//   - Con COMUNICACION_BT definido: Bluetooth "BALANCIN" (para probar con tuning.py y grabar todo).
// ======================================================================
#ifdef COMUNICACION_BT
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_spp_api.h"
#else
#include "AccessPoint.hpp"
#include "TCP_Server.hpp"
#endif

// Componentes fisicos de control y muestreo
#include "BMI160.hpp"
#include "DCMotor.hpp"
#include "Encoder.hpp"
#include "TCRT5000.hpp"

// =========================== Estructuras ========================== //
struct wheel_s      // Cada rueda tiene motor, encoder y sensor de linea
{
    DC_motor_t  DC_motor;    // Motor del robot
    Encoder_t   Encoder;    // Encoder del motor
    TCRT5000_t  TCRT5000;   // Sensor de linea
};

// =========================== Constantes =========================== //
    const float pi                  = 3.141593;       // Valor de PI
    const float pi_2                = 1.570796;     // Valor de PI/2

// Parametros del sistema
    const float Ts                  = 0.01;
    const float PPR                 = 12.0;
    const float NR                  = 34.0;

    const float Ra                  = 3.0;
    const float k_m                 = 0.0008;

    const float R                   = 0.0335;
    const float b                   = 0.157;

    const float tauM                = 0.3;
    const float alphaM              = 1.0;
    const float omegaM              = 16.54;       // 158 rpm // 16.54 rad/s
    const uint32_t dutyCicleM       = 3200;
    const float uN                  = 11.0;

// Factores de conversion
    const float deg_2_rad           = 0.0174533;
    const float rad_2_deg           = 57.29578;
    const float pulse_2_rad         = pi / (2.0 * PPR * NR);
    const float volts_2_dc          = dutyCicleM / uN;
    const float Rasnkm              = Ra / (NR * k_m);
    const float nkm                 = NR * k_m;
    
    const float accel_div_factor    = 16384.0;
    const float gyro_div_factor     = 131.0;
    const float accel_factor        = 0.0000610352;
    const float gyro_factor         = 0.0076336;

    // ---- Parametros ajustables desde la PC (paquete 0xAC, antes del START) ----
    // Los valores de aqui son los default si no llega el paquete 0xAC.
    // Valores FIJOS = configuracion de la corrida 174 (sintonia/ganancias_OK_174.json). Dev-C++ no los manda.
    float c1                        = 0.999;   // filtro complementario
    float c2                        = 1.0f - 0.999f;
    float calpha                    = 0.0;     // angulo del acelerometro en el punto de equilibrio [rad]
    float int_frac                  = 1.0;     // fraccion maxima del esfuerzo que puede dar la integral
    float dU_max                    = 6.0;     // tope del voltaje diferencial de direccion [V]
    float t_rampa                   = 0.0;     // (el arranque suave lo hace el perfil embebido)
    bool  init_acc                  = true;    // el filtro arranca desde el acelerometro (angulo absoluto)
    float vtil_max                  = 0.0;     // tope del error de velocidad usado por el control [m/s] (0 = sin tope)
    float int_fuga                  = 0.0;     // fuga de la integral [1/s] (0 = sin fuga)
    float dU_min                    = 2.0;     // voltaje minimo garantizado para la direccion [V] (solo en bajada)
    float umbral_dmin               = 0.05;    // dU_min solo aplica si alpha > umbral_dmin [rad]
    bool  usar_gyro                 = true;    // alphap = giroscopio
    float fv                        = 1.0;     // filtro de velocidad de ruedas: 1 = sin filtro
    float ajuste_der                = 0.05;    // la rueda derecha recibe (1 + ajuste_der) veces su voltaje (motor der ~11 % mas debil)
    float kfem_dir                  = 0.0;     // compensacion de fem en la diferencia entre ruedas, SOLO la parte lenta (curvas
                                               // sostenidas, filtro de 0.5 s): no quita el amortiguamiento de los giros rapidos

    // ---- Modos de prueba para identificar el modelo (paquete 0xAE; se apagan solos con STOP) ----
    int   modo_prueba               = 0;       // 0 normal, 1 motores con ruedas al aire, 2 pulsos en equilibrio
    float amp_prueba                = 0.0;     // modo 1: voltaje maximo [V]; modo 2: tamano del pulso [V]
    uint32_t n_ciclo                = 0;       // ciclos desde el START o desde el 0xAE
    // Modo 1: escalones de 1 s, fraccion de amp_prueba (subida, regreso a 0, bajada, regreso a 0)
    const float escalones[]         = {0.0f, 0.1f, 0.2f, 0.3f, 0.5f, 0.75f, 1.0f, 0.0f, -0.1f, -0.2f, -0.3f, -0.5f, -0.75f, -1.0f, 0.0f};
    const int   n_escalones         = sizeof(escalones) / sizeof(escalones[0]);

    const float u_reserva           = 0.5;     // voltaje que siempre se deja libre para el balance [V]
// ======================= Variables Globales ======================= //
const char *TAG = "Main";

// Variables para timer de ciclo de control
    esp_timer_handle_t Tmr_handle;
    bool is_on_route = false;

// Componentes fisicos
    wheel_s Left_Wheel, Right_Wheel;    // Rueda izquierda y derecha
    BMI160_t BMI160;                  // IMU del robot

// Parametros del controlador
    // Ganancias
        float kdi = 0.0, kpi = 0.0, kpv = 0.0, kiv = 0.0;
        float kpo = 0.0, kdo = 0.0;
    // Set points
        float v_d = 0.0;      // Velocidad traslacional deseada actual [m/s] (sube en rampa hasta vd_obj)
        float vd_obj = 0.0;   // Velocidad deseada final [m/s]
        bool  primer_ciclo = false;
        bool  primer_ciclo_dir = false;
        bool  primer_ciclo_vel = false;
        bool  primer_ciclo_vel_dir = false;
        float theta_d = 0.0;  // Angulo theta deseado

    // Variables
        float angulox_1 = 0.0;      // Valor anterior de angulo x_1
        float alpha_1 = 0.0;        // Valor anterior de alpha
        float intvtil = 0.0;        // Integral de v tilde

#ifdef COMUNICACION_BT
// Estado de la conexion Bluetooth
    static volatile uint32_t bt_handle = 0;
    static volatile bool bt_conectado = false;
    static volatile bool bt_congestionado = false;
    static uint8_t bt_rx[128];
    static int bt_rx_len = 0;
#endif

// ============================ Funciones =========================== //
void Process_Data(uint8_t *Data, int length);

// ======================================================================
// PERFIL EMBEBIDO (traduccion de hilo_perfil() de sintonia/tuning.py, configuracion de la corrida 174)
// Corre en cada ciclo de control (100 Hz). Decide la velocidad deseada por tramo de la pista, ajusta la
// integral antes de la cresta, la bajada, el fondo y el pie de la rampa (por distancia recorrida), y usa
// ganancias de direccion especiales en la subida.
// ======================================================================
namespace Perfil
{
    // --- variante: 174 (por defecto, rapida) o 167 (con -DPERFIL_167: sin empuje en el pie de la rampa, mas segura) ---
#ifdef PERFIL_167
    const bool PIE_RAMPA = false, CRESTA_DESDE_FONDO = false;    // ganancias_OK_167.json
#else
    const bool PIE_RAMPA = true,  CRESTA_DESDE_FONDO = true;     // ganancias_OK_174.json
#endif
    // --- constantes (ganancias_OK_174.json; la 167 es igual salvo las dos opciones de arriba) ---
    const float VD_RAMPA = 0.18f, T_ARR = 3.0f;
    const float TH_IN = -0.26f, TH_OUT = -0.20f, TH_BAJO = 0.05f;
    const int   N_IN = 25, N_OUT = 50;                 // 0.25 s y 0.5 s
    const float BAJA = 0.15f, SUBE = 0.14f;            // m/s^2 al cambiar la velocidad deseada
    // En la PC cada ajuste llegaba un poco tarde (revisaba cada 20 ms; medido: ~0.25 cm por ajuste) y se encadenaba vuelta a vuelta; se suma para reproducir la 174.
    const float LAT_D = 0.0025f;
    const float VD_BAJ = 0.18f, D_B = 1.05f, D_B_MAX = 2.2f, D_POST = 0.7f, D_PRE_FONDO = 3.60f + LAT_D;
    const float D_CRE = 0.30f + LAT_D, D_CRE_LEN = 0.08f, INT_CRE = -0.15f, D_FC = 2.12f + LAT_D;
    const float T_MAX = 0.6f;
    struct Tramo { float d_ini, d_len, obj, t_max; };
    const Tramo TRAMOS[3] = {                          // medidos desde el ajuste de la cresta
        {1.68f + LAT_D, 0.08f, 0.03f, 0.6f},           // antes de la bajada: frenar
        {1.95f + LAT_D, 0.07f, -0.10f, 0.6f},          // fondo: valor de plano
        {1.95f + 1.78f + LAT_D, 0.08f, -0.30f, 0.3f}}; // pie de la rampa siguiente: empuje de subida
    const float T_GUARDA = 1.0f, V_GUARDA = 0.30f, INT_GUARDA = -0.18f;
    const int   N_SAT_GUARDA = 5;
    const float KP_SUB = 0.03f / 0.04f, KV_SUB = 0.003f / 0.0023f;   // direccion en la subida (relativo a kp, kv)
    const float ILC_BIN = 0.10f;
    const int   ILC_NB = 43;
    const float MAPA[ILC_NB] = {0.190f, 0.190f, 0.160f, 0.160f, 0.240f, 0.240f, 0.240f, 0.240f, 0.240f, 0.240f, 0.220f, 0.220f, 0.220f, 0.220f, 0.220f, 0.240f, 0.240f, 0.240f, 0.240f, 0.240f, 0.240f, 0.210f, 0.210f, 0.210f, 0.240f, 0.240f, 0.240f, 0.240f, 0.240f, 0.240f, 0.200f, 0.200f, 0.200f, 0.200f, 0.200f, 0.220f, 0.240f, 0.240f, 0.240f, 0.240f, 0.240f, 0.240f, 0.130f};            // mapa de velocidades por tramo (corrida 167/174, congelado)

    enum Modo { ARRANQUE = 0, PLANO, SUBIDA, POST_CRESTA, PRE_BAJADA, BAJADA, POST_BAJADA };
    enum Evento { NINGUNO = 0, EV_SUBIDA, EV_CRESTA, EV_CANCELA, EV_BAJADA_FF, EV_FONDO_FF, EV_PIE_FF, EV_SUELTA, EV_SEGURO };

    // --- estado ---
    bool  activo = false;
    float Vd = 0.21f, kp_base = 0.0f, kv_base = 0.0f;
    int   modo = ARRANQUE, c = 0, n_sat = 0, evento = NINGUNO;
    float t = 0.0f, alpha_f = 0.0f, v_f = 0.0f, dist = 0.0f, vd_cmd = 0.0f;
    bool  af_ok = false;
    float d0 = 0.0f, d1 = 0.0f;
    bool  d_sub_ok = false;  float d_sub = 0.0f;
    int   cre_estado = 0;    float I0 = 0.0f, t_cre = 0.0f, cre_ini = 0.0f;
    bool  d_cf_ok = false;   float d_cf = 0.0f;
    int   tb_i = 0;          bool tb_I0_ok = false; float tb_I0 = 0.0f, t_tb = 0.0f;
    bool  d_fondo_ok = false; float d_fondo = 0.0f;
    float guarda_hasta = 0.0f;
    bool  ilc_ok = false;    float ilc_inicio = 0.0f;

    void reiniciar(float vd)
    {
        Vd = vd; activo = true;
        modo = ARRANQUE; c = 0; n_sat = 0; evento = NINGUNO;
        t = 0.0f; alpha_f = 0.0f; af_ok = false; v_f = 0.0f; dist = 0.0f; vd_cmd = 0.0f;
        d0 = d1 = 0.0f; d_sub_ok = false; cre_estado = 0; d_cf_ok = false; tb_i = 0; tb_I0_ok = false;
        d_fondo_ok = false; guarda_hasta = 0.0f; ilc_ok = false;
    }

    // Fija el aporte de la integral (en unidades de esfuerzo, como el 0xAD de la PC)
    void fijar(float iu) { if (fabsf(kiv) > 0.001f) intvtil = iu / kiv; }

    // Un ciclo del perfil. alpha y v_med son los mismos que se mandan por telemetria.
    void paso(float alpha, float v_med, float uL_ant, float uR_ant)
    {
        t += Ts;
        alpha_f = af_ok ? alpha_f + 0.2f * (alpha - alpha_f) : alpha; af_ok = true;
        v_f += 0.1f * (v_med - v_f);
        dist += v_med * Ts;
        n_sat = (fabsf(uL_ant) >= 10.9f && fabsf(uR_ant) >= 10.9f) ? n_sat + 1 : 0;
        float iu = kiv * intvtil;

        if (modo == ARRANQUE)
        {
            vd_cmd = fminf(Vd, Vd * t / T_ARR);
            if (t >= T_ARR) modo = PLANO;
        }
        else
        {
            // --- tramos detectados por inclinacion ---
            if (modo == PLANO || modo == POST_BAJADA)
            {
                c = (alpha_f < TH_IN) ? c + 1 : 0;
                if (c >= N_IN)
                {
                    modo = SUBIDA; c = 0; evento = EV_SUBIDA;
                    ilc_inicio = dist; ilc_ok = true;          // la rampa marca el inicio de vuelta del mapa
                    d_sub = dist; d_sub_ok = true; cre_estado = 0;
                }
            }
            if (modo == POST_BAJADA && dist - d1 >= D_POST)
                modo = PLANO;
            else if (modo == SUBIDA)
            {
                c = (alpha_f > TH_OUT) ? c + 1 : 0;
                if (c >= N_OUT) { modo = POST_CRESTA; c = 0; d0 = dist; }
            }
            else if (modo == POST_CRESTA)
            {
                bool ir_pre;
                if (d_fondo_ok && dist - d_fondo > 1.0f && dist - d_fondo < 4.5f)
                    ir_pre = (dist - d_fondo >= D_PRE_FONDO);
                else
                    ir_pre = (dist - d0 >= D_B);
                if (ir_pre && VD_BAJ < Vd) modo = PRE_BAJADA;
            }
            else if (modo == PRE_BAJADA)
            {
                if (alpha_f > TH_BAJO) { modo = BAJADA; c = 0; }
                else if (dist - d0 >= D_B_MAX) modo = PLANO;
            }
            else if (modo == BAJADA)
            {
                c = (alpha_f < 0.0f) ? c + 1 : 0;
                if (c >= N_OUT) { modo = POST_BAJADA; c = 0; d1 = dist; }
            }

            // --- cresta anticipada (desde la 2a vuelta se mide desde el fondo anterior) ---
            bool listo_cre;
            if (CRESTA_DESDE_FONDO && d_fondo_ok && dist - d_fondo > 1.0f && dist - d_fondo < 3.0f)
                listo_cre = (dist - d_fondo >= D_FC);
            else
                listo_cre = d_sub_ok && (dist - d_sub >= D_CRE);
            if (d_sub_ok && cre_estado < 2 && (cre_estado == 1 || listo_cre))
            {
                if (cre_estado == 0)
                {
                    I0 = iu; cre_estado = 1; t_cre = t; cre_ini = dist;
                    d_cf = dist; d_cf_ok = true; tb_i = 0; tb_I0_ok = false; evento = EV_CRESTA;
                    if (I0 >= INT_CRE) { cre_estado = 2; d_sub_ok = false; }
                }
                if (cre_estado == 1)
                {
                    float frac = fminf(1.0f, fmaxf((dist - cre_ini) / D_CRE_LEN, (t - t_cre) / T_MAX));
                    if (fabsf(v_f) < 0.03f && t - t_cre > 0.15f)
                    {   // se quedo sin fuerza en la rampa: regresarle el empuje y cancelar
                        fijar(I0); cre_estado = 2; d_sub_ok = false; evento = EV_CANCELA;
                    }
                    else
                    {
                        fijar(I0 + frac * (INT_CRE - I0));
                        if (frac >= 1.0f) { cre_estado = 2; d_sub_ok = false; }
                    }
                }
            }

            // --- bajada, fondo y pie de la rampa (por distancia desde la cresta) ---
            if (d_cf_ok && tb_i < (PIE_RAMPA ? 3 : 2))
            {
                const Tramo &T = TRAMOS[tb_i];
                float x = dist - d_cf;
                if (x > T.d_ini + T.d_len + 0.5f)
                    d_cf_ok = false;
                else if (x >= T.d_ini)
                {
                    if (!tb_I0_ok)
                    {
                        tb_I0 = iu; tb_I0_ok = true; t_tb = t; evento = EV_BAJADA_FF + tb_i;
                        if (tb_i == 1) { d_fondo = dist; d_fondo_ok = true; }
                    }
                    float frac = fminf(1.0f, fmaxf((x - T.d_ini) / fmaxf(T.d_len, 0.01f), (t - t_tb) / T.t_max));
                    bool soltar = false;
                    if (tb_i == 0 && fabsf(v_f) < 0.03f && t - t_tb > 0.15f)
                    {   // se atoro antes de la bajada: no frenar mas
                        frac = 1.0f; soltar = true; evento = EV_SUELTA;
                    }
                    if (!soltar) fijar(tb_I0 + frac * (T.obj - tb_I0));
                    if (frac >= 1.0f)
                    {
                        if (tb_i == 2) guarda_hasta = t + T_GUARDA;   // vigilar la entrada a la rampa
                        tb_i++; tb_I0_ok = false;
                    }
                }
            }

            // --- seguro de rampa: motores al tope y muy rapido tras el ajuste del pie ---
            if (guarda_hasta > 0.0f)
            {
                if (t < guarda_hasta)
                {
                    if (n_sat >= N_SAT_GUARDA && v_f > V_GUARDA)
                    { fijar(fmaxf(iu, INT_GUARDA)); evento = EV_SEGURO; guarda_hasta = 0.0f; }
                }
                else guarda_hasta = 0.0f;
            }

            // --- velocidad deseada: regla del tramo y mapa por posicion ---
            float regla = (modo == SUBIDA) ? VD_RAMPA :
                          ((modo == PRE_BAJADA || modo == BAJADA || modo == POST_BAJADA) ? VD_BAJ : Vd);
            float objetivo = regla;
            if (ilc_ok)
            {
                int b = (int)((dist - ilc_inicio) / ILC_BIN);
                if (b < 0) b = 0;
                if (b > ILC_NB - 1) b = ILC_NB - 1;
                float v_ilc = MAPA[b];
                if (modo == SUBIDA || modo == PRE_BAJADA || modo == BAJADA || modo == POST_CRESTA)
                    objetivo = fminf(v_ilc, regla);            // en rampa, cresta y bajada solo puede bajar
                else
                    objetivo = v_ilc;
            }
            if (vd_cmd > objetivo) vd_cmd = fmaxf(objetivo, vd_cmd - BAJA * Ts);
            else                   vd_cmd = fminf(objetivo, vd_cmd + SUBE * Ts);
        }

        vd_obj = vd_cmd;
        if (modo == SUBIDA) { kpo = kp_base * KP_SUB; kdo = kv_base * KV_SUB; }
        else                { kpo = kp_base;          kdo = kv_base; }
    }
}

static void controlLoop_Timer(void* arg)
{
//*/ Lectura de datos de sensores
    BMI160.get_data();

    Left_Wheel.TCRT5000.read_data();
    Right_Wheel.TCRT5000.read_data();
    
    Left_Wheel.Encoder.read_data();
    Right_Wheel.Encoder.read_data();

    // Definimos las entradas
        // IMU
        int aX = BMI160.accel.x;                        // Aceleracion en X [m/s^2]
        int gY = BMI160.giros.y;                        // Velocidad angular en Y [°/s]
        // TCRT5000
        int sL = Left_Wheel.TCRT5000.ADC_data >> 4;     // ADC de seguidor de linea izquierdo [8 bits]
        int sR = Right_Wheel.TCRT5000.ADC_data >> 4;    // ADC de seguidor de linea izquierdo [8 bits]
        // Encoder
        int posL = Left_Wheel.Encoder.position;         // Cuenta de enconder de posicion de motor
        int posR = Right_Wheel.Encoder.position;        // Cuenta de enconder de posicion de motor
//*/

//*/ Calculos del controlador
    // Calculo angulo theta de error de seguimiento de linea
        float theta = sR - sL;

        // Saturación del ángulo theta para mantenerlo dentro del rango [-160, 160]
        if (theta > 160)
            theta = 160;
        else if (theta < -160)
            theta = -160;
            
        theta = -0.3 * theta / 160.0;   // ?? REVISAR

        //ESP_LOGI(TAG, "theta: %.3f", theta);  // Debug del angulo theta

    // Calculo de velocidad angular de cada rueda    
        float omegaL = (float) (posL * pulse_2_rad) / Ts;       
        float omegaR = (float) (posR * pulse_2_rad) / Ts;

        if(fabs(omegaL) > 100)
            omegaL = 0;
            
        if(fabs(omegaR) > 100)
            omegaR = 0;

    // Velocidad de ruedas filtrada para el control (la telemetria sigue mandando la medida cruda)
        static float wLf = 0.0f, wRf = 0.0f;
        if (primer_ciclo_vel) { wLf = omegaL; wRf = omegaR; primer_ciclo_vel = false; }
        wLf += fv * (omegaL - wLf);
        wRf += fv * (omegaR - wRf);
        float omegaL_med = omegaL, omegaR_med = omegaR;
        omegaL = wLf; omegaR = wRf;

    // Calculo de angulo alpha
        // Escalamos los valores de MPU6050
            float Xa = -(aX) * accel_factor;         // Xa en rango de -1 a 1
            float Yg = gY * gyro_factor * deg_2_rad; // [rad/s]

        // Filtro complementario para estimar el angulo alpha a partir de la aceleracion en x y velocidad angular en y
            float accelx = Xa * pi_2;                                               // Inclinacion en rango de -pi/2 a pi/2 [rad]
            if (primer_ciclo)                       // Arranque: angulo absoluto desde el acelerometro
            {
                angulox_1 = init_acc ? accelx : 0.0f;
                alpha_1 = angulox_1 - calpha;
                primer_ciclo = false;
            }
            float angulox = c1 * (angulox_1 + Yg * Ts) + c2 * accelx;   // Ecuacion del filtro complementario
            angulox_1 = angulox;                                                    // Respaldando valor pasado
            float alpha = angulox;
            alpha = alpha - calpha;         // Compensacion de alineacion del MPU

        // Saturación de valores de angulo alpha
            if(alpha >= alphaM)
                alpha = alphaM;
            if(alpha <= (-alphaM))
                alpha = (-alphaM);

    // Calculo de velocidad traslacional
        float v = (omegaL + omegaR) * R / 2.0;     // Promedio de velocidad de las 2 ruedas por el radio (filtrada)
        float v_med = (omegaL_med + omegaR_med) * R / 2.0f;   // medida cruda (telemetria)
        
    // Calculo de theta punto
        float thetap = (omegaR - omegaL) * R / (2.0 * b);     

        float thetatil = theta - theta_d;    // Se calcula theta tilde
        float alphap = usar_gyro ? Yg : (alpha - alpha_1) / Ts;   // giroscopio directo o derivada sucia de alpha
         alpha_1 = alpha;                                            // Almacenamos alpha anterior
        
    // Perfil embebido (velocidad deseada por tramo, ajustes de la integral, ganancias de direccion)
        static float uL_ant = 0.0f, uR_ant = 0.0f;
        if (Perfil::activo)
            Perfil::paso(alpha, v_med, uL_ant, uR_ant);

    // Arranque suave de la velocidad deseada
        if (t_rampa > 0.0f && v_d != vd_obj)
        {
            float paso = fabsf(vd_obj) * Ts / t_rampa;
            if (v_d < vd_obj) v_d = fminf(v_d + paso, vd_obj);
            else              v_d = fmaxf(v_d - paso, vd_obj);
        }
        else
            v_d = vd_obj;

        float vtil = v - v_d;                // Se calcula v tilde
        if (vtil_max > 0.0f)                 // Topamos el error para que un golpe (pie de rampa) no domine al balance
            vtil = fminf(fmaxf(vtil, -vtil_max), vtil_max);

        float v2tauM = 2.0f * tauM;

    // Calculo de esfuerzo de control (con la integral actual; se actualiza al final)
        float taua = (-kdo * thetap - kpo * thetatil) * 2.0f * b / R;

    // En reversa la correccion de linea se invierte y saca al robot de la pista
    // (rebote al pie de la bajada / de la rampa): la direccion se apaga si va hacia atras.
        static float v_f = 0.0f;
        if (primer_ciclo_dir) { v_f = 0.0f; primer_ciclo_dir = false; }
        v_f += 0.1f * (v - v_f);                         // velocidad filtrada (~0.1 s)
        float k_dir = (v_f + 0.08f) / 0.06f;             // 1 si v_f >= -2 cm/s, 0 si v_f <= -8 cm/s (solo reversa clara)
        if (k_dir < 0.0f) k_dir = 0.0f;
        if (k_dir > 1.0f) k_dir = 1.0f;
        if (v_d < 0.03f) k_dir = 1.0f;                   // al arrancar (v_d casi 0) la direccion queda normal
        taua *= k_dir;
        float u = (- kdi * alphap) + (-kpi * alpha) + (kpv * vtil) + (kiv * intvtil);

        // Saturación del esfuerzo de balance
            if(u >= v2tauM)
                u = v2tauM;
            if(u <= (-v2tauM))
                u = -v2tauM;

    // Voltajes: el balance tiene prioridad sobre la direccion
        float uBal = (u / 2.0f) * Rasnkm;       // parte comun (balance + velocidad)
        float dU   = (taua / 2.0f) * Rasnkm;    // parte diferencial (direccion)
        // En curva la rueda de afuera gira mas rapido y pierde mas voltaje por fem; sin esto la direccion
        // necesita un error de linea grande y constante para sostener la vuelta.
        static float dw_lento = 0.0f;
        if (primer_ciclo_vel_dir) { dw_lento = 0.0f; primer_ciclo_vel_dir = false; }
        dw_lento += (Ts / 0.5f) * ((omegaR - omegaL) - dw_lento);   // diferencia de ruedas filtrada (0.5 s)
        dU += kfem_dir * dw_lento / 2.0f;

        // La direccion solo usa el voltaje que le sobra al balance
        float margen = uN - fabsf(uBal) - u_reserva;
        // Minimo de direccion SOLO en bajada (robot echado hacia atras frenando);
        // en la cresta (alpha negativo) no se le quita voltaje al balance.
        float dmin = (alpha > umbral_dmin) ? dU_min : 0.0f;
        if (margen < dmin) margen = dmin;
        if (margen > dU_max) margen = dU_max;
        if (dU >  margen) dU =  margen;
        if (dU < -margen) dU = -margen;

        // Para que el minimo de direccion se respete, el balance no puede pasar de (uN - |dU|)
        if (dmin > 0.0f)
        {
            float lim = uN - fabsf(dU);
            if (uBal >  lim) uBal =  lim;
            if (uBal < -lim) uBal = -lim;
        }
        // Modo 2: pulsos cortos sumados al balance (el control los corrige; sirven para identificar)
        n_ciclo++;
        if (modo_prueba == 2 && n_ciclo > 300)
        {
            static uint32_t lfsr = 0xACE1u, inicio = 0, periodo = 0;
            static bool positivo = true;
            if (n_ciclo < inicio) { inicio = 0; periodo = 0; }   // corrida nueva (n_ciclo se reinicio)
            if (n_ciclo >= inicio + periodo)                  // nuevo pulso cada 0.6-1.0 s, signo pseudoaleatorio
            {
                lfsr = (lfsr >> 1) ^ (-(lfsr & 1u) & 0xB400u);
                positivo = (lfsr & 1u);
                inicio = n_ciclo;
                periodo = 60 + (lfsr % 41);
            }
            if (n_ciclo - inicio < 5)                         // el pulso dura 5 ciclos (50 ms)
                uBal += positivo ? amp_prueba : -amp_prueba;
        }
        float uL = uBal - dU + (nkm * omegaL);
        float uR = (uBal + dU + (nkm * omegaR)) * (1.0f + ajuste_der);

        // Modo 1: motores en lazo abierto con escalones de voltaje (robot sostenido, ruedas al aire)
        if (modo_prueba == 1)
        {
            int i = (int)(n_ciclo / 100);
            float V = (i < n_escalones) ? escalones[i] * amp_prueba : 0.0f;
            uL = uR = V;
        }

        // Saturacion de voltaje para que no exceda el voltaje nominal
            if(uL >= uN)    uL = uN;
            if(uL <= (-uN)) uL = -uN;
            if(uR >= uN)    uR = uN;
            if(uR <= (-uN)) uR = -uN;

    // Integral de v tilde con anti-windup: no integra mientras algo este saturado
        bool saturado = (fabsf(u) >= v2tauM) || (fabsf(uL) >= uN) || (fabsf(uR) >= uN);
        if (!saturado && modo_prueba != 1)
            intvtil += Ts * vtil;
        if (int_fuga > 0.0f)
            intvtil -= Ts * int_fuga * intvtil;

        float int_lim = int_frac * v2tauM / fmaxf(fabsf(kiv), 0.001f);
        if (intvtil >  int_lim) intvtil =  int_lim;
        if (intvtil < -int_lim) intvtil = -int_lim;

        uL_ant = uL; uR_ant = uR;

    // Salida del sistema de control
        uint32_t dcL = (uint32_t) fabsf(uL * volts_2_dc);
        uint32_t dcR = (uint32_t) fabsf(uR * volts_2_dc);

        if (is_on_route)
        {
            Left_Wheel.DC_motor.set_movement(dcL, (uL >= 0));
            Right_Wheel.DC_motor.set_movement(dcR, (uR >= 0));
        }
        else
        {
            Left_Wheel.DC_motor.set_movement(0, true);
            Right_Wheel.DC_motor.set_movement(0, true);
        }
        
        // Logs desactivados: a 100 Hz saturaban el UART (~78% de 115200) dentro del lazo de control
        //ESP_LOGI(TAG, "Alpha: %.3f | posL: %d | posR: %d", alpha, posL, posR);
        //ESP_LOGI(TAG, "OutL: %lu | OutR: %lu | ", dcL, dcR);
//*/

//*/ Enviamos los datos del controlador al cliente para monitoreo
#ifdef COMUNICACION_BT
    if(bt_conectado && !bt_congestionado)          // Si hay un cliente Bluetooth y el canal no esta saturado
    {
        uint8_t data[10][4];   // 8 datos originales + 2 de diagnostico
        float int_u = kiv * intvtil;
        float codigo = (float)(Perfil::modo * 100 + Perfil::evento);   // modo del perfil y ultimo evento

        memcpy(data[0], &v_d, sizeof(float));
        memcpy(data[1], &v_med, sizeof(float));
        memcpy(data[2], &theta, sizeof(float));
        memcpy(data[3], &alpha, sizeof(float));
        memcpy(data[4], &omegaL_med, sizeof(float));
        memcpy(data[5], &uL, sizeof(float));
        memcpy(data[6], &omegaR_med, sizeof(float));
        memcpy(data[7], &uR, sizeof(float));
        memcpy(data[8], &codigo, sizeof(float));
        memcpy(data[9], &int_u, sizeof(float));

        esp_spp_write(bt_handle, sizeof(data), (uint8_t*) data);
    }
#else
    if(xEventGroupGetBits(TCP::eventGroup) & BIT0)          // Si hay un cliente (Dev-C++) conectado
    {
        uint8_t data[8][4];    // vd, v, theta, alpha, omegaL, uL, omegaR, uR (igual que el original)

        memcpy(data[0], &v_d, sizeof(float));
        memcpy(data[1], &v_med, sizeof(float));
        memcpy(data[2], &theta, sizeof(float));
        memcpy(data[3], &alpha, sizeof(float));
        memcpy(data[4], &omegaL_med, sizeof(float));
        memcpy(data[5], &uL, sizeof(float));
        memcpy(data[6], &omegaR_med, sizeof(float));
        memcpy(data[7], &uR, sizeof(float));

        send(TCP::Client::socket, data, sizeof(data), 0);
    }
    else if (is_on_route)                                   // Seguridad: si se cae la conexion, se detiene
    {
        is_on_route = false;
        Perfil::activo = false;
        Left_Wheel.DC_motor.set_movement(0, true);
        Right_Wheel.DC_motor.set_movement(0, true);
        esp_timer_stop(Tmr_handle);                         // (sin ESP_ERROR_CHECK: estamos dentro del propio timer)
    }
#endif
//*/
}

void Process_Data(uint8_t *Data, int length)       // Funcion para procesar los datos recibidos por el cliente
{
    switch (Data[0])            // Analizamos el primer byte del paquete
    {
    case 0xAA:                  // Se presiono start y se mando configuracion de control
        if(length == 33)        // Recibimos los 33 bytes de configuracion
        {
            float fData[8];
            memcpy(fData, &Data[1], sizeof(fData));   // (copia alineada: el buffer de TCP puede no estarlo)
            
        // Alamcenamos el valor de las ganancias
            kdi = fData[0];
            kpi = fData[1];
            kpv = fData[2];
            kiv = fData[3];
            kpo = fData[4];
            kdo = fData[5];
        
        // Almacenamos los valores de referencia y configuracion
            vd_obj = fData[7];
            theta_d = 0;
            Perfil::kp_base = fData[4];
            Perfil::kv_base = fData[5];
            bool con_ganancias = (fabsf(kpi) > 0.0f);   // (tuning.py "arma" con ganancias en cero)

        // Inicializamos el controlador
            if(!is_on_route)            // Si no estamos en un recorrido activo iniciamos ciclo
            {
                angulox_1 = alpha_1 = intvtil = 0.0;      // Valor anterior de angulo x_1
                v_d = (t_rampa > 0.0f) ? 0.0f : vd_obj;
                primer_ciclo = true;
                primer_ciclo_dir = true;
                primer_ciclo_vel = true;
                primer_ciclo_vel_dir = true;
                n_ciclo = 0;
                ESP_LOGI(TAG, "Start: c1=%.4f calpha=%.3f int_frac=%.2f dU_max=%.1f t_rampa=%.2f init_acc=%d vtil_max=%.2f fuga=%.2f dU_min=%.1f gyro=%d fv=%.2f",
                         c1, calpha, int_frac, dU_max, t_rampa, init_acc, vtil_max, int_fuga, dU_min, usar_gyro, fv);

                Perfil::activo = false;
                if (con_ganancias) Perfil::reiniciar(fData[7]);
                if (con_ganancias) vd_obj = 0.0f;       // el perfil sube la velocidad desde 0 en T_ARR

                ESP_ERROR_CHECK(esp_timer_start_periodic(Tmr_handle, Ts * 1000000));
                is_on_route = true;
            }
            else if (con_ganancias && !Perfil::activo)  // venia armado (ganancias en cero): aqui empieza la corrida
            {
                Perfil::reiniciar(fData[7]);
                vd_obj = 0.0f;
            }
        }
        break;
    case 0xAC:          // Configuracion extra: en el firmware de ENTREGA se ignora (los valores son fijos, los de la 174)
        if (false && length == 57 && !is_on_route)
        {
            float* f = (float*) &Data[1];
            if (f[0] > 0.9f && f[0] < 1.0f) { c1 = f[0]; c2 = 1.0f - c1; }
            calpha   = f[1];
            int_frac = fminf(fmaxf(f[2], 0.05f), 1.0f);
            dU_max   = fminf(fmaxf(f[3], 0.0f), uN);
            t_rampa  = fminf(fmaxf(f[4], 0.0f), 5.0f);
            init_acc = (f[5] > 0.5f);
            vtil_max = fmaxf(f[6], 0.0f);
            int_fuga = fminf(fmaxf(f[7], 0.0f), 5.0f);
            dU_min   = fminf(fmaxf(f[8], 0.0f), 4.0f);
            umbral_dmin = fminf(fmaxf(f[9], -0.5f), 0.5f);
            usar_gyro   = (f[10] > 0.5f);
            fv          = fminf(fmaxf(f[11], 0.05f), 1.0f);
            ajuste_der  = fminf(fmaxf(f[12], -0.3f), 0.3f);
            kfem_dir    = fminf(fmaxf(f[13], 0.0f), 1.0f);
        }
        break;
    case 0xAD:          // Precarga de la integral desde la PC: en ENTREGA la hace el perfil embebido (se ignora)
        if (false && length == 5 && is_on_route && fabsf(kiv) > 0.001f)
        {
            float* f = (float*) &Data[1];
            intvtil = f[0] / kiv;
        }
        break;
    case 0xAE:          // Modo de prueba: [modo, amplitud]; reinicia el contador de ciclos
        if (length == 9)
        {
            float* f = (float*) &Data[1];
            int m = (int) lroundf(f[0]);
            modo_prueba = (m >= 0 && m <= 2) ? m : 0;
            amp_prueba  = fminf(fmaxf(f[1], 0.0f), uN);
            n_ciclo = 0;
            ESP_LOGI(TAG, "Modo de prueba %d, amplitud %.2f V", modo_prueba, amp_prueba);
        }
        break;
    case 0xAB:          // Se presiono STOP
        if(is_on_route)                 // Si estamos en un recorrido activo finalizamos ciclo
        {
        // Detenemos ciclo de control
            ESP_ERROR_CHECK(esp_timer_stop(Tmr_handle));
        
        // Detenemos motores
            Left_Wheel.DC_motor.set_movement(0, true);
            Right_Wheel.DC_motor.set_movement(0, true);

            is_on_route = false;
        }
        Perfil::activo = false;
        modo_prueba = 0;                // las pruebas nunca quedan activas para la siguiente corrida
        break;
    default: break;
    }
}

#ifdef COMUNICACION_BT
// Procesa los bytes recibidos por Bluetooth (pueden llegar partidos)
static void bt_procesar_rx()
{
    while (bt_rx_len > 0)
    {
        int usados;
        if (bt_rx[0] == 0xAB) {                 // STOP: 1 byte
            Process_Data(bt_rx, 1);
            usados = 1;
        } else if (bt_rx[0] == 0xAC) {          // CONFIG: 25 bytes
            if (bt_rx_len < 57) return;
            static uint8_t cfg[60] __attribute__((aligned(4)));
            memcpy(cfg, bt_rx, 57);
            Process_Data(cfg, 57);
            usados = 57;
        } else if (bt_rx[0] == 0xAD) {          // FIJAR INTEGRAL (en unidades de esfuerzo): 5 bytes
            if (bt_rx_len < 5) return;
            static uint8_t pk[8] __attribute__((aligned(4)));
            memcpy(pk, bt_rx, 5);
            Process_Data(pk, 5);
            usados = 5;
        } else if (bt_rx[0] == 0xAE) {          // MODO DE PRUEBA: 9 bytes
            if (bt_rx_len < 9) return;
            static uint8_t pr[12] __attribute__((aligned(4)));
            memcpy(pr, bt_rx, 9);
            Process_Data(pr, 9);
            usados = 9;
        } else if (bt_rx[0] == 0xAA) {          // START: 33 bytes
            if (bt_rx_len < 33) return;         // esperamos el resto del paquete
            static uint8_t paquete[36] __attribute__((aligned(4)));
            memcpy(paquete, bt_rx, 33);
            Process_Data(paquete, 33);
            usados = 33;
        } else {
            usados = 1;                         // byte basura, lo descartamos
        }
        memmove(bt_rx, bt_rx + usados, bt_rx_len - usados);
        bt_rx_len -= usados;
    }
}

static void bt_spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param)
{
    switch (event)
    {
    case ESP_SPP_INIT_EVT:
        esp_bt_gap_set_device_name("BALANCIN");
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        esp_spp_start_srv(ESP_SPP_SEC_NONE, ESP_SPP_ROLE_SLAVE, 1, "SPP_BALANCIN");
        break;
    case ESP_SPP_START_EVT:
        ESP_LOGI(TAG, "Bluetooth listo: BALANCIN, canal %d", param->start.scn);
        break;
    case ESP_SPP_SRV_OPEN_EVT:
        bt_handle = param->srv_open.handle;
        bt_rx_len = 0;
        bt_congestionado = false;
        bt_conectado = true;
        ESP_LOGI(TAG, "Cliente Bluetooth conectado");
        break;
    case ESP_SPP_CLOSE_EVT:
    {
        bt_conectado = false;
        uint8_t stop = 0xAB;                    // Seguridad: si se pierde la conexion, se detiene
        Process_Data(&stop, 1);
        ESP_LOGI(TAG, "Cliente Bluetooth desconectado (motores detenidos)");
        break;
    }
    case ESP_SPP_CONG_EVT:
        bt_congestionado = param->cong.cong;
        break;
    case ESP_SPP_WRITE_EVT:
        bt_congestionado = param->write.cong;
        break;
    case ESP_SPP_DATA_IND_EVT:
    {
        int n = param->data_ind.len;
        if (n > (int)sizeof(bt_rx) - bt_rx_len) n = sizeof(bt_rx) - bt_rx_len;
        memcpy(bt_rx + bt_rx_len, param->data_ind.data, n);
        bt_rx_len += n;
        bt_procesar_rx();
        break;
    }
    default: break;
    }
}

static void bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    if (event == ESP_BT_GAP_CFM_REQ_EVT)        // Emparejamiento "just works"
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
}

static void init_Bluetooth()
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_bt_gap_register_callback(bt_gap_cb));
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(uint8_t));

    ESP_ERROR_CHECK(esp_spp_register_callback(bt_spp_cb));
    esp_spp_cfg_t spp_cfg = { .mode = ESP_SPP_MODE_CB, .enable_l2cap_ertm = true, .tx_buffer_size = 0 };
    ESP_ERROR_CHECK(esp_spp_enhanced_init(&spp_cfg));
}

#endif

void init_Peripherals()
{
#ifdef COMUNICACION_BT
    init_Bluetooth();                       // Bluetooth SPP "BALANCIN" (pruebas con tuning.py)
#else
    //*/ Wifi Access Point (igual que el original)
    const AP::config_s AP_config =
    {
        .ssid       = "TIBIOS",
        .password   = "123456789",
        .channel    = 1,
        .maxconn    = 1
    };
    AP::init(AP_config);

    //*/ Servidor TCP (puerto 4545, igual que el original)
    const TCP::config_s TCP_config =
    {
        .Port               = 4545,
        .Process_Data_func  = Process_Data,
        .KeepAlive  =
        {
            .enabled    = 1,
            .idle       = 5,
            .interval   = 5,
            .count      = 3
        },
    };
    TCP::Server::init(TCP_config);
#endif

    vTaskDelay(pdMS_TO_TICKS(1000));

// Inicializamos componentes
    //*/ Rueda izquierda
    const DC_motor_t::config_s LMotor_cfg = 
    { 
        .pins = 
        {
            .EN_pin     = GPIO_NUM_14, 
            .IN1_pin    = GPIO_NUM_32, 
            .IN2_pin    = GPIO_NUM_15
        },
        .PWM =      // Frecuencia PWM = resolution_hz / period_ticks = 25 kHz
        {
            .resolution_hz = 80000000, 
            .period_ticks  = dutyCicleM
            
        }
    };
    Left_Wheel.DC_motor.init(LMotor_cfg);
    
    //REVISAR****
    const Encoder_t::config_s LEncoder_cfg =    // Nota: Voltee las fases por la rotacion contraria entre los motores 
    { 
        .FaseA_pin  = GPIO_NUM_25, 
        .FaseB_pin  = GPIO_NUM_33,
       
        
        .max_glitch_ns = 10000
    };
    Left_Wheel.Encoder.init(LEncoder_cfg);

    Left_Wheel.TCRT5000.init(ADC_CHANNEL_6);
    //*/

    //*/ Rueda derecha
    const DC_motor_t::config_s RMotor_cfg = 
    { 
        .pins = 
        {
            .EN_pin     = GPIO_NUM_27, 
            .IN1_pin    = GPIO_NUM_5, 
            .IN2_pin    = GPIO_NUM_4
        },
        .PWM =      // Frecuencia PWM = resolution_hz / (2 * period_ticks) = 25 kHz
        {
           // .resolution_hz = 160000000, 
           // .period_ticks  = 6400,
.resolution_hz = 80000000, 
            .period_ticks  = dutyCicleM,
         
        }
    };
    Right_Wheel.DC_motor.init(RMotor_cfg);
    
    const Encoder_t::config_s REncoder_cfg = 
    {
        .FaseA_pin  = GPIO_NUM_12,
        .FaseB_pin  = GPIO_NUM_13,
        .max_glitch_ns = 10000
    };
    Right_Wheel.Encoder.init(REncoder_cfg);
    
    Right_Wheel.TCRT5000.init(ADC_CHANNEL_7);
    //*/

    //*/ IMU
    const BMI160_t::config_s BMI160_cfg = 
    { 
        .MOSI_pin   = GPIO_NUM_23,
        .MISO_pin   = GPIO_NUM_19,
        .SCLK_pin   = GPIO_NUM_18,
        .CS_pin     = GPIO_NUM_21
    };
    BMI160.init(BMI160_cfg);
    //*/
}

void init_Controller()
{
// Creamos el timer periodico para el lazo de control
    const esp_timer_create_args_t timer_args =
    {
        .callback = controlLoop_Timer,
        .name = "Control_Loop"
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &Tmr_handle));

/*/
// Indicamos que el lazo de control se ha inicializado
    ESP_LOGI(TAG, "Controlador inicializado con los siguientes valores:");
    ESP_LOGI(TAG, "kdi = %.3f | kpi = %.2f | kpv = %.2f | kiv =  %.2f | kpo =  %.2f | kdo = %.3f", kdi, kpi, kpv, kiv, kpo, kdo);
    ESP_LOGI(TAG, "v_d = %.3f | theta_d = %.3f", v_d, theta_d);
    
// Iniciamos el timer
    ESP_ERROR_CHECK(esp_timer_start_periodic(Tmr_handle, Ts * 1000000));
//*/
}

// ======================== Codigo Principal ======================== //
extern "C" void app_main(void)
{
    init_Peripherals();
    init_Controller();
}