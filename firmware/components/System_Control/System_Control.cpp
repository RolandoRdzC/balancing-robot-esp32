// FALTA CREAR CLASE VIRTUAL PARA CONTROLADORES, CUANDO APLIQUE MAS DE UNO

// ============================ Librerias =========================== //
#include "System_Control.hpp"

void SF_Controller_t::init(System_Config_s System_Config, esp_timer_cb_t Tmr_handle_func)    // Inicializa los controladores
{
    SF_Controller_t::Syst = System_Config;                       // Inicializamos el sistema a controlar de los controladores
    SF_Controller_t::Tmr_handle_func = Tmr_handle_func;          // Guardamos la funcion de callback del timer del lazo de control
}

SF_Controller_t::SF_Controller_t(Config_s cfg)
{
    Config = cfg;   // Guardamos la configuracion

// Inicializamos semaforo para la futura destruccion de controlador
    Semaphore_Tmr_Off = xSemaphoreCreateBinary();

// Creamos el timer periodico para la rutina de control
    const esp_timer_create_args_t timer_args =
    {
        .callback = Tmr_handle_func,
        .name = "Control_Loop"
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &Tmr_handle));

// Indicamos que el lazo de control se ha inicializado
    ESP_LOGI(TAG, "Controlador inicializado con los siguientes valores:");
    ESP_LOGI(TAG, "k1 = %.3f | k2 = %.2f | k3 = %.2f | k4 =  %.2f | kp =  %.2f | kv = %.3f", Config.Gains.k1, Config.Gains.k2, Config.Gains.k3, Config.Gains.k4, Config.Gains.kp, Config.Gains.kv);
    ESP_LOGI(TAG, "Ts = %.3f | vd = %.3f", Config.Ts, Config.References.V_d);
    
    // Iniciamos el timer
    ESP_ERROR_CHECK(esp_timer_start_periodic(Tmr_handle, Config.Ts * 1000000));
}

SF_Controller_t::Outputs_s SF_Controller_t::Loop(Inputs_s In)                    // Ciclo de control
{
    // Calculo angulo theta de error de seguimiento de linea
    float theta = In.sR - In.sL;

    // Saturación del ángulo theta para mantenerlo dentro del rango [-160, 160]
    if (theta > 160)
        theta = 160;
    else if (theta < -160)
        theta = -160;
        
    theta = -0.3 * theta / 160.0;   // ?? REVISAR

    //ESP_LOGI(TAG, "theta: %.3f", theta);  // Debug del angulo theta

// Calculo de velocidad angular de cada rueda
    static float PULSE_to_RAD = pi / (2.0 * Syst.Encoder.PPR * Syst.Encoder.NR);  // Constante para convertir de pulsos de encoder a radianes
    
    float omegaL = (float) (In.posL * PULSE_to_RAD) / Config.Ts;       
    float omegaR = (float) (In.posR * PULSE_to_RAD) / Config.Ts;

    if(fabs(omegaL) > 100)
        omegaL = 0;
        
    if(fabs(omegaR) > 100)
        omegaR = 0;

// Calculo de angulo alpha
    // Escalamos los valores de MPU6050
        float Xa = -(In.aX) * accel_factor;         // Xa en rango de -1 a 1
        float Yg = In.gY * gyro_factor * deg_2_rad; // [rad/s]

    // Filtro complementario para estimar el angulo alpha a partir de la aceleracion en x y velocidad angular en y
        float accelx = Xa * pi_2;                                               // Inclinacion en rango de -pi/2 a pi/2 [rad]
        float angulox = c1 * (angulox_1 + Yg * Config.Ts) + c2 * accelx;   // Ecuacion del filtro complementario
        angulox_1 = angulox;                                                    // Respaldando valor pasado
        float alpha = angulox;
        alpha = alpha - calpha;         // Compensacion de alineacion del MPU

    // Saturación de valores de angulo alpha
        if(alpha >= Syst.Max_Values.alpha)
            alpha = Syst.Max_Values.alpha;
        if(alpha <= (-Syst.Max_Values.alpha))
            alpha = -Syst.Max_Values.alpha;

// Calculo de velocidad traslacional
    float v = (omegaL + omegaR) * Syst.Geometry.R / 2.0;     // Promedio de velocidad de las 2 ruedas por el radio   
      
// Calculo de theta punto
    float thetap = (omegaR - omegaL) * Syst.Geometry.R / (2.0 * Syst.Geometry.b);     

    float thetatil = theta - Config.References.theta_d;    // Se calcula theta tilde
    float alphap = (alpha - alpha_1) / Config.Ts;          // Se calcula alpha punto (Derivada sucia de alpha)
    alpha_1 = alpha;                                            // Almacenamos alpha anterior
    
    float vtil = v - Config.References.V_d;                // Se calcula v tilde

    float v2tauM = 2.0 * Syst.Max_Values.tau;

    if ((intvtil < v2tauM) && (intvtil > -v2tauM))
        intvtil += Config.Ts * vtil;

// Calculo de esfuerzo de control
    float taua = (-Config.Gains.kv * thetap - Config.Gains.kp * thetatil) * 2.0 * Syst.Geometry.b / Syst.Geometry.R;
    float u = (Config.Gains.k1 * alphap) + (Config.Gains.k2 * alpha) + (Config.Gains.k3 * vtil) + (Config.Gains.k4 * intvtil);

    // Parece ser un PD para controlar el angulo alpha y un PI para controlar la velocidad traslacional
    
    // Saturación de voltaje de salida
        if(u >= v2tauM)
            u = v2tauM;
        if(u <= (-v2tauM))
            u = -v2tauM; 
                           
    // Calculo de pares por rueda      
        float tauL = (-taua + u) / 2.0;     // par izquierdo
        float tauR = (taua + u) / 2.0;      // par derecho
                           
// Calculo de voltaje de rueda izquierda
    float Rasnkm = Syst.DC_motor.Ra / (Syst.Encoder.NR * Syst.DC_motor.k_m);
    float nkm = Syst.Encoder.NR * Syst.DC_motor.k_m;

   // float uL = (tauL * Rasnkm) + (nkm * omegaL);   
    //ul=uNM*si n(0.314*t);
    float uL=0.0;

    // Saturacion de voltaje para que no exceda el voltaje nominal
        if(uL >= Syst.Max_Values.uN)
            uL = Syst.Max_Values.uN;
        if(uL <= (-Syst.Max_Values.uN))
            uL = -Syst.Max_Values.uN;
  
// Calculo de voltaje de rueda derecha
   // float uR = (tauR * Rasnkm) + (nkm * omegaR);
    //ur=uNM*cos(0.314*t);
   float uR=5.0;


    // Saturacion de voltaje para que no exceda el voltaje nominal
        if(uR >= Syst.Max_Values.uN)
            uR = Syst.Max_Values.uN;
        if(uR <= (-Syst.Max_Values.uN))
            uR = -Syst.Max_Values.uN;

// Salida del sistema de control
    float V_to_DC = Syst.Max_Values.duty_Cicle / Syst.Max_Values.uN;   // Constante para convertir voltaje a duty cicle

    Outputs_s Out = 
    {
        .movL = 
        {
            .dutyCicle = (uint32_t) fabsf(uL * V_to_DC),
            .direction = (uL >= 0)
        },
        .movR = 
        {
            .dutyCicle = (uint32_t) fabsf(uR * V_to_DC),
            .direction = (uR >= 0)
        },
        .monit_Data = 
        {
            .vd = Config.References.V_d,
            .v = v,
            .theta = theta,
            .alpha = alpha,
            .omegaL = omegaL,
            .uL = uL,
            .omegaR = omegaR,
            .uR = uR
        }
    };

    return Out;
}

SF_Controller_t::~SF_Controller_t()
{
// Detenemos el timer
    ESP_ERROR_CHECK(esp_timer_stop(Tmr_handle));
    // Destruimos el timer
    ESP_ERROR_CHECK(esp_timer_delete(Tmr_handle));

// Esperar a que el timer se detenga
    xSemaphoreGive(Semaphore_Tmr_Off);      // Liberamos el semaforo para indicar que el controlador fue eliminado    
    vTaskDelay(pdMS_TO_TICKS(Config.Ts * 1000));    // Esperar el tiempo de muestreo para que el timer se detenga
    
    vSemaphoreDelete(Semaphore_Tmr_Off);    // Destruimos el semaforo para no consumir recursos    
}