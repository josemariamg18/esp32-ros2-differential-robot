/*
 * ============================================================================
 *  CONFIGURACIÓN CENTRALIZADA DEL ROBOT DIFERENCIAL (COMPARTIDA POR TAREAS 1-7)
 * ============================================================================
 *  Cualquier cambio que hagas aquí (r_rueda, l_eje, CPR, pines, PID, WiFi o
 *  AGENT_IP) se aplica automáticamente a las 7 tareas al recompilar.
 *
 *  Enlazado como librería Arduino en:
 *    ~/Arduino/libraries/RobotConfig/src/config_robot.h
 * ============================================================================
 */
#ifndef CONFIG_ROBOT_H
#define CONFIG_ROBOT_H

#include <Arduino.h>

// ----------------------------------------------------------------------------
// 1. RED WIFI Y AGENTE MICRO-ROS (SOLO USADO EN TAREAS 3, 7 Y 8)
// ----------------------------------------------------------------------------
// Sustituye estos valores por los de tu red Wi-Fi 2.4 GHz y la IPv4 local del PC
// (puedes consultarla en Linux con 'hostname -I').
#define WIFI_SSID_STR     "YOUR_WIFI_SSID"
#define WIFI_PASSWORD_STR "YOUR_WIFI_PASSWORD"

#define AGENT_IP_STR      "192.168.1.100"
#define AGENT_PORT_NUM    8888

// ----------------------------------------------------------------------------
// 2. ASIGNACIÓN DE PINES DEL ESP32 (VERIFICADOS EN MONTAJE REAL)
// ----------------------------------------------------------------------------
// Motor Izquierdo (Canal B del L298N)
const int pinIN1_izq  = 27; // L298N IN4: PWM sentido directo motor izquierdo
const int pinIN2_izq  = 25; // L298N IN3: PWM sentido inverso motor izquierdo
const int pinEncA_izq = 26; // Fase A encoder izquierdo (interrupción CHANGE)
const int pinEncB_izq = 14; // Fase B encoder izquierdo (entrada digital)

// Motor Derecho (Canal A del L298N)
const int pinIN1_der  = 33; // L298N IN1: PWM sentido directo motor derecho
const int pinIN2_der  = 32; // L298N IN2: PWM sentido inverso motor derecho
const int pinEncA_der = 16; // Fase A encoder derecho (interrupción CHANGE)
const int pinEncB_der = 17; // Fase B encoder derecho (entrada digital)

// 3 Sensores de Ultrasonidos Analógicos US-016 (ADC1 compatible con WiFi; 3.3 V, RANGE al aire)
const int pinSonar_izq = 35; // OUT sonar izquierdo (GPIO 35 / ADC1_CH7)
const int pinSonar_cen = 34; // OUT sonar central   (GPIO 34 / ADC1_CH6)
const int pinSonar_der = 39; // OUT sonar derecho   (GPIO 39 = pin VN / ADC1_CH3)

// LED integrado del ESP32
const int LED_PIN = 2;

// ----------------------------------------------------------------------------
// 3. CONFIGURACIÓN PWM (ESP32 CORE v2.0.2)
// ----------------------------------------------------------------------------
const int freq         = 1000; // Frecuencia PWM: 1 kHz (validada en P2/P3)
const int resolution   = 10;   // Resolución PWM: 10 bits -> rango [0, 1023]
const int canalIN1_izq = 0;    // Canal PWM LEDC motor izquierdo directo
const int canalIN2_izq = 1;    // Canal PWM LEDC motor izquierdo inverso
const int canalIN1_der = 2;    // Canal PWM LEDC motor derecho directo
const int canalIN2_der = 3;    // Canal PWM LEDC motor derecho inverso

// ----------------------------------------------------------------------------
// 4. MOTOR JGA25-370, ENCODERS Y GEOMETRÍA DEL ROBOT
// ----------------------------------------------------------------------------
// Parámetros sacados de la ficha técnica del vendedor: 11 PPR * 2 flancos (CHANGE) * 21.3 reducción = 468.6 cuentas/vuelta
const float CPR        = 2.0 * 11.0 * 21.3;
const float factor_rad = (2.0 * PI) / CPR; // Conversión de cuentas a radianes (~0.01341 rad/cuenta)

// Radio ajustado experimentalmente con Tarea 2 en suelo (2.025 m reales vs 2.005 m odometría -> 0.03478 * 2.025/2.005)
const float r_rueda = 0.03515; // Radio efectivo de cada rueda en metros (ajustado experimentalmente)
// Separación centro-centro entre ruedas (248.5 mm exterior-exterior menos ancho de rueda; ajustado experimentalmente con Tarea 3: ~73 cm reales vs 80.5 cm odometría)
const float l_eje   = 0.224;   // Distancia centro-centro entre ruedas en metros (ajustada experimentalmente)

// Sentido de conteo de encoders verificado en banco (ambos suben en positivo al avanzar)
const int SIGNO_ENC_IZQ = -1;
const int SIGNO_ENC_DER =  1;

// ----------------------------------------------------------------------------
// 5. PARÁMETROS DE LOS ULTRASONIDOS ANALÓGICOS US-016 (3.3 V, RANGE AL AIRE)
// ----------------------------------------------------------------------------
const float US016_VCC_MV       = 3300.0; // Alimentación directa a 3.3 V (sin divisor resistivo)
const float US016_RANGO_MAX_CM = 307.2;  // Pin RANGE al aire = modo 3 metros (3072 mm = 307.2 cm)

// ----------------------------------------------------------------------------
// 6. GANANCIAS DEL CONTROLADOR PID DE VELOCIDAD (DE P3_vel_bc_man_mejorado.ino)
// ----------------------------------------------------------------------------
const float PID_KP    = 9.0907;   // Ganancia proporcional (MATLAB forma estándar)
const float PID_TI    = 0.069652; // Tiempo integral (s)
const float PID_TD    = 0.017413; // Tiempo derivativo (s)
const float PID_ALPHA = 0.3;      // Coeficiente del filtro paso bajo derivativo

#endif // CONFIG_ROBOT_H
