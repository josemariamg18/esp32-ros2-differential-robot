/*
 * ============================================================================
 *  WEB_ROBOT (PARTE A — ESP32): DRIVER MICRO-ROS COMPLETO PARA CONSOLA WEB
 * ============================================================================
 *  Base móvil ROS 2 en tiempo real (50 Hz) diseñada para trabajar con el
 *  servidor web Python/ROS 2 (web_robot/).
 *
 *  Totalmente compatible con las Tareas 3 y 7 (mismos topics /robot_pose y
 *  /cmd_vel con QoS BEST_EFFORT) y ampliada con telemetría ultrasónica y
 *  configuración dinámica sin recompilar:
 *    - Publica  /robot_pose   (geometry_msgs/Pose2D,  10 Hz): x, y, theta
 *    - Publica  /robot_sonars (geometry_msgs/Vector3, 10 Hz): izq, cen, der (cm)
 *    - Escucha  /cmd_vel      (geometry_msgs/Twist)         : linear.x = v, angular.z = w
 *    - Escucha  /robot_config (geometry_msgs/Twist)         :
 *        · linear.x  > 0.01  -> actualiza radio de rueda r_rueda_din (m)
 *        · linear.y  > 0.05  -> actualiza separación entre ruedas l_eje_din (m)
 *        · linear.z  > 0.50  -> puesta a cero atómica de encoders y odometría (0,0,0)
 *        · angular.x > 0.01  -> actualiza PID Kp
 *        · angular.y > 0.001 -> actualiza PID Ti
 *        · angular.z >= 0.0  -> actualiza PID Td
 *
 *  Hereda automáticamente pines, PWM, WiFi, AGENT_IP, geometría y PID desde
 *  config/config_robot.h (instalada como librería Arduino RobotConfig).
 *
 *  ARRANQUE EN EL PC:
 *    ./iniciar_web_robot.sh   (lanza micro_ros_agent + web_robot_server.py + QR)
 * ============================================================================
 */

// ----------------------------------------------------------------------------
// 1. LIBRERÍAS DE ARDUINO, HARDWARE Y MICRO-ROS
// ----------------------------------------------------------------------------
#include <Arduino.h>                     // Núcleo Arduino para ESP32 (Core v2.0.2)
#include <WiFi.h>                        // WiFi STA del ESP32
#include <config_robot.h>                // Pines, PWM, CPR, geometría, US-016, PID y WiFi compartidos
#include <micro_ros_arduino.h>           // Transporte WiFi UDP de micro-ROS (2.0.8-jazzy)
#include <stdio.h>                       // Utilidades estándar C para RCL
#include <math.h>                        // Funciones matemáticas (sin, cos, fabs)
#include <rcl/rcl.h>                     // Capa cliente ROS 2 (RCL)
#include <rcl/error_handling.h>          // Códigos de retorno RCL_RET_OK
#include <rclc/rclc.h>                   // Capa de conveniencia RCLC
#include <rclc/executor.h>               // Ejecutor para callbacks de suscripciones
#include <geometry_msgs/msg/twist.h>     // Mensajes /cmd_vel y /robot_config
#include <geometry_msgs/msg/pose2_d.h>   // Mensaje /robot_pose
#include <geometry_msgs/msg/vector3.h>   // Mensaje /robot_sonars (izq, cen, der en cm)

// ----------------------------------------------------------------------------
// 2. CONFIGURACIÓN WIFI Y TOPICS MICRO-ROS (HEREDADA DE config_robot.h)
// ----------------------------------------------------------------------------
char WIFI_SSID[]     = WIFI_SSID_STR;
char WIFI_PASSWORD[] = WIFI_PASSWORD_STR;
char AGENT_IP[]      = AGENT_IP_STR;
uint32_t AGENT_PORT  = AGENT_PORT_NUM;

const char *NOMBRE_NODO        = "web_robot_esp32";
const char *TOPIC_CMD_VEL      = "/cmd_vel";
const char *TOPIC_ROBOT_POSE   = "/robot_pose";
const char *TOPIC_ROBOT_SONARS = "/robot_sonars";
const char *TOPIC_ROBOT_CONFIG = "/robot_config";

// ----------------------------------------------------------------------------
// 3. PARÁMETROS DINÁMICOS (INICIALIZADOS DESDE config_robot.h, EDITABLES EN VIVO)
// ----------------------------------------------------------------------------
float r_rueda_din = r_rueda; // Radio efectivo de rueda editable desde la web (m)
float l_eje_din   = l_eje;   // Separación entre ruedas editable desde la web (m)

const unsigned long TIMEOUT_CMD_VEL_MS = 1000; // Watchdog: frena tras 1.0 s sin /cmd_vel
const float V_MAX_M_S                  = 0.35; // Límite físico seguro de velocidad lineal (m/s)
const float W_MAX_RAD_S                = 2.50; // Límite físico seguro de velocidad angular (rad/s)
const float DIST_MAX_CM                = US016_RANGO_MAX_CM;

// ----------------------------------------------------------------------------
// 4. TEMPORIZACIÓN (50 Hz CONTROL / 10 Hz PUBLICACIÓN) Y VARIABLES DE ESTADO
// ----------------------------------------------------------------------------
const float intervalo_muestreo   = 20.0;                        // 20 ms (50 Hz)
const float Ts                   = intervalo_muestreo / 1000.0; // 0.02 s
const int CICLOS_PUBLICACION_ROS = 5;                           // 100 ms (10 Hz)

unsigned long ultimo_ciclo_us = 0;
int contador_ciclos_ros       = 0;
hw_timer_t *timer             = NULL;
volatile bool onTimer         = false;

volatile long posicion_cuentas_izq = 0;
volatile long posicion_cuentas_der = 0;
long pos_anterior_izq = 0;
long pos_anterior_der = 0;

float vel_cuentas_izq = 0.0, vel_cuentas_der = 0.0;
float vel_izq         = 0.0, vel_der         = 0.0;
float ref_vel_izq     = 0.0, ref_vel_der     = 0.0;
float v_ref           = 0.0, w_ref           = 0.0;

float x_robot = 0.0, y_robot = 0.0, theta_robot = 0.0;

// Lecturas de los 3 ultrasonidos US-016 (ADC1 compatible con WiFi)
float dist_izq_cm = DIST_MAX_CM;
float dist_cen_cm = DIST_MAX_CM;
float dist_der_cm = DIST_MAX_CM;

// Consignas recibidas desde ROS 2 (/cmd_vel) y bandera de reset de odometría
float cmd_v_ros             = 0.0;
float cmd_w_ros             = 0.0;
unsigned long ultimo_cmd_ms = 0;
bool hay_cmd_vel_recibido   = false;
bool solicitar_reset_odom   = false;

// ----------------------------------------------------------------------------
// 5. PID DUAL DE VELOCIDAD (INICIALIZADO DESDE config_robot.h)
// ----------------------------------------------------------------------------
struct EstadoPID {
  float Kp, Ti, Td;
  float termino_integral;
  float vel_anterior;
  float termino_derivativo_filtrado;
  float alpha_filtro;
};

EstadoPID pid_izq = { PID_KP, PID_TI, PID_TD, 0.0, 0.0, 0.0, PID_ALPHA };
EstadoPID pid_der = { PID_KP, PID_TI, PID_TD, 0.0, 0.0, 0.0, PID_ALPHA };

// ----------------------------------------------------------------------------
// 6. OBJETOS MICRO-ROS (2 PUBLICADORES + 2 SUSCRIPTORES + EJECUTOR)
// ----------------------------------------------------------------------------
rcl_publisher_t    publisher_pose;
rcl_publisher_t    publisher_sonars;
rcl_subscription_t subscriber_cmd_vel;
rcl_subscription_t subscriber_config;

geometry_msgs__msg__Pose2D  msg_pose;
geometry_msgs__msg__Vector3 msg_sonars;
geometry_msgs__msg__Twist   msg_cmd;
geometry_msgs__msg__Twist   msg_cfg;

rclc_executor_t executor;
rclc_support_t  support;
rcl_allocator_t allocator;
rcl_node_t      node;

#define RCCHECK(fn)     { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) { error_loop(); } }
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) {} }

// ----------------------------------------------------------------------------
// 7. RUTINAS DE INTERRUPCIÓN HARDWARE (ISR)
// ----------------------------------------------------------------------------
void IRAM_ATTR manejador_encoder_izq() {
  int estadoB = digitalRead(pinEncB_izq);
  int estadoA = digitalRead(pinEncA_izq);
  if (estadoA != estadoB) posicion_cuentas_izq += SIGNO_ENC_IZQ;
  else                    posicion_cuentas_izq -= SIGNO_ENC_IZQ;
}

void IRAM_ATTR manejador_encoder_der() {
  int estadoB = digitalRead(pinEncB_der);
  int estadoA = digitalRead(pinEncA_der);
  if (estadoA != estadoB) posicion_cuentas_der += SIGNO_ENC_DER;
  else                    posicion_cuentas_der -= SIGNO_ENC_DER;
}

void IRAM_ATTR timer_callback() {
  onTimer = true;
}

// ----------------------------------------------------------------------------
// 8. ACTUACIÓN, PID, ERROR, MCI, ODOMETRÍA Y LECTURA US-016
// ----------------------------------------------------------------------------
void actua_motor(int canalIN1, int canalIN2, float m) {
  if (m > 1023.0)       m = 1023.0;
  else if (m < -1023.0) m = -1023.0;

  if (m > 0.0) {
    ledcWrite(canalIN1, (int)m);
    ledcWrite(canalIN2, 0);
  } else if (m < 0.0) {
    ledcWrite(canalIN1, 0);
    ledcWrite(canalIN2, (int)(-m));
  } else {
    ledcWrite(canalIN1, 0);
    ledcWrite(canalIN2, 0);
  }
}

void parar_motores() {
  actua_motor(canalIN1_izq, canalIN2_izq, 0.0);
  actua_motor(canalIN1_der, canalIN2_der, 0.0);
}

void resetear_PID(EstadoPID &pid) {
  pid.termino_integral            = 0.0;
  pid.vel_anterior                = 0.0;
  pid.termino_derivativo_filtrado = 0.0;
}

float calcular_PID(EstadoPID &pid, float ref_vel, float vel_actual, float dt) {
  float Ki = pid.Kp * (dt / pid.Ti);
  float Kd = pid.Kp * (pid.Td / dt);
  float error = ref_vel - vel_actual;

  float P = pid.Kp * error;

  pid.termino_integral += Ki * error;
  if (pid.termino_integral > 1023.0)       pid.termino_integral = 1023.0;
  else if (pid.termino_integral < -1023.0) pid.termino_integral = -1023.0;

  float D_bruto = -Kd * (vel_actual - pid.vel_anterior);
  pid.termino_derivativo_filtrado =
      pid.alpha_filtro * D_bruto + (1.0 - pid.alpha_filtro) * pid.termino_derivativo_filtrado;

  float m = P + pid.termino_integral + pid.termino_derivativo_filtrado;
  if (m > 1023.0)       m = 1023.0;
  else if (m < -1023.0) m = -1023.0;

  pid.vel_anterior = vel_actual;
  return m;
}

void error_loop() {
  parar_motores();
  while (1) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(150);
  }
}

float normalizar_angulo(float ang) {
  while (ang >  PI) ang -= 2.0 * PI;
  while (ang < -PI) ang += 2.0 * PI;
  return ang;
}

void aplicar_MCI(float v_lineal, float w_angular, float &ref_izq_rad_s, float &ref_der_rad_s) {
  float v_der   = v_lineal + w_angular * (l_eje_din / 2.0);
  float v_izq   = v_lineal - w_angular * (l_eje_din / 2.0);
  ref_der_rad_s = v_der / r_rueda_din;
  ref_izq_rad_s = v_izq / r_rueda_din;
}

void actualizar_odometria(long inc_cuentas_izq, long inc_cuentas_der) {
  float s_izq = 2.0 * PI * r_rueda_din * ((float)inc_cuentas_izq / CPR);
  float s_der = 2.0 * PI * r_rueda_din * ((float)inc_cuentas_der / CPR);
  float delta_theta = (s_der - s_izq) / l_eje_din;
  float dx_local, dy_local;

  if (fabs(s_der - s_izq) < 1e-6) {
    dx_local = 0.5 * (s_der + s_izq);
    dy_local = 0.0;
  } else {
    float R_icc = ((s_der + s_izq) / (s_der - s_izq)) * (l_eje_din / 2.0);
    dx_local = R_icc * sin(delta_theta);
    dy_local = R_icc * (1.0 - cos(delta_theta));
  }

  float c = cos(theta_robot);
  float s = sin(theta_robot);
  x_robot    += dx_local * c - dy_local * s;
  y_robot    += dx_local * s + dy_local * c;
  theta_robot = normalizar_angulo(theta_robot + delta_theta);
}

void resetear_odometria_atomico() {
  noInterrupts();
  posicion_cuentas_izq = 0;
  posicion_cuentas_der = 0;
  interrupts();
  pos_anterior_izq = 0;
  pos_anterior_der = 0;
  x_robot          = 0.0;
  y_robot          = 0.0;
  theta_robot      = 0.0;
  resetear_PID(pid_izq);
  resetear_PID(pid_der);
}

float medir_ultrasonido_cm(int pinOut) {
  uint32_t suma_mv = 0;
  for (int i = 0; i < 4; i++) {
    suma_mv += analogReadMilliVolts(pinOut);
  }
  float mv = (float)suma_mv / 4.0;
  float dist_cm = (mv / US016_VCC_MV) * US016_RANGO_MAX_CM;
  if (dist_cm > DIST_MAX_CM) dist_cm = DIST_MAX_CM;
  return dist_cm;
}

void leer_sonares() {
  dist_izq_cm = medir_ultrasonido_cm(pinSonar_izq);
  dist_cen_cm = medir_ultrasonido_cm(pinSonar_cen);
  dist_der_cm = medir_ultrasonido_cm(pinSonar_der);
}

// ----------------------------------------------------------------------------
// 9. MICRO-ROS: CALLBACKS, INICIALIZACIÓN Y PUBLICACIÓN (10 Hz)
// ----------------------------------------------------------------------------
void callback_cmd_vel(const void *msgin) {
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
  cmd_v_ros            = constrain((float)msg->linear.x,  -V_MAX_M_S,   V_MAX_M_S);
  cmd_w_ros            = constrain((float)msg->angular.z, -W_MAX_RAD_S, W_MAX_RAD_S);
  ultimo_cmd_ms        = millis();
  hay_cmd_vel_recibido = true;
}

void callback_config(const void *msgin) {
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;

  if (msg->linear.x > 0.01 && msg->linear.x < 0.20) {
    r_rueda_din = (float)msg->linear.x;
  }
  if (msg->linear.y > 0.05 && msg->linear.y < 0.60) {
    l_eje_din = (float)msg->linear.y;
  }
  if (msg->linear.z > 0.5) {
    solicitar_reset_odom = true;
  }
  if (msg->angular.x > 0.01 && msg->angular.x < 100.0) {
    pid_izq.Kp = (float)msg->angular.x;
    pid_der.Kp = (float)msg->angular.x;
  }
  if (msg->angular.y > 0.001 && msg->angular.y < 10.0) {
    pid_izq.Ti = (float)msg->angular.y;
    pid_der.Ti = (float)msg->angular.y;
  }
  if (msg->angular.z >= 0.0 && msg->angular.z < 5.0) {
    pid_izq.Td = (float)msg->angular.z;
    pid_der.Td = (float)msg->angular.z;
  }
}

void publicar_telemetria_ros() {
  msg_pose.x     = (double)x_robot;
  msg_pose.y     = (double)y_robot;
  msg_pose.theta = (double)theta_robot;
  RCSOFTCHECK(rcl_publish(&publisher_pose, &msg_pose, NULL));

  msg_sonars.x   = (double)dist_izq_cm;
  msg_sonars.y   = (double)dist_cen_cm;
  msg_sonars.z   = (double)dist_der_cm;
  RCSOFTCHECK(rcl_publish(&publisher_sonars, &msg_sonars, NULL));
}

void inicializar_microros() {
  Serial.print("Conectando a WiFi: ");
  Serial.println(WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  while (WiFi.status() != WL_CONNECTED) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(400);
  }
  digitalWrite(LED_PIN, LOW);
  Serial.print("WiFi conectado! IP ESP32: ");
  Serial.println(WiFi.localIP());

  static struct micro_ros_agent_locator locator;
  locator.address.fromString(AGENT_IP);
  locator.port = AGENT_PORT;
  rmw_uros_set_custom_transport(
    false,
    (void *) &locator,
    arduino_wifi_transport_open,
    arduino_wifi_transport_close,
    arduino_wifi_transport_write,
    arduino_wifi_transport_read
  );
  delay(800);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, NOMBRE_NODO, "", &support));

  RCCHECK(rclc_publisher_init_best_effort(
    &publisher_pose,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Pose2D),
    TOPIC_ROBOT_POSE));

  RCCHECK(rclc_publisher_init_best_effort(
    &publisher_sonars,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
    TOPIC_ROBOT_SONARS));

  RCCHECK(rclc_subscription_init_best_effort(
    &subscriber_cmd_vel,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    TOPIC_CMD_VEL));

  RCCHECK(rclc_subscription_init_best_effort(
    &subscriber_config,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    TOPIC_ROBOT_CONFIG));

  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &subscriber_cmd_vel, &msg_cmd, &callback_cmd_vel, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &subscriber_config, &msg_cfg, &callback_config, ON_NEW_DATA));
}

// ----------------------------------------------------------------------------
// 10. SETUP Y LOOP PRINCIPAL (50 Hz CONTROL + 10 Hz TELEMETRÍA ROS 2)
// ----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // PWM (ESP32 Core v2.0.2)
  ledcSetup(canalIN1_izq, freq, resolution);
  ledcAttachPin(pinIN1_izq, canalIN1_izq);
  ledcSetup(canalIN2_izq, freq, resolution);
  ledcAttachPin(pinIN2_izq, canalIN2_izq);
  ledcSetup(canalIN1_der, freq, resolution);
  ledcAttachPin(pinIN1_der, canalIN1_der);
  ledcSetup(canalIN2_der, freq, resolution);
  ledcAttachPin(pinIN2_der, canalIN2_der);
  parar_motores();

  // Encoders CHANGE
  pinMode(pinEncA_izq, INPUT);
  pinMode(pinEncB_izq, INPUT);
  attachInterrupt(digitalPinToInterrupt(pinEncA_izq), manejador_encoder_izq, CHANGE);

  pinMode(pinEncA_der, INPUT);
  pinMode(pinEncB_der, INPUT);
  attachInterrupt(digitalPinToInterrupt(pinEncA_der), manejador_encoder_der, CHANGE);

  // 3x US-016 en ADC1 (compatible con WiFi)
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(pinSonar_izq, INPUT);
  pinMode(pinSonar_cen, INPUT);
  pinMode(pinSonar_der, INPUT);

  inicializar_microros();
  digitalWrite(LED_PIN, HIGH); // LED fijo = conectado a micro_ros_agent y listo

  resetear_odometria_atomico();
  leer_sonares();
  publicar_telemetria_ros();

  ultimo_ciclo_us = micros();

  // Temporizador hardware 50 Hz (ESP32 Core v2.0.2)
  timer = timerBegin(0, 80, true);
  timerAttachInterrupt(timer, &timer_callback, true);
  timerAlarmWrite(timer, (uint64_t)(intervalo_muestreo * 1000.0), true);
  timerAlarmEnable(timer);
}

void loop() {
  // Atiende /cmd_vel y /robot_config sin bloquear el lazo de 50 Hz
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(2)));

  if (onTimer) {
    onTimer = false;

    if (solicitar_reset_odom) {
      solicitar_reset_odom = false;
      resetear_odometria_atomico();
      publicar_telemetria_ros();
    }

    noInterrupts();
    long pos_izq = posicion_cuentas_izq;
    long pos_der = posicion_cuentas_der;
    interrupts();

    unsigned long ahora_us = micros();
    float dt_real = (float)(ahora_us - ultimo_ciclo_us) / 1000000.0f;
    ultimo_ciclo_us = ahora_us;
    if (dt_real < 0.005f) dt_real = Ts;
    else if (dt_real > 0.25f) dt_real = 0.25f;

    long inc_pos_izq = pos_izq - pos_anterior_izq;
    long inc_pos_der = pos_der - pos_anterior_der;
    pos_anterior_izq = pos_izq;
    pos_anterior_der = pos_der;

    vel_cuentas_izq = (float)inc_pos_izq / dt_real;
    vel_cuentas_der = (float)inc_pos_der / dt_real;
    vel_izq         = vel_cuentas_izq * factor_rad;
    vel_der         = vel_cuentas_der * factor_rad;

    actualizar_odometria(inc_pos_izq, inc_pos_der);
    leer_sonares();

    // Watchdog de 1 s sobre /cmd_vel
    if (!hay_cmd_vel_recibido || (millis() - ultimo_cmd_ms > TIMEOUT_CMD_VEL_MS)) {
      v_ref = 0.0;
      w_ref = 0.0;
    } else {
      v_ref = cmd_v_ros;
      w_ref = cmd_w_ros;
    }

    aplicar_MCI(v_ref, w_ref, ref_vel_izq, ref_vel_der);

    if (fabs(ref_vel_izq) < 1e-3 && fabs(ref_vel_der) < 1e-3) {
      resetear_PID(pid_izq);
      resetear_PID(pid_der);
      parar_motores();
    } else {
      float m_izq = calcular_PID(pid_izq, ref_vel_izq, vel_izq, dt_real);
      float m_der = calcular_PID(pid_der, ref_vel_der, vel_der, dt_real);
      actua_motor(canalIN1_izq, canalIN2_izq, m_izq);
      actua_motor(canalIN1_der, canalIN2_der, m_der);
    }

    // Publica /robot_pose y /robot_sonars a 10 Hz
    contador_ciclos_ros++;
    if (contador_ciclos_ros >= CICLOS_PUBLICACION_ROS) {
      contador_ciclos_ros = 0;
      publicar_telemetria_ros();
    }
  }
}
