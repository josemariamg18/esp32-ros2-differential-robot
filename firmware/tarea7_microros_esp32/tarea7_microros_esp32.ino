/*
 * ============================================================================
 *  TAREA 7 (ESP32): DRIVER MICRO-ROS WIFI (/cmd_vel + /robot_pose)
 * ============================================================================
 */

// ----------------------------------------------------------------------------
// 1. LIBRERÍAS
// ----------------------------------------------------------------------------
#include <Arduino.h>
#include <config_robot.h> // Pines, PWM, CPR, r_rueda, l_eje, SIGNO_ENC, US-016, PID y WiFi compartidos
#include <micro_ros_arduino.h>
#include <stdio.h>
#include <math.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/pose2_d.h>

// ----------------------------------------------------------------------------
// 2. CONFIGURACIÓN WIFI Y MICRO-ROS
// ----------------------------------------------------------------------------
char WIFI_SSID[]     = WIFI_SSID_STR;
char WIFI_PASSWORD[] = WIFI_PASSWORD_STR;
char AGENT_IP[]      = AGENT_IP_STR;
uint32_t AGENT_PORT  = AGENT_PORT_NUM;

const char *NOMBRE_NODO      = "robot_tarea7_microros";
const char *TOPIC_CMD_VEL    = "/cmd_vel";    // Topic de suscripción (Twist)
const char *TOPIC_ROBOT_POSE = "/robot_pose"; // Topic de publicación (Pose2D)

// ----------------------------------------------------------------------------
// 3. PARÁMETROS DE SEGURIDAD (WATCHDOG Y ULTRASONIDOS OPCIONALES)
// ----------------------------------------------------------------------------
const unsigned long TIMEOUT_CMD_VEL_MS = 1000; // Watchdog: frena tras 1.0 s sin recibir /cmd_vel
const float V_MAX_M_S                  = 0.35; // Límite de velocidad lineal (m/s)
const float W_MAX_RAD_S                = 2.50; // Límite de velocidad angular (rad/s)

const bool ACTIVAR_FRENO_ULTRASONIDOS = false; // Activar solo con los 3 US-016 conectados
const float DIST_MAX_CM               = US016_RANGO_MAX_CM;
const float DIST_SAT_FILTRO_CM        = 150.0; // Satura lecturas lejanas para evitar retardo del filtro
const float ALPHA_FILTRO_SONAR        = 0.50;  // Coeficiente del filtro paso bajo exponencial (EMA)
const float DIST_PARADA_CM            = 30.0;  // Bloquea avance si obstáculo < 30 cm
const float DIST_REANUDAR_CM          = 38.0;  // Libera avance si obstáculo > 38 cm
const int CICLOS_LIBRE_PARA_REANUDAR  = 25;    // Ciclos seguidos libres (500 ms)

float dist_izq_cm          = DIST_SAT_FILTRO_CM;
float dist_cen_cm          = DIST_SAT_FILTRO_CM;
float dist_der_cm          = DIST_SAT_FILTRO_CM;
bool obstaculo_frontal     = false;
int contador_ciclos_libres = 0;

// ----------------------------------------------------------------------------
// 4. TEMPORIZACIÓN (50 Hz) Y VARIABLES DE ESTADO
// ----------------------------------------------------------------------------
const float intervalo_muestreo   = 20.0;                        // Periodo de muestreo: 20 ms (50 Hz)
const float Ts                   = intervalo_muestreo / 1000.0; // Tiempo de muestreo en segundos: 0.02 s
const int CICLOS_PUBLICACION_ROS = 5;                           // Publicación /robot_pose cada 100 ms (10 Hz)

unsigned long ultimo_ciclo_us = 0; // Marca temporal real (us) para compensar retrasos WiFi
int contador_ciclos_ros       = 0; // Contador divisor para publicar en ROS a 10 Hz

hw_timer_t *timer     = NULL;
volatile bool onTimer = false;

volatile long posicion_cuentas_izq = 0;
volatile long posicion_cuentas_der = 0;
long pos_anterior_izq = 0;
long pos_anterior_der = 0;

float vel_cuentas_izq = 0.0;
float vel_cuentas_der = 0.0;
float vel_izq         = 0.0;
float vel_der         = 0.0;

float ref_vel_izq = 0.0;
float ref_vel_der = 0.0;
float v_ref       = 0.0; // Velocidad lineal deseada del centro del robot (m/s)
float w_ref       = 0.0; // Velocidad angular deseada del robot (rad/s)

float x_robot     = 0.0; // Posición global X estimada por odometría (m)
float y_robot     = 0.0; // Posición global Y estimada por odometría (m)
float theta_robot = 0.0; // Orientación global theta en [-PI, PI] (rad)

// Consignas recibidas desde ROS 2 (/cmd_vel) y control de watchdog
float cmd_v_ros             = 0.0;
float cmd_w_ros             = 0.0;
unsigned long ultimo_cmd_ms = 0;
bool hay_cmd_vel_recibido   = false;

// ----------------------------------------------------------------------------
// 5. CONTROLADOR PID
// ----------------------------------------------------------------------------
struct EstadoPID {
  float Kp;
  float Ti;
  float Td;
  float termino_integral;
  float vel_anterior;
  float termino_derivativo_filtrado; // Término derivativo tras filtro exponencial paso bajo
  float alpha_filtro;                // Coeficiente del filtro paso bajo (0.3)
};

EstadoPID pid_izq = { PID_KP, PID_TI, PID_TD, 0.0, 0.0, 0.0, PID_ALPHA }; // PID motor izquierdo
EstadoPID pid_der = { PID_KP, PID_TI, PID_TD, 0.0, 0.0, 0.0, PID_ALPHA }; // PID motor derecho

// ----------------------------------------------------------------------------
// 6. OBJETOS MICRO-ROS
// ----------------------------------------------------------------------------
rcl_publisher_t    publisher_pose;
rcl_subscription_t subscriber_cmd_vel;
geometry_msgs__msg__Pose2D msg_pose;
geometry_msgs__msg__Twist  msg_cmd;
rclc_executor_t executor;
rclc_support_t  support;
rcl_allocator_t allocator;
rcl_node_t      node;

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) { error_loop(); } }
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) {} }

// ----------------------------------------------------------------------------
// 7. RUTINAS DE INTERRUPCIÓN HARDWARE
// ----------------------------------------------------------------------------
void IRAM_ATTR manejador_encoder_izq() {
  int estadoB = digitalRead(pinEncB_izq);
  int estadoA = digitalRead(pinEncA_izq);
  if (estadoA != estadoB) {
    posicion_cuentas_izq += SIGNO_ENC_IZQ;
  } else {
    posicion_cuentas_izq -= SIGNO_ENC_IZQ;
  }
}

void IRAM_ATTR manejador_encoder_der() {
  int estadoB = digitalRead(pinEncB_der);
  int estadoA = digitalRead(pinEncA_der);
  if (estadoA != estadoB) {
    posicion_cuentas_der += SIGNO_ENC_DER;
  } else {
    posicion_cuentas_der -= SIGNO_ENC_DER;
  }
}

void IRAM_ATTR timer_callback() {
  onTimer = true; // Dispara el ciclo determinista de 20 ms en loop()
}

// ----------------------------------------------------------------------------
// 8. ACTUACIÓN L298N, PID MEJORADO, MCI Y ODOMETRÍA POR ARCOS
// ----------------------------------------------------------------------------
void actua_motor(int canalIN1, int canalIN2, float m) {
  if (m > 1023.0) {
    m = 1023.0;
  } else if (m < -1023.0) {
    m = -1023.0;
  }

  if (m > 0.0) {                     // Avance
    ledcWrite(canalIN1, (int)m);
    ledcWrite(canalIN2, 0);
  } else if (m < 0.0) {              // Retroceso
    ledcWrite(canalIN1, 0);
    ledcWrite(canalIN2, (int)(-m));
  } else {                           // Parada
    ledcWrite(canalIN1, 0);
    ledcWrite(canalIN2, 0);
  }
}

void parar_motores() {
  actua_motor(canalIN1_izq, canalIN2_izq, 0.0); // Detiene motor izquierdo
  actua_motor(canalIN1_der, canalIN2_der, 0.0); // Detiene motor derecho
}

void resetear_PID(EstadoPID &pid) {
  pid.termino_integral            = 0.0;
  pid.vel_anterior                = 0.0;
  pid.termino_derivativo_filtrado = 0.0;
}

// Recibe dt real para que posibles retrasos del WiFi no alteren Ki/Kd
float calcular_PID(EstadoPID &pid, float ref_vel, float vel_actual, float dt) {
  float Ki = pid.Kp * (dt / pid.Ti);
  float Kd = pid.Kp * (pid.Td / dt);
  float error = ref_vel - vel_actual;

  float P = pid.Kp * error;

  pid.termino_integral += Ki * error;
  // Anti-windup
  if (pid.termino_integral > 1023.0) {
    pid.termino_integral = 1023.0;
  } else if (pid.termino_integral < -1023.0) {
    pid.termino_integral = -1023.0;
  }

  float D_bruto = -Kd * (vel_actual - pid.vel_anterior);
  pid.termino_derivativo_filtrado = pid.alpha_filtro * D_bruto + (1.0 - pid.alpha_filtro) * pid.termino_derivativo_filtrado;

  float m = P + pid.termino_integral + pid.termino_derivativo_filtrado; // Señal de control total
  if (m > 1023.0) {
    m = 1023.0;
  } else if (m < -1023.0) {
    m = -1023.0;
  }

  pid.vel_anterior = vel_actual;
  return m;
}

void error_loop() {
  parar_motores(); // Seguridad: motores apagados si falla la conexión al agente micro-ROS
  while (1) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN)); // Parpadeo rápido = fallo de conexión
    delay(150);
  }
}

float normalizar_angulo(float ang) {
  while (ang > PI) {
    ang -= 2.0 * PI; // Mantiene ángulo <= +PI
  }
  while (ang < -PI) {
    ang += 2.0 * PI; // Mantiene ángulo >= -PI
  }
  return ang;
}

void aplicar_MCI(float v_lineal, float w_angular, float &ref_izq_rad_s, float &ref_der_rad_s) {
  float v_der = v_lineal + w_angular * (l_eje / 2.0);
  float v_izq = v_lineal - w_angular * (l_eje / 2.0);
  ref_der_rad_s = v_der / r_rueda;
  ref_izq_rad_s = v_izq / r_rueda;
}

void actualizar_odometria(long inc_cuentas_izq, long inc_cuentas_der) {
  float s_izq = 2.0 * PI * r_rueda * ((float)inc_cuentas_izq / CPR);
  float s_der = 2.0 * PI * r_rueda * ((float)inc_cuentas_der / CPR);
  float delta_theta = (s_der - s_izq) / l_eje;
  float dx_local, dy_local;
  // Caso rectilíneo (evita 0/0)
  if (fabs(s_der - s_izq) < 1e-6) {
    dx_local = 0.5 * (s_der + s_izq);
    dy_local = 0.0;
  } else { // Caso curvo exacto
    float R_icc = ((s_der + s_izq) / (s_der - s_izq)) * (l_eje / 2.0);
    dx_local = R_icc * sin(delta_theta);
    dy_local = R_icc * (1.0 - cos(delta_theta));
  }

  float c = cos(theta_robot);
  float s = sin(theta_robot);
  x_robot    += dx_local * c - dy_local * s;
  y_robot    += dx_local * s + dy_local * c;
  theta_robot = normalizar_angulo(theta_robot + delta_theta);
}

// ----------------------------------------------------------------------------
// 9. ESCUDO FRONTAL OPCIONAL POR ULTRASONIDOS US-016
// ----------------------------------------------------------------------------
float medir_ultrasonido_cm(int pinOut) {
  uint32_t suma_mv = 0;
  for (int i = 0; i < 4; i++) {
    suma_mv += analogReadMilliVolts(pinOut);
  }
  float mv = (float)suma_mv / 4.0;
  float dist_cm = (mv / US016_VCC_MV) * US016_RANGO_MAX_CM;
  if (dist_cm > DIST_MAX_CM) {
    dist_cm = DIST_MAX_CM;
  }
  return dist_cm;
}

void actualizar_estado_obstaculos() {
  if (!ACTIVAR_FRENO_ULTRASONIDOS) {
    obstaculo_frontal = false;
    return;
  }

  float raw_izq = medir_ultrasonido_cm(pinSonar_izq);
  float raw_cen = medir_ultrasonido_cm(pinSonar_cen);
  float raw_der = medir_ultrasonido_cm(pinSonar_der);

  if (raw_izq > DIST_SAT_FILTRO_CM) {
    raw_izq = DIST_SAT_FILTRO_CM;
  }
  if (raw_cen > DIST_SAT_FILTRO_CM) {
    raw_cen = DIST_SAT_FILTRO_CM;
  }
  if (raw_der > DIST_SAT_FILTRO_CM) {
    raw_der = DIST_SAT_FILTRO_CM;
  }

  // Filtro paso bajo exponencial (EMA) para amortiguar picos y ecos perdidos
  dist_izq_cm = ALPHA_FILTRO_SONAR * raw_izq + (1.0 - ALPHA_FILTRO_SONAR) * dist_izq_cm;
  dist_cen_cm = ALPHA_FILTRO_SONAR * raw_cen + (1.0 - ALPHA_FILTRO_SONAR) * dist_cen_cm;
  dist_der_cm = ALPHA_FILTRO_SONAR * raw_der + (1.0 - ALPHA_FILTRO_SONAR) * dist_der_cm;

  float dist_min = dist_cen_cm;
  if (dist_izq_cm < dist_min) {
    dist_min = dist_izq_cm;
  }
  if (dist_der_cm < dist_min) {
    dist_min = dist_der_cm;
  }

  if (!obstaculo_frontal) {
    if (dist_min < DIST_PARADA_CM) {
      obstaculo_frontal      = true;
      contador_ciclos_libres = 0;
    }
  } else {
    if (dist_min > DIST_REANUDAR_CM) {
      contador_ciclos_libres++;
      if (contador_ciclos_libres >= CICLOS_LIBRE_PARA_REANUDAR) {
        obstaculo_frontal = false;
      }
    } else {
      contador_ciclos_libres = 0;
    }
  }
}

// ----------------------------------------------------------------------------
// 10. MICRO-ROS: CALLBACK DE /cmd_vel, INICIALIZACIÓN Y PUBLICACIÓN
// ----------------------------------------------------------------------------
void callback_cmd_vel(const void *msgin) {
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;

  // Satura consignas entrantes en límites seguros y reinicia el watchdog
  cmd_v_ros            = constrain((float)msg->linear.x,  -V_MAX_M_S,   V_MAX_M_S);
  cmd_w_ros            = constrain((float)msg->angular.z, -W_MAX_RAD_S, W_MAX_RAD_S);
  ultimo_cmd_ms        = millis();
  hay_cmd_vel_recibido = true;
}

void inicializar_microros() {
  Serial.print("Conectando a WiFi: ");
  Serial.println(WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false); // Desactiva ahorro WiFi para evitar latencias en UDP
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  while (WiFi.status() != WL_CONNECTED) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN)); // Parpadeo lento = esperando WiFi
    Serial.print("Esperando WiFi... estado=");
    Serial.println(WiFi.status());
    delay(500);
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
  delay(1000);

  Serial.print("Conectando con micro_ros_agent en ");
  Serial.print(AGENT_IP);
  Serial.print(":");
  Serial.println(AGENT_PORT);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, NOMBRE_NODO, "", &support));

  // Publicador BEST_EFFORT de /robot_pose
  RCCHECK(rclc_publisher_init_best_effort(
    &publisher_pose,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Pose2D),
    TOPIC_ROBOT_POSE));

  // Suscriptor BEST_EFFORT de /cmd_vel
  RCCHECK(rclc_subscription_init_best_effort(
    &subscriber_cmd_vel,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    TOPIC_CMD_VEL));

  // Ejecutor para despachar /cmd_vel
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(
    &executor,
    &subscriber_cmd_vel,
    &msg_cmd,
    &callback_cmd_vel,
    ON_NEW_DATA));
}

void publicar_pose_ros() {
  msg_pose.x     = (double)x_robot;
  msg_pose.y     = (double)y_robot;
  msg_pose.theta = (double)theta_robot;
  RCSOFTCHECK(rcl_publish(&publisher_pose, &msg_pose, NULL));
}

// ----------------------------------------------------------------------------
// 11. LÓGICA ESPECÍFICA DE LA TAREA 7
// ----------------------------------------------------------------------------
void ejecutar_tarea() {
  // Watchdog de seguridad: frena si no llega /cmd_vel durante más de 1 s
  if (!hay_cmd_vel_recibido || (millis() - ultimo_cmd_ms > TIMEOUT_CMD_VEL_MS)) {
    v_ref = 0.0;
    w_ref = 0.0;
  } else {
    v_ref = cmd_v_ros;
    w_ref = cmd_w_ros;

    // Bloquea el avance ante obstáculo frontal si el escudo ultrasónico está activo
    if (obstaculo_frontal && v_ref > 0.0) {
      v_ref = 0.0;
    }
  }

  // Convierte (v_ref, w_ref) a referencias de velocidad angular por rueda
  aplicar_MCI(v_ref, w_ref, ref_vel_izq, ref_vel_der);
}

// ----------------------------------------------------------------------------
// 12. SETUP Y LOOP PRINCIPAL (50 Hz)
// ----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // Inicializa canales PWM de ambos motores
  ledcSetup(canalIN1_izq, freq, resolution);
  ledcAttachPin(pinIN1_izq, canalIN1_izq);
  ledcSetup(canalIN2_izq, freq, resolution);
  ledcAttachPin(pinIN2_izq, canalIN2_izq);
  ledcSetup(canalIN1_der, freq, resolution);
  ledcAttachPin(pinIN1_der, canalIN1_der);
  ledcSetup(canalIN2_der, freq, resolution);
  ledcAttachPin(pinIN2_der, canalIN2_der);
  parar_motores(); // Garantiza partida desde parado

  // Inicializa pines e interrupciones de ambos encoders
  pinMode(pinEncA_izq, INPUT);
  pinMode(pinEncB_izq, INPUT);
  attachInterrupt(digitalPinToInterrupt(pinEncA_izq), manejador_encoder_izq, CHANGE);

  pinMode(pinEncA_der, INPUT);
  pinMode(pinEncB_der, INPUT);
  attachInterrupt(digitalPinToInterrupt(pinEncA_der), manejador_encoder_der, CHANGE);

  // Configura pines ADC1 de los 3 sensores US-016
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(pinSonar_izq, INPUT);
  pinMode(pinSonar_cen, INPUT);
  pinMode(pinSonar_der, INPUT);

  // Conecta al WiFi y registra /robot_pose y /cmd_vel en el agente micro-ROS
  inicializar_microros();
  digitalWrite(LED_PIN, HIGH); // LED fijo = listo para recibir /cmd_vel

  // Puesta a cero de encoders y odometría justo antes de arrancar
  noInterrupts();
  posicion_cuentas_izq = 0;
  posicion_cuentas_der = 0;
  interrupts();
  pos_anterior_izq = 0;
  pos_anterior_der = 0;
  x_robot = 0.0; y_robot = 0.0; theta_robot = 0.0;
  publicar_pose_ros();

  ultimo_ciclo_us = micros();

  // Arranca timer hardware de 20 ms exactos (50 Hz)
  timer = timerBegin(0, 80, true);
  timerAttachInterrupt(timer, &timer_callback, true);
  timerAlarmWrite(timer, (uint64_t)(intervalo_muestreo * 1000.0), true);
  timerAlarmEnable(timer);
}

void loop() {
  // Atiende mensajes entrantes de /cmd_vel con timeout breve (2 ms)
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(2)));

  if (onTimer) {
    onTimer = false;

    // Lectura de contadores de ambos encoders
    noInterrupts();
    long pos_izq = posicion_cuentas_izq;
    long pos_der = posicion_cuentas_der;
    interrupts();

    // Mide el dt real transcurrido para compensar posibles retrasos del WiFi
    unsigned long ahora_us = micros();
    float dt_real = (float)(ahora_us - ultimo_ciclo_us) / 1000000.0;
    ultimo_ciclo_us = ahora_us;
    if (dt_real < 0.005) {
      dt_real = Ts;
    } else if (dt_real > 0.25) {
      dt_real = 0.25;
    }

    // Cálculo de incrementos y velocidades angulares reales (rad/s)
    long inc_pos_izq = pos_izq - pos_anterior_izq;
    long inc_pos_der = pos_der - pos_anterior_der;
    pos_anterior_izq = pos_izq;
    pos_anterior_der = pos_der;

    vel_cuentas_izq = (float)inc_pos_izq / dt_real;
    vel_cuentas_der = (float)inc_pos_der / dt_real;
    vel_izq         = vel_cuentas_izq * factor_rad;
    vel_der         = vel_cuentas_der * factor_rad;

    // Actualización de odometría, ultrasonidos y consignas /cmd_vel
    actualizar_odometria(inc_pos_izq, inc_pos_der);
    actualizar_estado_obstaculos();
    ejecutar_tarea();

    // Lazo PID dual independiente por rueda o parada limpia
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

    // Publicación de pose en micro-ROS a 10 Hz
    contador_ciclos_ros++;
    if (contador_ciclos_ros >= CICLOS_PUBLICACION_ROS) {
      contador_ciclos_ros = 0;
      publicar_pose_ros();
    }
  }
}
