/*
 * ============================================================================
 *  TAREA 3: MOVIMIENTO CIRCULAR CON PUBLICACIÓN DE POSE POR MICRO-ROS (WIFI)
 * ============================================================================
 */

// ----------------------------------------------------------------------------
// 1. LIBRERÍAS
// ----------------------------------------------------------------------------
#include <Arduino.h>
#include <config_robot.h> // Pines, PWM, CPR, r_rueda, l_eje, SIGNO_ENC, PID y WiFi compartidos
#include <micro_ros_arduino.h>
#include <stdio.h>
#include <math.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <geometry_msgs/msg/pose2_d.h>

// ----------------------------------------------------------------------------
// 2. CONFIGURACIÓN WIFI Y MICRO-ROS
// ----------------------------------------------------------------------------
char WIFI_SSID[]     = WIFI_SSID_STR;
char WIFI_PASSWORD[] = WIFI_PASSWORD_STR;
char AGENT_IP[]      = AGENT_IP_STR;
uint32_t AGENT_PORT  = AGENT_PORT_NUM;

const char *NOMBRE_NODO      = "robot_tarea3_circunferencia";
const char *TOPIC_ROBOT_POSE = "/robot_pose"; // Topic donde publica (x, y, theta)

// ----------------------------------------------------------------------------
// 3. PARÁMETROS ESPECÍFICOS DE LA TAREA 3
// ----------------------------------------------------------------------------
const float RADIO_CIRCUNFERENCIA_M = 0.40;
const float W_OBJETIVO_RAD_S       = (2.0 * PI) / 10.0;                         // w = 2*pi/10 rad/s
const float V_OBJETIVO_M_S         = W_OBJETIVO_RAD_S * RADIO_CIRCUNFERENCIA_M; // v_P = w * R
const float DURACION_TAREA_S       = 10.0;
const float SENTIDO_GIRO           = 1.0; // +1.0 antihorario, -1.0 horario

bool tarea_finalizada = false; // Bandera que pasa a 'true' al cumplirse los 10.0 segundos

// ----------------------------------------------------------------------------
// 4. TEMPORIZACIÓN (50 Hz) Y VARIABLES DE ESTADO
// ----------------------------------------------------------------------------
const float intervalo_muestreo   = 20.0;                        // Periodo de muestreo: 20 ms (50 Hz)
const float Ts                   = intervalo_muestreo / 1000.0; // Tiempo de muestreo en segundos: 0.02 s
const int CICLOS_PUBLICACION_ROS = 5;                           // Publicación /robot_pose cada 100 ms (10 Hz)

unsigned long tiempo_inicio   = 0;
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
rcl_publisher_t publisher_pose;
geometry_msgs__msg__Pose2D msg_pose;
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
// 9. MICRO-ROS: INICIALIZACIÓN Y PUBLICACIÓN DE /robot_pose
// ----------------------------------------------------------------------------
void inicializar_microros() {
  // Conexión WiFi con diagnóstico por puerto serie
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

  // Configura el transporte UDP hacia micro_ros_agent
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

  // Publicador BEST_EFFORT (UDP sin espera de ACK para no bloquear el PID a 50 Hz)
  RCCHECK(rclc_publisher_init_best_effort(
    &publisher_pose,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Pose2D),
    TOPIC_ROBOT_POSE));

  Serial.println("micro-ROS OK! Arrancando en 3 s...");
}

void publicar_pose_ros() {
  msg_pose.x     = (double)x_robot;
  msg_pose.y     = (double)y_robot;
  msg_pose.theta = (double)theta_robot;
  RCSOFTCHECK(rcl_publish(&publisher_pose, &msg_pose, NULL));
}

// ----------------------------------------------------------------------------
// 10. LÓGICA ESPECÍFICA DE LA TAREA 3
// ----------------------------------------------------------------------------
void ejecutar_tarea(float t_seg) {
  // Si ya pasaron los 10 s, se mantiene parado
  if (tarea_finalizada) {
    v_ref = 0.0;
    w_ref = 0.0;
    aplicar_MCI(v_ref, w_ref, ref_vel_izq, ref_vel_der);
    return;
  }

  if (t_seg < DURACION_TAREA_S) {
    v_ref = V_OBJETIVO_M_S;
    w_ref = SENTIDO_GIRO * W_OBJETIVO_RAD_S;
  } else {
    v_ref            = 0.0;
    w_ref            = 0.0;
    tarea_finalizada = true;
    digitalWrite(LED_PIN, LOW);
  }

  // Convierte (v_ref, w_ref) en referencias diferenciadas para rueda exterior e interior
  aplicar_MCI(v_ref, w_ref, ref_vel_izq, ref_vel_der);
}

// ----------------------------------------------------------------------------
// 11. SETUP Y LOOP PRINCIPAL (50 Hz)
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

  // Conecta al WiFi y al agente micro-ROS del PC
  inicializar_microros();
  digitalWrite(LED_PIN, HIGH); // LED encendido = micro-ROS listo

  delay(3000); // Pausa de seguridad de 3 s antes de arrancar

  // Puesta a cero de encoders y odometría justo antes de arrancar
  noInterrupts();
  posicion_cuentas_izq = 0;
  posicion_cuentas_der = 0;
  interrupts();
  pos_anterior_izq = 0;
  pos_anterior_der = 0;
  x_robot = 0.0; y_robot = 0.0; theta_robot = 0.0;
  publicar_pose_ros(); // Publica la pose inicial (0, 0, 0)

  tiempo_inicio   = millis();
  ultimo_ciclo_us = micros();

  // Arranca timer hardware de 20 ms exactos (50 Hz)
  timer = timerBegin(0, 80, true);
  timerAttachInterrupt(timer, &timer_callback, true);
  timerAlarmWrite(timer, (uint64_t)(intervalo_muestreo * 1000.0), true);
  timerAlarmEnable(timer);
}

void loop() {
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

    // Actualización de odometría
    actualizar_odometria(inc_pos_izq, inc_pos_der);

    // Evalúa lógica de Tarea 3 con el tiempo transcurrido en segundos
    float t_seg = (float)(millis() - tiempo_inicio) / 1000.0;
    ejecutar_tarea(t_seg);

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
