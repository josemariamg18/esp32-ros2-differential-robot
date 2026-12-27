/*
 * ============================================================================
 *  TAREA 5: SEGUIMIENTO DE TRAYECTORIA (FOLLOW THE CARROT) EN EL ESP32
 * ============================================================================
 */

// ----------------------------------------------------------------------------
// 1. LIBRERÍAS
// ----------------------------------------------------------------------------
#include <Arduino.h>
#include <math.h>
#include <config_robot.h> // Pines, PWM, CPR, r_rueda, l_eje, SIGNO_ENC y ganancias PID compartidos

// ----------------------------------------------------------------------------
// 2. PARÁMETROS ESPECÍFICOS DE LA TAREA 5 (FOLLOW THE CARROT)
// ----------------------------------------------------------------------------
struct Punto2D {
  float x;
  float y;
};

// Trayectoria por defecto: triángulo (0,0) -> (1,1) -> (0,1) -> (0,0)
const Punto2D WAYPOINTS[] = {
  { 0.00, 0.00 },
  { 1.00, 1.00 },
  { 0.00, 1.00 },
  { 0.00, 0.00 }
};
const int NUM_WAYPOINTS = sizeof(WAYPOINTS) / sizeof(WAYPOINTS[0]);

const float VEL_BASE_M_S       = 0.14; // Velocidad lineal base de avance (m/s)
const float K_CARROT           = 0.12; // Ganancia angular [(m/s)/rad]
const float CORRECCION_MAX_M_S = 0.12; // Saturación de corrección diferencial por rueda (m/s)
const float DIST_LOOKAHEAD_M   = 0.25; // Distancia de anticipación del punto zanahoria (m)
const float DIST_CAMBIO_WP_M   = 0.15; // Radio para pasar suavemente al siguiente tramo (m)
const float TOLERANCIA_META_M  = 0.08; // Radio de parada definitiva en el último waypoint (m)

int tramo_actual        = 0;     // Índice del punto inicial A del segmento activo [A -> B]
bool tarea_finalizada   = false; // Bandera que pasa a 'true' al llegar a la meta
float ultimo_error_theta = 0.0;  // Último error angular hacia la zanahoria (rad)

// ----------------------------------------------------------------------------
// 3. TEMPORIZACIÓN (50 Hz) Y VARIABLES DE ESTADO
// ----------------------------------------------------------------------------
const float intervalo_muestreo  = 20.0;                        // Periodo de muestreo: 20 ms (50 Hz)
const float Ts                  = intervalo_muestreo / 1000.0; // Tiempo de muestreo en segundos: 0.02 s
const int CICLOS_TELEMETRIA_SER = 5;                           // Envío por puerto serie cada 100 ms (10 Hz)

unsigned long tiempo_inicio = 0;
int contador_telemetria     = 0; // Contador divisor para enviar telemetría a 10 Hz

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

float x_robot     = 0.0; // Posición global X estimada por odometría (m)
float y_robot     = 0.0; // Posición global Y estimada por odometría (m)
float theta_robot = 0.0; // Orientación global theta en [-PI, PI] (rad)

// ----------------------------------------------------------------------------
// 4. CONTROLADOR PID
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
// 5. RUTINAS DE INTERRUPCIÓN HARDWARE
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
// 6. ACTUACIÓN L298N, PID MEJORADO Y ODOMETRÍA POR ARCOS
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

float calcular_PID(EstadoPID &pid, float ref_vel, float vel_actual) {
  float Ki = pid.Kp * (Ts / pid.Ti);
  float Kd = pid.Kp * (pid.Td / Ts);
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

float normalizar_angulo(float ang) {
  while (ang > PI) {
    ang -= 2.0 * PI; // Mantiene ángulo <= +PI
  }
  while (ang < -PI) {
    ang += 2.0 * PI; // Mantiene ángulo >= -PI
  }
  return ang;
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

void enviar_telemetria_serie(float t_seg) {
  Serial.print(t_seg, 3);              Serial.print(" ");
  Serial.print(x_robot, 3);            Serial.print(" ");
  Serial.print(y_robot, 3);            Serial.print(" ");
  Serial.print(theta_robot, 3);        Serial.print(" ");
  Serial.print(tramo_actual);          Serial.print(" ");
  Serial.println(ultimo_error_theta, 3);
}

// ----------------------------------------------------------------------------
// 7. LÓGICA ESPECÍFICA DE LA TAREA 5 (FOLLOW THE CARROT)
// ----------------------------------------------------------------------------
Punto2D calcular_punto_carrot(Punto2D A, Punto2D B) {
  float vx = B.x - A.x;
  float vy = B.y - A.y;
  float longitud = sqrt(vx * vx + vy * vy);

  // Evita división por cero si coinciden dos waypoints
  if (longitud < 1e-4) {
    return B;
  }

  float ux = vx / longitud;
  float uy = vy / longitud;

  // Proyección del robot sobre el segmento [A -> B]
  float proj = (x_robot - A.x) * ux + (y_robot - A.y) * uy;
  if (proj < 0.0) {
    proj = 0.0;
  }

  // Adelanta el punto zanahoria una distancia DIST_LOOKAHEAD_M sin superar B
  float s_carrot = proj + DIST_LOOKAHEAD_M;
  if (s_carrot > longitud) {
    s_carrot = longitud;
  }

  Punto2D carrot;
  carrot.x = A.x + s_carrot * ux;
  carrot.y = A.y + s_carrot * uy;
  return carrot;
}

void ejecutar_tarea() {
  // Si ya llegó a la meta o no hay waypoints válidos, se mantiene parado
  if (tarea_finalizada || NUM_WAYPOINTS < 2) {
    ref_vel_izq = 0.0;
    ref_vel_der = 0.0;
    return;
  }

  Punto2D A = WAYPOINTS[tramo_actual];
  Punto2D B = WAYPOINTS[tramo_actual + 1];
  float dist_a_B       = hypot(B.x - x_robot, B.y - y_robot);
  bool es_ultimo_tramo = (tramo_actual >= NUM_WAYPOINTS - 2);

  // Criterio de llegada a meta definitiva
  if (es_ultimo_tramo && dist_a_B <= TOLERANCIA_META_M) {
    tarea_finalizada = true;
    ref_vel_izq      = 0.0;
    ref_vel_der      = 0.0;
    digitalWrite(LED_PIN, LOW);
    return;
  }

  // Transición suave al siguiente segmento antes de llegar a B
  if (!es_ultimo_tramo && dist_a_B <= DIST_CAMBIO_WP_M) {
    tramo_actual++;
    A = WAYPOINTS[tramo_actual];
    B = WAYPOINTS[tramo_actual + 1];
  }

  // Punto zanahoria y error angular en [-PI, PI]
  Punto2D carrot       = calcular_punto_carrot(A, B);
  float theta_objetivo = atan2(carrot.y - y_robot, carrot.x - x_robot);
  float error_theta    = normalizar_angulo(theta_objetivo - theta_robot);
  ultimo_error_theta   = error_theta;

  // Ley de control diferencial por rueda
  float correccion = constrain(K_CARROT * error_theta, -CORRECCION_MAX_M_S, CORRECCION_MAX_M_S);
  float v_der = VEL_BASE_M_S + correccion;
  float v_izq = VEL_BASE_M_S - correccion;

  ref_vel_der = v_der / r_rueda;
  ref_vel_izq = v_izq / r_rueda;
}

// ----------------------------------------------------------------------------
// 8. SETUP Y LOOP PRINCIPAL (50 Hz)
// ----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);       // Inicia puerto serie para registro de telemetría
  pinMode(LED_PIN, OUTPUT);   // Configura LED integrado
  digitalWrite(LED_PIN, LOW); // Apagado durante la espera de seguridad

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

  delay(3000); // Pausa de seguridad de 3 s antes de arrancar

  // Puesta a cero de encoders y odometría justo antes de arrancar
  noInterrupts();
  posicion_cuentas_izq = 0;
  posicion_cuentas_der = 0;
  interrupts();
  pos_anterior_izq = 0;
  pos_anterior_der = 0;
  x_robot = 0.0; y_robot = 0.0; theta_robot = 0.0;
  tramo_actual = 0;

  digitalWrite(LED_PIN, HIGH); // LED encendido = ensayo en curso
  tiempo_inicio = millis();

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

    // Cálculo de incrementos y velocidades angulares reales (rad/s)
    long inc_pos_izq = pos_izq - pos_anterior_izq;
    long inc_pos_der = pos_der - pos_anterior_der;
    pos_anterior_izq = pos_izq;
    pos_anterior_der = pos_der;

    vel_cuentas_izq = (float)inc_pos_izq / Ts;
    vel_cuentas_der = (float)inc_pos_der / Ts;
    vel_izq         = vel_cuentas_izq * factor_rad;
    vel_der         = vel_cuentas_der * factor_rad;

    // Actualización de odometría
    actualizar_odometria(inc_pos_izq, inc_pos_der);

    // Evalúa algoritmo Follow the carrot
    ejecutar_tarea();

    // Lazo PID dual independiente por rueda o parada limpia
    if (fabs(ref_vel_izq) < 1e-3 && fabs(ref_vel_der) < 1e-3) {
      resetear_PID(pid_izq);
      resetear_PID(pid_der);
      parar_motores();
    } else {
      float m_izq = calcular_PID(pid_izq, ref_vel_izq, vel_izq);
      float m_der = calcular_PID(pid_der, ref_vel_der, vel_der);
      actua_motor(canalIN1_izq, canalIN2_izq, m_izq);
      actua_motor(canalIN1_der, canalIN2_der, m_der);
    }

    // Telemetría serie a 10 Hz
    contador_telemetria++;
    if (contador_telemetria >= CICLOS_TELEMETRIA_SER) {
      contador_telemetria = 0;
      float t_seg = (float)(millis() - tiempo_inicio) / 1000.0;
      enviar_telemetria_serie(t_seg);
    }
  }
}
