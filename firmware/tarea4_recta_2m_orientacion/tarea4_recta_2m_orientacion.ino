/*
 * ============================================================================
 *  TAREA 4: RECORRER 2 METROS EN LÍNEA RECTA CON CONTROL DE ORIENTACIÓN
 * ============================================================================
 */

// ----------------------------------------------------------------------------
// 1. LIBRERÍAS
// ----------------------------------------------------------------------------
#include <Arduino.h>
#include <math.h>
#include <config_robot.h> // Pines, PWM, CPR, r_rueda, l_eje, SIGNO_ENC y ganancias PID compartidos

// ----------------------------------------------------------------------------
// 2. PARÁMETROS ESPECÍFICOS DE LA TAREA 4
// ----------------------------------------------------------------------------
const float DISTANCIA_OBJETIVO_M = 2.00;
const float VEL_CRUCERO_M_S      = 0.15;
const float VEL_MINIMA_M_S       = 0.06; // Velocidad mínima al final de la rampa (supera zona muerta)
const float DIST_FRENADO_M       = 0.15; // Últimos 15 cm: deceleración progresiva

// Parámetros del lazo externo proporcional de orientación
const float THETA_OBJETIVO_RAD = 0.0; // Rumbo deseado (rad)
const float K_THETA            = 2.0; // Ganancia proporcional de orientación (1/s)
const float W_CORRECCION_MAX   = 0.8; // Saturación de velocidad angular correctora (rad/s)

bool tarea_finalizada = false; // Bandera que pasa a 'true' al superar x_robot >= 2.00 m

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
float v_ref       = 0.0; // Velocidad lineal deseada del centro del robot (m/s)
float w_ref       = 0.0; // Velocidad angular deseada del robot (rad/s)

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
// 6. ACTUACIÓN L298N, PID MEJORADO, MCI Y ODOMETRÍA POR ARCOS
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

void enviar_telemetria_serie(float t_seg) {
  Serial.print(t_seg, 3);       Serial.print(" ");
  Serial.print(x_robot, 3);     Serial.print(" ");
  Serial.print(y_robot, 3);     Serial.print(" ");
  Serial.print(theta_robot, 4); Serial.print(" ");
  Serial.print(v_ref, 3);       Serial.print(" ");
  Serial.println(w_ref, 3);
}

// ----------------------------------------------------------------------------
// 7. LÓGICA ESPECÍFICA DE LA TAREA 4
// ----------------------------------------------------------------------------
void ejecutar_tarea() {
  // Si ya alcanzó los 2.00 m, se mantiene parado
  if (tarea_finalizada) {
    v_ref = 0.0;
    w_ref = 0.0;
    aplicar_MCI(v_ref, w_ref, ref_vel_izq, ref_vel_der);
    return;
  }

  // Avance restante proyectado sobre el eje +X
  float dist_restante = DISTANCIA_OBJETIVO_M - x_robot;

  if (dist_restante <= 0.0) {
    v_ref            = 0.0;
    w_ref            = 0.0;
    tarea_finalizada = true;
    digitalWrite(LED_PIN, LOW);
  } else {
    // Perfil de velocidad lineal con rampa suave en los últimos 15 cm
    if (dist_restante < DIST_FRENADO_M) {
      float factor = dist_restante / DIST_FRENADO_M;
      v_ref = VEL_MINIMA_M_S + factor * (VEL_CRUCERO_M_S - VEL_MINIMA_M_S);
    } else {
      v_ref = VEL_CRUCERO_M_S;
    }

    // Lazo externo proporcional de orientación sobre theta_robot
    float error_theta = normalizar_angulo(THETA_OBJETIVO_RAD - theta_robot);
    w_ref = constrain(K_THETA * error_theta, -W_CORRECCION_MAX, W_CORRECCION_MAX);
  }

  // Convierte (v_ref, w_ref) en consignas diferenciadas para corregir el rumbo
  aplicar_MCI(v_ref, w_ref, ref_vel_izq, ref_vel_der);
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

  delay(3000); // Pausa de seguridad de 3 s para apoyar el robot inmóvil en la línea de salida

  // Puesta a cero de encoders y odometría justo antes de arrancar
  noInterrupts();
  posicion_cuentas_izq = 0;
  posicion_cuentas_der = 0;
  interrupts();
  pos_anterior_izq = 0;
  pos_anterior_der = 0;
  x_robot = 0.0; y_robot = 0.0; theta_robot = 0.0;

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

    // Evalúa lógica de Tarea 4 (avance + control de rumbo)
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
