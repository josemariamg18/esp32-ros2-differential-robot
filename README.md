# ESP32 + ROS 2 Differential-Drive Mobile Robot (Lab. Robótica · UMA)

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=flat-square&logo=ros&logoColor=white)
![micro-ROS](https://img.shields.io/badge/micro--ROS-Wi--Fi_UDP-1D4ED8?style=flat-square)
![ESP32](https://img.shields.io/badge/ESP32-Arduino_Core_2.0.2-E7352C?style=flat-square&logo=espressif&logoColor=white)
![C++](https://img.shields.io/badge/C++-Firmware_50_Hz-00599C?style=flat-square&logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.12_%C2%B7_rclpy-3776AB?style=flat-square&logo=python&logoColor=white)
![PWA](https://img.shields.io/badge/Web_Console-PWA_HTTP%2FHTTPS-06B6D4?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-green?style=flat-square)

Robot móvil físico de **tracción diferencial** construido, calibrado y programado desde cero sobre **ESP32**, con núcleo de control en tiempo real a **50 Hz** (modelo cinemático inverso, PID dual de velocidad y odometría exacta por arcos), integración inalámbrica con **micro-ROS / ROS 2 Jazzy**, percepción frontal mediante **3× ultrasonidos analógicos US-016** y una **consola web PWA (`UMA//ROVER ROS2`)** para teleoperación, navegación interactiva y telemetría en vivo.

Desarrollado para la asignatura **Laboratorio de Robótica** del Grado en Ingeniería Electrónica, Robótica y Mecatrónica en la **Universidad de Málaga (UMA)**.

> 🎬 **Vídeo demostrativo completo en YouTube (Tareas 1–7 + Consola Web):** [https://youtu.be/sCQhA04_8Zk](https://youtu.be/sCQhA04_8Zk)

---

## Plataforma física y diseño CAD

| Diseño CAD 3D (Fusion 360) | Prototipo físico ensamblado |
| :---: | :---: |
| ![Diseño CAD del chasis](media/cad_robot_frontal.jpg) | ![Prototipo físico en pruebas](media/robot_real.jpg) |
| Chasis impreso en 3D con soportes para L298N, ESP32, 18650 y arco frontal US-016 | Robot operativo (~80 € en componentes) calibrado experimentalmente en suelo |

---

## Demos reales en pista

| Parada ante obstáculos (Tarea 6 · 2×) | *Follow the carrot* ROS 2 (Tarea 7 · 3×) | Consola Web PWA y RTH (Tarea 8 · 2×) |
| :---: | :---: | :---: |
| ![Demo obstáculos US-016](media/demo_t6_obstaculos.gif) | ![Demo Follow the carrot micro-ROS](media/demo_t7_microros.gif) | ![Demo Consola Web y RTH](media/demo_t8_web_rth.gif) |
| 3× US-016 con filtro EMA e histéresis (`30 / 38 cm`), retomando sin perder odometría | Triángulo de 1 m controlado desde nodo Python `rclpy` (20 Hz) vía `micro_ros_agent` | Interfaz `UMA//ROVER ROS2` en tablet con radar 2D en vivo y Vuelta a Casa autónoma |

---

## Hardware y calibración

Toda la asignación de pines, constantes de encoders, parámetros geométricos y ganancias PID están centralizados en una única cabecera compartida ([`config/config_robot.h`](config/config_robot.h)) que importan las 8 tareas para garantizar coherencia total al compilar.

| Subsistema | Componente / Modelo | Conexión en ESP32 y detalles |
| :--- | :--- | :--- |
| **Unidad de control** | ESP32 DevKit + shield de bornas | Temporizador hardware a **50 Hz** (`Ts = 20 ms`); LED de estado en `GPIO 2` |
| **Etapa de potencia** | Driver puente en H **L298N** | PWM LEDC 10 bits a 1 kHz (`[-1023, 1023]`). Izq.: `GPIO 27/25`; Der.: `GPIO 33/32` |
| **Tracción y encoders** | 2× **JGA25-370** con encoder magnético | Reductora `21.3:1`, `11 PPR` en flanco `CHANGE` (**468.6 cuentas/vuelta**). Izq.: `GPIO 26/14`; Der.: `GPIO 16/17` |
| **Percepción frontal** | 3× ultrasonidos analógicos **US-016** | Alimentación `3.3 V` (rango `3 m`, pin `RANGE` al aire) sobre `ADC1` compatible con Wi-Fi: `GPIO 35` (izq.), `34` (cen.), `39` (der.) |
| **Alimentación** | 2× baterías Li-ion **18650** + DC-DC 12 V → 5 V | Ramas de potencia y lógica separadas con masa común (coste total del robot: **79,86 €**) |

**Parámetros calibrados experimentalmente en suelo:**
- Radio efectivo de rueda: `r_rueda = 0.03515 m` (calibrado sobre recorrido recto de `2.00 m` en Tarea 2)
- Separación centro-centro entre ruedas: `l_eje = 0.224 m` (calibrado mediante ensayos de giro circular en Tarea 3)

---

## Arquitectura de control y comunicaciones

### Núcleo en tiempo real (ESP32 · 50 Hz)

Todas las tareas comparten la misma base determinista ejecutada mediante interrupción hardware cada `20 ms`:

- **Modelo Cinemático Inverso (MCI):** convierte las consignas del punto medio del eje `(v, ω)` en referencias angulares independientes para cada rueda: `ω_der = (v + ω · l/2) / r` y `ω_izq = (v - ω · l/2) / r`.
- **PID dual de velocidad mejorado:** sintonizado en MATLAB (`Kp = 9.0907`, `Ti = 0.069652 s`, `Td = 0.017413 s`) con saturación *anti-windup*, acción derivativa sobre la medida (evita picos ante escalones de referencia) y filtro paso bajo exponencial (`α = 0.3`).
- **Odometría exacta por arcos (`R_ICC`):** calcula los arcos incrementales `(s_izq, s_der)` y la variación angular `Δθ = (s_der - s_izq) / l`, empleando el centro instantáneo de curvatura en tramos curvos y normalizando `θ ∈ [-π, π]`.
- **Seguridad embebida:** pausa inicial de `3 s` con puesta a cero atómica de encoders y odometría antes de arrancar, además de *watchdog* de `1.0 s` sobre `/cmd_vel` en las tareas micro-ROS.

### Arquitectura distribuida ROS 2 / micro-ROS (Tareas 7 y 8)

```mermaid
flowchart LR
    subgraph ESP["ESP32 · Driver Tiempo Real (50 Hz)"]
        E1["MCI + PID Dual + L298N"]
        E2["Encoders + Odometría R_ICC"]
        E3["3× US-016 (ADC1 + EMA)"]
        E4["Watchdog 1.0 s"]
    end

    subgraph AGENT["PC · micro_ros_agent"]
        A1["Puente XRCE-DDS<br/>Wi-Fi UDP :8888"]
    end

    subgraph PC["PC · Nodo ROS 2 Jazzy (20 Hz)"]
        P1["Follow the Carrot (rclpy)<br/>o Servidor Web ROS 2"]
        P2["HTTP :8000 / HTTPS :8443<br/>+ QR de acceso rápido"]
    end

    subgraph CLIENT["Móvil / Tablet / PC"]
        C1["Consola PWA<br/>UMA//ROVER ROS2"]
    end

    ESP -- "/robot_pose (10 Hz)<br/>/robot_sonars (10 Hz)" --> AGENT
    AGENT --> PC
    PC -- "/cmd_vel (20 Hz)<br/>/robot_config" --> AGENT
    AGENT --> ESP
    PC <-->|"REST + Telemetría 10 Hz"| CLIENT
```

### Máquina de estados de seguridad ultrasónica (Tarea 6)

En la Tarea 6 se aplican tres capas de filtrado sobre los tres sensores **US-016** (promediado de 4 lecturas en `analogReadMilliVolts()`, saturación a `150 cm` y filtro EMA) combinadas con una banda de histéresis de `8 cm` y retardo antirrebotes de `500 ms` sin perder la odometría ni el segmento activo:

```mermaid
stateDiagram-v2
    [*] --> Navegando
    Navegando --> Pausado: d_min < 30 cm\n(parada inmediata + reset PID)
    Pausado --> ValidandoDespeje: d_min > 38 cm
    ValidandoDespeje --> Pausado: d_min ≤ 38 cm
    ValidandoDespeje --> Navegando: 25 ciclos seguidos libre (500 ms)\nconservando pose (x, y, θ)
```

---

## Tareas implementadas

| N.º | Tarea | Ejecución | Algoritmo / Ley de control | Código | Vídeo |
| :-: | :--- | :---: | :--- | :--- | :---: |
| **1** | Velocidad constante | ESP32 | `v = 0.10 m/s`, `ω = 0` durante `20.0 s` con PID dual a 50 Hz | [`tarea1_vel_constante.ino`](firmware/tarea1_vel_constante/tarea1_vel_constante.ino) | [0:00](https://youtu.be/sCQhA04_8Zk?t=0) |
| **2** | Recta 2 m sin rumbo | ESP32 | Crucero `0.15 m/s` + rampa lineal últimos `15 cm` hasta `0.06 m/s` | [`tarea2_recta_2m.ino`](firmware/tarea2_recta_2m/tarea2_recta_2m.ino) | [0:24](https://youtu.be/sCQhA04_8Zk?t=24) |
| **3** | Circunferencia micro-ROS | ESP32 → ROS 2 | `R = 0.40 m`, `ω = 2π/10 rad/s` (`10 s`), pub. `/robot_pose` a 10 Hz con `Δt` real | [`tarea3_circunferencia_microros.ino`](firmware/tarea3_circunferencia_microros/tarea3_circunferencia_microros.ino) | [0:41](https://youtu.be/sCQhA04_8Zk?t=41) |
| **4** | Recta 2 m con rumbo | ESP32 | Lazo en cascada P en rumbo (`Kθ = 2.0 s⁻¹`, sat. `±0.8 rad/s`) + rampa | [`tarea4_recta_2m_orientacion.ino`](firmware/tarea4_recta_2m_orientacion/tarea4_recta_2m_orientacion.ino) | [0:57](https://youtu.be/sCQhA04_8Zk?t=57) |
| **5** | *Follow the carrot* | ESP32 | Triángulo `1 m` `(0,0)→(1,1)→(0,1)→(0,0)`, `Ld = 0.25 m`, `v_base ± K·eθ` | [`tarea5_follow_the_carrot.ino`](firmware/tarea5_follow_the_carrot/tarea5_follow_the_carrot.ino) | [1:16](https://youtu.be/sCQhA04_8Zk?t=76) |
| **6** | Parada ante obstáculos | ESP32 | 3× US-016 + EMA + histéresis (`< 30 cm` para / `> 38 cm` durante `500 ms` sigue) | [`tarea6_obstaculos_ultrasonidos.ino`](firmware/tarea6_obstaculos_ultrasonidos/tarea6_obstaculos_ultrasonidos.ino) | [1:42](https://youtu.be/sCQhA04_8Zk?t=102) |
| **7** | *Follow the carrot* ROS 2 | ESP32 ↔ PC | Driver ESP32 + nodo `rclpy` a 20 Hz (`ω = 2Δv / l_eje`) + doble watchdog `1 s` | [`tarea7_microros_esp32.ino`](firmware/tarea7_microros_esp32/tarea7_microros_esp32.ino) · [`follow_the_carrot_ros2.py`](ros2_pc/follow_the_carrot_ros2.py) | [2:15](https://youtu.be/sCQhA04_8Zk?t=135) |
| **8** | Consola Web PWA *(Extra)* | ESP32 ↔ PC ↔ Web | `UMA//ROVER ROS2`: joystick/IMU, radar 2D, *Tap-to-Go*, RTH y ajuste PID en vivo | [`web_robot/`](web_robot/) | [2:44](https://youtu.be/sCQhA04_8Zk?t=164) |

---

## Consola Web PWA — `UMA//ROVER ROS2` (Tarea Extra)

![Interfaz web UMA//ROVER ROS2 en tablet](media/web_robot_ui.png)

Desarrollada en [`web_robot/`](web_robot/) como ampliación distribuida sobre ROS 2 sin dependencias externas pesadas (Python estándar + `rclpy` + HTML5/Canvas), accesible escaneando el código QR que imprime la terminal al arrancar:

- **Conducción multimodo y escudo anticolisión:** joystick táctil, teclado (`WASD` / flechas / `SPACE`), control por inclinación del móvil (giroscopio IMU sobre HTTPS `:8443` con botón *dead-man*) y freno automático configurable usando los tres US-016.
- **Mapa 2D en tiempo real con haces radar:** dibuja la pose `(x, y, θ)`, la estela recorrida, los tres conos ultrasónicos (`-35°`, `0°`, `+35°`) y los obstáculos detectados en rojo.
- **Navegación interactiva y Vuelta a Casa (RTH):** grabación automática de la ruta conducida para regresar autónomamente al origen recorriendo los puntos en orden inverso, además de modo *Tap-to-Go* para enviar al robot a cualquier punto tocado sobre el mapa.
- **Sintonización y telemetría en caliente:** modificación remota de `r_rueda`, `l_eje` y ganancias PID (`Kp`, `Ti`, `Td`) vía `/robot_config` sin recompilar el ESP32, ejecución de tareas desde la interfaz y exportación de registros `.txt` listos para MATLAB.

---

## Interfaz ROS 2 / micro-ROS

| Topic | Tipo de mensaje | QoS | Frecuencia | Dirección y función |
| :--- | :--- | :---: | :---: | :--- |
| `/robot_pose` | `geometry_msgs/msg/Pose2D` | `BEST_EFFORT` (`sensor_data`) | 10 Hz | ESP32 → PC: pose odométrica `(x, y, θ)` |
| `/robot_sonars` | `geometry_msgs/msg/Vector3` | `BEST_EFFORT` (`sensor_data`) | 10 Hz | ESP32 → PC *(Tarea 8)*: distancias US-016 `(izq, cen, der)` en cm |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `BEST_EFFORT` (`sensor_data`) | 20 Hz | PC → ESP32 *(Tareas 7 y 8)*: consignas `linear.x = v`, `angular.z = ω` |
| `/robot_config` | `geometry_msgs/msg/Twist` | `BEST_EFFORT` (`sensor_data`) | Bajo demanda | PC → ESP32 *(Tarea 8)*: ajuste en caliente de `r_rueda`, `l_eje`, PID y reset de odometría |

---

## Estructura del repositorio

```text
esp32-ros2-differential-robot/
├── config/
│   └── config_robot.h                        # Cabecera compartida: pines, PWM, CPR, PID y Wi-Fi (plantilla)
├── firmware/
│   ├── tarea1_vel_constante/                 # Avance recto a velocidad constante (0.10 m/s, 20 s)
│   ├── tarea2_recta_2m/                      # Recta de 2 m con rampa de frenado en los últimos 15 cm
│   ├── tarea3_circunferencia_microros/       # Circunferencia R = 0.40 m publicando /robot_pose
│   ├── tarea4_recta_2m_orientacion/          # Recta de 2 m con lazo en cascada de rumbo (Kθ = 2.0)
│   ├── tarea5_follow_the_carrot/             # Seguimiento de trayectoria triangular en ESP32
│   ├── tarea6_obstaculos_ultrasonidos/       # Navegación con parada/reanudación por 3× US-016
│   └── tarea7_microros_esp32/                # Driver micro-ROS en tiempo real para Tarea 7
├── ros2_pc/
│   └── follow_the_carrot_ros2.py             # Nodo ROS 2 Jazzy (rclpy, 20 Hz) para Tarea 7
├── web_robot/
│   ├── web_robot_esp32/web_robot_esp32.ino   # Driver ESP32 micro-ROS extendido (pose + sonars + config)
│   ├── index.html                            # Consola PWA UMA//ROVER ROS2
│   ├── web_robot_server.py                   # Servidor HTTP/HTTPS + nodo ROS 2 (20 Hz)
│   ├── qr_terminal.py                        # Renderizador UTF-8 de código QR en consola
│   ├── iniciar_web_robot.sh                  # Lanzador 1-clic (micro_ros_agent + servidor web)
│   └── web_robot_params.json                 # Parámetros y waypoints por defecto
├── media/
│   ├── cad_robot_frontal.jpg                 # Modelo CAD 3D (Fusion 360)
│   ├── robot_real.jpg                        # Fotografía del robot físico montado
│   ├── web_robot_ui.png                      # Captura de la consola web UMA//ROVER ROS2
│   ├── demo_t6_obstaculos.gif                # Demo real de parada ante obstáculos (US-016)
│   ├── demo_t7_microros.gif                  # Demo real de Follow the carrot en ROS 2
│   └── demo_t8_web_rth.gif                   # Demo real de la consola web y Vuelta a Casa (RTH)
├── .gitignore
├── LICENSE
└── README.md
```

---

## Instalación y puesta en marcha

### Requisitos

- **Firmware (ESP32):** Arduino IDE con **ESP32 Board Package `v2.0.2`** y librería **`micro_ros_arduino` (`2.0.8-jazzy`)**.
- **PC (Tareas 3, 7 y 8):** Ubuntu 24.04 con **ROS 2 Jazzy**, **`micro_ros_agent`** (UDP puerto `8888`) y Python 3 (`rclpy`).

### 1. Instalar y configurar `config_robot.h`

Copia (o enlaza simbólicamente) [`config/config_robot.h`](config/config_robot.h) como librería local de Arduino y rellena tus credenciales Wi-Fi y la IP local del PC (`hostname -I`):

```bash
mkdir -p ~/Arduino/libraries/RobotConfig/src
cp config/config_robot.h ~/Arduino/libraries/RobotConfig/src/config_robot.h
```

Edita `WIFI_SSID_STR`, `WIFI_PASSWORD_STR` y `AGENT_IP_STR` en `~/Arduino/libraries/RobotConfig/src/config_robot.h` antes de compilar y flashear cualquiera de los sketches `.ino`.

### 2. Ejecutar Tarea 7 (*Follow the carrot* distribuido en ROS 2)

1. Flashea [`firmware/tarea7_microros_esp32/tarea7_microros_esp32.ino`](firmware/tarea7_microros_esp32/tarea7_microros_esp32.ino) en el ESP32.
2. En el PC, lanza el agente micro-ROS y el nodo de seguimiento en dos terminales:

```bash
# Terminal 1: puente micro-ROS UDP
source /opt/ros/jazzy/setup.bash
source ~/microros_ws/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

# Terminal 2: nodo Follow the carrot (20 Hz)
source /opt/ros/jazzy/setup.bash
python3 ros2_pc/follow_the_carrot_ros2.py
```

### 3. Ejecutar Tarea 8 (Consola Web PWA `UMA//ROVER ROS2`)

1. Flashea [`web_robot/web_robot_esp32/web_robot_esp32.ino`](web_robot/web_robot_esp32/web_robot_esp32.ino) en el ESP32.
2. Ejecuta el lanzador en 1 clic en el PC y escanea el código QR desde tu móvil o tablet:

```bash
cd web_robot
chmod +x iniciar_web_robot.sh
./iniciar_web_robot.sh
```

> Para habilitar el control por giroscopio/inclinación (IMU) en iOS/Android, abre la URL HTTPS (`:8443`) que genera automáticamente el servidor con certificado autofirmado local.

---

## Créditos

- **Electrónica, calibración, firmware, ROS 2 y consola web:** José María Martos Gavilán.
- **Diseño CAD 3D del chasis (Fusion 360):** Manuel Díaz Galiano.
- **Asignatura:** *Laboratorio de Robótica* (Prof. Javier Serón Barba) — Departamento de Ingeniería de Sistemas y Automática, Escuela de Ingenierías Industriales, **Universidad de Málaga (UMA)**.
