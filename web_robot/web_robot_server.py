#!/usr/bin/env python3
"""
===============================================================================
 WEB_ROBOT (PARTE B — PC): NODO ROS 2 + SERVIDOR WEB MÓVIL/TABLET (PWA)
===============================================================================
 Unifica en un único script Python (sin dependencias externas aparte de ROS 2):
   1. Nodo ROS 2 (rclpy, QoS BEST_EFFORT):
        - Suscriptor /robot_pose   (geometry_msgs/Pose2D)
        - Suscriptor /robot_sonars (geometry_msgs/Vector3: izq, cen, der en cm)
        - Publicador /cmd_vel      (geometry_msgs/Twist) a 20 Hz
        - Publicador /robot_config (geometry_msgs/Twist: r_rueda, l_eje, reset, PID)
   2. Motor de tareas a 20 Hz:
        T1, T2, T3 (circunferencia ROS 2), T4, T6 (obstáculos US-016),
        T7 (Follow the Carrot ROS 2 con waypoints editables en mapa),
        TELEOP (joystick táctil o volante por inclinación IMU con freno US-016
        y grabación automática de ruta),
        RTH (Vuelta a Casa autónoma recorriendo al revés la ruta grabada).
   3. Servidor dual HTTP (:8000) + HTTPS autofirmado (:8443) para habilitar
      el acelerómetro/giroscopio en Safari iOS y Chrome móvil, con código QR
      en terminal para abrir directo desde móvil o tablet.

 Uso normal (con ESP32 + micro_ros_agent):
   ./iniciar_web_robot.sh
 Uso en simulación local sin robot (para probar la web en tablet/PC):
   python3 web_robot_server.py --sim
===============================================================================
"""

import argparse
import copy
import datetime
import json
import math
import os
import socket
import ssl
import statistics
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

from qr_terminal import render_qr_utf8

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
PARAMS_FILE = os.path.join(BASE_DIR, "web_robot_params.json")
LOGS_DIR = os.path.join(BASE_DIR, "logs")
INDEX_FILE = os.path.join(BASE_DIR, "index.html")
CERT_FILE = os.path.join(BASE_DIR, "web_robot_cert.pem")
KEY_FILE = os.path.join(BASE_DIR, "web_robot_key.pem")
CERT_META_FILE = os.path.join(BASE_DIR, "web_robot_cert.meta")

# Geometría original de los 3 US-016 en el parachoques (±35°)
# Formato: (offset_x_m, offset_y_m, angulo_rad)
SONAR_GEOM = {
    "izq": (0.14,  0.06,  math.radians(35.0)),
    "cen": (0.18,  0.00,  0.0),
    "der": (0.14, -0.06, -math.radians(35.0)),
}

# Obstáculos virtuales solo para modo --sim (permiten probar el radar rojo sin robot)
SIM_OBSTACLES = [
    (0.85, -0.46, 1.15, -0.24),
    (1.45,  0.16, 1.75,  0.42),
    (2.35, -0.25, 2.55,  0.25),
]

# Valores de fábrica sincronizados con config/config_robot.h
DEFAULT_PARAMS = {
    # Geometría y PID del ESP32 (enviados por /robot_config)
    "r_rueda": 0.03515,
    "l_eje": 0.224,
    "pid_kp": 9.0907,
    "pid_ti": 0.069652,
    "pid_td": 0.017413,
    # Navegación T1..T7 y Vuelta a Casa (RTH)
    "vel_base": 0.14,
    "vel_min": 0.07,
    "k_theta": 2.00,
    "k_carrot": 0.12,
    "corr_max": 0.12,
    "dist_lookahead": 0.25,
    "dist_cambio_wp": 0.15,
    "tol_meta": 0.08,
    # Ultrasonidos T6 y escudo manual (sincronizados con tarea6_obstaculos_ultrasonidos.ino)
    "dist_parada_cm": 30.0,
    "dist_reanudar_cm": 38.0,
    # Opciones de ejecución y conducción manual
    "cuenta_atras_3s": True,
    "escudo_teleop": True,
    "bucle_t7": False,
    "vel_teleop_max": 0.20,
    "w_teleop_max": 1.40,
}

DEFAULT_WAYPOINTS = [
    [0.00, 0.00],
    [1.00, 1.00],
    [0.00, 1.00],
    [0.00, 0.00],
]


def norm_ang(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def get_local_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


def ensure_self_signed_cert(hostname: str, local_ip: str) -> bool:
    """Genera (o renueva si cambia la IP) un certificado HTTPS local con openssl."""
    meta = f"{hostname}|{local_ip}"
    if os.path.isfile(CERT_FILE) and os.path.isfile(KEY_FILE) and os.path.isfile(CERT_META_FILE):
        try:
            with open(CERT_META_FILE, "r", encoding="utf-8") as f:
                if f.read().strip() == meta:
                    return True
        except Exception:
            pass

    san = f"DNS:{hostname}.local,DNS:localhost,IP:{local_ip},IP:127.0.0.1"
    cmd = [
        "openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
        "-keyout", KEY_FILE, "-out", CERT_FILE, "-days", "365",
        "-subj", f"/CN={hostname}.local",
        "-addext", f"subjectAltName={san}",
    ]
    try:
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        with open(CERT_META_FILE, "w", encoding="utf-8") as f:
            f.write(meta + "\n")
        return True
    except Exception as exc:
        print(f"[AVISO] No se pudo generar certificado HTTPS local: {exc}")
        return False


def _ray_box_dist(ox: float, oy: float, dx: float, dy: float, box: tuple[float, float, float, float]):
    x0, y0, x1, y1 = box
    tmin, tmax = 0.0, 3.07
    for o, d, b0, b1 in ((ox, dx, x0, x1), (oy, dy, y0, y1)):
        if abs(d) < 1e-9:
            if o < b0 or o > b1:
                return None
        else:
            t1, t2 = (b0 - o) / d, (b1 - o) / d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return None
    return tmin if tmin >= 0.0 else None


class RobotController:
    """Núcleo compartido entre el hilo de ROS 2 (20 Hz) y los servidores HTTP/HTTPS."""

    def __init__(self, sim_mode: bool = False):
        self.lock = threading.RLock()
        self.sim_mode = sim_mode

        self.params = copy.deepcopy(DEFAULT_PARAMS)
        self.waypoints = copy.deepcopy(DEFAULT_WAYPOINTS)
        self._load_params_from_disk()

        # Estado de sensores y odometría recibida del ESP32
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.d_izq = 307.2
        self.d_cen = 307.2
        self.d_der = 307.2
        self.d_izq_raw = 307.2
        self.d_cen_raw = 307.2
        self.d_der_raw = 307.2
        self.d_izq_filt = 150.0
        self.d_cen_filt = 150.0
        self.d_der_filt = 150.0
        self._buf_izq: list[float] = [307.2] * 5
        self._buf_cen: list[float] = [307.2] * 5
        self._buf_der: list[float] = [307.2] * 5
        self.last_pose_time = time.monotonic() if sim_mode else 0.0
        self.last_sonar_time = time.monotonic() if sim_mode else 0.0
        self.pose_timestamps: list[float] = []

        # Consignas y estimación de velocidades de rueda
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.v_izq_rad_s = 0.0
        self.v_der_rad_s = 0.0

        # Estado de la máquina de tareas
        self.modo = "IDLE"
        self.running = False
        self.fase = 0
        self.fase_texto = "En reposo"
        self.t_inicio = 0.0
        self.t_fase = 0.0
        self.countdown_end = 0.0

        # Variables internas de tareas
        self.tramo_actual = 0
        self.dist_recorrida = 0.0
        self.vuelta_t7 = 1
        self.target_theta = 0.0
        self.turn_label = "θ → 0°"
        self.goto_target: list[float] | None = None
        self.goto_waypoints: list[list[float]] = []
        self.waiting_odom_reset = False
        self.last_reset_retry = 0.0
        self.obstaculo_activo = False
        self.ciclos_libres = 0
        self.consec_obs_pkts = 0
        self.consec_free_pkts = 0

        # Teleoperación (Joystick / Volante por inclinación) + grabación de ruta y Vuelta a Casa
        self.teleop_v = 0.0
        self.teleop_w = 0.0
        self.teleop_source = "joystick"
        self.teleop_last_time = 0.0
        self.recorded_path: list[list[float]] = []
        self.rth_waypoints: list[list[float]] = []

        # Historial de trayectoria, detecciones rojas de sensores y log MATLAB
        self.trail: list[list[float]] = []
        self.detected_hits: list[list[float]] = []
        self.log_rows: list[tuple] = []
        self._last_log_t = -1.0

        # Callback para publicar /robot_config hacia el ESP32
        self.on_send_config = None

    # ---- Persistencia JSON en el PC -----------------------------------------
    def _load_params_from_disk(self):
        if os.path.isfile(PARAMS_FILE):
            try:
                with open(PARAMS_FILE, "r", encoding="utf-8") as f:
                    data = json.load(f)
                if isinstance(data.get("params"), dict):
                    for k, v in data["params"].items():
                        if k in self.params:
                            self.params[k] = v
                if isinstance(data.get("waypoints"), list) and len(data["waypoints"]) >= 2:
                    self.waypoints = [[float(p[0]), float(p[1])] for p in data["waypoints"]]
            except Exception as exc:
                print(f"[AVISO] No se pudo leer {PARAMS_FILE}: {exc}")

    def save_params_to_disk(self):
        with self.lock:
            payload = {"params": self.params, "waypoints": self.waypoints}
        with open(PARAMS_FILE, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)

    def push_esp32_config(self, reset_odom: bool = False):
        if self.on_send_config is not None:
            with self.lock:
                p = dict(self.params)
            self.on_send_config(p, reset_odom)
        if self.sim_mode and reset_odom:
            with self.lock:
                self.x = 0.0
                self.y = 0.0
                self.theta = 0.0

    # ---- Callbacks desde ROS 2 ----------------------------------------------
    def update_pose(self, x: float, y: float, theta: float):
        with self.lock:
            now = time.monotonic()
            self.last_pose_time = now
            self.pose_timestamps.append(now)
            cutoff = now - 2.0
            while self.pose_timestamps and self.pose_timestamps[0] < cutoff:
                self.pose_timestamps.pop(0)

            if self.waiting_odom_reset:
                if math.hypot(x, y) < 0.05:
                    self.waiting_odom_reset = False
                    self.x = x
                    self.y = y
                    self.theta = norm_ang(theta)
                    self.dist_recorrida = 0.0
                return

            step_dist = math.hypot(x - self.x, y - self.y)
            self.x = x
            self.y = y
            self.theta = norm_ang(theta)

            if self.running and self.modo == "T2" and self.countdown_end == 0.0 and step_dist < 0.25:
                self.dist_recorrida += step_dist

    def _process_sonar_packet(self, d_izq: float, d_cen: float, d_der: float):
        """Procesa un paquete NUEVO de 10 Hz: filtra picos (mediana + EMA) para radar y frenado."""
        self.d_izq_raw = d_izq
        self.d_cen_raw = d_cen
        self.d_der_raw = d_der
        raw_izq = min(d_izq, 150.0)
        raw_cen = min(d_cen, 150.0)
        raw_der = min(d_der, 150.0)
        alpha = 0.65
        self.d_izq_filt = alpha * raw_izq + (1.0 - alpha) * self.d_izq_filt
        self.d_cen_filt = alpha * raw_cen + (1.0 - alpha) * self.d_cen_filt
        self.d_der_filt = alpha * raw_der + (1.0 - alpha) * self.d_der_filt
        self._buf_izq = (self._buf_izq + [d_izq])[-5:]
        self._buf_cen = (self._buf_cen + [d_cen])[-5:]
        self._buf_der = (self._buf_der + [d_der])[-5:]
        self.d_izq = statistics.median(self._buf_izq)
        self.d_cen = statistics.median(self._buf_cen)
        self.d_der = statistics.median(self._buf_der)

        vals = [d for d in (d_izq, d_cen, d_der) if d > 5.0]
        d_min = min(vals) if vals else 307.2
        d_stop = float(self.params["dist_parada_cm"])
        d_res = float(self.params["dist_reanudar_cm"])

        if d_min < d_stop:
            self.consec_obs_pkts += 1
            self.consec_free_pkts = 0
        elif d_min > d_res:
            self.consec_free_pkts += 1
            self.consec_obs_pkts = 0
        else:
            self.consec_obs_pkts = 0
            self.consec_free_pkts = 0

    def update_sonars(self, d_izq: float, d_cen: float, d_der: float):
        with self.lock:
            self._process_sonar_packet(d_izq, d_cen, d_der)
            self.last_sonar_time = time.monotonic()

    # ---- Comandos desde la Web ----------------------------------------------
    def reset_odom_and_trail(self):
        with self.lock:
            self.trail = []
            self.detected_hits = []
            self.recorded_path = []
            self.rth_waypoints = []
            self.goto_target = None
            self.goto_waypoints = []
            self.log_rows = []
            self.dist_recorrida = 0.0
            if self.sim_mode:
                self.x = 0.0
                self.y = 0.0
                self.theta = 0.0
        self.push_esp32_config(reset_odom=True)

    def clear_recorded_route(self):
        with self.lock:
            self.recorded_path = [[round(self.x, 3), round(self.y, 3)]] if self.modo == "TELEOP" else []
            self.rth_waypoints = []

    def copy_route_to_waypoints(self) -> list[list[float]]:
        with self.lock:
            if len(self.recorded_path) < 2:
                raise ValueError("Aún no hay una ruta grabada (conduce un poco primero)")
            self.waypoints = copy.deepcopy(self.recorded_path)
            wps = copy.deepcopy(self.waypoints)
        self.save_params_to_disk()
        return wps

    def stop(self, reason: str = "Parado por usuario"):
        with self.lock:
            self.running = False
            self.modo = "IDLE"
            self.v_cmd = 0.0
            self.w_cmd = 0.0
            self.teleop_v = 0.0
            self.teleop_w = 0.0
            self.countdown_end = 0.0
            self.obstaculo_activo = False
            self.goto_target = None
            self.goto_waypoints = []
            self.fase = 0
            self.fase_texto = reason

    def start_turn(self, delta_deg: float | None = None, absolute_deg: float | None = None):
        now = time.monotonic()
        with self.lock:
            if absolute_deg is not None:
                target = norm_ang(math.radians(absolute_deg))
                label = f"θ → {absolute_deg:.0f}°"
            else:
                deg = float(delta_deg or 0.0)
                target = norm_ang(self.theta + math.radians(deg))
                label = f"Giro {deg:+.0f}°"
            err = norm_ang(target - self.theta)
            if abs(err) <= math.radians(2.5):
                raise ValueError(f"El robot ya está alineado ({label})")
            self.modo = "TURN_TO"
            self.target_theta = target
            self.turn_label = label
            self.goto_target = None
            self.goto_waypoints = []
            self.running = True
            self.fase = 0
            self.obstaculo_activo = False
            self.ciclos_libres = 0
            self.v_cmd = 0.0
            self.w_cmd = 0.0
            self.waiting_odom_reset = False
            self.countdown_end = 0.0
            self.t_inicio = now
            self.t_fase = now
            self.fase_texto = f"{label} ({math.degrees(err):+.1f}°)"

    def start_goto(self, tx: float, ty: float):
        now = time.monotonic()
        with self.lock:
            dist = math.hypot(tx - self.x, ty - self.y)
            if dist <= float(self.params["tol_meta"]):
                raise ValueError("El robot ya está en ese punto")
            dest = [round(tx, 3), round(ty, 3)]
            self.goto_target = dest
            self.goto_waypoints = [[round(self.x, 3), round(self.y, 3)], dest]
            self.rth_waypoints = []
            self.modo = "GOTO"
            self.running = True
            self.fase = 0  # Fase 0: girar hacia el destino; Fase 1: Follow the Carrot
            self.tramo_actual = 0
            self.obstaculo_activo = False
            self.ciclos_libres = 0
            self.v_cmd = 0.0
            self.w_cmd = 0.0
            self.waiting_odom_reset = False
            self.countdown_end = 0.0
            self.t_inicio = now
            self.t_fase = now
            self.fase_texto = f"Ir a ({dest[0]:.2f}, {dest[1]:.2f}) · Girando..."

    def start_mode(self, modo: str):
        modo = modo.upper()
        valid = {"T1", "T2", "T3", "T4", "T6", "T7", "TELEOP", "RTH", "ZERO_THETA"}
        if modo not in valid:
            raise ValueError(f"Modo desconocido: {modo}")

        if modo == "ZERO_THETA":
            self.start_turn(absolute_deg=0.0)
            return

        now = time.monotonic()
        with self.lock:
            if modo == "RTH":
                # Vuelta a casa: NO resetea odometría; recorre la ruta grabada en sentido inverso
                pts = list(reversed(self.recorded_path)) if len(self.recorded_path) >= 2 else [[0.0, 0.0]]
                cur = [round(self.x, 3), round(self.y, 3)]
                rth = [cur]
                for pt in pts:
                    if math.hypot(pt[0] - rth[-1][0], pt[1] - rth[-1][1]) >= 0.08:
                        rth.append([pt[0], pt[1]])
                home = self.recorded_path[0] if len(self.recorded_path) >= 1 else [0.0, 0.0]
                if math.hypot(home[0] - rth[-1][0], home[1] - rth[-1][1]) >= 0.04:
                    rth.append([home[0], home[1]])
                if len(rth) < 2 or math.hypot(home[0] - self.x, home[1] - self.y) <= float(self.params["tol_meta"]):
                    raise ValueError("El robot ya está en el punto de inicio")
                self.rth_waypoints = rth
                self.modo = "RTH"
                self.running = True
                self.fase = 0  # Fase 0: girar hacia el primer punto de vuelta; Fase 1: Follow the Carrot
                self.tramo_actual = 0
                self.obstaculo_activo = False
                self.ciclos_libres = 0
                self.v_cmd = 0.0
                self.w_cmd = 0.0
                self.waiting_odom_reset = False
                self.countdown_end = 0.0
                self.t_inicio = now
                self.t_fase = now
                self.fase_texto = "Vuelta a casa · Girando hacia la ruta..."
                return

            self.modo = modo
            self.running = True
            self.fase = 0
            self.tramo_actual = 0
            self.dist_recorrida = 0.0
            self.vuelta_t7 = 1
            self.goto_target = None
            self.goto_waypoints = []
            self.obstaculo_activo = False
            self.ciclos_libres = 0
            self.v_cmd = 0.0
            self.w_cmd = 0.0
            self.teleop_v = 0.0
            self.teleop_w = 0.0
            self.rth_waypoints = []

            if modo != "TELEOP":
                self.trail = []
                self.detected_hits = []
                self.log_rows = []
                self._last_log_t = -1.0
                self.x = 0.0
                self.y = 0.0
                self.theta = 0.0
                self.waiting_odom_reset = not self.sim_mode
                self.last_reset_retry = now
            else:
                self.waiting_odom_reset = False
                if len(self.recorded_path) == 0:
                    self.recorded_path = [[round(self.x, 3), round(self.y, 3)]]

            use_cd = bool(self.params["cuenta_atras_3s"]) and (modo != "TELEOP")
            self.countdown_end = (now + 3.0) if use_cd else 0.0
            self.t_inicio = now + (3.0 if use_cd else 0.0)
            self.t_fase = self.t_inicio
            self.fase_texto = "Cuenta atrás 3 s..." if use_cd else f"Ejecutando {modo}"

        if modo != "TELEOP":
            self.push_esp32_config(reset_odom=True)

    def set_teleop(self, norm_v: float, norm_w: float, source: str = "joystick"):
        with self.lock:
            if self.modo != "TELEOP" or not self.running:
                self.modo = "TELEOP"
                self.running = True
                self.countdown_end = 0.0
                self.waiting_odom_reset = False
                self.t_inicio = time.monotonic()
                if len(self.recorded_path) == 0:
                    self.recorded_path = [[round(self.x, 3), round(self.y, 3)]]
            self.goto_target = None
            self.goto_waypoints = []
            self.teleop_source = source if source in ("tilt", "keyboard") else "joystick"
            vmax = float(self.params["vel_teleop_max"])
            wmax = float(self.params["w_teleop_max"])
            self.teleop_v = clamp(norm_v, -1.0, 1.0) * vmax
            self.teleop_w = clamp(norm_w, -1.0, 1.0) * wmax
            self.teleop_last_time = time.monotonic()

    # ---- Utilidades de control y radar --------------------------------------
    def _eval_obstacle_hysteresis(self) -> bool:
        # Lógica de Tarea 6: parada inmediata < dist_parada_cm (30 cm)
        # y reanudación tras 10 ciclos libres (500 ms a 20 Hz) > dist_reanudar_cm (38 cm).
        d_min = min(self.d_izq_filt, self.d_cen_filt, self.d_der_filt)
        d_stop = float(self.params["dist_parada_cm"])
        d_res = float(self.params["dist_reanudar_cm"])
        if not self.obstaculo_activo:
            if d_min < d_stop:
                self.obstaculo_activo = True
                self.ciclos_libres = 0
        else:
            if d_min > d_res:
                self.ciclos_libres += 1
                if self.ciclos_libres >= 10:
                    self.obstaculo_activo = False
            else:
                self.ciclos_libres = 0
        return self.obstaculo_activo

    def _uses_sonars_now(self) -> bool:
        if self.modo == "T6":
            return True
        if self.modo in ("TELEOP", "RTH", "GOTO") and bool(self.params["escudo_teleop"]):
            return True
        return False

    def _record_sensor_hits(self):
        """Proyecta solo detecciones cercanas y estables (< 55 cm tras mediana de 5 muestras)."""
        if not self._uses_sonars_now():
            return
        max_hit_cm = max(55.0, float(self.params["dist_parada_cm"]) + 25.0)
        c, s = math.cos(self.theta), math.sin(self.theta)
        readings = (
            ("izq", self.d_izq, self._buf_izq),
            ("cen", self.d_cen, self._buf_cen),
            ("der", self.d_der, self._buf_der),
        )
        for key, d_cm, buf in readings:
            # Solo pinta punto rojo si el objeto está cerca Y al menos 3 de las últimas 5 muestras coinciden
            cerca_count = sum(1 for v in buf if 7.0 < v < max_hit_cm)
            if 7.0 < d_cm < max_hit_cm and cerca_count >= 3:
                ox, oy, ang_rel = SONAR_GEOM[key]
                sx = self.x + ox * c - oy * s
                sy = self.y + ox * s + oy * c
                ang = self.theta + ang_rel
                d_m = d_cm / 100.0
                hx = round(sx + d_m * math.cos(ang), 3)
                hy = round(sy + d_m * math.sin(ang), 3)
                # Evitar acumulación de puntos muy juntos (< 6 cm)
                dup = False
                for ex, ey in self.detected_hits:
                    if math.hypot(hx - ex, hy - ey) < 0.06:
                        dup = True
                        break
                if not dup:
                    self.detected_hits.append([hx, hy])
                    if len(self.detected_hits) > 65:
                        self.detected_hits.pop(0)

    def _update_sim_sonars(self):
        c, s = math.cos(self.theta), math.sin(self.theta)
        out = {}
        for key, (ox, oy, ang_rel) in SONAR_GEOM.items():
            sx = self.x + ox * c - oy * s
            sy = self.y + ox * s + oy * c
            best = 3.072
            for da in (-8.0, 0.0, 8.0):
                ang = self.theta + ang_rel + math.radians(da)
                dx, dy = math.cos(ang), math.sin(ang)
                for box in SIM_OBSTACLES:
                    t = _ray_box_dist(sx, sy, dx, dy, box)
                    if t is not None and t < best:
                        best = t
            out[key] = best * 100.0
        self._process_sonar_packet(out["izq"], out["cen"], out["der"])

    def _follow_the_carrot(self, waypoints: list[list[float]]) -> tuple[float, float, bool]:
        if len(waypoints) < 2:
            return 0.0, 0.0, True

        ax, ay = waypoints[self.tramo_actual]
        bx, by = waypoints[self.tramo_actual + 1]
        dist_b = math.hypot(bx - self.x, by - self.y)
        es_ultimo = self.tramo_actual >= (len(waypoints) - 2)

        if es_ultimo and dist_b <= float(self.params["tol_meta"]):
            return 0.0, 0.0, True

        if (not es_ultimo) and dist_b <= float(self.params["dist_cambio_wp"]):
            self.tramo_actual += 1
            ax, ay = waypoints[self.tramo_actual]
            bx, by = waypoints[self.tramo_actual + 1]

        vx, vy = bx - ax, by - ay
        long_seg = math.hypot(vx, vy)
        if long_seg < 1e-4:
            cx, cy = bx, by
        else:
            ux, uy = vx / long_seg, vy / long_seg
            proj = max(0.0, (self.x - ax) * ux + (self.y - ay) * uy)
            s_c = min(long_seg, proj + float(self.params["dist_lookahead"]))
            cx, cy = ax + s_c * ux, ay + s_c * uy

        th_obj = math.atan2(cy - self.y, cx - self.x)
        err_th = norm_ang(th_obj - self.theta)
        corr = clamp(float(self.params["k_carrot"]) * err_th,
                     -float(self.params["corr_max"]),
                     float(self.params["corr_max"]))
        v = float(self.params["vel_base"])
        l_eje = max(0.05, float(self.params["l_eje"]))
        w = (2.0 * corr) / l_eje
        return v, w, False

    def _straight_x(self, target_x: float, keep_lane_y: bool = True, vel_override: float | None = None) -> tuple[float, float, bool]:
        rem = target_x - self.x
        if rem <= 0.02:
            return 0.0, 0.0, True
        v_base = float(vel_override) if vel_override is not None else float(self.params["vel_base"])
        v_min = min(float(self.params["vel_min"]), v_base)
        v = v_base if rem > 0.15 else v_min + (rem / 0.15) * (v_base - v_min)
        err_th = norm_ang(0.0 - self.theta)
        k_th = float(self.params["k_theta"])
        w = clamp(k_th * err_th - (1.5 * self.y if keep_lane_y else 0.0), -0.8, 0.8)
        return v, w, False

    # ---- Paso de control a 20 Hz --------------------------------------------
    def step(self, dt: float = 0.05) -> tuple[float, float]:
        now = time.monotonic()
        with self.lock:
            if self.sim_mode:
                self._update_sim_sonars()
                self.last_pose_time = now
                self.last_sonar_time = now

            if not self.running or self.modo == "IDLE":
                self.v_cmd, self.w_cmd = 0.0, 0.0
                self._update_wheel_estimates()
                return 0.0, 0.0

            if self.waiting_odom_reset:
                if (now - self.last_reset_retry) >= 0.20:
                    self.last_reset_retry = now
                    self.push_esp32_config(reset_odom=True)
                if self.countdown_end == 0.0 and (now - self.t_inicio) < 1.0:
                    self.fase_texto = "Sincronizando reset de odometría..."
                    self.v_cmd, self.w_cmd = 0.0, 0.0
                    self._update_wheel_estimates()
                    return 0.0, 0.0
                elif self.countdown_end == 0.0:
                    self.waiting_odom_reset = False

            if self.countdown_end > 0.0:
                rem_cd = self.countdown_end - now
                if rem_cd > 0.0:
                    self.fase_texto = f"Arrancando en {rem_cd:.1f} s..."
                    self.v_cmd, self.w_cmd = 0.0, 0.0
                    self._update_wheel_estimates()
                    return 0.0, 0.0
                self.countdown_end = 0.0
                self.dist_recorrida = 0.0
                self.t_inicio = now
                self.t_fase = now

            if (not self.sim_mode) and (now - self.last_pose_time > 1.5):
                self.fase_texto = "Esperando señal /robot_pose del ESP32..."
                self.v_cmd, self.w_cmd = 0.0, 0.0
                self._update_wheel_estimates()
                return 0.0, 0.0

            t_run = now - self.t_inicio
            v, w = 0.0, 0.0
            finished = False

            if self.modo == "T1":
                self.fase_texto = f"T1 · Recta 0.10 m/s ({t_run:.1f} / 20.0 s)"
                if t_run >= 20.0:
                    finished = True
                else:
                    v, w = 0.10, 0.0

            elif self.modo == "T2":
                rem = 2.00 - self.dist_recorrida
                self.fase_texto = f"T2 · Recta 2 m sin rumbo ({self.dist_recorrida:.2f} m)"
                if rem <= 0.0:
                    finished = True
                else:
                    v = 0.15 if rem > 0.15 else 0.06 + (rem / 0.15) * (0.15 - 0.06)
                    w = 0.0

            elif self.modo == "T3":
                self.fase_texto = f"T3 · Circunferencia R=0.4 m ({t_run:.1f} / 10.0 s)"
                if t_run >= 10.0:
                    finished = True
                else:
                    w = (2.0 * math.pi) / 10.0
                    v = w * 0.40

            elif self.modo == "T4":
                v, w, done = self._straight_x(2.00, keep_lane_y=False)
                self.fase_texto = f"T4 · Recta 2 m con rumbo ({self.x:.2f} m)"
                if done:
                    finished = True

            elif self.modo == "T6":
                obs = self._eval_obstacle_hysteresis()
                if obs:
                    v, w = 0.0, 0.0
                    self.fase_texto = f"T6 · PAUSADO por obstáculo ({min(self.d_izq, self.d_cen, self.d_der):.0f} cm)"
                else:
                    v, w, done = self._straight_x(2.00, keep_lane_y=False, vel_override=0.10)
                    self.fase_texto = f"T6 · Vía libre ({self.x:.2f} / 2.00 m)"
                    if done:
                        finished = True

            elif self.modo == "T7":
                v, w, done = self._follow_the_carrot(self.waypoints)
                if done and bool(self.params.get("bucle_t7", False)) and len(self.waypoints) >= 2:
                    self.tramo_actual = 0
                    self.vuelta_t7 += 1
                    done = False
                sufijo = f" · Vuelta {self.vuelta_t7}" if bool(self.params.get("bucle_t7", False)) else ""
                self.fase_texto = f"T5/T7 · Follow the Carrot (tramo {self.tramo_actual + 1}/{max(1, len(self.waypoints) - 1)}{sufijo})"
                if done:
                    finished = True

            elif self.modo == "TELEOP":
                etiqueta = {"tilt": "Volante IMU", "keyboard": "Teclado"}.get(self.teleop_source, "Joystick")
                if (now - self.teleop_last_time) > 0.5:
                    v, w = 0.0, 0.0
                    self.fase_texto = f"{etiqueta} · En espera ({len(self.recorded_path)} pts grabados)"
                else:
                    v, w = self.teleop_v, self.teleop_w
                    if bool(self.params["escudo_teleop"]) and self._eval_obstacle_hysteresis() and v > 0.0:
                        v = 0.0
                        self.fase_texto = f"{etiqueta} · Freno anticolisión US-016 activo"
                    else:
                        self.fase_texto = f"{etiqueta} · v={v:+.2f} m/s · w={w:+.2f} rad/s"

                # Grabación automática de la ruta (cada 12 cm de avance real)
                if len(self.recorded_path) == 0:
                    self.recorded_path.append([round(self.x, 3), round(self.y, 3)])
                else:
                    lx, ly = self.recorded_path[-1]
                    if math.hypot(self.x - lx, self.y - ly) >= 0.12:
                        self.recorded_path.append([round(self.x, 3), round(self.y, 3)])
                        if len(self.recorded_path) > 400:
                            self.recorded_path.pop(0)

            elif self.modo in ("ZERO_THETA", "TURN_TO"):
                err = norm_ang(self.target_theta - self.theta)
                if abs(err) <= math.radians(2.5):
                    finished = True
                else:
                    w = clamp(2.0 * err, -0.95, 0.95)
                    if abs(w) < 0.48:
                        w = 0.48 if err >= 0.0 else -0.48
                    v = 0.0
                    self.fase_texto = f"{self.turn_label} · err {math.degrees(err):+.1f}°"

            elif self.modo == "GOTO":
                if not self.goto_waypoints or len(self.goto_waypoints) < 2:
                    finished = True
                elif self.fase == 0:
                    tx, ty = self.goto_waypoints[1]
                    th_obj = math.atan2(ty - self.y, tx - self.x)
                    err = norm_ang(th_obj - self.theta)
                    if abs(err) <= math.radians(12.0):
                        self.fase = 1
                        self.t_fase = now
                    else:
                        w = clamp(2.0 * err, -0.95, 0.95)
                        if abs(w) < 0.50:
                            w = 0.50 if err >= 0.0 else -0.50
                        v = 0.0
                        self.fase_texto = f"Ir a ({tx:.2f}, {ty:.2f}) · Girando ({math.degrees(err):+.0f}°)"
                else:
                    tx, ty = self.goto_waypoints[1]
                    if bool(self.params["escudo_teleop"]) and self._eval_obstacle_hysteresis():
                        v, w = 0.0, 0.0
                        self.fase_texto = f"Ir a ({tx:.2f}, {ty:.2f}) · PAUSADO obstáculo ({min(self.d_izq, self.d_cen, self.d_der):.0f} cm)"
                    else:
                        v, w, done = self._follow_the_carrot(self.goto_waypoints)
                        dist_rem = math.hypot(tx - self.x, ty - self.y)
                        self.fase_texto = f"Ir a ({tx:.2f}, {ty:.2f}) · quedan {dist_rem:.2f} m"
                        if done:
                            finished = True

            elif self.modo == "RTH":
                if self.fase == 0:
                    # Gira en el sitio apuntando al primer punto de retorno
                    tx, ty = self.rth_waypoints[1]
                    th_obj = math.atan2(ty - self.y, tx - self.x)
                    err = norm_ang(th_obj - self.theta)
                    if abs(err) <= math.radians(12.0):
                        self.fase = 1
                        self.t_fase = now
                    else:
                        w = clamp(2.0 * err, -0.95, 0.95)
                        if abs(w) < 0.50:
                            w = 0.50 if err >= 0.0 else -0.50
                        v = 0.0
                        self.fase_texto = f"Vuelta a casa · Girando ({math.degrees(err):+.0f}°)"
                else:
                    if bool(self.params["escudo_teleop"]) and self._eval_obstacle_hysteresis():
                        v, w = 0.0, 0.0
                        self.fase_texto = f"Vuelta a casa · PAUSADO por obstáculo ({min(self.d_izq, self.d_cen, self.d_der):.0f} cm)"
                    else:
                        v, w, done = self._follow_the_carrot(self.rth_waypoints)
                        self.fase_texto = f"Vuelta a casa · Tramo {self.tramo_actual + 1}/{max(1, len(self.rth_waypoints) - 1)}"
                        if done:
                            finished = True

            if finished:
                self.running = False
                self.v_cmd, self.w_cmd = 0.0, 0.0
                if self.modo == "RTH":
                    self.fase_texto = "Vuelta a casa completada"
                elif self.modo in ("ZERO_THETA", "TURN_TO"):
                    self.fase_texto = f"{self.turn_label} completado"
                elif self.modo == "GOTO":
                    dest = self.goto_target
                    self.goto_target = None
                    self.goto_waypoints = []
                    self.fase_texto = f"Llegada a ({dest[0]:.2f}, {dest[1]:.2f})" if dest else "Destino alcanzado"
                else:
                    self.fase_texto = f"{self.modo} completada"
            else:
                self.v_cmd, self.w_cmd = v, w

            if self.sim_mode:
                old_x, old_y = self.x, self.y
                self.x += self.v_cmd * math.cos(self.theta) * dt
                self.y += self.v_cmd * math.sin(self.theta) * dt
                self.theta = norm_ang(self.theta + self.w_cmd * dt)
                if self.modo == "T2":
                    self.dist_recorrida += math.hypot(self.x - old_x, self.y - old_y)

            self._update_wheel_estimates()

            # Registro de trayectoria, detecciones de sensores y log MATLAB (~10 Hz)
            if (now - self._last_log_t) >= 0.095:
                self._last_log_t = now
                self._record_sensor_hits()
                if len(self.trail) == 0 or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 0.015:
                    self.trail.append([round(self.x, 3), round(self.y, 3), 1 if self.v_cmd < -0.01 else 0])
                    if len(self.trail) > 1500:
                        self.trail.pop(0)
                self.log_rows.append((
                    round(t_run, 3), round(self.x, 4), round(self.y, 4), round(self.theta, 4),
                    round(self.v_cmd, 3), round(self.w_cmd, 3),
                    round(self.d_izq, 1), round(self.d_cen, 1), round(self.d_der, 1),
                    self.fase,
                ))
                if len(self.log_rows) > 5000:
                    self.log_rows.pop(0)

            return self.v_cmd, self.w_cmd

    def _update_wheel_estimates(self):
        r = max(0.01, float(self.params["r_rueda"]))
        l = max(0.05, float(self.params["l_eje"]))
        self.v_izq_rad_s = (self.v_cmd - self.w_cmd * l / 2.0) / r
        self.v_der_rad_s = (self.v_cmd + self.w_cmd * l / 2.0) / r

    def _recorded_length_m(self) -> float:
        total = 0.0
        for i in range(1, len(self.recorded_path)):
            a, b = self.recorded_path[i - 1], self.recorded_path[i]
            total += math.hypot(b[0] - a[0], b[1] - a[1])
        return total

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self.lock:
            connected = True if self.sim_mode else ((now - self.last_pose_time) < 1.5)
            cutoff = now - 2.0
            while self.pose_timestamps and self.pose_timestamps[0] < cutoff:
                self.pose_timestamps.pop(0)
            if self.sim_mode:
                pose_hz = 20.0
                pose_age_ms = 0
            else:
                pose_hz = round(len(self.pose_timestamps) / 2.0, 1)
                pose_age_ms = int(round((now - self.last_pose_time) * 1000.0)) if self.last_pose_time > 0 else -1
            return {
                "connected": connected,
                "sim_mode": self.sim_mode,
                "pose_hz": pose_hz,
                "pose_age_ms": pose_age_ms,
                "modo": self.modo,
                "running": self.running,
                "fase": self.fase,
                "fase_texto": self.fase_texto,
                "t": round(max(0.0, now - self.t_inicio), 2) if self.running else 0.0,
                "x": round(self.x, 3),
                "y": round(self.y, 3),
                "theta": round(self.theta, 4),
                "theta_deg": round(math.degrees(self.theta), 1),
                "v_cmd": round(self.v_cmd, 3),
                "w_cmd": round(self.w_cmd, 3),
                "v_izq": round(self.v_izq_rad_s, 2),
                "v_der": round(self.v_der_rad_s, 2),
                "d_izq": round(self.d_izq, 1),
                "d_cen": round(self.d_cen, 1),
                "d_der": round(self.d_der, 1),
                "obstaculo": self.obstaculo_activo,
                "escudo_teleop": bool(self.params["escudo_teleop"]),
                "bucle_t7": bool(self.params.get("bucle_t7", False)),
                "vuelta_t7": self.vuelta_t7,
                "dist_parada_cm": float(self.params["dist_parada_cm"]),
                "trail": self.trail,
                "waypoints": self.waypoints,
                "recorded_path": self.recorded_path,
                "recorded_len_m": round(self._recorded_length_m(), 2),
                "rth_waypoints": self.rth_waypoints,
                "goto_target": self.goto_target,
                "detected_hits": self.detected_hits,
                "log_count": len(self.log_rows),
            }

    def export_matlab_txt(self) -> str:
        with self.lock:
            lines = ["% t x y theta v_ref w_ref d_izq d_cen d_der fase"]
            for row in self.log_rows:
                lines.append(" ".join(str(v) for v in row))
        return "\n".join(lines) + "\n"

    def save_matlab_log_on_pc(self) -> str:
        os.makedirs(LOGS_DIR, exist_ok=True)
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        with self.lock:
            m = self.modo.lower()
        fname = f"log_{ts}_{m}.txt"
        fpath = os.path.join(LOGS_DIR, fname)
        with open(fpath, "w", encoding="utf-8") as f:
            f.write(self.export_matlab_txt())
        return fname


def start_ros_thread(ctrl: RobotController):
    """Lanza el nodo ROS 2 en un hilo daemon a 20 Hz."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Pose2D, Twist, Vector3

    class WebRobotROSNode(Node):
        def __init__(self):
            super().__init__("web_robot_server")
            self.sub_pose = self.create_subscription(
                Pose2D, "/robot_pose", self._cb_pose, qos_profile_sensor_data
            )
            self.sub_sonars = self.create_subscription(
                Vector3, "/robot_sonars", self._cb_sonars, qos_profile_sensor_data
            )
            self.pub_cmd = self.create_publisher(
                Twist, "/cmd_vel", qos_profile_sensor_data
            )
            self.pub_cfg = self.create_publisher(
                Twist, "/robot_config", qos_profile_sensor_data
            )
            ctrl.on_send_config = self.send_config
            self.timer = self.create_timer(0.05, self._cb_timer)  # 20 Hz

        def _cb_pose(self, msg: Pose2D):
            ctrl.update_pose(float(msg.x), float(msg.y), float(msg.theta))

        def _cb_sonars(self, msg: Vector3):
            ctrl.update_sonars(float(msg.x), float(msg.y), float(msg.z))

        def send_config(self, params: dict, reset_odom: bool = False):
            msg = Twist()
            msg.linear.x = float(params["r_rueda"])
            msg.linear.y = float(params["l_eje"])
            msg.linear.z = 1.0 if reset_odom else 0.0
            msg.angular.x = float(params["pid_kp"])
            msg.angular.y = float(params["pid_ti"])
            msg.angular.z = float(params["pid_td"])
            self.pub_cfg.publish(msg)
            self.pub_cfg.publish(msg)

        def _cb_timer(self):
            v, w = ctrl.step(0.05)
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(w)
            self.pub_cmd.publish(msg)

    def _run():
        rclpy.init()
        node = WebRobotROSNode()
        try:
            rclpy.spin(node)
        finally:
            stop_msg = Twist()
            node.pub_cmd.publish(stop_msg)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

    t = threading.Thread(target=_run, daemon=True)
    t.start()
    return t


def start_sim_thread(ctrl: RobotController):
    def _run():
        while True:
            ctrl.step(0.05)
            time.sleep(0.05)
    t = threading.Thread(target=_run, daemon=True)
    t.start()
    return t


ICON_SVG = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 128 128">
  <rect width="128" height="128" rx="26" fill="#0e0e10"/>
  <rect x="6" y="6" width="116" height="116" rx="22" fill="none" stroke="#ff5a1f" stroke-width="3" opacity="0.5"/>
  <rect x="28" y="34" width="72" height="60" rx="12" fill="#18181c" stroke="#ff5a1f" stroke-width="4"/>
  <rect x="15" y="45" width="13" height="38" rx="4" fill="#71717a"/>
  <rect x="100" y="45" width="13" height="38" rx="4" fill="#71717a"/>
  <circle cx="50" cy="60" r="7" fill="#ff5a1f"/>
  <circle cx="78" cy="60" r="7" fill="#ff5a1f"/>
  <path d="M 48 78 L 80 78" stroke="#22c55e" stroke-width="5" stroke-linecap="round"/>
</svg>"""

MANIFEST_JSON = json.dumps({
    "name": "Robot UMA · Telemetría",
    "short_name": "Robot UMA",
    "start_url": "/",
    "display": "standalone",
    "background_color": "#0e0e10",
    "theme_color": "#0e0e10",
    "icons": [{"src": "/icon.svg", "sizes": "any", "type": "image/svg+xml"}],
})


def make_handler(ctrl: RobotController, https_port: int):
    class WebRobotHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return  # Silencia logs HTTP repetitivos de /api/state a 5 Hz

        def _send(self, code: int, body: bytes, ctype: str):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, obj: dict, code: int = 200):
            self._send(code, json.dumps(obj).encode("utf-8"), "application/json; charset=utf-8")

        def _read_json(self) -> dict:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(raw.decode("utf-8")) if raw else {}

        def do_GET(self):
            path = urlparse(self.path).path
            if path in ("/", "/index.html"):
                with open(INDEX_FILE, "rb") as f:
                    self._send(200, f.read(), "text/html; charset=utf-8")
            elif path == "/manifest.json":
                self._send(200, MANIFEST_JSON.encode("utf-8"), "application/manifest+json")
            elif path == "/icon.svg":
                self._send(200, ICON_SVG.encode("utf-8"), "image/svg+xml")
            elif path == "/api/state":
                snap = ctrl.snapshot()
                snap["https_port"] = https_port
                self._send_json(snap)
            elif path == "/api/params":
                with ctrl.lock:
                    self._send_json({"params": ctrl.params, "waypoints": ctrl.waypoints, "defaults": DEFAULT_PARAMS})
            elif path == "/api/export.txt":
                txt = ctrl.export_matlab_txt().encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.send_header("Content-Disposition", 'attachment; filename="telemetria_robot.txt"')
                self.send_header("Content-Length", str(len(txt)))
                self.end_headers()
                self.wfile.write(txt)
            else:
                self._send(404, b"Not Found", "text/plain")

        def do_POST(self):
            path = urlparse(self.path).path
            try:
                data = self._read_json()
                if path == "/api/start":
                    ctrl.start_mode(str(data.get("modo", "T1")))
                    self._send_json({"ok": True, "state": ctrl.snapshot()})
                elif path == "/api/stop":
                    ctrl.stop("STOP de emergencia")
                    self._send_json({"ok": True, "state": ctrl.snapshot()})
                elif path == "/api/reset_odom":
                    ctrl.reset_odom_and_trail()
                    self._send_json({"ok": True})
                elif path == "/api/teleop":
                    ctrl.set_teleop(
                        float(data.get("v", 0.0)),
                        float(data.get("w", 0.0)),
                        str(data.get("source", "joystick")),
                    )
                    self._send_json({"ok": True})
                elif path == "/api/turn":
                    ctrl.start_turn(
                        delta_deg=data.get("delta_deg"),
                        absolute_deg=data.get("absolute_deg"),
                    )
                    self._send_json({"ok": True, "state": ctrl.snapshot()})
                elif path == "/api/goto":
                    ctrl.start_goto(float(data.get("x", 0.0)), float(data.get("y", 0.0)))
                    self._send_json({"ok": True, "state": ctrl.snapshot()})
                elif path == "/api/clear_route":
                    ctrl.clear_recorded_route()
                    self._send_json({"ok": True})
                elif path == "/api/route_to_waypoints":
                    wps = ctrl.copy_route_to_waypoints()
                    self._send_json({"ok": True, "waypoints": wps})
                elif path == "/api/params":
                    with ctrl.lock:
                        for k, v in data.get("params", {}).items():
                            if k in ctrl.params:
                                if isinstance(DEFAULT_PARAMS[k], bool):
                                    ctrl.params[k] = bool(v)
                                else:
                                    ctrl.params[k] = float(v)
                    ctrl.push_esp32_config(reset_odom=False)
                    if data.get("save", False):
                        ctrl.save_params_to_disk()
                    self._send_json({"ok": True, "params": ctrl.params})
                elif path == "/api/params/reset":
                    with ctrl.lock:
                        ctrl.params = copy.deepcopy(DEFAULT_PARAMS)
                        ctrl.waypoints = copy.deepcopy(DEFAULT_WAYPOINTS)
                    ctrl.push_esp32_config(reset_odom=False)
                    ctrl.save_params_to_disk()
                    self._send_json({"ok": True, "params": ctrl.params, "waypoints": ctrl.waypoints})
                elif path == "/api/waypoints":
                    wps = data.get("waypoints", [])
                    if not isinstance(wps, list) or len(wps) < 2:
                        self._send_json({"ok": False, "error": "Se necesitan al menos 2 waypoints"}, 400)
                        return
                    clean = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in wps]
                    with ctrl.lock:
                        ctrl.waypoints = clean
                    ctrl.save_params_to_disk()
                    self._send_json({"ok": True, "waypoints": clean})
                elif path == "/api/save_log":
                    fname = ctrl.save_matlab_log_on_pc()
                    self._send_json({"ok": True, "filename": fname})
                else:
                    self._send_json({"ok": False, "error": "Ruta no encontrada"}, 404)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, 400)

    return WebRobotHandler


def main():
    parser = argparse.ArgumentParser(description="Consola Web ROS 2 para Robot Diferencial UMA")
    parser.add_argument("--port", type=int, default=8000, help="Puerto HTTP (por defecto 8000)")
    parser.add_argument("--https-port", type=int, default=8443, help="Puerto HTTPS para giroscopio móvil (por defecto 8443)")
    parser.add_argument("--sim", action="store_true", help="Modo simulación local sin robot ni ROS 2")
    args = parser.parse_args()

    ctrl = RobotController(sim_mode=args.sim)
    if args.sim:
        start_sim_thread(ctrl)
    else:
        start_ros_thread(ctrl)

    hostname = socket.gethostname()
    local_ip = get_local_ip()
    has_https = ensure_self_signed_cert(hostname, local_ip)

    url_http = f"http://{hostname}.local:{args.port}"
    url_https = f"https://{hostname}.local:{args.https_port}"
    url_ip_https = f"https://{local_ip}:{args.https_port}"
    qr_url = url_https if has_https else url_http

    handler_cls = make_handler(ctrl, args.https_port if has_https else 0)
    http_server = ThreadingHTTPServer(("0.0.0.0", args.port), handler_cls)

    https_server = None
    if has_https:
        https_server = ThreadingHTTPServer(("0.0.0.0", args.https_port), handler_cls)
        ssl_ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ssl_ctx.load_cert_chain(certfile=CERT_FILE, keyfile=KEY_FILE)
        https_server.socket = ssl_ctx.wrap_socket(https_server.socket, server_side=True)
        t_https = threading.Thread(target=https_server.serve_forever, daemon=True)
        t_https.start()

    print("\n" + "=" * 66)
    print("  ROBOT UMA · CONSOLA WEB ROS 2 INICIADA" + (" [MODO SIMULACIÓN]" if args.sim else ""))
    print("=" * 66)
    if has_https:
        print(f"  HTTPS (giroscopio OK) : {url_https}")
        print(f"  HTTPS por IP actual   : {url_ip_https}")
    print(f"  HTTP clásico          : {url_http}")
    print("  Escanea este QR con tu móvil o tablet (iPad/iPhone/Android):")
    print()
    for line in render_qr_utf8(qr_url).splitlines():
        print("    " + line)
    print()
    if has_https:
        print("  Nota HTTPS local: la 1.ª vez pulsa 'Avanzado -> Continuar' en el móvil")
        print("  para desbloquear el sensor de inclinación (Volante Virtual).")
    print("  Pulsa Ctrl+C para detener limpiamente.")
    print("=" * 66 + "\n")

    try:
        http_server.serve_forever()
    except KeyboardInterrupt:
        print("\nDeteniendo servidor web_robot...")
        ctrl.stop("Servidor detenido")
        http_server.shutdown()
        if https_server is not None:
            https_server.shutdown()


if __name__ == "__main__":
    main()
