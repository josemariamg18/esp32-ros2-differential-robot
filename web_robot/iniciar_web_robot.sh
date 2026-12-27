#!/usr/bin/env bash
# =============================================================================
#  LANZADOR 1-CLIC DE WEB_ROBOT (micro_ros_agent + web_robot_server.py + QR)
# =============================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 1. Cargar entorno ROS 2 Jazzy y workspace de micro-ROS
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
  source /opt/ros/jazzy/setup.bash
else
  echo "[ERROR] No se encontró /opt/ros/jazzy/setup.bash"
  exit 1
fi

if [ -f "$HOME/microros_ws/install/setup.bash" ]; then
  source "$HOME/microros_ws/install/setup.bash"
else
  echo "[AVISO] No se encontró ~/microros_ws/install/setup.bash (asegúrate de tener micro_ros_agent)"
fi

echo "================================================================"
echo "  IP actual del PC (para AGENT_IP_STR en config_robot.h):"
echo "    $(hostname -I | awk '{print $1}')"
echo "================================================================"

# 2. Arrancar micro_ros_agent en segundo plano y cerrarlo limpiamente al salir
AGENT_PID=""
cleanup() {
  echo ""
  echo "Cerrando micro_ros_agent..."
  if [ -n "$AGENT_PID" ] && kill -0 "$AGENT_PID" 2>/dev/null; then
    kill "$AGENT_PID" 2>/dev/null || true
    wait "$AGENT_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

echo "Iniciando micro_ros_agent en UDP puerto 8888 (log en /tmp/microros_agent.log)..."
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 > /tmp/microros_agent.log 2>&1 &
AGENT_PID=$!
sleep 1

# 3. Arrancar servidor web + nodo ROS 2 en primer plano (muestra QR y URL .local)
python3 "$SCRIPT_DIR/web_robot_server.py" --port 8000 "$@"
