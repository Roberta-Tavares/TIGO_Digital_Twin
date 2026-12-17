#!/usr/bin/env bash
# Roda N execuções repetíveis de um controlador no mundo worlds/yolo_semantic.sdf.
#
# Pré-requisito (em outros terminais):
#   ./scripts/run_simulation.sh worlds/yolo_semantic.sdf
#   GZ_WORLD_NAME=lacea_yolo_semantic ./scripts/run_bridge.sh
#
# Uso:
#   ./scripts/rodar_experimento.sh yolo     5 90    # 5 execuções de 90 s com YOLO
#   ./scripts/rodar_experimento.sh baseline 5 90    # 5 execuções de 90 s do gap_phase35 (sem YOLO)
#
# A cada execução: para o robô, devolve-o à pose inicial do mundo, grava a trajetória
# (registrar_trajetoria.py) e roda o controlador pelo tempo pedido. Tudo vai para
#   resultados/<AAAAMMDD_HHMMSS>_<controlador>_<k>/
# Depois: python3 scripts/avaliar_resultados.py resultados/*_yolo_* resultados/*_baseline_*

set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RAIZ="$(dirname "$SCRIPT_DIR")"
cd "$RAIZ"

CONTROLADOR="${1:?informe o controlador: yolo ou baseline}"
N="${2:-3}"
DURACAO="${3:-90}"
export GZ_WORLD_NAME="${GZ_WORLD_NAME:-lacea_yolo_semantic}"

# Pose inicial do robô em worlds/yolo_semantic.sdf: (-3.81, 0.6, 0.041), yaw = -90 graus
POSE_INICIAL='name: "tigo", position: {x: -3.81, y: 0.6, z: 0.041}, orientation: {x: 0, y: 0, z: -0.7071068, w: 0.7071068}'

set +u; source /opt/ros/humble/setup.bash; set -u

parar_robo() {
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1 || true
}

for k in $(seq 1 "$N"); do
  SAIDA="resultados/$(date +%Y%m%d_%H%M%S)_${CONTROLADOR}_${k}"
  mkdir -p "$SAIDA"
  echo "================ Execução $k/$N ($CONTROLADOR, ${DURACAO}s) -> $SAIDA"

  parar_robo
  ign service -s "/world/${GZ_WORLD_NAME}/set_pose" \
    --reqtype ignition.msgs.Pose --reptype ignition.msgs.Boolean \
    --timeout 3000 --req "$POSE_INICIAL" >/dev/null
  sleep 2

  python3 scripts/registrar_trajetoria.py --saida "$SAIDA" --duracao "$DURACAO" &
  PID_REG=$!
  sleep 1

  case "$CONTROLADOR" in
    yolo)
      # SIGINT (e não SIGTERM) para o nó fechar os CSVs e escrever resumo.json
      timeout -s INT "$DURACAO" python3 scripts/yolo_depth_gap.py --log-dir "$SAIDA" ${YOLO_ARGS:-} || true ;;
    baseline)
      timeout -s INT "$DURACAO" python3 scripts/gap_phase35.py > "$SAIDA/gap_phase35.log" 2>&1 || true ;;
    *)
      echo "Controlador desconhecido: $CONTROLADOR (use yolo ou baseline)" >&2; kill "$PID_REG"; exit 1 ;;
  esac

  parar_robo
  wait "$PID_REG" || true
done

echo "Concluído. Avalie com: python3 scripts/avaliar_resultados.py resultados/*_${CONTROLADOR}_*"
