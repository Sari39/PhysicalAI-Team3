#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"

case "${1:-}" in
  -h|--help)
    cat <<'HELP'
./run_node_c.sh                    IMU 및 UART 운전 (Ctrl+C 종료)
./run_node_c.sh --no-uart          IMU 단독 인식
./run_node_c.sh --run --label      602초 운전 후 정답 입력 및 분석
./run_node_c.sh --report           최근 분류 로그 재분석
./run_node_c.sh --collect          제스처 데이터 수집
./run_node_c.sh --evaluate         k-NN·MLP 학습 및 평가
./run_node_c.sh --fault            UART 손상 패킷 모의시험
HELP
    exit 0 ;;
esac

py="$PWD/.venv/bin/python"
if [[ ! -x "$py" && -n "${VIRTUAL_ENV:-}" ]]; then
    py="$VIRTUAL_ENV/bin/python"
fi
if [[ ! -x "$py" ]]; then
    echo "먼저 bash setup.sh를 실행하거나 가상환경을 활성화하세요." >&2
    exit 1
fi
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1
case "${1:-}" in
    --run) exec "$py" src/report.py "$@" ;;
    --report) shift; exec "$py" src/report.py "$@" ;;
    --fault) shift; exec "$py" tests/36_uart_fault_test.py "$@" ;;
    --evaluate) shift; exec "$py" training/35_evaluate_gestures.py "$@" ;;
    --collect) shift; exec "$py" training/23_gesture_collect.py "$@" ;;
    *) exec "$py" src/30_node_c_uart.py --th 0.75 --cooldown 0.8 "$@" ;;
esac
