# Node B · Control & Web Server

Raspberry Pi 5에서 조이스틱·조도센서(CDS)·스위치·PWM 루프백 신호를 입력받아 FSM 기반으로 서보모터 게이트와 LED를 제어하고, Node A·Node C와의 UART 통신을 취합해 Flask 웹 대시보드로 실시간 상태·파형을 표시합니다. UART는 모두 115200 bps, 8N1을 사용합니다.

## 실행

저장소 루트(또는 `node_b` 폴더)에서 다음을 실행합니다.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python app.py
