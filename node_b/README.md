# Node B · Control & Web Server

Raspberry Pi 5에서 조이스틱·조도센서(CDS)·스위치·PWM 루프백 신호를 입력받아 FSM 기반으로 서보모터 게이트와 LED를 제어하고, Node A·Node C와의 UART 통신을 취합해 Flask 웹 대시보드로 실시간 상태·파형을 표시합니다. UART는 모두 115200 bps, 8N1을 사용합니다.

## 실행

실행에 필요한 라이브러리를 설치한 뒤 `app.py`를 실행합니다.

```bash

# 앱 실행
python3 app.py

<img width="1308" height="736" alt="Code Structure Diagram" src="https://github.com/user-attachments/assets/bed7ea6d-7cb1-44ab-beef-7c574417df64" />
