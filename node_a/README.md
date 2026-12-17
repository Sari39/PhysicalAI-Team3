# Node A · Vision/AI

Raspberry Pi 5에서 RealSense 컬러 영상을 읽고 LiteRT INT8 모델로 페트병, 캔, 종이컵, 빈 검사대를 분류합니다. Node B와의 UART는 115200 bps, 8N1입니다.

## 실행

저장소 최상위 폴더에서 다음을 실행합니다.

```bash
cd node_a
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python node_a/main.py --device /dev/video4 --port /dev/ttyAMA0
```

`/dev/video4`는 카메라 장치 예시입니다. 실제 보드에서 424×240 YUYV 컬러 스트림을 제공하는 장치로 바꾸세요. UART를 활성화하고 해당 포트의 시리얼 로그인 콘솔을 끈 뒤 A와 B의 TX/RX를 교차하고 GND를 연결합니다. 실행은 Ctrl+C로 종료합니다.

- `node_a/main.py`  요청 수신, 촬영·분류, 결과 송신 및 로그
- `node_a/preprocess.py` · `node_a/inference.py`  영상 전처리와 LiteRT 추론
- `common/uart_protocol.py`  프레임 인코딩과 파싱
- `models/node_a_v2/sorting_int8.tflite`  기본 추론 모델

기본 클래스 ID는 페트병 0, 캔 1, 종이컵 2, EMPTY 254, UNKNOWN 255입니다. Node B의 ID 설정과 맞추세요. 최고 점수가 기본 임계값 0.60 미만이면 UNKNOWN을 반환합니다. 분류 CSV는 요청마다 기록하고, RESULT는 클래스 ID가 바뀔 때 전송합니다. 유효 물체의 결과를 전송하면 해당 프레임을 `logs/classify_photos/`에 저장합니다.
