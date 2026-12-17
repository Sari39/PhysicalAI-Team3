# Node C – 제스처 인식 및 UART 통신

MPU-6050을 50 Hz로 읽어 제스처를 인식하고, Node B에 제스처 명령과 6축 IMU 데이터를 전송한다.

## 실행 환경

Raspberry Pi 5, Python 3 및 venv가 필요하다. I²C와 UART0을 활성화하고 시리얼 로그인 콘솔은 해제한다. IMU 주소는 `0x68`, UART는 `/dev/ttyAMA0` (115200 bps, 8N1)을 사용한다.

## 실행 방법

저장소 최상위 폴더에서 실행한다.

```bash
cd node_c
bash setup.sh
bash run_node_c.sh
```

종료는 Ctrl+C를 사용한다. 다음 명령은 `node_c/`에서 개별로 실행한다.

- `bash run_node_c.sh --no-uart`  IMU 단독 인식
- `bash run_node_c.sh --run --label`  602초 운전 후 정답 입력 및 분석
- `bash run_node_c.sh --fault`  UART 손상 패킷 모의시험
- `bash run_node_c.sh --evaluate`  동봉한 1인 데이터로 k-NN과 MLP 평가

