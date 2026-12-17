# Node B · Control & Web Server

Raspberry Pi 5에서 조이스틱·조도센서(CDS)·스위치·PWM 루프백 신호를 입력받아 FSM 기반으로 서보모터 게이트와 LED를 제어하고, Node A·Node C와의 UART 통신을 취합해 Flask 웹 대시보드로 실시간 상태·파형을 표시합니다. UART는 모두 115200 bps, 8N1을 사용합니다.

## 코드 구조도

![Code Structure Diagram](Code%20Structure%20Diagram.png)

## `config.txt` 설정 (Raspberry Pi 5 — PWM · SPI · UART)

`/boot/firmware/config.txt`를 열고 아래 항목이 활성화되어 있는지 확인한 뒤 `sudo reboot`로 재부팅합니다.

* **하드웨어 PWM (`GPIO 13`, `HardwarePWM(pwm_channel=1, hz=50, chip=0)`)**: `GPIO 13` PWM 채널(채널 1)이 활성화되도록 PWM 오버레이 설정(`dtoverlay=pwm` 또는 `dtoverlay=pwm-2chan` 등 실제 적용한 `dtoverlay` 구문 확인 후 기재)
* **SPI (`spidev` / MCP3208)**: `dtparam=spi=on` 설정(MCP3208 ADC 채널 `CH2` 조도센서 통신용)
* **UART (`UART 0`, `UART 2`)**: `dtparam=uart0=on` 및 `UART 2` 오버레이 활성화(`dtoverlay=uart2`)

```bash
sudo reboot
```

## 언어 · 환경 · 모듈 구성

* **언어**: Python 3
* **외부 라이브러리 설치 (Node B 기준)**

```bash
pip install flask pyserial gpiozero spidev rpi-hardware-pwm
```

* **사용된 표준 라이브러리**: `atexit`, `collections`, `contextlib`, `dataclasses`, `fcntl`, `json`, `math`, `os`, `pathlib`, `queue`, `signal`, `socket`, `struct`, `subprocess`, `sys`, `threading`, `time`
* **내부 모듈 및 웹 템플릿**
  * 실행 진입점: `app.py`
  * 제어·센서·통신·모니터링 모듈: `joy_mode.py`, `servo_joy_ctrl.py`, `cds_monitor.py`, `node_a_b_link.py`, `node_b_c_link.py`, `estop_scope_monitor.py`, `servo_scope_web.py`, `img_recv_server.py`
  * 웹 UI 템플릿: `index.html`, `uart_monitor.html`, `scope.html`

## 빌드 및 실행 순서

별도의 컴파일 빌드는 필요 없으며, `config.txt` 설정 후 재부팅과 라이브러리·파일 배치를 마친 뒤 아래 순서로 실행합니다.

1. `/boot/firmware/config.txt`에 PWM(`GPIO 13` 채널 1), SPI, `UART 0`·`UART 2` 설정을 반영한 뒤 `sudo reboot` 실행
2. `UART` 장치 노드(`/dev/ttyAMA*` 등), `SPI` 장치 노드(`/dev/spidev*`), `PWM`(`chip=0`, 채널 `1` / `GPIO 13`) 정상 생성 확인
3. Node B 폴더에서 `app.py` 실행

```bash
python3 app.py
```

4. Node A·Node C 스크립트를 실행하고 `UART 0, 2` 연결 및 대시보드/상태 동작 확인 *(Node A·Node C 노드 실행 부분은 여기에선 생략)*
