# Node B · Control & Web Server

Raspberry Pi 5에서 조이스틱·조도센서(CDS)·스위치·PWM 루프백 신호를 입력받아 FSM 기반으로 서보모터 게이트와 LED를 제어하고, Node A·Node C와의 UART 통신을 취합해 Flask 웹 대시보드로 실시간 상태·파형을 표시합니다. UART는 모두 `115200 bps`, `8N1`을 사용합니다.

## 코드 구조도

![Code Structure Diagram](Code%20Structure%20Diagram.png)

> GitHub 저장소에 `README.md`와 같은 폴더(또는 지정한 경로)에 `Code Structure Diagram.png`를 함께 올려두면 다이어그램이 정상 표시됩니다.

## `config.txt` 설정 (Raspberry Pi 5 — PWM · SPI · UART)

`/boot/firmware/config.txt`를 열고 아래 항목이 활성화되어 있는지 확인한 뒤 `sudo reboot`로 재부팅합니다.

* **하드웨어 PWM (`GPIO 13`, `HardwarePWM(pwm_channel=1, hz=50, chip=0)`)**: `GPIO 13` PWM 채널(채널 1)이 활성화되도록 PWM 오버레이 설정(`dtoverlay=pwm-2chan` 또는 `dtoverlay=pwm` 등 실제 적용한 `dtoverlay` 구문 확인 후 기재)
* **SPI (`spidev` / MCP3208)**: `dtparam=spi=on` 설정(MCP3208 ADC 채널 `CH2` 조도센서 통신용)
* **UART (`UART 0`, `UART 2`)**: `dtparam=uart0=on` 및 `UART 2` 오버레이 활성화(`dtoverlay=uart2`)

```bash
sudo reboot
