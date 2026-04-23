# wego-rf

로봇 텔레메트리(위치/배터리/상태)를 LoRaWAN KR920으로 송신하는 트랜스폰더와 수신 파이프라인.

| 구성 | 하드웨어 | 경로 |
|---|---|---|
| 송신 (로봇) | RAK3172 (USB-Serial) | [src/lora_transponder](src/lora_transponder) |
| 수신 GW | RAK7268V2 | — |
| 터미널 CLI 도구 | PC / 노트북 | [src/lora_util](src/lora_util) |

## Quick start

1. **동글 설정 읽기**
   ```bash
   cd src/lora_util
   pip install -r requirements.txt
   python dongle_setup.py --port COM9 --output ../lora_transponder/config/transponder.yaml
   ```

2. **ROS 2 빌드 & 실행**
   ```bash
   colcon build --packages-select lora_transponder
   source install/setup.bash
   ros2 launch lora_transponder transponder.launch.py \
     config:=src/lora_transponder/config/transponder.yaml
   ```

3. **업링크 수신 확인**
   ```bash
   cd src/lora_util
   python uplink_mon.py --host <gateway-ip> --no-system
   ```

## lora_util — 터미널 CLI 도구

**RAK7268V2 내장 MQTT**만으로 end-to-end를 검증할 수 있는 독립 스크립트 세트.
ROS 2 빌드 환경 없이 PC에서 바로 실행 가능.

```bash
cd src/lora_util
pip install -r requirements.txt
```

| 스크립트 | 역할 |
|---|---|
| `dongle_setup.py` | RAK3172 동글 AT 쿼리 → `transponder.yaml` 생성 |
| `uplink.py` | AT+SEND로 텍스트/hex 업링크 전송 |
| `uplink_mon.py` | RAK7268V2 MQTT 구독 → 업링크 실시간 출력 |
| `downlink.py` | RAK7268V2 MQTT로 다운링크 전송 |
| `downlink_mon.py` | RAK3172 시리얼 → 수신된 다운링크 실시간 출력 |

### 동글 설정 읽기

```bash
python dongle_setup.py --port COM9
python dongle_setup.py --port COM9 --output ../lora_transponder/config/transponder.yaml
```

### 업링크 전송 (RAK3172 → 게이트웨이)

```bash
python uplink.py --port COM9 "hello"
python uplink.py --port COM9 --fport 2 --hex DEADBEEF
```

### 업링크 수신 (게이트웨이 MQTT → 터미널)

RAK7268V2 내장 브로커 토픽: `application/{appName}/device/{devEUI}/rx`

```bash
python uplink_mon.py --host 192.168.0.83 --no-system
```

### 다운링크 전송 & 수신 확인

```bash
# 터미널 1: 수신 감시
python downlink_mon.py --port COM9

# 터미널 2: 게이트웨이로 전송
python downlink.py --host 192.168.0.83 \
    --app RF_TEST --dev-eui ac1f09fffe1e41f4 --fport 10 "hello"
```

자세한 옵션은 [src/lora_util/README.md](src/lora_util/README.md) 참고.

## 테스트

```bash
cd src/lora_transponder
python -m pytest test/
```

## 페이로드 포맷 (14 B, fport=2, big-endian)

`lat:i32 | lon:i32 | yaw:i16 | alt_cm:i16 | batt:u8 | status:u8`

- lat/lon: deg × 10⁷
- yaw: deg × 100 (−180~180)
- status 비트: bit0 moving, bit1 charging, bit2 error, bit4..7 mode(0..15)

파이썬 구현: [src/lora_transponder/lora_transponder/payload_codec.py](src/lora_transponder/lora_transponder/payload_codec.py)
