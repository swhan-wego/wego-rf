# lora_util — 터미널 CLI 도구

RAK3172 동글 설정, 업링크 전송, MQTT 수신을 터미널에서 처리하는 독립 스크립트 세트.
ROS 2 빌드 없이 PC에서 바로 실행 가능. ChirpStack 없이 RAK7268V2 내장 MQTT만으로 end-to-end 검증 가능.

## end-to-end 흐름

```
dongle_setup.py
      │  (transponder.yaml 생성)
      ▼
  RAK3172 (COM9)
      │  AT+SEND  LoRa RF
      ▼
  uplink.py ─────────────────────────▶  RAK7268V2 (192.168.0.83)
                                            │  MQTT 1883
                                            ▼
                                        uplink_mon.py
                          application/{app}/device/{eui}/rx
```

## 설치

```bash
cd src/lora_util
pip install -r requirements.txt
```

`requirements.txt`: `rich>=13.0`, `pyserial>=3.5`, `paho-mqtt>=1.6`

---

## dongle_setup.py

RAK3172 USB 동글에 AT 쿼리를 보내 DevEUI/AppKey/Band/TX Power 등을 읽고 `transponder.yaml`을 생성한다.

```bash
# 포트 목록 출력 후 인터랙티브 선택
python dongle_setup.py

# 포트 직접 지정, stdout 출력
python dongle_setup.py --port COM9

# 파일로 저장
python dongle_setup.py --port COM9 --output ../lora_transponder/config/transponder.yaml
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--port` | (인터랙티브) | COM 포트 또는 `/dev/ttyUSBx` |
| `--baud` | 115200 | 보레이트 |
| `--output`, `-o` | stdout | 저장할 파일 경로 |

> 주의: 시리얼 포트는 독점. bridge_node나 WisToolBox가 같은 포트를 쓰고 있으면 먼저 닫아야 한다.

읽은 값은 서버/메모리에 저장되지 않는다 — 반드시 복사/저장할 것.


---

## uplink.py

AT+SEND 커맨드로 RAK3172를 통해 LoRaWAN 업링크를 전송한다.

```bash
# 텍스트 전송 (fPort 1)
python uplink.py --port COM9 "hello world"

# hex payload, fPort 지정
python uplink.py --port COM9 --fport 2 --hex DEADBEEF

# join 후 전송
python uplink.py --port COM9 --join "status ok"

# confirmed 업링크 (ack 요청)
python uplink.py --port COM9 --confirmed "ping"
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--port` | COM9 | 시리얼 포트 |
| `--baud` | 115200 | 보레이트 |
| `--fport` | 1 | LoRaWAN fPort (1..223) |
| `--hex` | — | 메시지를 hex 문자열로 해석 |
| `--confirmed` | — | AT+CFM=1 (ack 요청) |
| `--join` | — | 전송 전 AT+JOIN 실행 |
| `--no-evt` | — | +EVT 확인 대기 생략 |

Class A 특성상 전송 확인(`+EVT:TX DONE`)은 다음 업링크 RX 창 직후에 온다.

---

## uplink_mon.py

RAK7268V2 내장 MQTT 브로커를 구독해 업링크를 실시간으로 표시한다.

RAK7268V2 토픽 포맷:
- `application/{appName}/device/{devEUI}/rx` — 업링크
- `loranet/application/{appName}/device/{devEUI}/rx` — 동일 패킷 미러 (자동 중복 제거)

```bash
# 기본 (게이트웨이 IP 지정, 시스템 토픽 숨김)
python uplink_mon.py --host 192.168.0.83 --no-system

# 모든 토픽 포함
python uplink_mon.py --host 192.168.0.83

# 특정 앱만
python uplink_mon.py --host 192.168.0.83 --topic "application/RF_TEST/#"
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--host` | localhost (또는 `MQTT_HOST` env) | MQTT 브로커 주소 |
| `--port` | 1883 | MQTT 포트 |
| `--topic` | `#` | 구독 토픽 필터 |
| `--no-system` | — | RAK 내부 health 토픽 숨김 |
| `--username` / `--password` | — | 인증 |

수신 예시 출력:
```
╭─ uplink  14:58:15 ──────────────────────────╮
│ App          RF_TEST                         │
│ DevEUI       ac1f09fffe1e41f4                │
│ fPort        1                               │
│ FCnt         11                              │
│ DR / Freq    DR5  922.300 MHz                │
│ RSSI/SNR     -66 dBm  /  SNR 13.5 dB        │
│                                              │
│   text       test message                   │
╰──────────────────────────────────────────────╯
```

fPort=2인 경우 14바이트 로봇 텔레메트리(lat/lon/yaw/alt/battery/status)를 자동 디코딩한다.

---

## downlink_mon.py

RAK3172 시리얼 포트를 감시해 수신된 다운링크 프레임(`+EVT:RX_1` / `+EVT:RX_2`)을 표시한다.

Class A 동작 방식: 게이트웨이가 다운링크를 큐잉한 뒤, 동글이 다음 업링크를 보내면
RX1(~1 s) 또는 RX2(~2 s) 창에서 수신된다.

```bash
python downlink_mon.py --port COM9
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--port` | COM9 | 시리얼 포트 |
| `--baud` | 115200 | 보레이트 |

수신 예시 출력:
```
╭─ downlink received  15:23:44 ───────────────╮
│ RX window    RX1                             │
│ fPort        10                              │
│ RSSI/SNR     -68 dBm  /  SNR 12.5 dB        │
│ hex          68656C6C6F                      │
│ bytes        5                               │
│ text         hello                           │
╰──────────────────────────────────────────────╯
```

end-to-end 테스트 순서:
1. `python downlink_mon.py --port COM9` — 모니터 실행
2. `python downlink.py --host 192.168.0.83 --app RF_TEST --dev-eui ... --fport 10 "hello"` — 전송
3. `python uplink.py --port COM9 "trigger"` — 업링크로 RX 창 열기
4. 모니터에 수신 패널 출력 확인

---

## 관련 파일

| 파일 | 설명 |
|---|---|
| `dongle.py` | AT 쿼리 파서 + YAML 렌더러 (dongle_setup.py 내부 라이브러리) |
| `lora_dongle.yaml` | dongle_setup.py 출력 예시 |
| `requirements.txt` | 의존성 목록 |
