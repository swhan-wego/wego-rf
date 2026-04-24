# beacon_scanner

nRF52840 BLE 비콘 스캐너 Arduino 스케치.  
주변 BLE 광고 패킷을 수신해 시리얼(115200 baud)로 CSV 출력.  
iBeacon 자동 파싱, Eddystone 감지, 제조사 데이터 hex 출력.

**대상 보드**: NU40 DK (NUCODE, nRF52840)  
**BLE 스택**: Adafruit/NUCODE nRF52 BSP 내장 Bluefruit (ArduinoBLE 아님)

---

## 출력 포맷

```
TIME_MS, MAC, NAME, RSSI, TYPE, PAYLOAD
```

| TYPE | PAYLOAD |
|---|---|
| `ibeacon` | UUID, Major, Minor, TxPower |
| `eddystone` | `-` |
| `mfg` | 제조사 데이터 hex |
| `adv` | `-` (광고 패킷만) |

예시:
```
97495,C3:00:00:6E:CC:4C,-,-66,ibeacon,FDA50693-A4E2-4FB1-AFCF-C6EB07647825,10001,19641,-59
97702,98:DA:10:08:4D:20,-,-65,mfg,000098DA10084D20
97908,6B:0F:9B:4F:BA:9B,-,-74,adv,-
```

---

## 빌드 & 플래시

### 사전 준비

```bash
# 1. arduino-cli 다운로드 (설치되어 있지 않은 경우)
#    https://arduino.github.io/arduino-cli/latest/installation/
#    또는 winget:
winget install ArduinoSA.CLI

# 2. uf2conv 도구 (hex → uf2 변환)
curl -o tools/uf2conv.py https://raw.githubusercontent.com/microsoft/uf2/master/utils/uf2conv.py
curl -o tools/uf2families.json https://raw.githubusercontent.com/microsoft/uf2/master/utils/uf2families.json
```

### 보드 패키지 설치 (최초 1회)

```bash
# NUCODE 커스텀 보드 URL 추가
arduino-cli config init
arduino-cli config add board_manager.additional_urls \
  https://raw.githubusercontent.com/Nucode01/Adafruit_nRF52_Arduino/refs/heads/master/package_nuduino_index.json

# 인덱스 갱신 및 패키지 설치
arduino-cli core update-index
arduino-cli core install nucode:nrf52
```

### 빌드

```bash
arduino-cli compile \
  --fqbn nucode:nrf52:nu40dk \
  --output-dir src/beacon_scanner/build \
  src/beacon_scanner/beacon_scanner.ino
```

빌드 결과물: `src/beacon_scanner/build/beacon_scanner.ino.hex`

### UF2 변환 & 플래시

NU40 DK를 부트로더 모드로 진입시키면 드라이브(`BARAM-NU40`)로 인식됩니다.

```bash
# hex → uf2 변환 (nRF52840 family ID: 0xADA52840)
python tools/uf2conv.py \
  src/beacon_scanner/build/beacon_scanner.ino.hex \
  --convert --family 0xADA52840 \
  -o src/beacon_scanner/build/beacon_scanner.uf2

# 드라이브에 복사 (Windows: E:\ / Mac·Linux: /Volumes/BARAM-NU40/)
cp src/beacon_scanner/build/beacon_scanner.uf2 E:/
```

복사 완료 후 보드가 자동 재부팅되면서 펌웨어가 적용됩니다.

### 부트로더 진입 방법

- 보드의 리셋 버튼을 **더블 클릭** → `BARAM-NU40` 드라이브 출현

---

## 스케치 설정

`beacon_scanner.ino` 상단에서 조정:

```cpp
static const int      RSSI_THRESHOLD = -90;  // 이보다 약한 신호 무시 (0 = 무시 안 함)
static const uint32_t DEDUP_MS       = 500;  // 동일 MAC 재출력 억제 시간 (ms)
```
