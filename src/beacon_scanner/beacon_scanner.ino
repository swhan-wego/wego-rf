/**
 * nRF52840 BLE Beacon Scanner (Adafruit/NUCODE nRF52 BSP)
 *
 * Bluefruit.h 기반 — ArduinoBLE가 아닌 BSP 내장 BLE 스택 사용.
 * 주변 BLE 광고 패킷을 스캔해 시리얼로 출력합니다.
 * iBeacon 포맷 자동 파싱.
 *
 * 보드: NU40 DK (nucode:nrf52:nu40dk)
 * 라이브러리: 별도 설치 불필요 (BSP 내장)
 *
 * 출력 포맷 (CSV):
 *   TIME_MS, MAC, NAME, RSSI, TYPE, PAYLOAD
 *
 * 115200 baud
 */

#include <bluefruit.h>

// ── 설정 ────────────────────────────────────────────────────────────────────

static const int     RSSI_THRESHOLD = -90;   // 이보다 약한 신호 무시 (0 = 무시 안 함)
static const uint32_t DEDUP_MS      = 500;   // 동일 MAC 재출력 억제 시간 (ms)

// ── iBeacon ──────────────────────────────────────────────────────────────────

struct IBeacon {
    uint8_t  uuid[16];
    uint16_t major;
    uint16_t minor;
    int8_t   txPower;
};

bool parseIBeacon(const uint8_t* d, int len, IBeacon& out) {
    // Apple (0x004C) + subtype 0x02 + length 0x15 + UUID(16) + Major(2) + Minor(2) + TxPwr(1)
    if (len < 25) return false;
    if (d[0] != 0x4C || d[1] != 0x00) return false;
    if (d[2] != 0x02 || d[3] != 0x15) return false;
    memcpy(out.uuid, d + 4, 16);
    out.major   = ((uint16_t)d[20] << 8) | d[21];
    out.minor   = ((uint16_t)d[22] << 8) | d[23];
    out.txPower = (int8_t)d[24];
    return true;
}

// ── AD 파싱 유틸 ──────────────────────────────────────────────────────────────

// AD 구조에서 type에 해당하는 데이터 포인터 반환 (없으면 nullptr)
const uint8_t* adFind(const uint8_t* data, uint8_t len, uint8_t type, uint8_t& outLen) {
    uint8_t i = 0;
    while (i < len) {
        uint8_t fieldLen  = data[i];
        if (fieldLen == 0 || i + fieldLen >= len) break;
        uint8_t fieldType = data[i + 1];
        if (fieldType == type) {
            outLen = fieldLen - 1;
            return data + i + 2;
        }
        i += fieldLen + 1;
    }
    return nullptr;
}

// 이름 추출 (type 0x08 or 0x09)
String adName(const uint8_t* data, uint8_t len) {
    uint8_t nameLen = 0;
    const uint8_t* p = adFind(data, len, 0x09, nameLen);
    if (!p) p = adFind(data, len, 0x08, nameLen);
    if (!p || nameLen == 0) return "";
    char buf[32] = {};
    memcpy(buf, p, min((int)nameLen, 31));
    return String(buf);
}

// ── 출력 유틸 ────────────────────────────────────────────────────────────────

void printHex(const uint8_t* d, int len) {
    for (int i = 0; i < len; i++) {
        if (d[i] < 0x10) Serial.print('0');
        Serial.print(d[i], HEX);
    }
}

void printUUID(const uint8_t* uuid) {
    const int groups[] = {4, 2, 2, 2, 6};
    int pos = 0;
    for (int g = 0; g < 5; g++) {
        if (g) Serial.print('-');
        for (int i = 0; i < groups[g]; i++) {
            if (uuid[pos] < 0x10) Serial.print('0');
            Serial.print(uuid[pos++], HEX);
        }
    }
}

// MAC 출력 (nRF5 SDK는 little-endian 역순)
void printMAC(const ble_gap_addr_t& addr) {
    for (int i = 5; i >= 0; i--) {
        if (addr.addr[i] < 0x10) Serial.print('0');
        Serial.print(addr.addr[i], HEX);
        if (i > 0) Serial.print(':');
    }
}

// ── 중복 필터 ────────────────────────────────────────────────────────────────

struct SeenEntry {
    uint8_t  mac[6];
    uint32_t ts;
    bool     valid;
};
static SeenEntry seen[64];
static uint8_t   seenIdx = 0;

bool isDuplicate(const uint8_t* mac) {
    if (DEDUP_MS == 0) return false;
    uint32_t now = millis();
    for (auto& e : seen) {
        if (e.valid && memcmp(e.mac, mac, 6) == 0 && (now - e.ts) < DEDUP_MS)
            return true;
    }
    uint8_t idx = seenIdx++ % 64;
    memcpy(seen[idx].mac, mac, 6);
    seen[idx].ts    = now;
    seen[idx].valid = true;
    return false;
}

// ── 스캔 콜백 (ISR 아님, 메인 컨텍스트) ────────────────────────────────────

void scan_callback(ble_gap_evt_adv_report_t* report) {
    int rssi = report->rssi;
    if (RSSI_THRESHOLD != 0 && rssi < RSSI_THRESHOLD) {
        Bluefruit.Scanner.resume();
        return;
    }
    if (isDuplicate(report->peer_addr.addr)) {
        Bluefruit.Scanner.resume();
        return;
    }

    const uint8_t* data = report->data.p_data;
    uint8_t        dlen = report->data.len;

    // 기본 필드
    Serial.print(millis());     Serial.print(',');
    printMAC(report->peer_addr); Serial.print(',');

    String name = adName(data, dlen);
    Serial.print(name.length() ? name : F("-"));
    Serial.print(',');
    Serial.print(rssi);         Serial.print(',');

    // Manufacturer specific data (type 0xFF)
    uint8_t mfgLen = 0;
    const uint8_t* mfg = adFind(data, dlen, 0xFF, mfgLen);

    if (mfg && mfgLen > 0) {
        IBeacon beacon;
        if (parseIBeacon(mfg, mfgLen, beacon)) {
            Serial.print(F("ibeacon,"));
            printUUID(beacon.uuid);
            Serial.print(',');
            Serial.print(beacon.major);  Serial.print(',');
            Serial.print(beacon.minor);  Serial.print(',');
            Serial.print(beacon.txPower);
        } else {
            Serial.print(F("mfg,"));
            printHex(mfg, mfgLen);
        }
    } else {
        // 서비스 UUID 0xFEAA = Eddystone
        uint8_t svcLen = 0;
        const uint8_t* svc = adFind(data, dlen, 0x03, svcLen);  // 16-bit UUIDs
        bool eddystone = false;
        if (svc) {
            for (int i = 0; i + 1 < svcLen; i += 2) {
                if (svc[i] == 0xAA && svc[i+1] == 0xFE) { eddystone = true; break; }
            }
        }
        if (eddystone)
            Serial.print(F("eddystone,-"));
        else
            Serial.print(F("adv,-"));
    }

    Serial.println();
    Bluefruit.Scanner.resume();   // 다음 패킷 수신 재개
}

// ── setup / loop ─────────────────────────────────────────────────────────────

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000);

    Serial.println(F("# nRF52840 BLE Beacon Scanner  (Bluefruit)"));
    Serial.println(F("# TIME_MS,MAC,NAME,RSSI,TYPE,PAYLOAD"));

    Bluefruit.begin(0, 0);          // peripheral=0, central=0 (scan only)
    Bluefruit.setTxPower(4);        // dBm
    Bluefruit.setName("NU40-Scanner");

    Bluefruit.Scanner.setRxCallback(scan_callback);
    Bluefruit.Scanner.restartOnDisconnect(true);
    Bluefruit.Scanner.setInterval(160, 80);  // interval, window (0.625 ms 단위)
    Bluefruit.Scanner.useActiveScan(true);   // 이름 등 추가 데이터 요청
    Bluefruit.Scanner.start(0);              // 0 = 무제한

    Serial.println(F("# Scanning..."));
}

void loop() {
    // 스캔은 콜백으로 처리 — 여기서는 아무 것도 안 함
}
