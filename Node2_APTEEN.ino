/*
 * NODE 2 - APTEEN + ACTIVE/LIGHT SLEEP + DYNAMIC CH/CM
 * APTEEN: HT = 60 NTU, ST = perubahan NTU >= 7, COUNT_TIME = 60 detik.
 * Bila HT dan ST tidak terpenuhi, data dikirim ketika COUNT_TIME tercapai.
 * Payload CSV 18 field; sink harus menggunakan urutan field yang sama.
 *
 * Library Arduino: LoRa (Sandeep Mistry), RTClib, Adafruit INA219.
 * Sesuaikan ADC_JERNIH dengan hasil kalibrasi sensor milik Anda.
 */
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <RTClib.h>
#include <SPI.h>
#include <LoRa.h>
#include <math.h>
#include "esp_sleep.h"

#define NODE_ID 2
#define TX_SCENARIO "APTEEN"
#define ADC_PIN 34
#define ADC_JERNIH 2406.0f
#define REG_K 0.09346f
#define NTU_MAX 3000.0f
#define BATT_CAPACITY 6800.0f

#define STATUS_CLEAR_MAX 15.0f
#define STATUS_HARD_NTU 60.0f
#define APTEEN_HARD_NTU 60.0f
#define APTEEN_SOFT_DLT 7.0f
#define APTEEN_COUNT_MS 60000UL

#define STATUS_CONFIRM 2
#define CLEAR_STABLE_COUNT 2
#define CLEAR_SLEEP_MS 5000UL
#define IDLE_LIGHT_SLEEP_MS 500UL

#define LORA_SS 5
#define LORA_RST 14
#define LORA_DIO0 2
#define LORA_FREQ 915E6
#define ACK_WAIT_MS 1000UL
#define MAX_TX_ATTEMPTS 6

#define READ_SAMPLE 100
#define READ_DELAY_MS 2
#define SENSOR_PERIOD_MS 1000UL

RTC_DS3231 rtc;
Adafruit_INA219 ina219;
bool rtcOK = false, inaOK = false;
DateTime compileTime;

float energy_mwh_acc = 0, used_mah_acc = 0, total_used_mah = 0;
float remaining_mah = BATT_CAPACITY;
float lastSentNtu = -1;
String lastSentStatus = "";
String assignedRole = "CM";
String stableStatus = "JERNIH", candidateStatus = "JERNIH";
int candidateCount = 0, clearStableCount = 0;
int lastRssiFromSink = 0;
float lastSnrFromSink = 0;
unsigned long lastEnergyMs = 0, lastReadMs = 0, lastTxMs = 0;
unsigned long lastApteenMs = 0;
bool pendingTx = false;
int txAttempts = 0;
int pendingAdc = 0;
float pendingVolt = 0, pendingNtu = 0;
String pendingReason = "NO_TX", pendingStatus = "JERNIH";

String fieldAt(const String &s, int index) {
  int start = 0;
  for (int i = 0; i < index; i++) {
    int comma = s.indexOf(',', start);
    if (comma < 0) return "";
    start = comma + 1;
  }
  int end = s.indexOf(',', start);
  if (end < 0) end = s.length();
  return s.substring(start, end);
}

bool validTime(DateTime t) {
  return t.year() >= 2024 && t.year() <= 2099 &&
         t.month() >= 1 && t.month() <= 12 &&
         t.day() >= 1 && t.day() <= 31 &&
         t.hour() <= 23 && t.minute() <= 59 && t.second() <= 59;
}
DateTime nowTime() {
  if (rtcOK) {
    DateTime t = rtc.now();
    if (validTime(t)) return t;
  }
  return compileTime + TimeSpan(millis() / 1000);
}
void timestamp(char *out, size_t n, DateTime t) {
  snprintf(out, n, "%04d-%02d-%02d %02d:%02d:%02d",
           t.year(), t.month(), t.day(), t.hour(), t.minute(), t.second());
}
int readAdcAverage() {
  uint32_t total = 0;
  for (int i = 0; i < READ_SAMPLE; i++) {
    total += analogRead(ADC_PIN);
    delay(READ_DELAY_MS);
  }
  return total / READ_SAMPLE;
}
float adcToVolt(int adc) { return adc * (3.3f / 4095.0f); }
float adcToNtu(int adc) {
  float ntu = REG_K * (ADC_JERNIH - (float)adc);
  if (!isfinite(ntu) || ntu < 0) ntu = 0;
  if (ntu > NTU_MAX) ntu = NTU_MAX;
  return ntu;
}
String getRawStatus(float ntu) {
  if (ntu > STATUS_HARD_NTU) return "SANGAT_KERUH";
  if (ntu > STATUS_CLEAR_MAX) return "KERUH";
  return "JERNIH";
}
String getStableStatus(float ntu) {
  String current = getRawStatus(ntu);
  if (current == "SANGAT_KERUH") {
    stableStatus = candidateStatus = current;
    candidateCount = STATUS_CONFIRM;
    return stableStatus;
  }
  if (stableStatus == "SANGAT_KERUH") {
    stableStatus = candidateStatus = current;
    candidateCount = STATUS_CONFIRM;
    return stableStatus;
  }
  if (current == candidateStatus) candidateCount++;
  else { candidateStatus = current; candidateCount = 1; }
  if (candidateCount >= STATUS_CONFIRM) stableStatus = candidateStatus;
  return stableStatus;
}
bool shouldTransmit(float ntu, const String &status, String &reason) {
  unsigned long now = millis();
  if (lastSentNtu < 0) { reason = "FIRST_TX"; return true; }

  // HT: kirim ketika NTU mencapai/melewati 60.
  if (ntu >= APTEEN_HARD_NTU &&
      (lastSentNtu < APTEEN_HARD_NTU || fabsf(ntu-lastSentNtu) >= APTEEN_SOFT_DLT)) {
    reason = "HARD_THRESHOLD";
    return true;
  }

  // ST: kirim jika perubahan NTU minimal 7, baik naik maupun turun.
  if (fabsf(ntu - lastSentNtu) >= APTEEN_SOFT_DLT) {
    reason = "SOFT_THRESHOLD";
    return true;
  }

  // Jika HT/ST/status tidak memicu, kirim data berkala melalui COUNT_TIME.
  if (now - lastApteenMs >= APTEEN_COUNT_MS) {
    reason = "COUNT_TIME";
    return true;
  }

  reason = "NO_TX";
  return false;
}
void sampleEnergy() {
  if (!inaOK) return;
  unsigned long now = millis();
  if (!lastEnergyMs) { lastEnergyMs = now; return; }
  float dtHours = (now - lastEnergyMs) / 3600000.0f;
  float v = ina219.getBusVoltage_V();
  float ma = fabsf(ina219.getCurrent_mA());
  if (isfinite(v) && isfinite(ma) && v > 0) {
    energy_mwh_acc += v * ma * dtHours;
    float deltaMah = ma * dtHours;
    used_mah_acc += deltaMah;
    total_used_mah += deltaMah;
    remaining_mah = constrain(BATT_CAPACITY - total_used_mah, 0.0f, BATT_CAPACITY);
  }
  lastEnergyMs = now;
}
bool receiveAck() {
  int size = LoRa.parsePacket();
  if (!size) return false;
  String msg;
  while (LoRa.available()) msg += (char)LoRa.read();
  int rssi = LoRa.packetRssi();
  float snr = LoRa.packetSnr();
  char expected[32];
  snprintf(expected, sizeof(expected), "ACK_FROM_SINK_100_TO_NODE_%d_OK", NODE_ID);
  if (msg.indexOf(expected) >= 0) {
    lastRssiFromSink = rssi;
    lastSnrFromSink = snr;
    Serial.printf("[ACK] %s | RSSI=%d dBm SNR=%.2f dB\n", msg.c_str(), rssi, snr);
    return true;
  }
  Serial.printf("[RX] Paket bukan ACK node ini: %s\n", msg.c_str());
  return false;
}
void processRoleControl() {
  int size = LoRa.parsePacket();
  if (!size) return;
  String msg;
  while (LoRa.available()) msg += (char)LoRa.read();
  if (msg.startsWith("ROLE,")) {
    // Format broadcast: ROLE,1,CH,2,CM
    String role = fieldAt(msg, NODE_ID * 2);
    if (role == "CH" || role == "CM") {
      if (role != assignedRole) {
        assignedRole = role;
        Serial.printf("[ROLE] Node %d sekarang %s\n", NODE_ID, assignedRole.c_str());
      }
    }
  }
  LoRa.receive();
}

void sendPending() {
  float busV = inaOK ? ina219.getBusVoltage_V() : 0;
  float currentMa = inaOK ? ina219.getCurrent_mA() : 0;
  if (!isfinite(busV) || busV < 0) busV = 0;
  if (!isfinite(currentMa)) currentMa = 0;
  char ts[24]; timestamp(ts, sizeof(ts), nowTime());

  // Urutan 18 field: node_id,timestamp,bus_volt,current_ma,adc_val,sensor_volt,
  // ntu_val,energy_mwh,interval_sec,used_mah,total_used_mah,batt_pct,
  // remaining_mah,reason,status_air,scenario,node_rssi,node_snr
  float battPct = 100.0f * remaining_mah / BATT_CAPACITY;
  float interval = (millis() - lastTxMs) / 1000.0f;
  char payload[360];
  snprintf(payload, sizeof(payload),
    "%d,%s,%.3f,%.3f,%d,%.3f,%.2f,%.4f,%.1f,%.6f,%.6f,%.2f,%.2f,%s,%s,%s,%d,%.2f",
    NODE_ID, ts, busV, currentMa, pendingAdc, pendingVolt, pendingNtu,
    energy_mwh_acc, interval, used_mah_acc, total_used_mah, battPct,
    remaining_mah, pendingReason.c_str(), pendingStatus.c_str(), TX_SCENARIO,
    lastRssiFromSink, lastSnrFromSink);

  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print(payload);
  int ok = LoRa.endPacket();
  LoRa.receive();
  Serial.printf("[TX] %s | %s\n", ok ? "OK" : "GAGAL", payload);
  lastTxMs = millis();

  bool ack = false;
  unsigned long start = millis();
  while (millis() - start < ACK_WAIT_MS) {
    if (receiveAck()) { ack = true; break; }
    delay(10);
  }
  if (ack) {
    lastSentNtu = pendingNtu;
    lastSentStatus = pendingStatus;
    lastApteenMs = millis();
    pendingTx = false;
    txAttempts = 0;
    used_mah_acc = 0;
    energy_mwh_acc = 0;
    Serial.println("[ACK] Data dikonfirmasi diterima sink/server.");
  } else {
    txAttempts++;
    Serial.printf("[ACK] Timeout %d/%d\n", txAttempts, MAX_TX_ATTEMPTS);
    if (txAttempts >= MAX_TX_ATTEMPTS) {
      Serial.println("[ACK] Batas retry tercapai; pending data dilepas.");
      pendingTx = false;
      txAttempts = 0;
    }
  }
}
void lightSleepMs(uint32_t ms) {
  LoRa.receive();
  Serial.flush();
  esp_sleep_enable_timer_wakeup((uint64_t)ms * 1000ULL);
  esp_light_sleep_start();
}
void setup() {
  Serial.begin(115200);
  delay(500);
  compileTime = DateTime(F(__DATE__), F(__TIME__));
  analogReadResolution(12);
  analogSetPinAttenuation(ADC_PIN, ADC_11db);
  pinMode(ADC_PIN, INPUT);

  Wire.begin();
  rtcOK = rtc.begin();
  if (rtcOK) {
    DateTime t = rtc.now();
    if (rtc.lostPower() || !validTime(t)) rtc.adjust(compileTime);
  }
  inaOK = ina219.begin();

  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("[ERROR] LoRa gagal dimulai. Periksa pin/kabel/frekuensi.");
    while (true) delay(1000);
  }
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();
  LoRa.receive();
  lastEnergyMs = lastTxMs = lastApteenMs = millis();
  Serial.println("NODE 2 APTEEN siap | HT=60 NTU | ST=7 NTU | COUNT_TIME=60 detik | CH/CM dinamis");
}
void loop() {
  processRoleControl();
  sampleEnergy();

  if (millis() - lastReadMs >= SENSOR_PERIOD_MS && !pendingTx) {
    lastReadMs = millis();
    int adc = readAdcAverage();
    float volt = adcToVolt(adc);
    float ntu = adcToNtu(adc);
    String status = getStableStatus(ntu);
    String reason;
    bool trigger = shouldTransmit(ntu, status, reason);
    if (trigger) {
      pendingAdc = adc;
      pendingVolt = volt;
      pendingNtu = ntu;
      pendingStatus = status;
      pendingReason = reason;
      pendingTx = true;
      txAttempts = 0;
    }
    if (status == "JERNIH" && ntu <= STATUS_CLEAR_MAX) clearStableCount++;
    else clearStableCount = 0;
    Serial.printf("[SENSOR] N%d role=%s ADC=%d NTU=%.2f status=%s trigger=%s reason=%s\n",
      NODE_ID, assignedRole.c_str(), adc, ntu, status.c_str(), trigger ? "YA" : "TIDAK", reason.c_str());
  }

  if (pendingTx) sendPending();
  else if (clearStableCount >= CLEAR_STABLE_COUNT) {
    Serial.println("[SLEEP] Air jernih stabil, light sleep 5 detik.");
    clearStableCount = 0;
    lightSleepMs(CLEAR_SLEEP_MS);
  } else {
    // Idle sleep pendek; sensor dibaca lagi setelah bangun.
    lightSleepMs(IDLE_LIGHT_SLEEP_MS);
  }
}
