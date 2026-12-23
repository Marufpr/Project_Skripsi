#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <RTClib.h>

// =============================================================
// NODE 2 - KOLAM B
// FULL PERIODIK + TDMA + ACK + RTC SYNC
//
// Pengiriman data setiap 30 detik.
// Tidak menggunakan APTEEN threshold-sensitive.
// Tidak menggunakan Active-Sleep.
// =============================================================

#define NODE_ID 2

// =============================================================
// LORA
// =============================================================

#define LORA_SS    5
#define LORA_RST   14
#define LORA_DIO0  2

#define LORA_FREQ  915E6
#define LORA_SF    7
#define LORA_BW    125E3
#define LORA_CR    5

// =============================================================
// SENSOR TURBIDITY
// =============================================================

#define TURBIDITY_PIN 34

#define ADC_JERNIH 2164.0
#define REG_K      0.09346
#define NTU_MAX    3000.0

// Batas ini hanya untuk menentukan STATUS AIR.
// Bukan sebagai pemicu pengiriman data.
#define NTU_BATAS_KERUH         20.0
#define NTU_BATAS_SANGAT_KERUH  80.0

// =============================================================
// INA219
// =============================================================

Adafruit_INA219 ina219;

// =============================================================
// RTC
// =============================================================

RTC_DS3231 rtc;

bool rtcSynced = false;

// =============================================================
// PERIODIK
// =============================================================

#define PERIODIC_MS 30000UL

// Node 1 = slot 0 detik
#define START_OFFSET_MS 5000UL

// =============================================================
// ACK
// =============================================================

#define ACK_WAIT_MS 1000UL
#define MAX_RETRY 2

// =============================================================
// BATTERY
// =============================================================

float energy_left_mWh = 25160.0;

const float BATTERY_CAPACITY_mAh = 6800.0;

float total_used_mAh = 0.0;

// =============================================================
// RSSI & SNR
// Nilai terakhir dari ACK Gateway
// =============================================================

int lastRSSI = -999;
float lastSNR = -999.0;

// =============================================================
// TIMESTAMP
// =============================================================

String getTimestamp() {

  DateTime now = rtc.now();

  char buffer[25];

  sprintf(
    buffer,
    "%04d-%02d-%02d %02d:%02d:%02d",
    now.year(),
    now.month(),
    now.day(),
    now.hour(),
    now.minute(),
    now.second()
  );

  return String(buffer);
}

// =============================================================
// TURBIDITY
// =============================================================

float readNTU(int adcValue) {

  float ntu =
    REG_K *
    (ADC_JERNIH - adcValue) +
    1.0;

  if (ntu < 0)
    ntu = 0;

  if (ntu > NTU_MAX)
    ntu = NTU_MAX;

  return ntu;
}

// =============================================================
// STATUS AIR
// Hanya informasi kondisi air.
// Tidak digunakan sebagai pemicu pengiriman.
// =============================================================

String getWaterStatus(float ntu) {

  if (ntu < NTU_BATAS_KERUH) {

    return "JERNIH";

  } else if (
    ntu < NTU_BATAS_SANGAT_KERUH
  ) {

    return "KERUH";

  } else {

    return "SANGAT_KERUH";
  }
}

// =============================================================
// BATTERY PERCENTAGE
// =============================================================

float getBatteryPercentage() {

  float maxEnergy =
    BATTERY_CAPACITY_mAh * 3.7;

  float percentage =
    (energy_left_mWh /
     maxEnergy) * 100.0;

  if (percentage < 0)
    percentage = 0;

  if (percentage > 100)
    percentage = 100;

  return percentage;
}

// =============================================================
// PROSES ACK
//
// FORMAT:
// ACK|100|1|EPOCH
// =============================================================

bool processACK() {

  int packetSize =
    LoRa.parsePacket();

  if (!packetSize)
    return false;

  String packet = "";

  while (LoRa.available()) {

    packet +=
      (char)LoRa.read();
  }

  Serial.print(
    "Paket diterima : "
  );

  Serial.println(packet);

  // -----------------------------------------------------------
  // HARUS ACK
  // -----------------------------------------------------------

  if (
    !packet.startsWith("ACK|")
  ) {

    Serial.println(
      "Bukan ACK. Diabaikan."
    );

    return false;
  }

  // -----------------------------------------------------------
  // PARSING
  // -----------------------------------------------------------

  int p1 =
    packet.indexOf('|');

  int p2 =
    packet.indexOf(
      '|',
      p1 + 1
    );

  int p3 =
    packet.indexOf(
      '|',
      p2 + 1
    );

  if (
    p1 == -1 ||
    p2 == -1 ||
    p3 == -1
  ) {

    Serial.println(
      "Format ACK tidak valid."
    );

    return false;
  }

  String ackType =
    packet.substring(
      0,
      p1
    );

  int gatewayID =
    packet.substring(
      p1 + 1,
      p2
    ).toInt();

  int targetNode =
    packet.substring(
      p2 + 1,
      p3
    ).toInt();

  String epochString =
    packet.substring(
      p3 + 1
    );

  // -----------------------------------------------------------
  // VALIDASI ACK
  // -----------------------------------------------------------

  if (ackType != "ACK") {

    return false;
  }

  if (gatewayID != 100) {

    Serial.println(
      "ACK bukan dari Gateway 100."
    );

    return false;
  }

  // ACK harus khusus untuk Node 1
  if (targetNode != NODE_ID) {

    Serial.print(
      "ACK untuk Node "
    );

    Serial.print(
      targetNode
    );

    Serial.println(
      ". Diabaikan."
    );

    return false;
  }

  // ===========================================================
  // ACK VALID
  // ===========================================================

  lastRSSI =
    LoRa.packetRssi();

  lastSNR =
    LoRa.packetSnr();

  Serial.println(
    "========== ACK VALID =========="
  );

  Serial.print(
    "Gateway : "
  );

  Serial.println(
    gatewayID
  );

  Serial.print(
    "Node    : "
  );

  Serial.println(
    targetNode
  );

  Serial.print(
    "RSSI    : "
  );

  Serial.print(
    lastRSSI
  );

  Serial.println(
    " dBm"
  );

  Serial.print(
    "SNR     : "
  );

  Serial.print(
    lastSNR,
    2
  );

  Serial.println(
    " dB"
  );

  // ===========================================================
  // SINKRONISASI RTC
  // ===========================================================

  unsigned long epoch =
    strtoul(
      epochString.c_str(),
      NULL,
      10
    );

  if (epoch > 1000000000UL) {

    rtc.adjust(
      DateTime(epoch)
    );

    rtcSynced = true;

    Serial.println(
      "RTC berhasil disinkronkan."
    );

    Serial.print(
      "Waktu RTC : "
    );

    Serial.println(
      getTimestamp()
    );
  }

  return true;
}

// =============================================================
// TUNGGU ACK
// =============================================================

bool waitForACK() {

  unsigned long start =
    millis();

  while (
    millis() - start <
    ACK_WAIT_MS
  ) {

    if (processACK()) {

      return true;
    }

    delay(5);
  }

  return false;
}

// =============================================================
// KIRIM DATA
//
// FULL PERIODIK
//
// Data SELALU dikirim setiap 30 detik.
// Nilai NTU tidak menentukan pengiriman.
// =============================================================

void sendData() {

  // ===========================================================
  // SENSOR
  // ===========================================================

  int adcValue =
    analogRead(
      TURBIDITY_PIN
    );

  float sensorVoltage =
    adcValue *
    (3.3 / 4095.0);

  float ntu =
    readNTU(
      adcValue
    );

  String statusAir =
    getWaterStatus(
      ntu
    );

  // ===========================================================
  // RTC
  // ===========================================================

  String timestamp =
    getTimestamp();

  // ===========================================================
  // ALASAN PENGIRIMAN
  //
  // SELALU PERIODIC
  // ===========================================================

  String reason =
    "PERIODIC";

  // ===========================================================
  // INA219
  // ===========================================================

  float busVoltage =
    ina219.getBusVoltage_V();

  float current_mA =
    ina219.getCurrent_mA();

  if (current_mA < 0) {

    current_mA = 0;
  }

  // Daya listrik: P = V x I
  // current_mA dikonversi ke Ampere untuk power_W.
  float current_A = current_mA / 1000.0;
  float power_W = busVoltage * current_A;
  float power_mW = power_W * 1000.0;

  // ===========================================================
  // ENERGI
  // ===========================================================

  float used_mAh =
    (current_mA * 30.0) /
    3600.0;

  if (used_mAh < 0)
    used_mAh = 0;

  total_used_mAh +=
    used_mAh;

  if (total_used_mAh < 0)
    total_used_mAh = 0;

  energy_left_mWh -=
    used_mAh *
    busVoltage;

  if (
    energy_left_mWh < 0
  ) {

    energy_left_mWh = 0;
  }

  float battPct =
    getBatteryPercentage();

  float remaining_mAh =
    energy_left_mWh /
    3.7;

  // ===========================================================
  // SCENARIO
  //
  // Hanya sebagai penanda bahwa data berasal
  // dari pengujian full periodik.
  // ===========================================================

  String scenario =
    "FULL_PERIODIC";

  // ===========================================================
  // PAYLOAD 18 FIELD
  // ===========================================================

  String payload = "";

  payload += String(NODE_ID);
  payload += "|";

  payload += timestamp;
  payload += "|";

  payload += String(
    busVoltage,
    2
  );

  payload += "|";

  payload += String(
    current_mA,
    2
  );

  payload += "|";

  payload += String(
    adcValue
  );

  payload += "|";

  payload += String(
    sensorVoltage,
    3
  );

  payload += "|";

  payload += String(
    ntu,
    2
  );

  payload += "|";

  payload += String(
    energy_left_mWh,
    2
  );

  payload += "|";

  payload += "30";

  payload += "|";

  payload += String(
    used_mAh,
    6
  );

  payload += "|";

  payload += String(
    total_used_mAh,
    6
  );

  payload += "|";

  payload += String(
    battPct,
    2
  );

  payload += "|";

  payload += String(
    remaining_mAh,
    2
  );

  payload += "|";

  payload += reason;

  payload += "|";

  payload += statusAir;

  payload += "|";

  payload += scenario;

  payload += "|";

  // RSSI/SNR dari ACK sebelumnya
  payload += String(
    lastRSSI
  );

  payload += "|";

  payload += String(
    lastSNR,
    2
  );

  // ===========================================================
  // SERIAL MONITOR
  // ===========================================================

  Serial.println();
  Serial.println(
    "================================"
  );

  Serial.println(
    "NODE 2 - FULL PERIODIK"
  );

  Serial.println(
    "Mengirim data..."
  );

  Serial.println(
    payload
  );

  Serial.print("Daya P=VI : ");
  Serial.print(power_mW, 2);
  Serial.println(" mW");

  // ===========================================================
  // RETRY ACK
  // ===========================================================

  bool ackReceived =
    false;

  for (
    int retry = 1;
    retry <= MAX_RETRY;
    retry++
  ) {

    Serial.print(
      "Percobaan : "
    );

    Serial.println(
      retry
    );

    LoRa.idle();

    LoRa.beginPacket();

    LoRa.print(
      payload
    );

    LoRa.endPacket();

    LoRa.receive();

    if (
      waitForACK()
    ) {

      ackReceived =
        true;

      Serial.println(
        "ACK berhasil diterima."
      );

      break;
    }

    Serial.println(
      "ACK tidak diterima."
    );
  }

  if (!ackReceived) {

    Serial.println(
      "Gagal mendapatkan ACK."
    );
  }

  LoRa.receive();
}

// =============================================================
// SETUP
// =============================================================

void setup() {

  Serial.begin(
    115200
  );

  delay(1000);

  Serial.println();
  Serial.println(
    "======================================"
  );

  Serial.println(
    "NODE 2 - KOLAM B"
  );

  Serial.println(
    "FULL PERIODIK"
  );

  Serial.println(
    "TDMA SLOT 5 DETIK"
  );

  Serial.println(
    "PERIODE 30 DETIK"
  );

  Serial.println(
    "RTC AUTO SYNC"
  );

  Serial.println(
    "======================================"
  );

  // =========================================================
  // I2C
  // =========================================================

  Wire.begin();

  // =========================================================
  // INA219
  // =========================================================

  if (!ina219.begin()) {

    Serial.println(
      "INA219 tidak ditemukan!"
    );
  }

  // =========================================================
  // RTC
  // =========================================================

  if (!rtc.begin()) {

    Serial.println(
      "RTC tidak ditemukan!"
    );
  }

  // =========================================================
  // LORA
  // =========================================================

  LoRa.setPins(
    LORA_SS,
    LORA_RST,
    LORA_DIO0
  );

  if (
    !LoRa.begin(
      LORA_FREQ
    )
  ) {

    Serial.println(
      "LoRa gagal!"
    );

    while (1) {
      delay(1000);
    }
  }

  LoRa.setSpreadingFactor(
    LORA_SF
  );

  LoRa.setSignalBandwidth(
    LORA_BW
  );

  LoRa.setCodingRate4(
    LORA_CR
  );

  LoRa.receive();

  Serial.println(
    "LoRa Node 2 siap."
  );

  // Tunggu sampai slot Node 2 (5 detik)
  Serial.println("Menunggu slot Node 2 selama 5 detik...");
  delay(START_OFFSET_MS);

  // Pengiriman pertama setelah offset
  sendData();
}

// =============================================================
// LOOP
// =============================================================

void loop() {

  static unsigned long
    nextSend =
      millis() +
      PERIODIC_MS;

  unsigned long now =
    millis();

  if (
    (long)(now - nextSend) >= 0
  ) {

    sendData();

    nextSend +=
      PERIODIC_MS;
  }

  delay(10);
}