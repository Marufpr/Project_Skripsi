#include <SPI.h>
#include <LoRa.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <time.h>

// =============================================================
// SINK / GATEWAY - CH 100
// Menerima data Node 1 dan Node 2 melalui LoRa.
// Meneruskan data ke insert.php melalui WiFi.
// Mengirim ACK + epoch ke node.
// used_mah dan total_used_mah diteruskan apa adanya,
// tanpa pembagian atau perkalian 1000.
// =============================================================

#define GATEWAY_ID 100

#define LORA_SS    5
#define LORA_RST   14
#define LORA_DIO0  2
#define LORA_FREQ  915E6
#define LORA_SF    7
#define LORA_BW    125E3
#define LORA_CR    5

const char* WIFI_SSID = "hi";
const char* WIFI_PASSWORD = "qwerty123";
const char* SERVER_URL = "http://10.219.120.84/tambak_airr/insert.php";

const char* NTP_1 = "pool.ntp.org";
const char* NTP_2 = "id.pool.ntp.org";
const char* NTP_3 = "time.google.com";
const long GMT_OFFSET_SEC = 7 * 3600;
const int DAYLIGHT_OFFSET_SEC = 0;

String urlEncode(const String& input) {
  String encoded = "";
  for (size_t i = 0; i < input.length(); i++) {
    char c = input[i];
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
        (c >= '0' && c <= '9') || c == '-' || c == '_' ||
        c == '.' || c == '~') {
      encoded += c;
    } else if (c == ' ') {
      encoded += '+';
    } else {
      char hex[4];
      sprintf(hex, "%%%02X", (unsigned char)c);
      encoded += hex;
    }
  }
  return encoded;
}

String getEpochString() {
  time_t now;
  time(&now);
  if (now < 1000000000) return "0";
  return String((unsigned long)now);
}

String getTimeString() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 1000)) return "1970-01-01 00:00:00";
  char buffer[25];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &timeinfo);
  return String(buffer);
}

void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  Serial.println("Menghubungkan WiFi...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000UL) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi OK. IP Gateway: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi gagal terhubung.");
  }
}

bool syncNTP() {
  Serial.println("Sinkronisasi NTP...");
  configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, NTP_1, NTP_2, NTP_3);
  struct tm timeinfo;
  if (getLocalTime(&timeinfo, 5000)) {
    Serial.print("NTP OK: ");
    Serial.println(getTimeString());
    return true;
  }
  Serial.println("NTP gagal.");
  return false;
}

bool postToServer(
  int nodeID, String timestamp, float busVolt, float currentMA,
  int adcVal, float sensorVolt, float ntu, float energyMWh,
  int intervalSec, float usedMAh, float totalUsedMAh,
  float batteryPct, float remainingMAh, String txReason,
  String waterStatus, String scenario, int nodeRSSI, float nodeSNR,
  String nodeRole, String nodeStatus
) {
  if (WiFi.status() != WL_CONNECTED) connectWiFi();
  if (WiFi.status() != WL_CONNECTED) return false;

  HTTPClient http;
  http.setConnectTimeout(5000);
  http.setTimeout(5000);
  http.begin(SERVER_URL);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");

  String body = "";
  body += "node_id=" + String(nodeID);
  body += "&node_role=" + urlEncode(nodeRole);
  body += "&node_status=" + urlEncode(nodeStatus);
  body += "&timestamp=" + urlEncode(timestamp);
  body += "&bus_volt=" + String(busVolt, 3);
  body += "&current_ma=" + String(currentMA, 3);
  body += "&adc_val=" + String(adcVal);
  body += "&sensor_volt=" + String(sensorVolt, 3);
  body += "&ntu_val=" + String(ntu, 3);
  body += "&energy_mwh=" + String(energyMWh, 3);
  body += "&interval_sec=" + String(intervalSec);

  // Nilai mAh diteruskan langsung, tidak dibagi/dikali 1000.
  body += "&used_mah=" + String(usedMAh, 6);
  body += "&total_used_mah=" + String(totalUsedMAh, 6);

  body += "&battery_pct=" + String(batteryPct, 3);
  body += "&remaining_mah=" + String(remainingMAh, 3);
  body += "&tx_reason=" + urlEncode(txReason);
  body += "&water_status=" + urlEncode(waterStatus);
  body += "&scenario=" + urlEncode(scenario);
  body += "&node_rssi=" + String(nodeRSSI);
  body += "&node_snr=" + String(nodeSNR, 2);
  body += "&gateway_id=" + String(GATEWAY_ID);

  Serial.println("POST ke server:");
  Serial.println(body);

  int httpCode = http.POST(body);
  String response = http.getString();

  Serial.print("HTTP Code: ");
  Serial.println(httpCode);
  Serial.print("Response: ");
  Serial.println(response);

  bool success = (httpCode == 200 && response.indexOf("INSERT_SUCCESS") != -1);

  http.end();
  return success;
}

bool parsePayload(
  String payload, int &nodeID, String &timestamp, float &busVolt,
  float &currentMA, int &adcVal, float &sensorVolt, float &ntu,
  float &energyMWh, int &intervalSec, float &usedMAh,
  float &totalUsedMAh, float &batteryPct, float &remainingMAh,
  String &txReason, String &waterStatus, String &scenario,
  int &nodeRSSI, float &nodeSNR
) {
  String fields[18];
  int count = 0;
  int start = 0;

  while (count < 18) {
    int pos = payload.indexOf('|', start);
    if (pos == -1) {
      fields[count++] = payload.substring(start);
      break;
    }
    fields[count++] = payload.substring(start, pos);
    start = pos + 1;
  }

  if (count != 18) {
    Serial.print("Jumlah field tidak valid: ");
    Serial.println(count);
    return false;
  }

  nodeID = fields[0].toInt();
  timestamp = fields[1];
  busVolt = fields[2].toFloat();
  currentMA = fields[3].toFloat();
  adcVal = fields[4].toInt();
  sensorVolt = fields[5].toFloat();
  ntu = fields[6].toFloat();
  energyMWh = fields[7].toFloat();
  intervalSec = fields[8].toInt();
  usedMAh = fields[9].toFloat();
  totalUsedMAh = fields[10].toFloat();
  batteryPct = fields[11].toFloat();
  remainingMAh = fields[12].toFloat();
  txReason = fields[13];
  waterStatus = fields[14];
  scenario = fields[15];
  nodeRSSI = fields[16].toInt();
  nodeSNR = fields[17].toFloat();

  return nodeID == 1 || nodeID == 2;
}

void sendACK(int nodeID) {
  String ack = "ACK|" + String(GATEWAY_ID) + "|" +
               String(nodeID) + "|" + getEpochString();

  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print(ack);
  LoRa.endPacket();

  Serial.print("ACK dikirim: ");
  Serial.println(ack);
  LoRa.receive();
}

void processPayload(String payload) {
  int nodeID, adcVal, intervalSec, nodeRSSI;
  String timestamp, txReason, waterStatus, scenario;
  float busVolt, currentMA, sensorVolt, ntu, energyMWh;
  float usedMAh, totalUsedMAh, batteryPct, remainingMAh, nodeSNR;

  if (!parsePayload(payload, nodeID, timestamp, busVolt, currentMA,
                    adcVal, sensorVolt, ntu, energyMWh, intervalSec,
                    usedMAh, totalUsedMAh, batteryPct, remainingMAh,
                    txReason, waterStatus, scenario, nodeRSSI, nodeSNR)) {
    return;
  }

  int linkRSSI = LoRa.packetRssi();
  float linkSNR = LoRa.packetSnr();

  String nodeRole = "CM";
  String nodeStatus = "active";

  Serial.println();
  Serial.println("========================================");
  Serial.println("DATA NODE DITERIMA");
  Serial.println("========================================");
  Serial.print("Node       : "); Serial.println(nodeID);
  Serial.print("Timestamp  : "); Serial.println(timestamp);
  Serial.print("NTU        : "); Serial.println(ntu, 2);
  Serial.print("Status Air : "); Serial.println(waterStatus);
  Serial.print("Voltage    : "); Serial.print(busVolt, 2); Serial.println(" V");
  Serial.print("Current    : "); Serial.print(currentMA, 2); Serial.println(" mA");

  float power_mW = busVolt * currentMA;
  Serial.print("P = V x I  : "); Serial.print(power_mW, 2); Serial.println(" mW");

  Serial.print("Interval   : "); Serial.print(intervalSec); Serial.println(" detik");
  Serial.print("Used       : "); Serial.print(usedMAh, 6); Serial.println(" mAh");
  Serial.print("Total Used : "); Serial.print(totalUsedMAh, 6); Serial.println(" mAh");
  Serial.print("RSSI link  : "); Serial.print(linkRSSI); Serial.println(" dBm");
  Serial.print("SNR link   : "); Serial.print(linkSNR, 2); Serial.println(" dB");

  bool postOK = postToServer(
    nodeID, timestamp, busVolt, currentMA, adcVal, sensorVolt, ntu,
    energyMWh, intervalSec, usedMAh, totalUsedMAh, batteryPct,
    remainingMAh, txReason, waterStatus, scenario,
    linkRSSI, linkSNR, nodeRole, nodeStatus
  );

  sendACK(nodeID);

  Serial.println(postOK ? "INSERT SERVER BERHASIL." : "INSERT SERVER GAGAL.");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("========================================");
  Serial.println("SINK / GATEWAY CH 100");
  Serial.println("PERIODIK 30 DETIK");
  Serial.println("========================================");

  connectWiFi();
  syncNTP();

  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa gagal!");
    while (1) delay(1000);
  }

  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(LORA_CR);
  LoRa.receive();

  Serial.println("Sink/Gateway siap.");
}

void loop() {
  int packetSize = LoRa.parsePacket();

  if (packetSize) {
    String payload = "";
    while (LoRa.available()) payload += (char)LoRa.read();

    Serial.print("Payload masuk: ");
    Serial.println(payload);

    processPayload(payload);
    LoRa.receive();
  }

  static unsigned long lastWiFiCheck = 0;
  if (millis() - lastWiFiCheck > 10000UL) {
    lastWiFiCheck = millis();
    if (WiFi.status() != WL_CONNECTED) connectWiFi();
  }

  delay(5);
}
