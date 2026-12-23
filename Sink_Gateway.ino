/*
  SINK / GATEWAY ESP32
  LoRa RFM95W + Wi-Fi + HTTP + PHP/MySQL  (versi perbaikan)

  1. Menerima data Node 1 dan Node 2 via LoRa.
  2. Membaca RSSI dan SNR paket.
  3. Menentukan CH/CM berdasarkan remaining_mah terbesar.
  4. Mengirim data ke insert.php (dengan diagnosis koneksi).
  5. Mengirim ACK hanya setelah data berhasil disimpan.
  6. Menyiarkan role CH/CM ke node.
*/

#include <WiFi.h>
#include <HTTPClient.h>
#include <SPI.h>
#include <LoRa.h>
#include <math.h>

// ==================================================
// 1. KONFIGURASI
// ==================================================
#define SINK_ID 100

#define WIFI_SSID     "Mi"
#define WIFI_PASSWORD "pppppppp"

// Ubah sesuai IP komputer server (cek dengan ipconfig) dan port Apache.
#define SERVER_HOST "10.38.242.84"
#define SERVER_PORT 80
#define SERVER_PATH "/Buwung/insert.php"

#define LORA_SS   5
#define LORA_RST  14
#define LORA_DIO0 2
#define LORA_FREQ 915E6

#define NODE_COUNT 2

const unsigned long WIFI_TIMEOUT_MS = 10000;
const unsigned long HTTP_TIMEOUT_MS = 5000;
const unsigned long TCP_TEST_MS     = 2000;
const int HTTP_MAX_TRY = 2;

// ==================================================
// 2. VARIABEL NODE DAN ROLE
// ==================================================
float latestRemaining[NODE_COUNT + 1] = {0};
bool nodeSeen[NODE_COUNT + 1] = {false, false, false};
String nodeRole[NODE_COUNT + 1] = {"", "CM", "CM"};

// ==================================================
// 3. MEMBACA FIELD CSV
// ==================================================
String fieldAt(const String &data, int index) {
  int start = 0;
  for (int i = 0; i < index; i++) {
    int comma = data.indexOf(',', start);
    if (comma < 0) return "";
    start = comma + 1;
  }
  int end = data.indexOf(',', start);
  if (end < 0) end = data.length();
  return data.substring(start, end);
}

// ==================================================
// 4. URL ENCODING
// ==================================================
String urlEncode(const String &input) {
  const char *hex = "0123456789ABCDEF";
  String output;
  output.reserve(input.length() * 3);
  for (size_t i = 0; i < input.length(); i++) {
    uint8_t c = (uint8_t)input[i];
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
        (c >= '0' && c <= '9') || c == '-' || c == '_' ||
        c == '.' || c == '~') {
      output += (char)c;
    } else {
      output += '%';
      output += hex[(c >> 4) & 0x0F];
      output += hex[c & 0x0F];
    }
  }
  return output;
}

// ==================================================
// 5. KONEKSI WI-FI
// ==================================================
bool ensureWiFiConnected() {
  if (WiFi.status() == WL_CONNECTED) return true;

  Serial.println("\n[WiFi] Koneksi terputus, mencoba menyambung ulang...");
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TIMEOUT_MS) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi ERROR] Gagal terhubung.");
    return false;
  }
  Serial.print("[WiFi] IP Sink: ");  Serial.println(WiFi.localIP());
  Serial.print("[WiFi] Gateway: ");  Serial.println(WiFi.gatewayIP());
  Serial.print("[WiFi] Subnet: ");   Serial.println(WiFi.subnetMask());
  return true;
}

// ==================================================
// 6. TES KONEKSI TCP KE SERVER (DIAGNOSIS)
// ==================================================
bool testServerPort() {
  WiFiClient test;
  Serial.printf("[NET] Tes TCP ke %s:%d ... ", SERVER_HOST, SERVER_PORT);
  bool ok = test.connect(SERVER_HOST, SERVER_PORT, TCP_TEST_MS);
  if (ok) {
    Serial.println("TERBUKA");
    test.stop();
    return true;
  }
  Serial.println("GAGAL");
  Serial.println("[NET] Penyebab umum:");
  Serial.println("[NET]  - Apache/XAMPP belum dijalankan");
  Serial.println("[NET]  - IP server berubah (cek ipconfig)");
  Serial.println("[NET]  - Port Apache bukan 80");
  Serial.println("[NET]  - Firewall memblokir port");
  return false;
}

// ==================================================
// 7. PEMILIHAN CH / CM
// ==================================================
void electRoles() {
  nodeRole[1] = "CM";
  nodeRole[2] = "CM";

  if (nodeSeen[1] && nodeSeen[2]) {
    if (latestRemaining[1] >= latestRemaining[2]) {
      nodeRole[1] = "CH";
      nodeRole[2] = "CM";
    } else {
      nodeRole[1] = "CM";
      nodeRole[2] = "CH";
    }
  }

  Serial.printf("[ELECTION] N1=%.2f mAh (%s), N2=%.2f mAh (%s)\n",
                latestRemaining[1], nodeRole[1].c_str(),
                latestRemaining[2], nodeRole[2].c_str());
}

// ==================================================
// 8. SIARAN ROLE KE NODE
// ==================================================
void broadcastRoles() {
  String message = "ROLE,1," + nodeRole[1] + ",2," + nodeRole[2];

  LoRa.idle();
  if (LoRa.beginPacket() == 1) {
    LoRa.print(message);
    int result = LoRa.endPacket();
    if (result == 1) Serial.println("[ROLE TX] " + message);
    else Serial.println("[ROLE ERROR] Pengiriman role gagal.");
  } else {
    Serial.println("[ROLE ERROR] Gagal memulai paket.");
  }
  LoRa.receive();
}

// ==================================================
// 9. KIRIM DATA KE PHP
// ==================================================
bool postOnce(const String &body) {
  WiFiClient client;
  HTTPClient http;

  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.setTimeout(HTTP_TIMEOUT_MS);

  if (!http.begin(client, SERVER_HOST, SERVER_PORT, SERVER_PATH)) {
    Serial.println("[HTTP ERROR] http.begin gagal.");
    return false;
  }
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");

  int httpCode = http.POST(body);
  String response = "";
  if (httpCode > 0) {
    response = http.getString();
    response.trim();
  }

  Serial.printf("[HTTP] Kode=%d | Respons=%s\n", httpCode, response.c_str());
  if (httpCode < 0) {
    Serial.print("[HTTP ERROR] ");
    Serial.println(HTTPClient::errorToString(httpCode));
  }
  http.end();

  return (httpCode == HTTP_CODE_OK && response == "OK_INSERT_SUCCESS");
}

bool postToServer(const String &payload, int rssi, float snr, const String &role) {
  if (!ensureWiFiConnected()) return false;

  String body =
    "payload=" + urlEncode(payload) +
    "&node_rssi=" + String(rssi) +
    "&node_snr=" + String(snr, 2) +
    "&node_role=" + role +
    "&node_status=active";

  Serial.printf("[HTTP] POST http://%s:%d%s | payload %u karakter | role=%s\n",
                SERVER_HOST, SERVER_PORT, SERVER_PATH,
                (unsigned int)payload.length(), role.c_str());

  for (int attempt = 1; attempt <= HTTP_MAX_TRY; attempt++) {
    // Tes port dulu agar pesan error jelas dan tidak menunggu lama.
    if (!testServerPort()) {
      if (attempt < HTTP_MAX_TRY) { delay(200); continue; }
      return false;
    }
    if (postOnce(body)) {
      Serial.println("[SERVER] Data berhasil disimpan.");
      return true;
    }
    Serial.printf("[HTTP] Percobaan %d/%d gagal.\n", attempt, HTTP_MAX_TRY);
    delay(200);
  }

  Serial.println("[SERVER] Penyimpanan belum terkonfirmasi.");
  return false;
}

// ==================================================
// 10. KIRIM ACK KE NODE
// ==================================================
void sendAck(int nodeId) {
  String ack = "ACK_FROM_SINK_100_TO_NODE_" + String(nodeId) + "_OK";

  LoRa.idle();
  if (LoRa.beginPacket() == 1) {
    LoRa.print(ack);
    int result = LoRa.endPacket();
    if (result == 1) Serial.println("[ACK TX] " + ack);
    else Serial.println("[ACK ERROR] Pengiriman ACK gagal.");
  } else {
    Serial.println("[ACK ERROR] Gagal memulai paket ACK.");
  }
  LoRa.receive();
}

// ==================================================
// 11. VALIDASI JUMLAH FIELD
// ==================================================
bool validatePayload(const String &payload) {
  int commas = 0;
  for (unsigned int i = 0; i < payload.length(); i++) {
    if (payload[i] == ',') commas++;
  }
  if (commas != 17) {
    Serial.printf("[ERROR] Payload harus 18 field, diterima %d field.\n", commas + 1);
    return false;
  }
  return true;
}

// ==================================================
// 12. SETUP
// ==================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println();
  Serial.println("==================================");
  Serial.println(" ESP32 SINK / GATEWAY");
  Serial.println(" LoRa RFM95W + HTTP + PHP");
  Serial.println("==================================");

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("[WiFi] Menghubungkan");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("[WiFi] Terhubung.");
    Serial.print("[WiFi] IP Sink: ");
    Serial.println(WiFi.localIP());
    testServerPort();   // diagnosis awal saat boot
  } else {
    Serial.println("[WiFi] Belum terhubung; akan dicoba lagi saat diperlukan.");
  }

  SPI.begin();
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("[ERROR] LoRa gagal dimulai.");
    while (true) delay(1000);
  }

  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();
  LoRa.receive();

  Serial.println("[LoRa] Berhasil dimulai.");
  Serial.printf("[LoRa] Frekuensi: %.0f Hz\n", (double)LORA_FREQ);
  Serial.println("[SINK] Siap menerima data dari Node 1 dan Node 2.");
}

// ==================================================
// 13. LOOP UTAMA
// ==================================================
void loop() {
  int packetSize = LoRa.parsePacket();
  if (packetSize <= 0) return;

  String payload;
  payload.reserve(packetSize + 1);
  while (LoRa.available()) payload += (char)LoRa.read();

  int rssi = LoRa.packetRssi();
  float snr = LoRa.packetSnr();

  Serial.println();
  Serial.println("----------------------------------");
  Serial.printf("[LoRa RX] RSSI=%d dBm | SNR=%.2f dB\n", rssi, snr);
  Serial.println("[LoRa DATA] " + payload);

  if (!validatePayload(payload)) { LoRa.receive(); return; }

  String nodeIdText = fieldAt(payload, 0);
  if (nodeIdText.length() == 0) {
    Serial.println("[ERROR] Node ID kosong.");
    LoRa.receive();
    return;
  }
  for (unsigned int i = 0; i < nodeIdText.length(); i++) {
    if (!isDigit(nodeIdText[i])) {
      Serial.println("[ERROR] Format Node ID tidak valid.");
      LoRa.receive();
      return;
    }
  }

  int nodeId = nodeIdText.toInt();
  if (nodeId < 1 || nodeId > NODE_COUNT) {
    Serial.println("[ERROR] Node ID di luar rentang.");
    LoRa.receive();
    return;
  }

  String remainingText = fieldAt(payload, 12);   // remaining_mah = field ke-13
  if (remainingText.length() == 0 || !isfinite(remainingText.toFloat())) {
    Serial.println("[ERROR] remaining_mah tidak valid.");
    LoRa.receive();
    return;
  }

  float remaining = remainingText.toFloat();
  if (remaining < 0) remaining = 0;

  latestRemaining[nodeId] = remaining;
  nodeSeen[nodeId] = true;

  electRoles();
  String role = nodeRole[nodeId];

  bool saved = postToServer(payload, rssi, snr, role);

  if (saved) {
    sendAck(nodeId);
    delay(180);
    broadcastRoles();
  } else {
    Serial.println("[SERVER] Simpan gagal atau belum terkonfirmasi.");
    Serial.println("[SERVER] ACK tidak dikirim agar node dapat mencoba ulang.");
    LoRa.receive();
  }
}