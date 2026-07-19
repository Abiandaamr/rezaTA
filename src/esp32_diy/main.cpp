/*
 * Skripsi: Implementasi Routing Dinamis Multihop pada Jaringan LoRa
 *          Menggunakan Konsep Distance Vector
 * Board: ESP32 DevKit + modul LoRa terpisah (RA-02/RFM95, chip SX1276 — mendukung 137-1020 MHz)
 * Library: RadioLib.
 *
 * Tabel routing menampilkan: Destinasi, Hop Count, RSSI (dBm, nilai terlemah/
 * bottleneck di sepanjang jalur — bukan cuma link terakhir), dan Next Hop.
 * Dicetak otomatis tiap siklus broadcast DV (10 detik).
 *
 * Firmware ini sama untuk semua node (wiring & frekuensi sudah identik di semua board).
 * WAJIB diubah per node sebelum upload:
 *   - MY_NODE_ID   : ID unik node ini (1..MAX_NODES) — satu-satunya yang beda antar node
 *
 * Cara pakai via Serial Monitor (115200 baud):
 *   send <destId> <pesan>   -> kirim pesan ke node lain (akan di-multihop otomatis)
 *   table                   -> tampilkan routing table saat ini
 */

#include <RadioLib.h>

// ---------------------------------------------------------------------------
// Konfigurasi node
// ---------------------------------------------------------------------------
#define MY_NODE_ID      1// ganti untuk tiap node sebelum upload: 1, 2, 3, ... (harus unik per node)
#define MAX_NODES       10       // kapasitas alamat node dalam jaringan (1..MAX_NODES)
#define BROADCAST_ID    0xFF
#define INFINITY_METRIC 16       // metric >= ini dianggap unreachable (gaya RIP)

#define DV_UPDATE_INTERVAL_MS   10000UL   // siklus broadcast routing table
#define ROUTE_TIMEOUT_MS        (DV_UPDATE_INTERVAL_MS * 3)  // route basi jika tak di-refresh
#define TTL_DEFAULT             8

// ---------------------------------------------------------------------------
// Wiring SX1276 (sesuaikan dengan modul Anda)
// ---------------------------------------------------------------------------
// Jalur SPI (default pin VSPI bawaan ESP32 — ganti jika Anda solder ke GPIO lain)
#define LORA_SCK   5
#define LORA_MISO  19
#define LORA_MOSI  27

#define LORA_NSS   18
#define LORA_DIO0  26
#define LORA_RST   14
#define LORA_DIO1  33

#define LORA_FREQUENCY   923.0   // MHz — pita ISM Indonesia; sesuaikan jika beda wilayah
#define LORA_BANDWIDTH   125.0
#define LORA_SPREADING   9
#define LORA_CODING_RATE 7
#define LORA_TX_POWER    17

SX1276 radio = new Module(LORA_NSS, LORA_DIO0, LORA_RST, LORA_DIO1);

// ---------------------------------------------------------------------------
// Format paket
// ---------------------------------------------------------------------------
enum PacketType : uint8_t {
  PKT_DV   = 0,  // pengumuman distance-vector antar tetangga langsung
  PKT_DATA = 1,  // data aplikasi yang di-multihop
};

#pragma pack(push, 1)
struct PacketHeader {
  uint8_t  type;
  uint8_t  srcId;
  uint8_t  destId;   // BROADCAST_ID untuk paket DV
  uint8_t  ttl;
  uint16_t seq;
};

struct RouteAdvert {
  uint8_t destId;
  uint8_t metric;
  int8_t  rssi;   // RSSI terlemah (bottleneck) sepanjang jalur pengirim iklan ini menuju destId
};
#pragma pack(pop)

#define MAX_PAYLOAD_BYTES 64
#define MAX_ADVERTS_PER_PKT ((MAX_PAYLOAD_BYTES) / sizeof(RouteAdvert))

// ---------------------------------------------------------------------------
// Routing table (distance vector)
// ---------------------------------------------------------------------------
struct RouteEntry {
  uint8_t  metric;       // hop count; INFINITY_METRIC berarti tidak diketahui/unreachable
  uint8_t  nextHop;
  float    rssi;         // RSSI (dBm) TERLEMAH sepanjang seluruh jalur ke dest (bottleneck link),
                          // bukan cuma RSSI link ke nextHop — didapat dari propagasi antar node
  unsigned long lastUpdate;
  bool     valid;
};

RouteEntry routingTable[MAX_NODES + 1]; // index 1..MAX_NODES dipakai

// dedup pengiriman DATA: seq terakhir yang sudah diproses per srcId
uint16_t lastSeqSeen[MAX_NODES + 1];

uint16_t txSeqCounter = 0;
unsigned long lastDvBroadcast = 0;
volatile bool packetReceivedFlag = false;

// PlatformIO compiles .cpp files as plain C++ (no Arduino .ino auto-prototyping),
// so forward declarations are needed for functions used before their definition.
void printRoutingTable();
void broadcastRoutingTable();

void IRAM_ATTR onRadioAction() {
  packetReceivedFlag = true;
}

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------
void initRoutingTable() {
  for (int i = 0; i <= MAX_NODES; i++) {
    routingTable[i].valid = false;
    routingTable[i].metric = INFINITY_METRIC;
    routingTable[i].nextHop = 0;
    routingTable[i].rssi = 0.0f;
    routingTable[i].lastUpdate = 0;
    lastSeqSeen[i] = 0;
  }
  routingTable[MY_NODE_ID].valid = true;
  routingTable[MY_NODE_ID].metric = 0;
  routingTable[MY_NODE_ID].nextHop = MY_NODE_ID;
  routingTable[MY_NODE_ID].lastUpdate = millis();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("Node %d starting...\n", MY_NODE_ID);

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  int state = radio.begin(LORA_FREQUENCY, LORA_BANDWIDTH, LORA_SPREADING, LORA_CODING_RATE);
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("Radio init failed, code %d\n", state);
    while (true) delay(1000);
  }
  radio.setOutputPower(LORA_TX_POWER);
  radio.setCRC(true);

  radio.setDio0Action(onRadioAction, RISING);
  radio.startReceive();

  initRoutingTable();
  lastDvBroadcast = millis();

  Serial.println("Ready. Commands: send <destId> <text> | table");
}

// ---------------------------------------------------------------------------
// Kirim paket mentah lalu kembali ke mode receive
// ---------------------------------------------------------------------------
void transmitRaw(uint8_t *buf, size_t len) {
  radio.transmit(buf, len);
  radio.startReceive();
}

// ---------------------------------------------------------------------------
// Distance Vector: broadcast routing table ke tetangga langsung
// ---------------------------------------------------------------------------
void broadcastRoutingTable() {
  uint8_t buf[sizeof(PacketHeader) + MAX_PAYLOAD_BYTES];
  PacketHeader *hdr = (PacketHeader *)buf;
  hdr->type = PKT_DV;
  hdr->srcId = MY_NODE_ID;
  hdr->destId = BROADCAST_ID;
  hdr->ttl = 1; // DV update tidak pernah di-forward, hanya didengar tetangga langsung
  hdr->seq = 0;

  RouteAdvert *adverts = (RouteAdvert *)(buf + sizeof(PacketHeader));
  int count = 0;
  for (int i = 1; i <= MAX_NODES && count < (int)MAX_ADVERTS_PER_PKT; i++) {
    if (!routingTable[i].valid) continue;
    adverts[count].destId = (uint8_t)i;
    adverts[count].metric = routingTable[i].metric;
    adverts[count].rssi = (int8_t)roundf(routingTable[i].rssi);
    count++;
  }

  size_t totalLen = sizeof(PacketHeader) + count * sizeof(RouteAdvert);
  transmitRaw(buf, totalLen);
}

// ---------------------------------------------------------------------------
// Bellman-Ford: proses DV update dari tetangga langsung
// ---------------------------------------------------------------------------
void handleDvPacket(uint8_t neighborId, uint8_t *payload, size_t payloadLen, float rssi) {
  // tetangga langsung selalu berjarak 1 hop
  if (routingTable[neighborId].metric > 1) {
    routingTable[neighborId].metric = 1;
    routingTable[neighborId].nextHop = neighborId;
    routingTable[neighborId].valid = true;
  }
  routingTable[neighborId].lastUpdate = millis();
  routingTable[neighborId].rssi = rssi; // link langsung: belum ada jalur sebelumnya, RSSI apa adanya

  int count = payloadLen / sizeof(RouteAdvert);
  RouteAdvert *adverts = (RouteAdvert *)payload;

  bool changed = false;
  for (int i = 0; i < count; i++) {
    uint8_t dest = adverts[i].destId;
    if (dest == MY_NODE_ID || dest < 1 || dest > MAX_NODES) continue;

    uint8_t candidateMetric = adverts[i].metric >= INFINITY_METRIC
                                   ? INFINITY_METRIC
                                   : adverts[i].metric + 1;
    if (candidateMetric > INFINITY_METRIC) candidateMetric = INFINITY_METRIC;

    // RSSI jalur = link terlemah (bottleneck) antara link langsung ke neighborId
    // dan RSSI jalur yang sudah dilaporkan neighborId menuju dest tersebut.
    // Ini membuat RSSI berbeda per destinasi walau nextHop-nya sama, karena
    // tiap destinasi mewarisi kelemahan link di ruas jalurnya masing-masing.
    float candidateRssi = min(rssi, (float)adverts[i].rssi);

    RouteEntry &entry = routingTable[dest];
    bool isCurrentNextHop = entry.valid && entry.nextHop == neighborId;

    if (!entry.valid || candidateMetric < entry.metric || isCurrentNextHop) {
      if (candidateMetric != entry.metric || entry.nextHop != neighborId) changed = true;
      entry.metric = candidateMetric;
      entry.nextHop = neighborId;
      entry.rssi = candidateRssi;
      entry.valid = candidateMetric < INFINITY_METRIC;
      entry.lastUpdate = millis();
    }
  }

  if (changed) {
    Serial.println("Routing table updated (triggered):");
    printRoutingTable();
    broadcastRoutingTable(); // triggered update supaya konvergensi lebih cepat
  }
}

// ---------------------------------------------------------------------------
// Aging: buang route yang tidak di-refresh (kecuali diri sendiri)
// ---------------------------------------------------------------------------
void ageRoutes() {
  unsigned long now = millis();
  for (int i = 1; i <= MAX_NODES; i++) {
    if (i == MY_NODE_ID || !routingTable[i].valid) continue;
    if (now - routingTable[i].lastUpdate > ROUTE_TIMEOUT_MS) {
      routingTable[i].metric = INFINITY_METRIC;
      routingTable[i].valid = false;
      Serial.printf("Route to node %d timed out (unreachable)\n", i);
    }
  }
}

// ---------------------------------------------------------------------------
// Data plane: kirim / forward paket DATA lintas hop
// ---------------------------------------------------------------------------
void sendDataPacket(uint8_t destId, uint8_t srcId, uint16_t seq, uint8_t ttl,
                     const uint8_t *payload, size_t payloadLen) {
  uint8_t buf[sizeof(PacketHeader) + MAX_PAYLOAD_BYTES];
  PacketHeader *hdr = (PacketHeader *)buf;
  hdr->type = PKT_DATA;
  hdr->srcId = srcId;
  hdr->destId = destId;
  hdr->ttl = ttl;
  hdr->seq = seq;

  size_t copyLen = min(payloadLen, (size_t)MAX_PAYLOAD_BYTES);
  memcpy(buf + sizeof(PacketHeader), payload, copyLen);

  transmitRaw(buf, sizeof(PacketHeader) + copyLen);
}

// dipanggil dari aplikasi lokal untuk mengirim pesan baru ke node lain
void appSendMessage(uint8_t destId, const char *text) {
  txSeqCounter++;
  lastSeqSeen[MY_NODE_ID] = txSeqCounter;
  sendDataPacket(destId, MY_NODE_ID, txSeqCounter, TTL_DEFAULT,
                 (const uint8_t *)text, strlen(text));
  Serial.printf("Sent to %d (seq %u): %s\n", destId, txSeqCounter, text);
}

void handleDataPacket(PacketHeader *hdr, uint8_t *payload, size_t payloadLen) {
  // dedup: paket yang sama (src+seq) sudah pernah diproses -> abaikan (cegah loop/badai forward)
  if (hdr->seq != 0 && hdr->seq == lastSeqSeen[hdr->srcId]) return;
  lastSeqSeen[hdr->srcId] = hdr->seq;

  if (hdr->destId == MY_NODE_ID) {
    char msg[MAX_PAYLOAD_BYTES + 1] = {0};
    memcpy(msg, payload, min(payloadLen, (size_t)MAX_PAYLOAD_BYTES));
    Serial.printf("[RECV] from %d (seq %u): %s\n", hdr->srcId, hdr->seq, msg);
    return;
  }

  if (hdr->ttl == 0) return; // habis umur, jangan forward

  RouteEntry &route = routingTable[hdr->destId];
  if (!route.valid || route.metric >= INFINITY_METRIC) {
    Serial.printf("No route to %d, dropping packet from %d\n", hdr->destId, hdr->srcId);
    return;
  }

  // forward: kurangi TTL, kirim ulang broadcast (penerima berikutnya ditentukan oleh siapa yang punya rute)
  uint8_t buf[sizeof(PacketHeader) + MAX_PAYLOAD_BYTES];
  PacketHeader *outHdr = (PacketHeader *)buf;
  *outHdr = *hdr;
  outHdr->ttl = hdr->ttl - 1;
  size_t copyLen = min(payloadLen, (size_t)MAX_PAYLOAD_BYTES);
  memcpy(buf + sizeof(PacketHeader), payload, copyLen);

  delay(random(20, 120)); // jitter kecil untuk kurangi tabrakan antar node yang forward bersamaan
  transmitRaw(buf, sizeof(PacketHeader) + copyLen);
  Serial.printf("Forwarded packet from %d to %d via next hop %d (ttl %d)\n",
                hdr->srcId, hdr->destId, route.nextHop, outHdr->ttl);
}

// ---------------------------------------------------------------------------
// Debug helper
// ---------------------------------------------------------------------------
void printRoutingTable() {
  Serial.println("=======================================================");
  Serial.println(" Destinasi | Hop Count |  RSSI (dBm) | Next Hop");
  Serial.println("-------------------------------------------------------");
  for (int i = 1; i <= MAX_NODES; i++) {
    if (i == MY_NODE_ID) {
      Serial.printf(" %-9d | %-9d | %-11s | %-8s\n", i, 0, "-", "self");
      continue;
    }
    if (!routingTable[i].valid) continue;
    Serial.printf(" %-9d | %-9d | %-11.1f | %-8d\n",
                  i, routingTable[i].metric, routingTable[i].rssi, routingTable[i].nextHop);
  }
  Serial.println("=======================================================");
}

// ---------------------------------------------------------------------------
// Serial command handling (untuk testing manual)
// ---------------------------------------------------------------------------
void handleSerialInput() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();

  if (line.startsWith("send ")) {
    int firstSpace = line.indexOf(' ');
    int secondSpace = line.indexOf(' ', firstSpace + 1);
    if (secondSpace < 0) {
      Serial.println("Usage: send <destId> <text>");
      return;
    }
    uint8_t destId = (uint8_t)line.substring(firstSpace + 1, secondSpace).toInt();
    String text = line.substring(secondSpace + 1);
    if (destId < 1 || destId > MAX_NODES) {
      Serial.println("Invalid destId");
      return;
    }
    appSendMessage(destId, text.c_str());
  } else if (line == "table") {
    printRoutingTable();
  } else if (line.length() > 0) {
    Serial.println("Unknown command. Use: send <destId> <text> | table");
  }
}

// ---------------------------------------------------------------------------
// Loop
// ---------------------------------------------------------------------------
void loop() {
  if (packetReceivedFlag) {
    packetReceivedFlag = false;

    uint8_t buf[sizeof(PacketHeader) + MAX_PAYLOAD_BYTES];
    int state = radio.readData(buf, sizeof(buf));
    radio.startReceive();

    if (state != RADIOLIB_ERR_NONE) {
      // paket sampai secara fisik tapi gagal dibaca (mis. CRC error karena sinyal lemah/interferensi)
      Serial.printf("[RX ERROR] readData failed, code %d\n", state);
    } else {
      size_t len = radio.getPacketLength();
      float rssi = radio.getRSSI();
      if (len < sizeof(PacketHeader)) {
        Serial.printf("[RX] paket terlalu pendek (%u byte), diabaikan\n", (unsigned)len);
      } else {
        PacketHeader *hdr = (PacketHeader *)buf;
        uint8_t *payload = buf + sizeof(PacketHeader);
        size_t payloadLen = len - sizeof(PacketHeader);

        Serial.printf("[RX] type=%d src=%d dest=%d rssi=%.1f len=%u\n",
                      hdr->type, hdr->srcId, hdr->destId, rssi, (unsigned)len);

        if (hdr->srcId == MY_NODE_ID) {
          Serial.println("[RX WARNING] srcId sama dengan MY_NODE_ID sendiri!"
                          " Kemungkinan ada 2 board dengan Node ID yang sama"
                          " (paket ini diabaikan, tidak diproses).");
        } else if (hdr->srcId >= 1 && hdr->srcId <= MAX_NODES) {
          if (hdr->type == PKT_DV) {
            handleDvPacket(hdr->srcId, payload, payloadLen, rssi);
          } else if (hdr->type == PKT_DATA) {
            handleDataPacket(hdr, payload, payloadLen);
          }
        }
      }
    }
  }

  unsigned long now = millis();
  if (now - lastDvBroadcast >= DV_UPDATE_INTERVAL_MS) {
    lastDvBroadcast = now;
    ageRoutes();
    broadcastRoutingTable();
    Serial.println("Periodic routing table broadcast:");
    printRoutingTable();
  }

  handleSerialInput();
}
