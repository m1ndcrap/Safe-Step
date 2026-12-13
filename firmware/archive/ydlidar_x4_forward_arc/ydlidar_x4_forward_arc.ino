// YDLIDAR X4 PRO forward-arc zone parser.
// Splits the forward arc into zones and reports the nearest obstacles using median filtering.
//
// Wiring (TX/RX labels are from the host's perspective):
// LiDAR TX -> ESP32 GPIO17
// LiDAR RX -> ESP32 GPIO16
// LiDAR M_CTR -> ESP32 GPIO4
// LiDAR +5V/GND -> external 5V supply (common ground with ESP32)

const uint8_t LIDAR_EN_PIN = 4;
const uint8_t LIDAR_TX_PIN = 16;
const uint8_t LIDAR_RX_PIN = 17;

HardwareSerial LidarSerial(1);

// Orientation + zone config
// Adjust FORWARD_OFFSET_DEG to the raw sensor angle that points straight ahead.
// Place an object directly ahead and adjust the offset until it appears in the center zones.
const float FORWARD_OFFSET_DEG = 0;
const float ARC_WIDTH_DEG = 120; // total forward field of view

const uint8_t NUM_ZONES = 8; // 15 degrees per zone
const uint16_t MIN_VALID_MM = 150; // X4 minimum range is ~120 mm
const uint16_t MAX_VALID_MM = 12000;
const uint8_t MIN_ZONE_PTS = 2;
const uint8_t PRINT_EVERY_N_ROTATIONS = 3;

const float ZONE_WIDTH_DEG = ARC_WIDTH_DEG / NUM_ZONES;

// Per-rotation accumulators
uint16_t zoneMin[NUM_ZONES];
uint16_t zoneMin2[NUM_ZONES];
uint8_t zoneCount[NUM_ZONES];

// Rolling history for median filtering
const uint8_t HISTORY = 5;
uint16_t zoneHist[NUM_ZONES][HISTORY];
uint8_t histIdx = 0;
bool histFilled = false;

// Packet tracking
uint32_t okPackets = 0, badPackets = 0;

uint8_t pkt[100];
uint8_t pktLen = 0, needLen = 0;
uint8_t state = 0;
float lastStartAng = 0;

// Zone helpers
void resetZones()
{
  for (uint8_t i = 0; i < NUM_ZONES; i++)
  {
    zoneMin[i] = 0xFFFF;
    zoneMin2[i] = 0xFFFF;
    zoneCount[i] = 0;
  }
}

uint16_t medianOf(uint16_t *vals, uint8_t n)
{
  uint16_t tmp[HISTORY];
  uint8_t count = 0;

  for (uint8_t i = 0; i < n; i++)
    if (vals[i] != 0xFFFF) tmp[count++] = vals[i];

  if (count == 0) return 0xFFFF;

  // Insertion sort
  for (uint8_t i = 1; i < count; i++)
  {
    uint16_t v = tmp[i];
    int8_t j = i - 1;

    while (j >= 0 && tmp[j] > v)
    {
      tmp[j + 1] = tmp[j];
      j--;
    }

    tmp[j + 1] = v;
  }

  return tmp[count / 2];
}

void printZones()
{
  Serial.print("L ");

  for (uint8_t i = 0; i < NUM_ZONES; i++)
  {
    uint16_t m = medianOf(zoneHist[i], histFilled ? HISTORY : histIdx);

    if (m == 0xFFFF) Serial.print("---- ");
    else
    {
      Serial.print(m);
      Serial.print(" ");
    }
  }

  Serial.print("R [");
  Serial.print(okPackets);
  Serial.println("]");
  okPackets = badPackets = 0;
}

void setup()
{
  Serial.begin(115200);
  delay(500);
  Serial.print("YDLIDAR X4 forward arc: ");
  Serial.print(ARC_WIDTH_DEG);
  Serial.print(" deg centered on raw ");
  Serial.print(FORWARD_OFFSET_DEG);
  Serial.print(" deg, ");
  Serial.print(ZONE_WIDTH_DEG);
  Serial.println(" deg per zone");

  pinMode(LIDAR_EN_PIN, OUTPUT);
  digitalWrite(LIDAR_EN_PIN, HIGH); // motor on

  LidarSerial.setRxBufferSize(4096);
  LidarSerial.begin(128000, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);
  delay(1500); // motor spin-up

  LidarSerial.write(0xA5); // start scan
  LidarSerial.write(0x60);

  resetZones();

  for (uint8_t i = 0; i < NUM_ZONES; i++)
    for (uint8_t j = 0; j < HISTORY; j++) zoneHist[i][j] = 0xFFFF;
}

// Maps a raw sensor angle to a zone, or -1 if outside the forward arc.
// Zone 0 is leftmost, NUM_ZONES - 1 is rightmost.
int8_t angleToZone(float rawAng)
{
  float rel = rawAng - FORWARD_OFFSET_DEG;

  while (rel < -180.0) rel += 360.0;
  while (rel > 180.0) rel -= 360.0;

  float half = ARC_WIDTH_DEG / 2.0;

  if (rel < -half || rel > half) return -1;

  int8_t z = (int8_t)((rel + half) / ZONE_WIDTH_DEG);

  if (z < 0) z = 0;
  if (z >= NUM_ZONES) z = NUM_ZONES - 1;

  return z;
}

// Packet layout: AA 55 | CT | LSN | FSA(2) | LSA(2) | CS(2) | samples(LSN*2)
// pkt[] stores everything after the AA 55 header.
void processPacket()
{
  uint8_t lsn = pkt[1];
  uint16_t fsa = pkt[2] | (pkt[3] << 8);
  uint16_t lsa = pkt[4] | (pkt[5] << 8);

  float startAng = (fsa >> 1) / 64.0;
  float endAng = (lsa >> 1) / 64.0;

  // Reject invalid packets and false headers
  if (lsn != 40) return;
  if (startAng < 0 || startAng >= 360) return;
  if (endAng < 0 || endAng >= 360) return;

  float diff = endAng - startAng;

  if (diff < 0) diff += 360.0;
  if (diff > 40.0) return;

  // New rotation when the angle wraps back toward 0
  if (startAng < lastStartAng - 180.0)
  {
    for (uint8_t i = 0; i < NUM_ZONES; i++)
      zoneHist[i][histIdx] = (zoneCount[i] < MIN_ZONE_PTS) ? 0xFFFF : zoneMin2[i];

    histIdx = (histIdx + 1) % HISTORY;
    if (histIdx == 0) histFilled = true;

    static uint8_t rot = 0;

    if (++rot >= PRINT_EVERY_N_ROTATIONS)
    {
      printZones();
      rot = 0;
    }

    resetZones();
  }

  lastStartAng = startAng;

  uint8_t valid = 0;

  for (uint8_t i = 0; i < lsn; i++)
  {
    uint16_t raw = (uint16_t)pkt[8 + i * 2] | ((uint16_t)pkt[9 + i * 2] << 8);
    uint16_t distMm = raw >> 2; // X4 distance is encoded as value/4

    if (distMm < MIN_VALID_MM || distMm > MAX_VALID_MM) continue;
    valid++;

    float ang = startAng + diff * i / (lsn - 1);

    while (ang >= 360.0) ang -= 360.0;

    int8_t z = angleToZone(ang);
    if (z < 0) continue; // outside the forward arc

    zoneCount[z]++;

    if (distMm < zoneMin[z])
    {
      zoneMin2[z] = zoneMin[z];
      zoneMin[z] = distMm;
    }
    else if (distMm < zoneMin2[z])
    {
      zoneMin2[z] = distMm;
    }
  }

  if (valid >= 8) okPackets++;
  else badPackets++;
}

// Serial packet parser
void loop()
{
  while (LidarSerial.available())
  {
    uint8_t b = LidarSerial.read();

    switch (state)
    {
      case 0:
        if (b == 0xAA) state = 1;
        break;

      case 1:
        if (b == 0x55)
        {
          state = 2;
          pktLen = 0;
        }
        else state = (b == 0xAA) ? 1 : 0;

        break;

      case 2:
        pkt[pktLen++] = b;

        if (pktLen == 8)
        {
          uint8_t n = pkt[1];

          if (n == 0 || n > 40)
          {
            state = 0;
            break;
          }

          needLen = 8 + n * 2;
          state = 3;
        }

        break;

      case 3:
        pkt[pktLen++] = b;

        if (pktLen >= needLen)
        {
          processPacket();
          state = 0;
        }

        break;
    }
  }
}