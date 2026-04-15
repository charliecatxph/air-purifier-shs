#include <dhtnew.h>
#include "DFRobot_MICS.h"

#define PMS_RX 17
#define PMS_TX 16

#define ADC_PIN     32
#define POWER_PIN   33

#define DHT_PIN     22 

#define OUTPUT_PIN  25

bool systemReady = false;
int warmupSeconds = 10;

// ================= HARD-CODED SENSITIVITY =================
float sensitivityFactor = 1.0;

DHTNEW dht(DHT_PIN);
DFRobot_MICS_ADC mics(ADC_PIN, POWER_PIN);

struct PMSDATA {
  uint16_t framelen;
  uint16_t pm10_standard, pm25_standard, pm100_standard;
  uint16_t pm10_env, pm25_env, pm100_env;
  uint16_t p03, p05, p10, p25, p50, p100;
  uint16_t unused;
  uint16_t checksum;
};

PMSDATA data;

unsigned long lastDHT = 0;
float hum = 0;
float temp = 0;

void printProgress(int current, int total) {
  int barWidth = 30;
  float ratio = (float)current / total;
  int filled = ratio * barWidth;

  Serial.print("[");
  for (int i = 0; i < barWidth; i++) {
    if (i < filled) Serial.print("#");
    else Serial.print("-");
  }

  Serial.print("] ");
  Serial.print(current);
  Serial.println("s");
}

bool readPMS(Stream *s) {
  if (!s->available()) return false;
  if (s->peek() != 0x42) { s->read(); return false; }
  if (s->available() < 32) return false;

  uint8_t buffer[32];
  uint16_t sum = 0;

  s->readBytes(buffer, 32);

  for (int i = 0; i < 30; i++) sum += buffer[i];

  uint16_t buf16[15];
  for (int i = 0; i < 15; i++) {
    buf16[i] = buffer[2 + i * 2] << 8 | buffer[3 + i * 2];
  }

  memcpy(&data, buf16, 30);

  return (sum == data.checksum);
}

bool detectCombustion(float &scoreOut) {

  float pm25 = data.pm25_standard;
  float pm10 = data.pm100_standard;

  float co   = mics.getGasData(CO);
  float nh3  = mics.getGasData(NH3);
  float no2  = mics.getGasData(NO2);

  float score = 0;

  if (pm25 > 35) score += 2;
  if (pm10 > 80) score += 2;
  if (co > 10)   score += 2;
  if (nh3 > 5)   score += 1;
  if (no2 > 5)   score += 2;
  if (hum > 80)  score += 1;
  if (temp > 40) score += 1;

  scoreOut = score;

  float threshold = 5.0 * sensitivityFactor;

  return (score >= threshold);
}

bool detectUFP() {

  float p03 = data.p03;
  float pm25 = data.pm25_standard;

  float threshold = 8000 * sensitivityFactor;

  bool spike = (p03 > threshold);
  bool moderate = (pm25 > 20 && pm25 < 80);

  return spike && moderate;
}

// =====================================================
//                 DHT SCHEDULER (FIX)
// =====================================================
void updateDHT() {

  if (millis() - lastDHT >= 2000) {

    int chk = dht.read();

    if (chk == DHTLIB_OK) {
      hum = dht.getHumidity();
      temp = dht.getTemperature();
    }

    lastDHT = millis();
  }
}

void logSystem(float score, bool combustion, bool ufp) {

  Serial.println("\n================ AIR QUALITY REPORT ================");

  Serial.print("PM2.5: "); Serial.println(data.pm25_standard);
  Serial.print("PM10 : "); Serial.println(data.pm100_standard);
  Serial.print("0.3µm: "); Serial.println(data.p03);

  Serial.print("CO  : "); Serial.println(mics.getGasData(CO));
  Serial.print("NH3 : "); Serial.println(mics.getGasData(NH3));
  Serial.print("NO2 : "); Serial.println(mics.getGasData(NO2));

  Serial.print("Temp: "); Serial.println(temp);
  Serial.print("Hum : "); Serial.println(hum);

  Serial.print("Sensitivity: "); Serial.println(sensitivityFactor);
  Serial.print("Score: "); Serial.println(score);

  Serial.print("Classification: ");

  if (combustion) Serial.println("COMBUSTION EVENT");
  else if (ufp) Serial.println("ULTRAFINE PARTICLE EVENT");
  else Serial.println("NORMAL AIR");

  Serial.println("====================================================\n");
}

void setup() {

  Serial.begin(115200);
  delay(500);

  pinMode(OUTPUT_PIN, OUTPUT);
  digitalWrite(OUTPUT_PIN, LOW); // 2N2222

  Serial.println("\nSYSTEM INITIALIZATION STARTING\n");

  Serial.println("[1/3] PMS5003 initializing...");
  Serial2.begin(9600, SERIAL_8N1, PMS_RX, PMS_TX);

  Serial.println("[2/3] DHT11 initializing...");
  dht.setType(11);

  Serial.println("[3/3] MICS initializing...");
  while (!mics.begin()) {
    Serial.println("MICS not found...");
    delay(1000);
  }

  if (mics.getPowerState() == SLEEP_MODE) {
    mics.wakeUpMode();
  }

  Serial.println("\nWARMUP...");
  for (int i = 0; i <= warmupSeconds; i++) {
    printProgress(i, warmupSeconds);
    delay(1000);
  }

  Serial.println("\nSYSTEM READY\n");

  systemReady = true;
}

void loop() {

  if (!systemReady) return;

  if (!readPMS(&Serial2)) return;

  updateDHT();

  float score = 0;

  bool combustion = detectCombustion(score);
  bool ufp = detectUFP();

  digitalWrite(OUTPUT_PIN, combustion ? HIGH : LOW);
  Serial.println(combustion ? "HIGH" : "LOW");

  logSystem(score, combustion, ufp);

  if (combustion) {
    Serial.println("!!! COMBUSTION EVENT DETECTED !!!");
  }

  if (ufp && !combustion) {
    Serial.println("!!! ULTRAFINE PARTICLE EVENT DETECTED !!!");
  }

  delay(1000);
}
