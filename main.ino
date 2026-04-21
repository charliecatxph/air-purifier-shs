#define BLYNK_PRINT Serial
#define BLYNK_AUTH_TOKEN "****"
#define BLYNK_TEMPLATE_ID "****"
#define BLYNK_TEMPLATE_NAME "AQS"

#include <WiFi.h>
#include <WiFiClient.h>
#include <BlynkSimpleEsp32.h>
#include <dhtnew.h>
#include "DFRobot_MICS.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#define PMS_RX 17
#define PMS_TX 16

#define ADC_PIN     32
#define POWER_PIN   33

#define DHT_PIN     22 
#define OUTPUT_PIN  25

bool systemReady = false;
int warmupSeconds = 10;

float sensitivityFactor = 1.0;
char ssid[] = "***";
char pass[] = "***";

// ================= EMA FILTER =================
float pm25_filtered = 0;
float pm10_filtered = 0;

float alpha = 0.2; // damping factor
bool filterInitialized = false;

// ================= OBJECTS =================
DHTNEW dht(DHT_PIN);
DFRobot_MICS_ADC mics(ADC_PIN, POWER_PIN);

// ================= PMS STRUCT =================
struct PMSDATA {
  uint16_t framelen;
  uint16_t pm10_standard, pm25_standard, pm100_standard;
  uint16_t pm10_env, pm25_env, pm100_env;
  uint16_t p03, p05, p10, p25, p50, p100;
  uint16_t unused;
  uint16_t checksum;
};

PMSDATA data;

// ================= GLOBALS =================
unsigned long lastDHT = 0;
float hum = 0;
float temp = 0;

// =====================================================
//                 EMA FUNCTION
// =====================================================
float ema(float input, float prev, float alpha) {
  return alpha * input + (1 - alpha) * prev;
}

// =====================================================
//                 AQI CALCULATION
// =====================================================

int calcAQI(float Cp, float Clow, float Chigh, int Ilow, int Ihigh) {
  return ((Ihigh - Ilow) / (Chigh - Clow)) * (Cp - Clow) + Ilow;
}

int getPM25AQI(float pm25) {
  if (pm25 <= 12.0) return calcAQI(pm25, 0.0, 12.0, 0, 50);
  else if (pm25 <= 35.4) return calcAQI(pm25, 12.1, 35.4, 51, 100);
  else if (pm25 <= 55.4) return calcAQI(pm25, 35.5, 55.4, 101, 150);
  else if (pm25 <= 150.4) return calcAQI(pm25, 55.5, 150.4, 151, 200);
  else if (pm25 <= 250.4) return calcAQI(pm25, 150.5, 250.4, 201, 300);
  else return calcAQI(pm25, 250.5, 500.4, 301, 500);
}

int getPM10AQI(float pm10) {
  if (pm10 <= 54) return calcAQI(pm10, 0, 54, 0, 50);
  else if (pm10 <= 154) return calcAQI(pm10, 55, 154, 51, 100);
  else if (pm10 <= 254) return calcAQI(pm10, 155, 254, 101, 150);
  else if (pm10 <= 354) return calcAQI(pm10, 255, 354, 151, 200);
  else if (pm10 <= 424) return calcAQI(pm10, 355, 424, 201, 300);
  else return calcAQI(pm10, 425, 604, 301, 500);
}

int getFinalAQI(float pm25, float pm10) {
  int aqi25 = getPM25AQI(pm25);
  int aqi10 = getPM10AQI(pm10);
  return max(aqi25, aqi10);
}

String getAQICategory(int aqi) {
  if (aqi <= 50) return "GOOD";
  else if (aqi <= 100) return "MODERATE";
  else if (aqi <= 150) return "UNHEALTHY FOR SENSITIVE";
  else if (aqi <= 200) return "UNHEALTHY";
  else if (aqi <= 300) return "VERY UNHEALTHY";
  else return "HAZARDOUS";
}

// =====================================================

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

// =====================================================
// PMS READ
// =====================================================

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

// =====================================================
// EVENT DETECTION (RAW DATA ONLY)
// =====================================================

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

// =====================================================
// LOG SYSTEM WITH FILTERED AQI
// =====================================================

void logSystem(float score, bool combustion, bool ufp) {

  int aqi = getFinalAQI(pm25_filtered, pm10_filtered);
  String category = getAQICategory(aqi);

  float co  = mics.getGasData(CO);
  float nh3 = mics.getGasData(NH3);
  float no2 = mics.getGasData(NO2);

  Serial.println("\n================ AIR QUALITY REPORT ================");

  Serial.print("PM2.5(raw): "); Serial.println(data.pm25_standard);
  Serial.print("PM2.5(flt): "); Serial.println(pm25_filtered);

  Serial.print("PM10 (raw): "); Serial.println(data.pm100_standard);
  Serial.print("PM10 (flt): "); Serial.println(pm10_filtered);

  Serial.print("AQI  : "); Serial.print(aqi);
  Serial.print(" ("); Serial.print(category); Serial.println(")");

  Serial.print("CO  : "); Serial.println(co);
  Serial.print("NH3 : "); Serial.println(nh3);
  Serial.print("NO2 : "); Serial.println(no2);

  Serial.print("Temp: "); Serial.println(temp);
  Serial.print("Hum : "); Serial.println(hum);

  Serial.print("Score: "); Serial.println(score);

  Serial.print("Classification: ");
  if (combustion) Serial.println("COMBUSTION EVENT");
  else if (ufp) Serial.println("ULTRAFINE PARTICLE EVENT");
  else Serial.println("NORMAL AIR");

  Serial.println("====================================================\n");

  // ================= BLYNK OUTPUT =================

  Blynk.virtualWrite(V0, data.pm25_standard);   // PM2.5
  Blynk.virtualWrite(V1, data.pm100_standard);  // PM10
  Blynk.virtualWrite(V2, data.p03);             // 0.3µm

  Blynk.virtualWrite(V3, co);                   // CO
  Blynk.virtualWrite(V4, nh3);                  // NH3
  Blynk.virtualWrite(V5, no2);                  // NO2

  Blynk.virtualWrite(V6, temp);                 // Temperature
  Blynk.virtualWrite(V7, hum);                  // Humidity

  Blynk.virtualWrite(V8, aqi);                  // AQI
}

// =====================================================

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(9600);
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
  delay(500);

  pinMode(OUTPUT_PIN, OUTPUT);
  digitalWrite(OUTPUT_PIN, LOW);

  Serial.println("\nSYSTEM INITIALIZATION STARTING\n");

  Serial2.begin(9600, SERIAL_8N1, PMS_RX, PMS_TX);

  dht.setType(11);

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

// =====================================================

void loop() {

  if (!systemReady) return;
  if (!readPMS(&Serial2)) {
    Serial.println("PM2 not connected, please connect the PM2 properly, check TX/RX connections, and power.");
    delay(200);
    return;
  }

  updateDHT();

  // ================= RAW VALUES =================
  float raw_pm25 = data.pm25_standard;
  float raw_pm10 = data.pm100_standard;

  // Clamp extreme spikes
  if (raw_pm25 > 500) raw_pm25 = 500;
  if (raw_pm10 > 600) raw_pm10 = 600;

  // ================= EMA FILTER =================
  if (!filterInitialized) {
    pm25_filtered = raw_pm25;
    pm10_filtered = raw_pm10;
    filterInitialized = true;
  } else {
    pm25_filtered = ema(raw_pm25, pm25_filtered, alpha);
    pm10_filtered = ema(raw_pm10, pm10_filtered, alpha);
  }

  float score = 0;

  bool combustion = detectCombustion(score);
  bool ufp = detectUFP();

  digitalWrite(OUTPUT_PIN, combustion ? HIGH : LOW);
  logSystem(score, combustion, ufp);

  Blynk.run();
  delay(1000);
}
