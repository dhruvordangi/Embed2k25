#include "DHT.h"
#include "BluetoothSerial.h"
BluetoothSerial SerialBT;

// ---------- PINS ----------
#define DHTPIN 4
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);

#define MQ2PIN 34
#define LIGHT_PIN 13     
#define FAN_PIN 27      
#define BUZZERPIN 26

// ---------- THRESHOLDS ----------
#define TEMP_THRESHOLD 35
#define HUM_THRESHOLD 80
#define MQ2_THRESHOLD 1700

const unsigned long SENSOR_INTERVAL = 2000;
const unsigned long DEBOUNCE_MS = 700;

// ---------- MQ2 CONSTANTS ----------
const float RL_VALUE = 10000.0;
const float RO_CLEAN_AIR_FACTOR = 9.83;
const float LPGCurve[3]   = {2.3, 0.21, -0.47};
const float COCurve[3]    = {2.3, 0.72, -0.34};
const float SmokeCurve[3] = {2.3, 0.53, -0.44};

// ---------- GLOBALS ----------
bool lightState = false;
bool fanState = false;
String voiceBuffer = "";
unsigned long lastSensorMillis = 0;
unsigned long lastCmdTime = 0;
String lastCmd = "";
float R0 = -1.0;

// ---------- SETUP ----------
void setup() {
  Serial.begin(9600);
  SerialBT.begin("ESP32_Home");
  dht.begin();

  pinMode(LIGHT_PIN, OUTPUT);
  digitalWrite(LIGHT_PIN, LOW);

  pinMode(FAN_PIN, OUTPUT);
  digitalWrite(FAN_PIN, HIGH);

  pinMode(BUZZERPIN, OUTPUT);
  digitalWrite(BUZZERPIN, LOW);

  Serial.println("\n=== System starting ===");
  Serial.println("Calibrating MQ-2 (~25s in clean air)");
  R0 = MQCalibration(MQ2PIN);
  Serial.print("R0 = "); Serial.println(R0, 2);
  Serial.println("System Ready. Connect via Bluetooth.");
  SerialBT.println("System Ready.");
}

// ---------- MQ-2 HELPERS ----------
float MQResistanceCalculation(int raw_adc) {
  if (raw_adc <= 0) return -1.0;
  const float adc_max = 4095.0;
  float v_ratio = (adc_max - raw_adc) / (float)raw_adc;
  return RL_VALUE * v_ratio;
}

float MQCalibration(int pin) {
  const int samples = 50;
  const int interval = 500;
  float val = 0;
  for (int i = 0; i < samples; i++) {
    int raw = analogRead(pin);
    float rs = MQResistanceCalculation(raw);
    if (rs > 0) val += rs;
    delay(interval);
  }
  val /= samples;
  return val / RO_CLEAN_AIR_FACTOR;
}

float MQGetGasPercentage(float rs_ro_ratio, const float *pcurve) {
  float log_rs_ro = log10(rs_ro_ratio);
  float ppm_log = (log_rs_ro - pcurve[1]) / pcurve[2] + pcurve[0];
  return pow(10, ppm_log);
}

// ---------- DEVICE CONTROL ----------
void setLight(bool on) {
  lightState = on;
  digitalWrite(LIGHT_PIN, on ? HIGH : LOW);
}

void setFan(bool on) {
  fanState = on;
  digitalWrite(FAN_PIN, on ? LOW : HIGH);
}

void applyOnOffCommand(const String &cmdLabel, const String &target, const String &source) {
  unsigned long now = millis();
  String key = cmdLabel + ":" + target;
  if (key == lastCmd && (now - lastCmdTime) < DEBOUNCE_MS) return;
  lastCmd = key; lastCmdTime = now;

  bool on = (cmdLabel == "on");
  if (target == "light") {
    setLight(on);
    SerialBT.printf("Light %s (via %s)\n", on ? "ON" : "OFF", source.c_str());
  } else if (target == "fan") {
    setFan(on);
    SerialBT.printf("Fan %s (via %s)\n", on ? "ON" : "OFF", source.c_str());
  } else { // all
    setLight(on); setFan(on);
    SerialBT.printf("Both %s (via %s)\n", on ? "ON" : "OFF", source.c_str());
  }
}

// ---------- COMMAND HANDLER ----------
void handleCommandString(const String &cmdRaw, const String &source = "voice") {
  String s = cmdRaw; s.trim();
  if (s.length() == 0) return;

  String lower = s; lower.toLowerCase();

  // Switch/Button mappings
  if (lower == "1") { applyOnOffCommand(lightState ? "off" : "on", "light", source); return; } 
  if (lower == "2") { applyOnOffCommand(fanState ? "off" : "on", "fan", source); return; }   
  if (lower == "3") { 
    bool bothOn = !(lightState && fanState);
    applyOnOffCommand(bothOn ? "on" : "off", "all", source); 
    return; 
  }

  // Voice commands
  String target = "light";
  if (lower.indexOf("fan") >= 0) target = "fan";
  if (lower.indexOf("all") >= 0 || lower.indexOf("both") >= 0) target = "all";

  if (lower.indexOf("on") >= 0)  { applyOnOffCommand("on", target, source); return; }
  if (lower.indexOf("off") >= 0) { applyOnOffCommand("off", target, source); return; }

  SerialBT.printf("Unknown command: %s\n", s.c_str());
}

// ---------- BLUETOOTH PROCESS ----------
void processBTCommands() {
  while (SerialBT.available()) {
    char c = SerialBT.read();


    if (c >= '1' && c <= '8') {
      handleCommandString(String(c), "switch");
      continue;
    }

  
    if (c >= 32) voiceBuffer += c;

    String lower = voiceBuffer; lower.toLowerCase();
    const String phrases[] = {
      "fan on", "fan off", "light on", "light off",
      "both on", "both off"
    };

    for (auto &p : phrases) {
      if (lower.indexOf(p) >= 0) {
        handleCommandString(p, "voice");
        voiceBuffer = "";
        break;
      }
    }

    if (c == '\n' || c == '\r') {
      if (voiceBuffer.length() > 0) {
        handleCommandString(voiceBuffer, "voice");
        voiceBuffer = "";
      }
    }
  }
}

// ---------- SENSOR READ ----------
void readAndSendSensors() {
  float temp = dht.readTemperature();
  float hum = dht.readHumidity();
  int mq_raw = analogRead(MQ2PIN);
  float rs = MQResistanceCalculation(mq_raw);
  float rs_ro_ratio = (R0 > 0 && rs > 0) ? (rs / R0) : -1.0;

  float lpg_ppm = (rs_ro_ratio > 0) ? MQGetGasPercentage(rs_ro_ratio, LPGCurve) : -1.0;
  float co_ppm  = (rs_ro_ratio > 0) ? MQGetGasPercentage(rs_ro_ratio, COCurve) : -1.0;
  float smoke_ppm = (rs_ro_ratio > 0) ? MQGetGasPercentage(rs_ro_ratio, SmokeCurve) : -1.0;

  if (!isnan(temp) && !isnan(hum))
    SerialBT.printf("TEMP:%.1f°C  HUM:%.1f%%\n", temp, hum);
  else SerialBT.println("DHT11 error!");

  SerialBT.printf("MQ2_RAW:%d\n", mq_raw);
  if (rs > 0 && R0 > 0)
    SerialBT.printf("LPG:%dppm  CO:%dppm  Smoke:%dppm\n", (int)lpg_ppm, (int)co_ppm, (int)smoke_ppm);

  if (temp > TEMP_THRESHOLD || hum > HUM_THRESHOLD || mq_raw > MQ2_THRESHOLD)
    tone(BUZZERPIN, 2000);
  else
    noTone(BUZZERPIN);
}

// ---------- MAIN LOOP ----------
void loop() {
  processBTCommands();

  unsigned long now = millis();
  if (now - lastSensorMillis >= SENSOR_INTERVAL) {
    lastSensorMillis = now;
    readAndSendSensors();
  }

  digitalWrite(LIGHT_PIN, lightState ? HIGH : LOW);
  digitalWrite(FAN_PIN, fanState ? LOW : HIGH); 
  delay(2);
}
