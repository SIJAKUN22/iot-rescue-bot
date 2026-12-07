#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <driver/ledc.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <RTClib.h>
#include <Adafruit_MLX90614.h>
#include <Preferences.h>
#include <WiFiManager.h>  
#include <time.h>
#include <esp_system.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#define PIN_SDA 21
#define PIN_SCL 22
#define SD_CS 5
#define SD_SCK 18
#define SD_MISO 19
#define SD_MOSI 23
#define SERVO_ARM_PIN 13
#define SERVO_GRIP_PIN 16

Adafruit_MLX90614 mlx;
RTC_DS3231 rtc;
Preferences servoPrefs;

bool mlxReady = false;
bool rtcReady = false;
bool sdReady = false;
bool sdLogWriteReady = false;
uint32_t sdWriteErrors = 0;
uint32_t sdRowsWritten = 0;
bool servoReady = false;
bool motorPwmReady = false;
bool ntpSyncPending = false;
uint32_t ntpSyncStartedMs = 0;



int armMinAngle = 55;
int armMaxAngle = 180;
int armStartAngle = 130;
int gripMinAngle = 20;
int gripMaxAngle = 90;
int gripStartAngle = 20;
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;

int armAngle = 130;     
int armTarget = 130;    
int gripAngle = 20;
int gripTarget = 20;
uint32_t lastServoCmdMs = 0;

char currentLogName[20] = "";


volatile float suhuAmbientTerakhir = NAN;
volatile float suhuObjekTerakhir = NAN;
volatile bool adaPembacaanMlx = false;
volatile uint32_t lastMlxSampleUptimeMs = 0;
char timestampLogTerakhir[24] = "";

uint32_t lastLogMs = 0;
uint32_t lastMlxReadMs = 0;
uint32_t mlxReadErrors = 0;
uint8_t mlxGagalBeruntun = 0;   

const uint32_t LOG_INTERVAL_MS = 5000;
const uint32_t MLX_READ_INTERVAL_MS = 500;

const int ENA = 32;
const int IN1 = 33;
const int IN2 = 25;
const int ENB = 14;
const int IN3 = 26;
const int IN4 = 27;

const uint32_t PWM_FREQ = 10000;
const int PWM_MAX = 255;
const int PWM_DEFAULT = 150;
const int DIAGONAL_INNER_PWM_PERCENT = 75;
const int TURN_PERCENT_DEFAULT = 90;   
const int TURN_PERCENT_MIN = 10;
const int TURN_PERCENT_MAX = 100;
const int MUNDUR_TRIM_KIRI = 100;     
const int MUNDUR_TRIM_KANAN = 100;


const bool MATIKAN_BROWNOUT_DETECTOR = false;
const bool REVERSE_MOTOR_A = false;
const bool REVERSE_MOTOR_B = true;


const char *WM_AP_NAME = "Robot-Senyum-Setup";  
const char *WM_AP_PASS = "12345678";            
const int PIN_WIFI_RESET = 0;                   


const char *FIREBASE_TELEMETRY_URL =
  "https://garudaoperationiot-default-rtdb.asia-southeast1.firebasedatabase.app/missions/team02.json";


const char *FIREBASE_CMD_URL =
  "https://robot-team02-dashboard-default-rtdb.asia-southeast1.firebasedatabase.app/command.json";

const char *FIREBASE_HOST = "robot-team02-dashboard-default-rtdb.asia-southeast1.firebasedatabase.app";
const char *FIREBASE_CMD_PATH = "/command.json";
const char *FIREBASE_STATUS_URL =
  "https://robot-team02-dashboard-default-rtdb.asia-southeast1.firebasedatabase.app/status.json";

const uint32_t MOTION_TIMEOUT_MS = 1500;          
const uint32_t FIREBASE_INTERVAL_MS = 3000;       
const uint32_t STREAM_IDLE_TIMEOUT_MS = 45000;    
const uint32_t STATUS_UPLOAD_INTERVAL_MS = 700;   
const float SUHU_OBJEK_ALERT_C = 45.0f;  

enum Gerakan {
  BERHENTI,
  MAJU,
  MUNDUR,
  KIRI,
  KANAN,
  MAJU_KIRI,
  MAJU_KANAN,
  MUNDUR_KIRI,
  MUNDUR_KANAN
};

Gerakan gerakanSekarang = BERHENTI;
int speedPWM = PWM_DEFAULT;
int turnLeftPercent = TURN_PERCENT_DEFAULT;
int turnRightPercent = TURN_PERCENT_DEFAULT;
bool gripHold = false;            
int savedArmLast = -1;            
int savedGripLast = -1;           
char resetReasonText[32] = "";
uint32_t lastMotionCommandMs = 0;

bool setupServos() {
  ledc_timer_config_t timer = {};
  timer.speed_mode = LEDC_HIGH_SPEED_MODE;
  timer.duty_resolution = LEDC_TIMER_16_BIT;
  timer.timer_num = LEDC_TIMER_1;
  timer.freq_hz = 50;
  timer.clk_cfg = LEDC_AUTO_CLK;
  if (ledc_timer_config(&timer) != ESP_OK) return false;

  ledc_channel_config_t arm = {};
  arm.gpio_num = SERVO_ARM_PIN;
  arm.speed_mode = LEDC_HIGH_SPEED_MODE;
  arm.channel = LEDC_CHANNEL_2;
  arm.intr_type = LEDC_INTR_DISABLE;
  arm.timer_sel = LEDC_TIMER_1;
  arm.duty = 0;
  arm.hpoint = 0;
  if (ledc_channel_config(&arm) != ESP_OK) return false;

  ledc_channel_config_t grip = arm;
  grip.gpio_num = SERVO_GRIP_PIN;
  grip.channel = LEDC_CHANNEL_3;
  return ledc_channel_config(&grip) == ESP_OK;
}

void requestRtcSync() {
  if (!rtcReady || WiFi.status() != WL_CONNECTED) {
    if (!rtcReady) {
      Serial.println("Sync NTP gagal: DS3231 offline.");
    } else {
      Serial.println("Sync NTP menunggu Wi-Fi.");
    }
    return;
  }
  configTime(7 * 3600, 0, "pool.ntp.org", "time.google.com");
  ntpSyncPending = true;
  ntpSyncStartedMs = millis();
  Serial.println("Permintaan sinkronisasi NTP dikirim.");
}

void serviceRtcSync() {
  if (!ntpSyncPending) return;
  const time_t epoch = time(nullptr);
  if (epoch > 1700000000) {
    struct tm localTime;
    localtime_r(&epoch, &localTime);
    rtc.adjust(DateTime(localTime.tm_year + 1900, localTime.tm_mon + 1,
                        localTime.tm_mday, localTime.tm_hour,
                        localTime.tm_min, localTime.tm_sec));
    ntpSyncPending = false;
    Serial.println("RTC berhasil disinkronkan dari NTP.");
  } else if (millis() - ntpSyncStartedMs > 15000) {
    ntpSyncPending = false;
    Serial.println("NTP timeout; RTC tetap memakai waktu tersimpan.");
  }
}

void tulisSudutServo(ledc_channel_t channel, int angle) {
  angle = constrain(angle, 0, 180);
  const uint32_t pulseUs = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  const uint32_t duty = (pulseUs * 65535UL) / 20000UL;
  ledc_set_duty(LEDC_HIGH_SPEED_MODE, channel, duty);
  ledc_update_duty(LEDC_HIGH_SPEED_MODE, channel);
}


void setLengan(int a) {
  armAngle = armTarget = constrain(a, armMinAngle, armMaxAngle);
  if (servoReady) tulisSudutServo(LEDC_CHANNEL_2, armAngle);
  lastServoCmdMs = millis();
}

void setCapit(int a) {
  gripAngle = gripTarget = constrain(a, gripMinAngle, gripMaxAngle);
  if (servoReady) tulisSudutServo(LEDC_CHANNEL_3, gripAngle);
  lastServoCmdMs = millis();
}


bool servoBergerak() {
  return millis() - lastServoCmdMs < 300;
}

bool setupMotorPWM() {
  ledc_timer_config_t timer = {};
  timer.speed_mode = LEDC_HIGH_SPEED_MODE;
  timer.duty_resolution = LEDC_TIMER_8_BIT;
  timer.timer_num = LEDC_TIMER_0;
  timer.freq_hz = PWM_FREQ;
  timer.clk_cfg = LEDC_AUTO_CLK;
  if (ledc_timer_config(&timer) != ESP_OK) {
    return false;
  }

  ledc_channel_config_t motorKiri = {};
  motorKiri.gpio_num = ENA;
  motorKiri.speed_mode = LEDC_HIGH_SPEED_MODE;
  motorKiri.channel = LEDC_CHANNEL_0;
  motorKiri.intr_type = LEDC_INTR_DISABLE;
  motorKiri.timer_sel = LEDC_TIMER_0;
  motorKiri.duty = 0;
  motorKiri.hpoint = 0;
  if (ledc_channel_config(&motorKiri) != ESP_OK) {
    return false;
  }

  ledc_channel_config_t motorKanan = {};
  motorKanan.gpio_num = ENB;
  motorKanan.speed_mode = LEDC_HIGH_SPEED_MODE;
  motorKanan.channel = LEDC_CHANNEL_1;
  motorKanan.intr_type = LEDC_INTR_DISABLE;
  motorKanan.timer_sel = LEDC_TIMER_0;
  motorKanan.duty = 0;
  motorKanan.hpoint = 0;
  return ledc_channel_config(&motorKanan) == ESP_OK;
}

void setMotorPWM(ledc_channel_t channel, int duty) {
  duty = constrain(duty, 0, PWM_MAX);
  ledc_set_duty(LEDC_HIGH_SPEED_MODE, channel, duty);
  ledc_update_duty(LEDC_HIGH_SPEED_MODE, channel);
}

void aturMotor(int pin1, int pin2, ledc_channel_t channel, int pwm) {
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
  if (pwm > 0) {
    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, LOW);
  } else if (pwm < 0) {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, HIGH);
  } else {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
  }
  setMotorPWM(channel, abs(pwm));
}

void aturRoda(int pwmKiri, int pwmKanan) {
  if (REVERSE_MOTOR_A) {
    pwmKiri = -pwmKiri;
  }
  if (REVERSE_MOTOR_B) {
    pwmKanan = -pwmKanan;
  }
  aturMotor(IN1, IN2, LEDC_CHANNEL_0, pwmKiri);
  aturMotor(IN3, IN4, LEDC_CHANNEL_1, pwmKanan);
}

void terapkanGerakan() {
  switch (gerakanSekarang) {
    case MAJU:
      aturRoda(speedPWM, speedPWM);
      lastMotionCommandMs = millis();
      break;
    case MUNDUR:
      aturRoda(-(speedPWM * MUNDUR_TRIM_KIRI) / 100, -(speedPWM * MUNDUR_TRIM_KANAN) / 100);
      lastMotionCommandMs = millis();
      break;
    case KIRI: {
      const int pwmBelok = (speedPWM * turnLeftPercent) / 100;
      aturRoda(-pwmBelok, pwmBelok);
      lastMotionCommandMs = millis();
      break;
    }
    case KANAN: {
      const int pwmBelok = (speedPWM * turnRightPercent) / 100;
      aturRoda(pwmBelok, -pwmBelok);
      lastMotionCommandMs = millis();
      break;
    }
    case MAJU_KIRI: {
      const int rodaDalam = (speedPWM * DIAGONAL_INNER_PWM_PERCENT) / 100;
      aturRoda(rodaDalam, speedPWM);
      lastMotionCommandMs = millis();
      break;
    }
    case MAJU_KANAN: {
      const int rodaDalam = (speedPWM * DIAGONAL_INNER_PWM_PERCENT) / 100;
      aturRoda(speedPWM, rodaDalam);
      lastMotionCommandMs = millis();
      break;
    }
    case MUNDUR_KIRI: {
      const int rodaDalam = (speedPWM * DIAGONAL_INNER_PWM_PERCENT) / 100;
      aturRoda(-rodaDalam, -speedPWM);
      lastMotionCommandMs = millis();
      break;
    }
    case MUNDUR_KANAN: {
      const int rodaDalam = (speedPWM * DIAGONAL_INNER_PWM_PERCENT) / 100;
      aturRoda(-speedPWM, -rodaDalam);
      lastMotionCommandMs = millis();
      break;
    }
    case BERHENTI:
    default:
      aturRoda(0, 0);
      break;
  }
}

void gerakMaju() {
  gerakanSekarang = MAJU;
  terapkanGerakan();
}

void gerakMundur() {
  gerakanSekarang = MUNDUR;
  terapkanGerakan();
}

void belokKiri() {
  gerakanSekarang = KIRI;
  terapkanGerakan();
}

void belokKanan() {
  gerakanSekarang = KANAN;
  terapkanGerakan();
}

void gerakMajuKiri() {
  gerakanSekarang = MAJU_KIRI;
  terapkanGerakan();
}

void gerakMajuKanan() {
  gerakanSekarang = MAJU_KANAN;
  terapkanGerakan();
}

void gerakMundurKiri() {
  gerakanSekarang = MUNDUR_KIRI;
  terapkanGerakan();
}

void gerakMundurKanan() {
  gerakanSekarang = MUNDUR_KANAN;
  terapkanGerakan();
}

void berhenti() {
  gerakanSekarang = BERHENTI;
  terapkanGerakan();
}

void aturSpeedPWM(int nilai, bool tampilkanSerial = true) {
  speedPWM = constrain(nilai, 0, PWM_MAX);
  terapkanGerakan();
  if (tampilkanSerial) {
    Serial.print("PWM sekarang: ");
    Serial.println(speedPWM);
  }
}

bool isAllowedCommand(const String &command) {
  if (command == "W" || command == "S" || command == "A" || command == "D" ||
      command == "Q" || command == "E" || command == "Z" || command == "C" ||
      command == "X" || command == "+" || command == "-" || command == "T" ||
      command == "H1" || command == "H0") {
    return true;
  }
  if (command == "U+" || command == "U-") return true;
  if (command.startsWith("B")) {
    int aMin, aMax, aStart, gMin, gMax, gStart;
    int parsed = sscanf(command.c_str() + 1, "%d,%d,%d,%d,%d,%d",
                        &aMin, &aMax, &aStart, &gMin, &gMax, &gStart);
    return parsed == 6 && aMin >= 0 && aMax <= 180 && aMin < aMax &&
           aStart >= aMin && aStart <= aMax && gMin >= 0 && gMax <= 180 &&
           gMin < gMax && gStart >= gMin && gStart <= gMax;
  }
  if (command.startsWith("L") && command.length() >= 2) {
    for (size_t i = 1; i < command.length(); i++) {
      if (!isDigit(command[i])) return false;
    }
    int angle = command.substring(1).toInt();
    return angle >= armMinAngle && angle <= armMaxAngle;
  }
  if (command.startsWith("G") && command.length() >= 2) {
    for (size_t i = 1; i < command.length(); i++) {
      if (!isDigit(command[i])) return false;
    }
    int angle = command.substring(1).toInt();
    return angle >= gripMinAngle && angle <= gripMaxAngle;
  }
  if (command.startsWith("K")) {
    int kiri, kanan;
    int parsed = sscanf(command.c_str() + 1, "%d,%d", &kiri, &kanan);
    return parsed == 2 && kiri >= TURN_PERCENT_MIN && kiri <= TURN_PERCENT_MAX &&
           kanan >= TURN_PERCENT_MIN && kanan <= TURN_PERCENT_MAX;
  }
  if (!command.startsWith("V") || command.length() < 2) {
    return false;
  }
  for (size_t i = 1; i < command.length(); i++) {
    if (!isDigit(command[i])) {
      return false;
    }
  }
  return command.substring(1).toInt() <= PWM_MAX;
}

void prosesPerintah(String perintah, bool tampilkanSerial = true) {
  perintah.trim();
  perintah.toUpperCase();
  if (perintah == "W") {
    gerakMaju();
    if (tampilkanSerial) Serial.println("MAJU");
  } else if (perintah == "S") {
    gerakMundur();
    if (tampilkanSerial) Serial.println("MUNDUR");
  } else if (perintah == "A") {
    belokKiri();
    if (tampilkanSerial) Serial.println("KIRI");
  } else if (perintah == "D") {
    belokKanan();
    if (tampilkanSerial) Serial.println("KANAN");
  } else if (perintah == "Q") {
    gerakMajuKiri();
    if (tampilkanSerial) Serial.println("MAJU KIRI");
  } else if (perintah == "E") {
    gerakMajuKanan();
    if (tampilkanSerial) Serial.println("MAJU KANAN");
  } else if (perintah == "Z") {
    gerakMundurKiri();
    if (tampilkanSerial) Serial.println("MUNDUR KIRI");
  } else if (perintah == "C") {
    gerakMundurKanan();
    if (tampilkanSerial) Serial.println("MUNDUR KANAN");
  } else if (perintah == "X") {
    berhenti();
    if (tampilkanSerial) Serial.println("BERHENTI");
  } else if (perintah == "+") {
    aturSpeedPWM(speedPWM + 10, tampilkanSerial);
  } else if (perintah == "-") {
    aturSpeedPWM(speedPWM - 10, tampilkanSerial);
  } else if (perintah.startsWith("V")) {
    String angka = perintah.substring(1);
    for (size_t i = 0; i < angka.length(); i++) {
      if (!isDigit(angka[i])) {
        return;
      }
    }
    aturSpeedPWM(angka.toInt(), tampilkanSerial);
  } else if (perintah == "U+") {
    setLengan(armAngle - 5);
  } else if (perintah == "U-") {
    setLengan(armAngle + 5);
  } else if (perintah.startsWith("B")) {
    int aMin, aMax, aStart, gMin, gMax, gStart;
    sscanf(perintah.c_str() + 1, "%d,%d,%d,%d,%d,%d",
           &aMin, &aMax, &aStart, &gMin, &gMax, &gStart);
    armMinAngle = aMin;
    armMaxAngle = aMax;
    armStartAngle = aStart;
    gripMinAngle = gMin;
    gripMaxAngle = gMax;
    gripStartAngle = gStart;
    setLengan(armAngle);   
    setCapit(gripAngle);
    servoPrefs.putInt("armMin", armMinAngle);
    servoPrefs.putInt("armMax", armMaxAngle);
    servoPrefs.putInt("armStart", armStartAngle);
    servoPrefs.putInt("gripMin", gripMinAngle);
    servoPrefs.putInt("gripMax", gripMaxAngle);
    servoPrefs.putInt("gripStart", gripStartAngle);
  } else if (perintah.startsWith("L")) {
    setLengan(perintah.substring(1).toInt());
  } else if (perintah.startsWith("G")) {
    if (!gripHold) setCapit(perintah.substring(1).toInt());
  } else if (perintah == "H1" || perintah == "H0") {
    gripHold = (perintah == "H1");
    servoPrefs.putBool("holdOn", gripHold);
    if (gripHold) {
      servoPrefs.putInt("gripLast", gripTarget);  
      savedGripLast = gripTarget;
    }
  } else if (perintah.startsWith("K")) {
    int kiri, kanan;
    if (sscanf(perintah.c_str() + 1, "%d,%d", &kiri, &kanan) == 2) {
      turnLeftPercent = constrain(kiri, TURN_PERCENT_MIN, TURN_PERCENT_MAX);
      turnRightPercent = constrain(kanan, TURN_PERCENT_MIN, TURN_PERCENT_MAX);
      servoPrefs.putInt("turnL", turnLeftPercent);
      servoPrefs.putInt("turnR", turnRightPercent);
    }
  } else if (perintah == "T") {
    requestRtcSync();
  }
}


void jalankanPerintahGabungan(const String &gabungan) {
  int mulai = 0;
  while (mulai <= (int)gabungan.length()) {
    int akhir = gabungan.indexOf(';', mulai);
    if (akhir < 0) akhir = gabungan.length();
    String bagian = gabungan.substring(mulai, akhir);
    bagian.trim();
    bagian.toUpperCase();
    if (bagian.length() > 0 && isAllowedCommand(bagian)) {
      prosesPerintah(bagian, false);
    }
    mulai = akhir + 1;
  }
}




SemaphoreHandle_t cmdMux = nullptr;
SemaphoreHandle_t statusMux = nullptr;
String pendingCmd = "";
volatile bool pendingCmdReady = false;
String statusJsonCache = "{\"ok\":false}";
volatile int hotspotLastCode = 0;               
volatile uint32_t hotspotOkCount = 0;
volatile uint32_t hotspotFailCount = 0;
volatile uint32_t hotspotLastAttemptMs = 0;     
volatile float hotspotLastTemp = NAN;
volatile bool ujiDosenDiminta = false;       



int patchHotspot(WiFiClientSecure &client, const String &payload, const char *label) {
  HTTPClient http;
  http.setReuse(false);
  http.setConnectTimeout(8000);
  http.setTimeout(8000);
  if (!http.begin(client, FIREBASE_TELEMETRY_URL)) {
    Serial.print("Firebase dosen [");
    Serial.print(label);
    Serial.println("] gagal memulai koneksi.");
    return -1;
  }
  http.addHeader("Content-Type", "application/json");
  const int kode = http.PATCH(payload);
  Serial.print("Firebase dosen [");
  Serial.print(label);
  Serial.print("] HTTP ");
  Serial.print(kode);
  if (kode > 0) {
    String jawab = http.getString();
    jawab.trim();
    if (jawab.length() > 120) jawab = jawab.substring(0, 120);
    Serial.print(" -> ");
    Serial.println(jawab);
  } else {
    Serial.print(" -> ");
    Serial.println(http.errorToString(kode));
  }
  http.end();
  return kode;
}


void ujiDatabaseDosen(WiFiClientSecure &client) {
  Serial.println("=== TES DATABASE DOSEN ===");
  client.stop();
  String url = String(FIREBASE_TELEMETRY_URL);
  url.replace(".json", "/hotspot.json");
  String nilai = "";
  {
    HTTPClient http;
    http.setReuse(false);
    http.setConnectTimeout(8000);
    http.setTimeout(8000);
    if (!http.begin(client, url)) {
      Serial.println("HASIL: gagal memulai koneksi.");
      return;
    }
    const int kode = http.GET();
    Serial.print("BACA hotspot -> HTTP ");
    Serial.print(kode);
    if (kode > 0) {
      nilai = http.getString();
      nilai.trim();
      Serial.print(" | isi: ");
      Serial.println(nilai);
    } else {
      Serial.print(" | ");
      Serial.println(http.errorToString(kode));
    }
    http.end();
    if (kode != 200) {
      Serial.println("HASIL: database dosen tidak bisa dibaca (cek internet/hotspot).");
      client.stop();
      return;
    }
  }
  if (nilai != "true" && nilai != "false") {
    Serial.println("HASIL: nilai hotspot tidak dikenal, tes tulis dilewati agar data tidak berubah.");
    client.stop();
    return;
  }
  client.stop();
  const int kodeTulis = patchHotspot(client, "{\"hotspot\":" + nilai + "}", "tes tulis, nilai sama");
  if (kodeTulis == 200) Serial.println("HASIL: TULIS DIIZINKAN (data tidak berubah).");
  else Serial.println("HASIL: TULIS DITOLAK/GAGAL, lihat kode dan jawaban di atas.");
  client.stop();
}


bool kirimDataHotspot(WiFiClientSecure &client, float suhuObjek) {
  hotspotLastTemp = suhuObjek;
  client.stop();  
  int kode = patchHotspot(client, "{\"hotspot\":true,\"suhuObjek\":" + String(suhuObjek, 2) + "}", "hotspot+suhu");
  if (kode == 400 || kode == 401 || kode == 403) {
    
    client.stop();
    kode = patchHotspot(client, "{\"hotspot\":true}", "hanya hotspot");
  }
  client.stop();  
  hotspotLastCode = kode;
  hotspotLastAttemptMs = millis();
  if (kode == 200) hotspotOkCount = hotspotOkCount + 1;
  else hotspotFailCount = hotspotFailCount + 1;
  Serial.print("Firebase hotspot HTTP: ");
  Serial.println(kode);
  return kode == 200;
}


bool parseCommandJson(const String &body, int64_t &seq, String &cmd) {
  int s = body.indexOf("\"seq\":");
  int c = body.indexOf("\"cmd\":\"");
  if (s < 0 || c < 0) return false;
  seq = atoll(body.c_str() + s + 6);
  int cs = c + 7;
  int ce = body.indexOf('"', cs);
  if (ce < 0) return false;
  cmd = body.substring(cs, ce);
  return true;
}


void antrekanPerintah(const String &cmd) {
  if (cmd.length() == 0 || cmd.length() > 120 || !cmdMux) return;
  if (xSemaphoreTake(cmdMux, pdMS_TO_TICKS(50)) == pdTRUE) {
    if (pendingCmdReady && pendingCmd.length() < 200) pendingCmd += ";" + cmd;
    else pendingCmd = cmd;
    pendingCmdReady = true;
    xSemaphoreGive(cmdMux);
  }
}





void taskCommand(void *parameter) {
  WiFiClientSecure client;
  client.setInsecure();  

  String host = FIREBASE_HOST;
  String path = FIREBASE_CMD_PATH;
  int64_t lastSeq = 0;

  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      client.stop();
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    if (!client.connect(host.c_str(), 443, 5000)) {
      Serial.println("Firebase stream: gagal konek, coba lagi.");
      client.stop();
      vTaskDelay(pdMS_TO_TICKS(1500));
      continue;
    }
    client.setNoDelay(true);
    client.print(String("GET ") + path + " HTTP/1.1\r\nHost: " + host +
                 "\r\nAccept: text/event-stream\r\nCache-Control: no-cache\r\nConnection: keep-alive\r\n\r\n");

    String line;
    line.reserve(256);
    String event = "";
    String location = "";
    int statusKode = 0;
    bool headerSelesai = false;
    bool baseline = false;          
    uint32_t terakhirData = millis();
    bool redirect = false;

    while (client.connected() || client.available()) {
      if (WiFi.status() != WL_CONNECTED) break;
      if (!client.available()) {
        if (millis() - terakhirData > STREAM_IDLE_TIMEOUT_MS) {
          Serial.println("Firebase stream: tidak ada data/keep-alive, sambung ulang.");
          break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
        continue;
      }
      terakhirData = millis();
      const char ch = (char)client.read();
      if (ch == '\r') continue;
      if (ch != '\n') {
        if (line.length() < 400) line += ch;
        continue;
      }

      
      String baris = line;
      line = "";

      if (!headerSelesai) {
        if (statusKode == 0 && baris.startsWith("HTTP/")) {
          statusKode = baris.substring(9, 12).toInt();
        } else if (baris.startsWith("Location:") || baris.startsWith("location:")) {
          location = baris.substring(9);
          location.trim();
        } else if (baris.length() == 0) {
          headerSelesai = true;
          if (statusKode == 307 || statusKode == 302 || statusKode == 301) { redirect = true; break; }
          if (statusKode != 200) {
            Serial.print("Firebase stream ditolak, HTTP ");
            Serial.println(statusKode);
            break;
          }
          Serial.println("Firebase stream tersambung (perintah real-time).");
        }
        continue;
      }

      if (baris.startsWith("event:")) {
        event = baris.substring(6);
        event.trim();
      } else if (baris.startsWith("data:")) {
        if (event == "cancel" || event == "auth_revoked") break;
        if (event != "put" && event != "patch") continue;   
        int64_t seq = 0;
        String cmd;
        if (parseCommandJson(baris, seq, cmd)) {
          if (!baseline) {
            baseline = true;
            lastSeq = seq;
            Serial.println("Firebase: perintah lama saat tersambung diabaikan.");
          } else if (seq != lastSeq) {
            lastSeq = seq;
            antrekanPerintah(cmd);
          }
        } else if (!baseline && baris.indexOf("\"data\":null") >= 0) {
          baseline = true;   
          lastSeq = 0;
        }
      }
      
    }

    client.stop();

    if (redirect && location.startsWith("https://")) {
      String sisa = location.substring(8);
      int slash = sisa.indexOf('/');
      if (slash > 0) {
        host = sisa.substring(0, slash);
        path = sisa.substring(slash);
        Serial.print("Firebase stream dialihkan ke ");
        Serial.println(host);
        continue;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(500));   
  }
}


void taskStatus(void *parameter) {
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.setReuse(true);
  http.setConnectTimeout(5000);
  http.setTimeout(4000);

  uint32_t lastHotspotMs = 0;

  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    if (ujiDosenDiminta) {
      ujiDosenDiminta = false;
      ujiDatabaseDosen(client);
    }

    String body;
    if (statusMux && xSemaphoreTake(statusMux, pdMS_TO_TICKS(200)) == pdTRUE) {
      body = statusJsonCache;
      xSemaphoreGive(statusMux);
    }

    if (body.length() > 2 && http.begin(client, FIREBASE_STATUS_URL)) {
      http.addHeader("Content-Type", "application/json");
      const int kode = http.PUT(body);
      http.end();
      if (kode != 200) {
        Serial.print("Firebase /status gagal, kode: ");
        Serial.println(kode);
        client.stop();
        vTaskDelay(pdMS_TO_TICKS(1000));
      }
    }

    const bool sampelSegar = mlxReady && adaPembacaanMlx &&
                             (millis() - lastMlxSampleUptimeMs < 3000);
    const float suhu = suhuObjekTerakhir;
    if (sampelSegar && isfinite(suhu) && suhu >= SUHU_OBJEK_ALERT_C &&
        millis() - lastHotspotMs >= FIREBASE_INTERVAL_MS) {
      lastHotspotMs = millis();
      Serial.print("Suhu objek ");
      Serial.print(suhu, 2);
      Serial.println(" C >= batas, kirim hotspot ke Firebase...");
      kirimDataHotspot(client, suhu);
    }

    vTaskDelay(pdMS_TO_TICKS(STATUS_UPLOAD_INTERVAL_MS));
  }
}



const char *motionName() {
  switch (gerakanSekarang) {
    case MAJU: return "FORWARD";
    case MUNDUR: return "BACKWARD";
    case KIRI: return "LEFT";
    case KANAN: return "RIGHT";
    case MAJU_KIRI: return "FORWARD_LEFT";
    case MAJU_KANAN: return "FORWARD_RIGHT";
    case MUNDUR_KIRI: return "BACKWARD_LEFT";
    case MUNDUR_KANAN: return "BACKWARD_RIGHT";
    case BERHENTI:
    default: return "STOP";
  }
}

void buatFileLogBaru() {
  if (!sdReady) return;
  uint32_t nomor = 1;
  char logPath[24];
  do {
    snprintf(currentLogName, sizeof(currentLogName), "MLX%lu.csv", (unsigned long)nomor);
    snprintf(logPath, sizeof(logPath), "/%s", currentLogName);
    nomor++;
  } while (SD.exists(logPath) && nomor < 100000);

  File file = SD.open(logPath, FILE_WRITE);
  if (!file) {
    sdLogWriteReady = false;
    Serial.print("SD ERROR: gagal membuat ");
    Serial.println(currentLogName);
    currentLogName[0] = '\0';
    return;
  }
  file.println("tanggal_waktu,ambient_c,object_c,pwm,gerakan");
  file.flush();
  file.close();
  sdLogWriteReady = SD.exists(logPath);
  Serial.print("SD CSV dibuat: ");
  Serial.println(currentLogName);
  Serial.print("SD file exists: ");
  if (sdLogWriteReady) Serial.println("YA");
  else Serial.println("TIDAK");
}

void bacaPembacaanMlx() {
  if (!mlxReady) return;
  const float ambient = mlx.readAmbientTempC();
  const float object = mlx.readObjectTempC();
  if (!isfinite(ambient) || !isfinite(object)) {
    mlxReadErrors++;
    if (++mlxGagalBeruntun >= 5) {   
      mlxReady = false;
      adaPembacaanMlx = false;
      Serial.println("MLX90614 gagal dibaca berulang, akan di-init ulang.");
    }
    return;  
  }
  mlxGagalBeruntun = 0;
  suhuAmbientTerakhir = ambient;
  suhuObjekTerakhir = object;
  lastMlxSampleUptimeMs = millis();
  adaPembacaanMlx = true;
  if (rtcReady) {
    DateTime sekarang = rtc.now();
    snprintf(timestampLogTerakhir, sizeof(timestampLogTerakhir),
             "%04u-%02u-%02u %02u:%02u:%02u",
             sekarang.year(), sekarang.month(), sekarang.day(),
             sekarang.hour(), sekarang.minute(), sekarang.second());
  } else {
    snprintf(timestampLogTerakhir, sizeof(timestampLogTerakhir), "RTC_TIDAK_TERSEDIA");
  }
}

void catatPembacaanMlx() {
  if (!mlxReady || !adaPembacaanMlx) return;
  if (millis() - lastMlxSampleUptimeMs > MLX_READ_INTERVAL_MS * 3) return;
  Serial.print(timestampLogTerakhir);
  Serial.print(" | Ambient: ");
  Serial.print(suhuAmbientTerakhir, 2);
  Serial.print(" C | Objek: ");
  Serial.print(suhuObjekTerakhir, 2);
  Serial.println(" C");
  if (!sdReady || currentLogName[0] == '\0') return;
  char logPath[24];
  snprintf(logPath, sizeof(logPath), "/%s", currentLogName);
  File file = SD.open(logPath, FILE_APPEND);
  if (!file) {
    sdLogWriteReady = false;
    sdWriteErrors++;
    Serial.print("SD ERROR: gagal append ke ");
    Serial.println(currentLogName);
    return;
  }
  file.print(timestampLogTerakhir);
  file.print(',');
  file.print(suhuAmbientTerakhir, 2);
  file.print(',');
  file.print(suhuObjekTerakhir, 2);
  file.print(',');
  file.print(speedPWM);
  file.print(',');
  file.println(motionName());
  file.flush();
  sdLogWriteReady = file.getWriteError() == 0;
  file.close();
  if (!sdLogWriteReady) {
    sdWriteErrors++;
    Serial.println("SD ERROR: penulisan CSV gagal.");
  } else {
    sdRowsWritten++;
    if (sdRowsWritten == 1 || sdRowsWritten % 10 == 0) {
      Serial.print("SD APPEND OK: ");
      Serial.print(currentLogName);
      Serial.print(" | baris data: ");
      Serial.println(sdRowsWritten);
    }
  }
}

String buatStatusJson() {
  String body = "{\"ok\":true,\"motion\":\"";
  body += motionName();
  body += "\",\"pwm\":" + String(speedPWM);
  body += ",\"pwmDefault\":" + String(PWM_DEFAULT);
  body += ",\"pwmMax\":" + String(PWM_MAX);
  body += ",\"hotspotCode\":" + String((int)hotspotLastCode);
  body += ",\"hotspotOk\":" + String((unsigned long)hotspotOkCount);
  body += ",\"hotspotFail\":" + String((unsigned long)hotspotFailCount);
  body += ",\"hotspotAgeMs\":";
  if (hotspotLastAttemptMs == 0) body += "-1";
  else body += String((unsigned long)(millis() - hotspotLastAttemptMs));
  body += ",\"hotspotTemp\":";
  if (isfinite((float)hotspotLastTemp)) body += String((float)hotspotLastTemp, 2);
  else body += "null";
  body += ",\"hotspotAlertC\":" + String(SUHU_OBJEK_ALERT_C, 1);
  body += ",\"turnLeft\":" + String(turnLeftPercent);
  body += ",\"turnRight\":" + String(turnRightPercent);
  body += ",\"gripHold\":";
  if (gripHold) body += "true";
  else body += "false";
  body += ",\"resetReason\":\"";
  body += resetReasonText;
  body += "\"";
  body += ",\"wifiConnected\":";
  if (WiFi.status() == WL_CONNECTED) body += "true";
  else body += "false";
  body += ",\"wifiRSSI\":";
  if (WiFi.status() == WL_CONNECTED) body += String(WiFi.RSSI());
  else body += "0";
  body += ",\"ambientC\":";
  if (mlxReady && adaPembacaanMlx && isfinite(suhuAmbientTerakhir)) body += String(suhuAmbientTerakhir, 2);
  else body += "null";
  body += ",\"objectC\":";
  if (mlxReady && adaPembacaanMlx && isfinite(suhuObjekTerakhir)) body += String(suhuObjekTerakhir, 2);
  else body += "null";
  body += ",\"rtcReady\":";
  if (rtcReady) body += "true";
  else body += "false";
  body += ",\"rtcTime\":\"";
  if (rtcReady) {
    DateTime waktuRtc = rtc.now();
    char waktuRtcText[24];
    snprintf(waktuRtcText, sizeof(waktuRtcText), "%04u-%02u-%02u %02u:%02u:%02u",
             waktuRtc.year(), waktuRtc.month(), waktuRtc.day(),
             waktuRtc.hour(), waktuRtc.minute(), waktuRtc.second());
    body += waktuRtcText;
  }
  body += "\"";
  body += ",\"mlxReady\":";
  if (mlxReady) body += "true";
  else body += "false";
  body += ",\"sdReady\":";
  if (sdReady) body += "true";
  else body += "false";
  body += ",\"servoReady\":";
  if (servoReady) body += "true";
  else body += "false";
  body += ",\"motorPwmReady\":";
  if (motorPwmReady) body += "true";
  else body += "false";
  body += ",\"ntpSyncPending\":";
  if (ntpSyncPending) body += "true";
  else body += "false";
  body += ",\"armAngle\":" + String(armAngle);
  body += ",\"armTarget\":" + String(armTarget);
  body += ",\"armMin\":" + String(armMinAngle) + ",\"armMax\":" + String(armMaxAngle) + ",\"armStart\":" + String(armStartAngle);
  body += ",\"gripAngle\":" + String(gripAngle);
  body += ",\"gripTarget\":" + String(gripTarget);
  body += ",\"gripMin\":" + String(gripMinAngle) + ",\"gripMax\":" + String(gripMaxAngle) + ",\"gripStart\":" + String(gripStartAngle);
  body += ",\"gripDegrees\":" + String(gripAngle);
  body += ",\"gripTargetDegrees\":" + String(gripTarget);
  body += ",\"logReady\":";
  if (sdReady && sdLogWriteReady && currentLogName[0] != '\0') body += "true";
  else body += "false";
  body += ",\"logFile\":\"";
  body += currentLogName;
  body += "\",\"sampleTime\":\"";
  body += timestampLogTerakhir;
  body += "\",\"uptimeMs\":";
  body += String(millis());
  body += ",\"sdWriteErrors\":";
  body += String(sdWriteErrors);
  body += ",\"sdRowsWritten\":";
  body += String(sdRowsWritten);
  body += ",\"sampleUptimeMs\":";
  body += String(lastMlxSampleUptimeMs);
  body += ",\"mlxSampleIntervalMs\":";
  body += String(MLX_READ_INTERVAL_MS);
  body += ",\"mlxReadErrors\":";
  body += String(mlxReadErrors);
  body += ",\"logIntervalMs\":";
  body += String(LOG_INTERVAL_MS);
  body += ",\"logElapsedMs\":";
  uint32_t logElapsedMs = millis() - lastLogMs;
  if (logElapsedMs > LOG_INTERVAL_MS) logElapsedMs = LOG_INTERVAL_MS;
  body += String(logElapsedMs);
  body += "}";
  return body;
}



const char *namaAlasanReset(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "Power-on";
    case ESP_RST_EXT: return "Tombol EN/reset";
    case ESP_RST_SW: return "Restart software";
    case ESP_RST_PANIC: return "Crash (panic)";
    case ESP_RST_INT_WDT: return "Watchdog interrupt";
    case ESP_RST_TASK_WDT: return "Watchdog task";
    case ESP_RST_WDT: return "Watchdog";
    case ESP_RST_DEEPSLEEP: return "Deep sleep";
    case ESP_RST_BROWNOUT: return "Brownout (tegangan drop)";
    default: return "Tidak diketahui";
  }
}

void hapusWiFiTersimpan() {
  WiFiManager wm;
  wm.resetSettings();
  Serial.println("WiFi tersimpan dihapus.");
}

void setupWiFiManager() {
  WiFiManager wm;
  wm.setConnectTimeout(20);        
  wm.setConfigPortalTimeout(180);  
  Serial.println("Menyambungkan ke WiFi tersimpan...");
  if (wm.autoConnect(WM_AP_NAME, WM_AP_PASS)) {
    Serial.print("WiFi tersambung: ");
    Serial.println(WiFi.SSID());
  } else {
    Serial.println("WiFi belum tersambung (portal setup timeout).");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);

  servoPrefs.begin("servo-limits", false);
  armMinAngle = servoPrefs.getInt("armMin", 55);
  armMaxAngle = servoPrefs.getInt("armMax", 180);
  armStartAngle = servoPrefs.getInt("armStart", 130);
  gripMinAngle = servoPrefs.getInt("gripMin", 20);
  gripMaxAngle = servoPrefs.getInt("gripMax", 90);
  gripStartAngle = servoPrefs.getInt("gripStart", 20);
  turnLeftPercent = constrain(servoPrefs.getInt("turnL", TURN_PERCENT_DEFAULT), TURN_PERCENT_MIN, TURN_PERCENT_MAX);
  turnRightPercent = constrain(servoPrefs.getInt("turnR", TURN_PERCENT_DEFAULT), TURN_PERCENT_MIN, TURN_PERCENT_MAX);
  armStartAngle = constrain(armStartAngle, armMinAngle, armMaxAngle);
  gripStartAngle = constrain(gripStartAngle, gripMinAngle, gripMaxAngle);
  armAngle = armTarget = armStartAngle;
  gripAngle = gripTarget = gripStartAngle;

  
  const esp_reset_reason_t alasanReset = esp_reset_reason();
  strlcpy(resetReasonText, namaAlasanReset(alasanReset), sizeof(resetReasonText));
  const bool resetTakSengaja = (alasanReset == ESP_RST_BROWNOUT || alasanReset == ESP_RST_PANIC ||
                                alasanReset == ESP_RST_INT_WDT || alasanReset == ESP_RST_TASK_WDT ||
                                alasanReset == ESP_RST_WDT);
  savedArmLast = servoPrefs.getInt("armLast", -1);
  savedGripLast = servoPrefs.getInt("gripLast", -1);
  if (resetTakSengaja) {
    gripHold = servoPrefs.getBool("holdOn", false);
    
    if (savedArmLast >= armMinAngle && savedArmLast <= armMaxAngle) {
      armAngle = armTarget = savedArmLast;
    }
    if (savedGripLast >= gripMinAngle && savedGripLast <= gripMaxAngle) {
      gripAngle = gripTarget = savedGripLast;
    }
  } else if (servoPrefs.getBool("holdOn", false)) {
    servoPrefs.putBool("holdOn", false);
  }
  Serial.print("Alasan restart: ");
  Serial.println(resetReasonText);
  if (MATIKAN_BROWNOUT_DETECTOR) {
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
    Serial.println("PERINGATAN: deteksi brownout dimatikan (mode uji).");
  }

  
  servoReady = setupServos();
  if (servoReady) {
    tulisSudutServo(LEDC_CHANNEL_2, armAngle);
    tulisSudutServo(LEDC_CHANNEL_3, gripAngle);
  }

  Wire.begin(PIN_SDA, PIN_SCL);
  mlxReady = mlx.begin();
  rtcReady = rtc.begin(&Wire);
  if (mlxReady) {
    Serial.println("MLX90614 terhubung.");
  } else {
    Serial.println("MLX90614 tidak terdeteksi; pembacaan suhu dinonaktifkan.");
  }
  if (rtcReady) {
    Serial.println("DS3231 terhubung.");
  } else {
    Serial.println("DS3231 tidak terdeteksi; timestamp CSV tidak tersedia.");
  }

  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  Serial.println("Memeriksa microSD (CS=5, SCK=18, MISO=19, MOSI=23)...");
  sdReady = SD.begin(SD_CS, SPI, 1000000);
  if (sdReady) {
    Serial.println("SD DETECTED: YA");
    Serial.print("SD card type: ");
    Serial.println(SD.cardType());
    Serial.print("SD capacity MB: ");
    Serial.println((uint32_t)(SD.cardSize() / (1024ULL * 1024ULL)));
  } else {
    Serial.println("SD DETECTED: TIDAK (SD.begin gagal)");
    Serial.println("Cek CS/SCK/MISO/MOSI, format FAT32, catu daya, dan koneksi GND.");
  }

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  if (!setupMotorPWM()) {
    Serial.println("Gagal mengatur PWM. Periksa board dan pin.");
    while (true) {
      delay(1000);
    }
  }
  motorPwmReady = true;

  if (!servoReady) Serial.println("Servo PWM gagal diinisialisasi.");
  else Serial.println("Servo lengan/capit siap di GPIO 13/16.");

  setMotorPWM(LEDC_CHANNEL_0, 0);
  setMotorPWM(LEDC_CHANNEL_1, 0);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  pinMode(PIN_WIFI_RESET, INPUT_PULLUP);
  setupWiFiManager();
  WiFi.setSleep(false);   

  requestRtcSync();
  buatFileLogBaru();
  if (sdReady && currentLogName[0] == '\0') {
    Serial.println("SD STATUS: kartu terdeteksi, tetapi file CSV gagal dibuat.");
  }
  berhenti();
  lastMlxReadMs = millis();
  lastLogMs = millis();
  Serial.println("Kontrol motor siap.");

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("IP ESP32 (info saja): ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("Wi-Fi belum tersambung. Periksa nama dan password Wi-Fi.");
  }
  Serial.print("PWM awal: ");
  Serial.println(speedPWM);

  cmdMux = xSemaphoreCreateMutex();
  statusMux = xSemaphoreCreateMutex();

  xTaskCreatePinnedToCore(taskCommand, "FirebaseCmd", 12288, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(taskStatus, "FirebaseStatus", 12288, nullptr, 1, nullptr, 0);
  Serial.println("Kontrol hanya lewat Firebase (tidak ada server lokal di ESP32).");
  Serial.print("Free heap: ");
  Serial.println(ESP.getFreeHeap());
}

void loop() {
  
  if (pendingCmdReady) {
    String cmd = "";
    if (cmdMux && xSemaphoreTake(cmdMux, pdMS_TO_TICKS(10)) == pdTRUE) {
      cmd = pendingCmd;
      pendingCmd = "";
      pendingCmdReady = false;
      xSemaphoreGive(cmdMux);
    }
    if (cmd.length() > 0) jalankanPerintahGabungan(cmd);
  }

  
  static uint32_t lastStatusBuildMs = 0;
  if (statusMux && millis() - lastStatusBuildMs >= 500) {
    lastStatusBuildMs = millis();
    String snapshot = buatStatusJson();
    if (xSemaphoreTake(statusMux, pdMS_TO_TICKS(20)) == pdTRUE) {
      statusJsonCache = snapshot;
      xSemaphoreGive(statusMux);
    }
  }

  
  static uint32_t lastI2cRetryMs = 0;
  if ((!mlxReady || !rtcReady) && millis() - lastI2cRetryMs >= 3000) {
    lastI2cRetryMs = millis();
    if (!mlxReady) {
      mlxReady = mlx.begin();
      if (mlxReady) { mlxGagalBeruntun = 0; Serial.println("MLX90614 terhubung (percobaan ulang)."); }
    }
    if (!rtcReady) {
      rtcReady = rtc.begin(&Wire);
      if (rtcReady) Serial.println("DS3231 terhubung (percobaan ulang).");
    }
  }

  serviceRtcSync();

  if (mlxReady && millis() - lastMlxReadMs >= MLX_READ_INTERVAL_MS) {
    lastMlxReadMs = millis();
    bacaPembacaanMlx();
  }

  
  static uint32_t lastPosSaveMs = 0;
  if (!servoBergerak() && millis() - lastPosSaveMs >= 1000) {
    lastPosSaveMs = millis();
    if (armAngle != savedArmLast) { servoPrefs.putInt("armLast", armAngle); savedArmLast = armAngle; }
    if (gripAngle != savedGripLast) { servoPrefs.putInt("gripLast", gripAngle); savedGripLast = gripAngle; }
  }

  
  if (millis() - lastLogMs >= LOG_INTERVAL_MS && !servoBergerak()) {
    lastLogMs = millis();
    catatPembacaanMlx();
  }

  static uint32_t lastReconnectAttempt = 0;
  if (WiFi.status() != WL_CONNECTED &&
      millis() - lastReconnectAttempt >= 10000) {
    lastReconnectAttempt = millis();
    Serial.println("Wi-Fi putus; mencoba menyambung lagi...");
    WiFi.reconnect();
    WiFi.setSleep(false);
  }

  if (gerakanSekarang != BERHENTI &&
      millis() - lastMotionCommandMs > MOTION_TIMEOUT_MS) {
    berhenti();
    Serial.println("Berhenti otomatis: perintah gerak timeout.");
  }

  
  static uint32_t bootTekanMs = 0;
  if (digitalRead(PIN_WIFI_RESET) == LOW) {
    if (bootTekanMs == 0) {
      bootTekanMs = millis();
    } else if (millis() - bootTekanMs > 3000) {
      berhenti();
      hapusWiFiTersimpan();
      delay(300);
      ESP.restart();
    }
  } else {
    bootTekanMs = 0;
  }

  if (Serial.available()) {
    String perintah = Serial.readStringUntil('\n');
    perintah.trim();
    perintah.toUpperCase();
    if (perintah == "WIFIRESET") {
      berhenti();
      hapusWiFiTersimpan();
      delay(300);
      ESP.restart();
    } else if (perintah == "TESTDOSEN") {
      ujiDosenDiminta = true;
      Serial.println("Tes database dosen diminta, tunggu beberapa detik...");
    } else {
      prosesPerintah(perintah);
    }
  }
}