#include <WiFi.h>
#include <Wire.h>
#include <DHT.h>
#include <LiquidCrystal_I2C.h>
#include <max6675.h>
#include <FirebaseESP32.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

// =====================================================
// 1. WIFI DAN FIREBASE
// =====================================================

#define WIFI_SSID       "Rozaq"
#define WIFI_PASSWORD   "RozaqYulianHarahap"

// Tanpa "https://"  ->  contoh: "project-xxxx-default-rtdb.firebaseio.com"
#define FIREBASE_HOST "https://project-incubator-e66a2-default-rtdb.firebaseio.com/"
#define FIREBASE_AUTH "oLOMh7rY9SjMC03w7gmjrcBf7dHxUPs5faTkVd40"

#define PATH_ROOT          "/inkubator"
#define PATH_SETPOINT      "/inkubator/setpoint_suhu"   // ditulis website
#define PATH_TARGET_KIPAS  "/inkubator/speed_kipas"     // ditulis website (slider 0-100)
#define KEY_KIPAS_AKTUAL   "speed_kipas_aktual"         // ditulis ESP32

// =====================================================
// 2. KONFIGURASI PIN ESP32
// =====================================================

// DHT11
#define PIN_DHT 4
#define DHT_TYPE DHT11

// MAX6675
#define PIN_SCK 18
#define PIN_CS  5
#define PIN_SO  19

// LCD I2C
#define PIN_SDA 21
#define PIN_SCL 22

// Relay
#define PIN_RELAY_HEATER 26
#define PIN_RELAY_FAN12V 25

// L298N - Exhaust fan
#define PIN_ENA 32
#define PIN_IN1 33
#define PIN_IN2 14

// =====================================================
// 3. OBJEK MODUL
// =====================================================

DHT dht(PIN_DHT, DHT_TYPE);

MAX6675 thermocouple(PIN_SCK, PIN_CS, PIN_SO);

LiquidCrystal_I2C lcd(0x27, 16, 2);

FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// =====================================================
// 4. KONFIGURASI RELAY ACTIVE LOW
// =====================================================

const int RELAY_ON = LOW;
const int RELAY_OFF = HIGH;

// =====================================================
// 5. SETPOINT DAN BATAS SUHU
// =====================================================

// Nilai awal; selanjutnya diatur dari website
float setpointSuhu = 40.0;

const float SETPOINT_MIN = 30.0;
const float SETPOINT_MAX = 40.0;

// Pita histeresis (di bawah setpoint).
// Contoh setpoint 37.5 dan histeresis 0.5:
//   heater ON  saat suhu <  37.0
//   heater OFF saat suhu >= 37.5
// Makin kecil = suhu makin rapat ke setpoint tetapi relay makin sering berpindah.
const float HISTERESIS = 0.5;

// Batas over temperature = Setpoint + 3.0 C
const float OVERTEMP_OFFSET = 3.0;

// Over temperature baru dikunci setelah terbaca N kali berturut-turut
const uint8_t OVERTEMP_CONFIRM_COUNT = 2;

// Fault sensor dikunci setelah N kali gagal baca berturut-turut
const uint8_t SENSOR_FAIL_LIMIT = 3;

// Rentang valid pembacaan termokopel.
// Batas bawah 5 C: pembacaan 0.00 persis biasanya berarti kabel SO/CS MAX6675 lepas.
const float TEMP_MIN_VALID = 5.0;
const float TEMP_MAX_VALID = 100.0;

// =====================================================
// 6. KENDALI HEATER ON/OFF
// =====================================================

// Waktu minimum ON/OFF relay (pelindung relay mekanis)
const unsigned long MIN_RELAY_STATE_MS = 5000;

unsigned long lastRelayChange = 0;

bool statusHeater = false;
bool statusFan12V = false;

// Dikirim ke Firebase sebagai "pid_output" (100 = heater ON, 0 = OFF)
float outputHeater = 0.0;

// =====================================================
// 7. INTERVAL
// =====================================================

const unsigned long SENSOR_INTERVAL = 2000;
const unsigned long LCD_INTERVAL = 1000;

// Website menganggap ESP32 OFFLINE bila heartbeat tidak berubah lebih dari
// 12 detik, jadi interval ini harus jauh di bawah 12 detik.
const unsigned long FIREBASE_INTERVAL = 4000;

// Jeda sebelum mencoba Firebase lagi setelah gagal
const unsigned long FIREBASE_JEDA_GAGAL = 20000;

// Data DHT11 yang gagal dibaca tetap dipakai sampai selama ini
const unsigned long DHT_BASI_MS = 30000;

unsigned long lastSensorTime = 0;
unsigned long lastLCDTime = 0;
unsigned long lastFirebaseTime = 0;
unsigned long lastWiFiAttempt = 0;

bool firebaseDitunda = false;
unsigned long firebaseTundaMulai = 0;

// =====================================================
// 8. VARIABEL SENSOR
// =====================================================

float suhuThermocouple = NAN;
float suhuDHT = NAN;
float kelembapan = NAN;

bool sensorThermocoupleValid = false;
bool sensorDHTValid = false;

bool dhtPernahValid = false;
unsigned long waktuDHTValid = 0;

// =====================================================
// 9. KONFIGURASI EXHAUST FAN (KONTROL WEB + OTOMATIS)
// =====================================================

const int PWM_FREQ = 5000;       // coba 1000 jika kipas berdengung / sulit berputar
const int PWM_RESOLUTION = 8;

const int EXHAUST_MIN_PERCENT = 30;      // batas bawah dikunci firmware
const int EXHAUST_MAX_PERCENT = 100;     // fault / over temperature
const int EXHAUST_DEFAULT_PERCENT = 60;  // dipakai sebelum nilai dari web terbaca

// Duty PWM fisik (%) saat kecepatan = EXHAUST_MIN_PERCENT.
// Jika kipas tidak mau berputar di 30%, naikkan nilai ini (mis. 45-60).
const int EXHAUST_MIN_DUTY_PERCENT = 30;

// Dorongan awal 100% supaya kipas mau mulai berputar
const unsigned long EXHAUST_KICK_MS = 1500;

int targetKipasWeb = EXHAUST_DEFAULT_PERCENT;   // dari /inkubator/speed_kipas
int speedKipasAktual = 0;                       // yang benar-benar dijalankan (30-100)

bool pwmReady = false;

int dutyTerakhir = 0;
bool kickAktif = false;
unsigned long kickMulai = 0;

// =====================================================
// 10. STATUS SISTEM DAN PENGAMAN
// =====================================================

// Jika terjadi kegagalan sensor utama (3x berturut-turut) atau suhu berlebih,
// sistem mengunci heater OFF dan exhaust 100% sampai ESP32 di-reset.
bool faultLatched = false;

const char *statusAlarm = "NORMAL";

uint8_t sensorFailCount = 0;   // gagal baca termokopel berturut-turut
uint8_t overTempCount = 0;     // pembacaan berturut-turut >= batas over temperature

unsigned long heartbeatCounter = 0;

// true = setpoint di Firebase kosong / di luar rentang -> tulis balik setpoint aktif
bool perluSinkronSetpoint = false;

// =====================================================
// 11. DEKLARASI FUNGSI
// =====================================================

void kontrolExhaust();

// =====================================================
// 12. FUNGSI RELAY
// =====================================================

void tulisRelay(int pin, bool kondisi) {
  digitalWrite(pin, kondisi ? RELAY_ON : RELAY_OFF);
}

void matikanSemuaHeater() {

  if (statusHeater) {
    lastRelayChange = millis();
  }

  statusHeater = false;
  statusFan12V = false;
  outputHeater = 0;

  tulisRelay(PIN_RELAY_HEATER, false);
  tulisRelay(PIN_RELAY_FAN12V, false);
}

void ubahStatusHeater(bool kondisi) {

  if (statusHeater == kondisi) {
    return;
  }

  statusHeater = kondisi;
  statusFan12V = kondisi;
  outputHeater = kondisi ? 100.0 : 0.0;

  tulisRelay(PIN_RELAY_HEATER, kondisi);
  tulisRelay(PIN_RELAY_FAN12V, kondisi);

  lastRelayChange = millis();

  Serial.print("Heater: ");
  Serial.println(kondisi ? "ON" : "OFF");

  Serial.print("Kipas Intex 12V: ");
  Serial.println(kondisi ? "ON" : "OFF");
}

// =====================================================
// 13. FUNGSI PENGAMAN
// =====================================================

float batasOverTemp() {
  return setpointSuhu + OVERTEMP_OFFSET;
}

// true = heater harus OFF dan exhaust harus 100%
bool kondisiDarurat() {
  return faultLatched || sensorFailCount > 0 || overTempCount > 0;
}

void aktifkanFault(const char *alasan) {

  faultLatched = true;
  statusAlarm = alasan;

  // Heater harus OFF segera
  matikanSemuaHeater();

  // Exhaust 100% sebagai pendinginan darurat
  kontrolExhaust();

  Serial.println("!!! SISTEM FAULT !!!");
  Serial.println(alasan);
}

// Dipanggil tepat setelah setiap pembacaan sensor baru
void evaluasiKeselamatan() {

  if (faultLatched) {
    return;
  }

  // 1) Termokopel gagal dibaca
  if (!sensorThermocoupleValid) {

    overTempCount = 0;

    if (sensorFailCount < 255) {
      sensorFailCount++;
    }

    Serial.print("Termokopel gagal dibaca: ");
    Serial.print(sensorFailCount);
    Serial.print("/");
    Serial.println(SENSOR_FAIL_LIMIT);

    if (sensorFailCount >= SENSOR_FAIL_LIMIT) {
      aktifkanFault("SENSOR THERMOCOUPLE ERROR");
    }

    return;
  }

  sensorFailCount = 0;

  // 2) Over temperature: Setpoint + 3.0 C
  if (suhuThermocouple >= batasOverTemp()) {

    if (overTempCount < 255) {
      overTempCount++;
    }

    if (overTempCount >= OVERTEMP_CONFIRM_COUNT) {
      aktifkanFault("OVER TEMPERATURE");
    }

  } else {
    overTempCount = 0;
  }
}

// =====================================================
// 14. PEMBACAAN SENSOR
// =====================================================

void bacaSensor() {

  // Sensor utama (umpan balik kendali)
  float suhu = thermocouple.readCelsius();

  suhuThermocouple = suhu;

  sensorThermocoupleValid =
    !isnan(suhu) &&
    suhu >= TEMP_MIN_VALID &&
    suhu <= TEMP_MAX_VALID;

  // DHT11 untuk monitoring
  float suhuBaru = dht.readTemperature();
  float lembapBaru = dht.readHumidity();

  if (
    !isnan(suhuBaru) &&
    !isnan(lembapBaru) &&
    lembapBaru >= 0 &&
    lembapBaru <= 100
  ) {
    suhuDHT = suhuBaru;
    kelembapan = lembapBaru;
    waktuDHTValid = millis();
    dhtPernahValid = true;
  }

  sensorDHTValid =
    dhtPernahValid &&
    (millis() - waktuDHTValid < DHT_BASI_MS);
}

// =====================================================
// 15. KENDALI HEATER ON/OFF (CLOSED LOOP)
// =====================================================

void kontrolHeaterOnOff() {

  // Fault terkunci / sensor gagal baca / suhu mencurigakan: heater OFF
  if (kondisiDarurat() || !sensorThermocoupleValid) {
    matikanSemuaHeater();
    return;
  }

  unsigned long sekarang = millis();

  bool permintaanHeater = statusHeater;   // default: pertahankan kondisi

  if (suhuThermocouple < setpointSuhu - HISTERESIS) {
    permintaanHeater = true;
  } else if (suhuThermocouple >= setpointSuhu) {
    permintaanHeater = false;
  }

  // Menghormati waktu minimum perpindahan relay
  if (permintaanHeater != statusHeater) {

    if (!permintaanHeater || sekarang - lastRelayChange >= MIN_RELAY_STATE_MS) {
      ubahStatusHeater(permintaanHeater);
    }
  }
}

// =====================================================
// 16. KENDALI EXHAUST FAN (SLIDER WEB + FAILSAFE)
// =====================================================

// Exhaust otomatis: 0% saat pemanasan, 100% setelah setpoint.
// Pendinginan dipertahankan sampai heater kembali ON.
bool pendinginanAktif = false;

int hitungKecepatanExhaust() {
  if (kondisiDarurat() || !sensorThermocoupleValid) {
    return 100;
  }
  if (statusHeater || statusFan12V) {
    pendinginanAktif = false;
    return 0;
  }
  if (suhuThermocouple >= setpointSuhu) {
    pendinginanAktif = true;
  }
  return pendinginanAktif ? 100 : 0;
}

void kontrolExhaust() {
  int kecepatan = hitungKecepatanExhaust();
  speedKipasAktual = kecepatan;
  if (!pwmReady) return;

  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);
  // PWM 8 bit: 0 = benar-benar mati, 255 = 100%.
  ledcWrite(PIN_ENA, kecepatan == 100 ? 255 : 0);
}

// =====================================================
// 17. WIFI
// =====================================================

void mulaiWiFi() {

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  lastWiFiAttempt = millis();

  Serial.println("Menghubungkan WiFi...");
}

void periksaWiFi() {

  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  if (millis() - lastWiFiAttempt >= 15000) {

    lastWiFiAttempt = millis();

    WiFi.reconnect();

    Serial.println("Mencoba menghubungkan WiFi...");
  }
}

// =====================================================
// 18. FIREBASE
// =====================================================

const int BACA_GAGAL = 0;        // request gagal (jaringan / izin)
const int BACA_BUKAN_ANGKA = 1;  // request berhasil, tetapi node kosong / bukan angka
const int BACA_OK = 2;

void mulaiFirebase() {

  config.database_url = FIREBASE_HOST;
  config.signer.tokens.legacy_token = FIREBASE_AUTH;

  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);
}

// Menambahkan teks berformat ke buffer JSON (tanpa String)
void tambahJson(char *buf, size_t ukuran, const char *format, ...) {

  size_t panjang = strlen(buf);

  if (panjang >= ukuran - 1) {
    return;
  }

  va_list args;
  va_start(args, format);
  vsnprintf(buf + panjang, ukuran - panjang, format, args);
  va_end(args);
}

int bacaAngkaFirebase(const char *path, float &hasil) {

  if (!Firebase.get(fbdo, path)) {
    Serial.print("Firebase GET gagal: ");
    Serial.println(fbdo.errorReason());
    return BACA_GAGAL;
  }

  String tipe = fbdo.dataType();

  if (tipe != "int" && tipe != "float" && tipe != "double") {
    return BACA_BUKAN_ANGKA;
  }

  float nilai = fbdo.floatData();

  if (!isfinite(nilai)) {
    return BACA_BUKAN_ANGKA;
  }

  hasil = nilai;

  return BACA_OK;
}

// Mengembalikan false jika koneksi ke Firebase bermasalah
bool bacaPengaturanFirebase() {

  float nilai = 0;

  // ---- Setpoint suhu dari website ----
  int hasil = bacaAngkaFirebase(PATH_SETPOINT, nilai);

  if (hasil == BACA_GAGAL) {
    return false;
  }

  if (hasil == BACA_OK && nilai >= SETPOINT_MIN && nilai <= SETPOINT_MAX) {
    setpointSuhu = nilai;
    perluSinkronSetpoint = false;
  } else {
    // Node kosong / di luar rentang: tulis balik setpoint yang sedang aktif
    perluSinkronSetpoint = true;
  }

  // ---- Target web lama: dibaca untuk kompatibilitas, tidak mengendalikan exhaust ----
  hasil = bacaAngkaFirebase(PATH_TARGET_KIPAS, nilai);

  if (hasil == BACA_GAGAL) {
    return false;
  }

  if (hasil == BACA_OK) {
    targetKipasWeb = constrain((int)lroundf(nilai), 0, 100);
  }

  return true;
}

// Semua data dikirim dalam SATU request (PATCH).
// speed_kipas dan setpoint_suhu SENGAJA tidak ikut ditulis agar tidak menimpa
// nilai yang diatur dari website.
bool kirimDataFirebase() {

  static char payload[512];
  payload[0] = '\0';

  tambahJson(payload, sizeof(payload), "{");

  if (sensorThermocoupleValid) {
    tambahJson(payload, sizeof(payload),
      "\"suhu_thermocouple\":%.2f,", suhuThermocouple);
  } else {
    tambahJson(payload, sizeof(payload),
      "\"suhu_thermocouple\":null,");
  }

  if (sensorDHTValid) {
    tambahJson(payload, sizeof(payload),
      "\"suhu_dht\":%.1f,\"kelembapan\":%.1f,", suhuDHT, kelembapan);
  } else {
    tambahJson(payload, sizeof(payload),
      "\"suhu_dht\":null,\"kelembapan\":null,");
  }

  // Dipertahankan agar kompatibel dengan website (100 = ON, 0 = OFF)
  tambahJson(payload, sizeof(payload),
    "\"pid_output\":%.1f,", outputHeater);

  tambahJson(payload, sizeof(payload),
    "\"status_heater\":%s,", statusHeater ? "true" : "false");

  tambahJson(payload, sizeof(payload),
    "\"status_fan_12v\":%s,", statusFan12V ? "true" : "false");

  tambahJson(payload, sizeof(payload),
    "\"" KEY_KIPAS_AKTUAL "\":%d,", speedKipasAktual);

  tambahJson(payload, sizeof(payload),
    "\"alarm\":%s,", faultLatched ? "true" : "false");

  tambahJson(payload, sizeof(payload),
    "\"alarm_pesan\":\"%s\",", statusAlarm);

  if (perluSinkronSetpoint) {
    tambahJson(payload, sizeof(payload),
      "\"setpoint_suhu\":%.1f,", setpointSuhu);
  }

  heartbeatCounter = (heartbeatCounter + 1) % 1000000UL;

  tambahJson(payload, sizeof(payload),
    "\"heartbeat\":%lu}", heartbeatCounter);

  FirebaseJson json;
  json.setJsonData(String(payload));

  if (!Firebase.updateNode(fbdo, PATH_ROOT, json)) {
    Serial.print("Firebase UPDATE gagal: ");
    Serial.println(fbdo.errorReason());
    return false;
  }

  perluSinkronSetpoint = false;

  return true;
}

// Mengembalikan false jika Firebase bermasalah
bool sinkronFirebase() {

  if (WiFi.status() != WL_CONNECTED || !Firebase.ready()) {
    return true;
  }

  if (!bacaPengaturanFirebase()) {
    return false;
  }

  return kirimDataFirebase();
}

// =====================================================
// 19. LCD
// =====================================================

void tulisBarisLCD(uint8_t baris, const char *teks) {

  char buf[17];

  snprintf(buf, sizeof(buf), "%-16s", teks);

  lcd.setCursor(0, baris);
  lcd.print(buf);
}

void tampilkanLCD() {

  char teks[24];

  if (!sensorThermocoupleValid) {
    snprintf(teks, sizeof(teks), "THERMO ERROR");
  } else {
    snprintf(teks, sizeof(teks), "T:%.1f SP:%.1f",
      suhuThermocouple, setpointSuhu);
  }

  tulisBarisLCD(0, teks);

  // Baris 2 bergantian tiap 3 detik
  bool halamanKedua = ((millis() / 3000UL) % 2UL) == 1UL;

  if (faultLatched) {

    tulisBarisLCD(1, halamanKedua ? "EXHAUST FAN 100%" : "FAULT HEATER OFF");

  } else if (halamanKedua) {

    snprintf(teks, sizeof(teks), "EXH:%3d%% WEB:%3d",
      speedKipasAktual, targetKipasWeb);

    tulisBarisLCD(1, teks);

  } else {

    snprintf(teks, sizeof(teks), "MODE ON/OFF H:%s",
      statusHeater ? "ON" : "OFF");

    tulisBarisLCD(1, teks);
  }
}

// =====================================================
// 20. LOG SERIAL
// =====================================================

void cetakStatusSerial() {

  char suhuTeks[24];

  if (sensorThermocoupleValid) {
    snprintf(suhuTeks, sizeof(suhuTeks), "%.2f C", suhuThermocouple);
  } else {
    snprintf(suhuTeks, sizeof(suhuTeks), "ERROR %u/%u",
      (unsigned)sensorFailCount, (unsigned)SENSOR_FAIL_LIMIT);
  }

  Serial.printf(
    "[STATUS] MAX6675: %s | SP: %.1f (ON<%.1f OFF>=%.1f, OT %.1f) | "
    "Heater: %s | Exhaust: %d%% (web %d%%) | Alarm: %s\n",
    suhuTeks,
    setpointSuhu,
    setpointSuhu - HISTERESIS,
    setpointSuhu,
    batasOverTemp(),
    statusHeater ? "ON" : "OFF",
    speedKipasAktual,
    targetKipasWeb,
    statusAlarm
  );

  if (sensorDHTValid) {
    Serial.printf("[DHT11]  Suhu: %.1f C | Kelembapan: %.0f%%\n",
      suhuDHT, kelembapan);
  }
}

// =====================================================
// 21. SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  // Menyiapkan pin relay dan langsung mematikan relay
  digitalWrite(PIN_RELAY_HEATER, RELAY_OFF);
  digitalWrite(PIN_RELAY_FAN12V, RELAY_OFF);

  pinMode(PIN_RELAY_HEATER, OUTPUT);
  pinMode(PIN_RELAY_FAN12V, OUTPUT);

  matikanSemuaHeater();

  // L298N
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);

  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);

  // PWM Arduino-ESP32 Core 3.x
  pwmReady = ledcAttach(
    PIN_ENA,
    PWM_FREQ,
    PWM_RESOLUTION
  );

  if (pwmReady) {
    ledcWrite(PIN_ENA, 0);
  } else {
    Serial.println("GAGAL INISIALISASI PWM");
  }

  // Sensor
  dht.begin();

  delay(500);

  // LCD
  Wire.begin(PIN_SDA, PIN_SCL);

  lcd.init();
  lcd.backlight();

  lcd.setCursor(0, 0);
  lcd.print("INKUBATOR ON/OFF");

  lcd.setCursor(0, 1);
  lcd.print("Memulai sistem");

  // Sensor awal: beri sampai 3 kali kesempatan sebelum dianggap error
  for (uint8_t i = 0; i < SENSOR_FAIL_LIMIT; i++) {

    bacaSensor();

    if (sensorThermocoupleValid) {
      break;
    }

    delay(300);
  }

  if (!sensorThermocoupleValid) {
    sensorFailCount = SENSOR_FAIL_LIMIT;
    aktifkanFault("SENSOR AWAL ERROR");
  }

  // Waktu awal
  lastSensorTime = millis();
  lastLCDTime = millis();
  lastFirebaseTime = millis();

  // Dianggap sudah lama tidak berpindah, jadi heater boleh langsung menyala
  lastRelayChange = millis() - MIN_RELAY_STATE_MS;

  // Jalankan kendali awal sebelum menentukan exhaust.
  kontrolHeaterOnOff();
  kontrolExhaust();

  // Jaringan
  mulaiWiFi();
  mulaiFirebase();

  Serial.println("============================");
  Serial.println("SISTEM INKUBATOR ON/OFF");
  Serial.println("Closed loop tanpa PID (histeresis)");
  Serial.println("Arduino ESP32 Core 3.x");
  Serial.println("Relay Active LOW");
  Serial.println("Exhaust otomatis: pemanasan 0%, setpoint/fault 100%");
  Serial.println("============================");
}

// =====================================================
// 22. LOOP UTAMA
// =====================================================

void loop() {

  unsigned long sekarang = millis();

  // Membaca sensor
  if (sekarang - lastSensorTime >= SENSOR_INTERVAL) {

    lastSensorTime = sekarang;

    bacaSensor();

    evaluasiKeselamatan();

    cetakStatusSerial();
  }

  // Kendali heater ON/OFF dan kipas Intex
  kontrolHeaterOnOff();

  // Kendali exhaust (slider web + failsafe 100%)
  kontrolExhaust();

  // LCD
  if (sekarang - lastLCDTime >= LCD_INTERVAL) {

    lastLCDTime = sekarang;

    tampilkanLCD();
  }

  // WiFi
  periksaWiFi();

  // Firebase
  if (
    firebaseDitunda &&
    (sekarang - firebaseTundaMulai >= FIREBASE_JEDA_GAGAL)
  ) {
    firebaseDitunda = false;
  }

  if (
    !firebaseDitunda &&
    (sekarang - lastFirebaseTime >= FIREBASE_INTERVAL)
  ) {

    lastFirebaseTime = sekarang;

    if (!sinkronFirebase()) {
      firebaseDitunda = true;
      firebaseTundaMulai = millis();
    }
  }
}
