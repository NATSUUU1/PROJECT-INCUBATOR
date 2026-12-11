/*
  =====================================================================
  SISTEM KENDALI SUHU INKUBATOR TELUR - ESP32
  FINAL REVISION - PID CLOSED LOOP
  Arduino-ESP32 Core 3.x
  =====================================================================

  KOMPONEN DAN PIN:

  DHT11                 -> GPIO 4 (monitoring)
  MAX6675 SCK           -> GPIO 18
  MAX6675 CS            -> GPIO 5
  MAX6675 SO            -> GPIO 19
  LCD SDA               -> GPIO 21
  LCD SCL               -> GPIO 22
  Relay CH1 Heater      -> GPIO 26
  Relay CH2 Kipas 12V   -> GPIO 25
  L298N ENA              -> GPIO 32
  L298N IN1              -> GPIO 33
  L298N IN2              -> GPIO 14

  KENDALI:
  - MAX6675 sebagai feedback utama PID.
  - DHT11 untuk monitoring suhu dan kelembapan.
  - PID mengatur heater melalui time-proportional control.
  - Relay CH2 mengikuti status heater.
  - Exhaust fan 5V menggunakan PWM.
  - Exhaust fan 0% saat suhu di bawah 40°C.
  - Exhaust fan otomatis 100% saat suhu mencapai 40°C.
  - Kecepatan exhaust tidak diatur manual dari website.
  - Firebase untuk setpoint dan monitoring.

  RELAY:
  Active LOW (LOW = ON).

  PERHATIAN:
  Isi kembali 4 konfigurasi Wi-Fi/Firebase pada bagian konfigurasi.
  Setpoint tidak boleh sama dengan batas overheat; jika setpoint 40°C
  dan batas overheat 40°C, proteksi akan mematikan heater saat target.
  Parameter PID harus dituning melalui pengujian.
  Relay mekanis tidak cocok untuk switching cepat.
  Proteksi suhu independen tetap wajib dipasang.
  =====================================================================
*/

#include <WiFi.h>
#include <DHT.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <max6675.h>
#include <FirebaseESP32.h>
#include <math.h>

// =====================================================
// 1. KONFIGURASI WIFI
// =====================================================

// Isi dengan konfigurasi Wi-Fi milikmu.
#define WIFI_SSID     "Cah Ndeso"
#define WIFI_PASSWORD "putuneeyangsuro131"

// =====================================================
// 2. KONFIGURASI FIREBASE
// =====================================================

// Isi dengan konfigurasi Firebase milikmu.
#define FIREBASE_HOST "https://project-incubator-e66a2-default-rtdb.firebaseio.com/"
#define FIREBASE_AUTH "oLOMh7rY9SjMC03w7gmjrcBf7dHxUPs5faTkVd40"

FirebaseData firebaseData;
FirebaseConfig firebaseConfig;
FirebaseAuth firebaseAuth;

// =====================================================
// 3. PIN
// =====================================================

#define PIN_DHT       4

#define PIN_MAX_SCK   18
#define PIN_MAX_CS    5
#define PIN_MAX_SO    19

#define PIN_RELAY     26
#define PIN_RELAY2    25

#define PIN_ENA       32
#define PIN_IN1       33
#define PIN_IN2       14

#define PIN_SDA_LCD   21
#define PIN_SCL_LCD   22

// =====================================================
// 4. RELAY ACTIVE LOW
// =====================================================

const bool RELAY_ACTIVE_LOW = true;

const int RELAY_ON =
  RELAY_ACTIVE_LOW ? LOW : HIGH;

const int RELAY_OFF =
  RELAY_ACTIVE_LOW ? HIGH : LOW;

// =====================================================
// 5. SENSOR DAN LCD
// =====================================================

DHT dht(PIN_DHT, DHT11);

MAX6675 thermocouple(
  PIN_MAX_SCK,
  PIN_MAX_CS,
  PIN_MAX_SO
);

LiquidCrystal_I2C lcd(0x27, 16, 2);

// =====================================================
// 6. SETPOINT
// =====================================================

float setpointSuhu = 37.5;

const float SETPOINT_MIN = 30.0;
const float SETPOINT_MAX = 40.0;

// Batas proteksi tetap 40°C sesuai permintaan.
const float BATAS_OVERHEAT = 40.0;

// =====================================================
// 7. PARAMETER PID
// =====================================================

// Parameter awal untuk proses tuning.
// Bukan hasil tuning final.

float Kp = 15.0;
float Ki = 0.02;
float Kd = 30.0;

float errorPID = 0.0;
float integralPID = 0.0;
float derivativePID = 0.0;

float pidOutput = 0.0;

float previousTemperature = 0.0;

const unsigned long INTERVAL_PID = 2000;

unsigned long lastPIDCalculation = 0;

// =====================================================
// 8. TIME PROPORTIONAL CONTROL
// =====================================================

// Jendela kendali 5 menit.
const unsigned long PID_WINDOW_MS = 300000;

// Batas minimum perubahan status relay.
const unsigned long MIN_RELAY_STATE_MS = 60000;

// Output minimum heater.
const float MIN_PID_OUTPUT = 20.0;

unsigned long windowStart = 0;
unsigned long lastRelayChange = 0;

unsigned long heaterOnDuration = 0;

float pidOutputWindow = 0.0;

// =====================================================
// 9. DATA SENSOR
// =====================================================

float suhuDHT = NAN;
float humDHT = NAN;
float suhuMax = NAN;

float gSuhuDHT = NAN;
float gHumDHT = NAN;
float gSuhuMax = NAN;

bool dhtValid = false;
bool maxValid = false;

int maxGagalBerturut = 0;
int dhtGagalBerturut = 0;

const int MAX_GAGAL_MAKS = 3;
const int DHT_GAGAL_MAKS = 5;

const float MAX_TEMP_MIN_VALID = 0.0;
const float MAX_TEMP_MAX_VALID = 500.0;

// =====================================================
// 10. STATUS SISTEM
// =====================================================

bool statusHeater = false;
bool statusAlarm = false;

bool faultLatched = false;

int heartbeatCounter = 0;

// =====================================================
// 11. KIPAS EXHAUST
// =====================================================

// Kecepatan aktual exhaust hanya 0% atau 100%.
int speedKipasAktual = 0;

const int PWM_FREQ = 1000;
const int PWM_RES = 8;

bool pwmReady = false;

// =====================================================
// 12. INTERVAL
// =====================================================

unsigned long lastSensorRead = 0;
unsigned long lastFirebaseSync = 0;

const unsigned long INTERVAL_SENSOR = 2000;
const unsigned long INTERVAL_FIREBASE = 3000;

// =====================================================
// 13. DEKLARASI FUNGSI
// =====================================================

void bacaSensor();
void hitungPID();
void kontrolHeaterPID();
void kontrolExhaust();

void ubahStatusHeater(bool kondisi);
void matikanHeater();
void aktifkanFault(const char* alasan);

void bacaPengaturanFirebase();
void kirimDataFirebase();
void sinkronFirebase();

void tampilkanLCD(float suhu, float hum, bool alarm);

// =====================================================
// 14. STATUS HEATER DAN RELAY CH2
// =====================================================

void ubahStatusHeater(bool kondisi) {

  if (statusHeater == kondisi) {
    return;
  }

  statusHeater = kondisi;

  digitalWrite(
    PIN_RELAY,
    kondisi ? RELAY_ON : RELAY_OFF
  );

  // Relay CH2 mengikuti heater.
  digitalWrite(
    PIN_RELAY2,
    kondisi ? RELAY_ON : RELAY_OFF
  );

  lastRelayChange = millis();

  Serial.print("Heater CH1: ");
  Serial.println(kondisi ? "ON" : "OFF");

  Serial.print("Kipas 12V CH2: ");
  Serial.println(kondisi ? "ON" : "OFF");
}

void matikanHeater() {

  statusHeater = false;

  digitalWrite(PIN_RELAY, RELAY_OFF);
  digitalWrite(PIN_RELAY2, RELAY_OFF);

  lastRelayChange = millis();
}

// =====================================================
// 15. FAULT SYSTEM
// =====================================================

void aktifkanFault(const char* alasan) {

  if (faultLatched) {
    return;
  }

  faultLatched = true;
  statusAlarm = true;

  // Heater langsung OFF.
  matikanHeater();

  // Exhaust maksimum saat fault.
  if (pwmReady) {
    ledcWrite(PIN_ENA, 255);
    speedKipasAktual = 100;
  }

  // Reset integral PID.
  integralPID = 0.0;
  pidOutput = 0.0;

  Serial.println();
  Serial.println("================================");
  Serial.println("SISTEM FAULT");
  Serial.println(alasan);
  Serial.println("HEATER OFF");
  Serial.println("EXHAUST 100%");
  Serial.println("================================");
}

// =====================================================
// 16. PEMBACAAN SENSOR
// =====================================================

void bacaSensor() {

  suhuMax = thermocouple.readCelsius();

  maxValid =
    !isnan(suhuMax) &&
    suhuMax >= MAX_TEMP_MIN_VALID &&
    suhuMax <= MAX_TEMP_MAX_VALID;

  if (maxValid) {
    maxGagalBerturut = 0;
  } else {
    maxGagalBerturut++;
  }

  // DHT11 hanya untuk monitoring.
  suhuDHT = dht.readTemperature();
  humDHT = dht.readHumidity();

  dhtValid =
    !isnan(suhuDHT) &&
    !isnan(humDHT) &&
    humDHT >= 0.0 &&
    humDHT <= 100.0;

  if (dhtValid) {
    dhtGagalBerturut = 0;
  } else {
    dhtGagalBerturut++;
  }

  gSuhuDHT = suhuDHT;
  gHumDHT = humDHT;
  gSuhuMax = suhuMax;
}

// =====================================================
// 17. PERHITUNGAN PID
// =====================================================

void hitungPID() {

  unsigned long now = millis();

  if (now - lastPIDCalculation < INTERVAL_PID) {
    return;
  }

  float dt =
    (now - lastPIDCalculation) / 1000.0;

  lastPIDCalculation = now;

  if (!maxValid || faultLatched || dt <= 0.0) {
    pidOutput = 0.0;
    return;
  }

  // Error PID.
  errorPID = setpointSuhu - suhuMax;

  // Derivative on measurement.
  float perubahanSuhu =
    (suhuMax - previousTemperature) / dt;

  derivativePID = -Kd * perubahanSuhu;

  // Integral sementara.
  float kandidatIntegral =
    integralPID + Ki * errorPID * dt;

  kandidatIntegral = constrain(
    kandidatIntegral,
    -100.0,
    100.0
  );

  float outputSementara =
    Kp * errorPID +
    kandidatIntegral +
    derivativePID;

  // Anti-windup.
  if (!(
    (outputSementara > 100.0 && errorPID > 0.0) ||
    (outputSementara < 0.0 && errorPID < 0.0)
  )) {

    integralPID = kandidatIntegral;
  }

  // Output PID.
  pidOutput =
    Kp * errorPID +
    integralPID +
    derivativePID;

  pidOutput = constrain(
    pidOutput,
    0.0,
    100.0
  );

  previousTemperature = suhuMax;

  Serial.print("Error PID: ");
  Serial.println(errorPID);

  Serial.print("Output PID: ");
  Serial.print(pidOutput);
  Serial.println("%");
}

// =====================================================
// 18. KENDALI HEATER PID
// =====================================================

void kontrolHeaterPID() {

  if (faultLatched) {
    matikanHeater();
    return;
  }

  if (!maxValid) {
    if (maxGagalBerturut >= MAX_GAGAL_MAKS) {
      aktifkanFault("MAX6675 ERROR");
    }
    return;
  }

  // Proteksi overtemperature.
  if (suhuMax >= BATAS_OVERHEAT) {
    aktifkanFault("OVER TEMPERATURE");
    return;
  }

  unsigned long now = millis();

  // Perbarui jendela waktu.
  if (now - windowStart >= PID_WINDOW_MS) {

    windowStart = now;

    pidOutputWindow = pidOutput;

    if (pidOutputWindow < MIN_PID_OUTPUT) {

      heaterOnDuration = 0;

    } else {

      heaterOnDuration =
        (unsigned long)(
          PID_WINDOW_MS *
          pidOutputWindow / 100.0
        );
    }

    Serial.print("PID window: ");
    Serial.print(pidOutputWindow);
    Serial.println("%");
  }

  unsigned long waktuWindow =
    now - windowStart;

  bool permintaanHeater =
    waktuWindow < heaterOnDuration;

  // Batas minimum waktu relay.
  if (permintaanHeater != statusHeater) {

    if (
      now - lastRelayChange >= MIN_RELAY_STATE_MS
    ) {
      ubahStatusHeater(permintaanHeater);
    }
  }
}

// =====================================================
// 19. KENDALI EXHAUST FAN 5V
// =====================================================

void kontrolExhaust() {

  // Jika PWM gagal disiapkan, jangan mengaku kipas sedang bekerja.
  if (!pwmReady) {
    speedKipasAktual = 0;
    return;
  }

  // Proteksi bekerja independen dari PID dan Firebase.
  // Normal: 0%. Overheat/fault/sensor MAX6675 tidak valid: 100%.
  const bool kondisiDarurat =
    faultLatched ||
    !maxValid ||
    (isfinite(suhuMax) && suhuMax >= BATAS_OVERHEAT);

  const int speedTarget = kondisiDarurat ? 100 : 0;
  speedKipasAktual = speedTarget;

  // Arah putaran tetap. Jika kipas berputar terbalik,
  // tukar HIGH/LOW ini atau polaritas kabel motor.
  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);

  // PWM 8-bit: 0 = mati, 255 = duty cycle 100%.
  const uint32_t pwmValue = (speedTarget * 255UL) / 100UL;
  ledcWrite(PIN_ENA, pwmValue);
}

// =====================================================
// 20. BACA PENGATURAN FIREBASE
// =====================================================

void bacaPengaturanFirebase() {

  if (
    WiFi.status() != WL_CONNECTED ||
    !Firebase.ready()
  ) {
    return;
  }

  // Setpoint website.
  if (
    Firebase.getFloat(
      firebaseData,
      "/inkubator/setpoint_suhu"
    )
  ) {

    float nilai = firebaseData.floatData();

    if (
      isfinite(nilai) &&
      nilai >= SETPOINT_MIN &&
      nilai <= SETPOINT_MAX
    ) {
      setpointSuhu = nilai;
    }
  }

  // Kecepatan exhaust tidak dibaca dari website.
  // Website hanya menampilkan /inkubator/speed_kipas_aktual.
}

// =====================================================
// 21. KIRIM DATA FIREBASE
// =====================================================

void kirimDataFirebase() {

  if (
    WiFi.status() != WL_CONNECTED ||
    !Firebase.ready()
  ) {
    return;
  }

  if (!isnan(gSuhuDHT)) {
    Firebase.setFloat(
      firebaseData,
      "/inkubator/suhu_dht",
      gSuhuDHT
    );
  }

  if (!isnan(gHumDHT)) {
    Firebase.setFloat(
      firebaseData,
      "/inkubator/kelembapan",
      gHumDHT
    );
  }

  if (!isnan(gSuhuMax)) {
    Firebase.setFloat(
      firebaseData,
      "/inkubator/suhu_thermocouple",
      gSuhuMax
    );
  }

  Firebase.setBool(
    firebaseData,
    "/inkubator/status_heater",
    statusHeater
  );

  Firebase.setBool(
    firebaseData,
    "/inkubator/status_fan_12v",
    statusHeater
  );

  Firebase.setBool(
    firebaseData,
    "/inkubator/alarm",
    statusAlarm
  );

  Firebase.setFloat(
    firebaseData,
    "/inkubator/pid_output",
    pidOutput
  );

  // Kirim kecepatan exhaust aktual agar website menampilkan 0% atau 100%.
  Firebase.setInt(
    firebaseData,
    "/inkubator/speed_kipas_aktual",
    speedKipasAktual
  );

  heartbeatCounter =
    (heartbeatCounter + 1) % 1000000;

  Firebase.setInt(
    firebaseData,
    "/inkubator/heartbeat",
    heartbeatCounter
  );
}

// =====================================================
// 22. SINKRONISASI FIREBASE
// =====================================================

void sinkronFirebase() {

  bacaPengaturanFirebase();
  kirimDataFirebase();
}

// =====================================================
// 23. LCD
// =====================================================

void tampilkanLCD(
  float suhu,
  float hum,
  bool alarm
) {

  lcd.setCursor(0, 0);

  if (alarm) {

    lcd.print("!! OVERHEAT !!  ");

  } else {

    lcd.print("T:");

    if (isnan(suhu)) {
      lcd.print("--.-");
    } else {
      lcd.print(suhu, 1);
    }

    lcd.print("C H:");

    if (isnan(hum)) {
      lcd.print("--");
    } else {
      lcd.print(hum, 0);
    }

    lcd.print("%   ");
  }

  lcd.setCursor(0, 1);

  if (faultLatched) {

    lcd.print("FAULT HEATER OFF");

  } else {

    lcd.print("Htr:");
    lcd.print(statusHeater ? "ON " : "OFF");

    lcd.print(" SP:");
    lcd.print(setpointSuhu, 1);

    lcd.print(" ");
  }
}

// =====================================================
// 24. SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  // Kondisi awal relay OFF.
  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_RELAY2, OUTPUT);

  digitalWrite(PIN_RELAY, RELAY_OFF);
  digitalWrite(PIN_RELAY2, RELAY_OFF);

  // L298N: inisialisasi arah dan PWM (Arduino-ESP32 Core 3.x).
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENA, OUTPUT);

  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_ENA, LOW);

  pwmReady = ledcAttach(PIN_ENA, PWM_FREQ, PWM_RES);

  if (pwmReady) {
    ledcWrite(PIN_ENA, 0);
    Serial.println("PWM exhaust berhasil diinisialisasi.");
  } else {
    Serial.println("ERROR: PWM exhaust gagal diinisialisasi.");
  }

  // Sensor.
  dht.begin();

  // LCD.
  Wire.begin(PIN_SDA_LCD, PIN_SCL_LCD);

  lcd.init();
  lcd.backlight();

  lcd.setCursor(0, 0);
  lcd.print("Inkubator ESP32");

  lcd.setCursor(0, 1);
  lcd.print("Memulai PID...");

  delay(500);

  // Pembacaan sensor awal.
  bacaSensor();

  if (!maxValid || suhuMax >= BATAS_OVERHEAT) {
    statusAlarm = true;
    matikanHeater();
  }

  if (maxValid) {

    previousTemperature = suhuMax;

  } else {

    Serial.println(
      "MAX6675 belum valid saat startup."
    );
  }

  unsigned long now = millis();

  lastSensorRead = now;

  // PID dihitung pada kesempatan pertama.
  lastPIDCalculation = now - INTERVAL_PID;

  // Jendela pertama dimulai segera.
  windowStart = now - PID_WINDOW_MS;

  lastRelayChange = now;

  // Wi-Fi.
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("Menghubungkan Wi-Fi");

  unsigned long mulaiWiFi = millis();

  while (
    WiFi.status() != WL_CONNECTED &&
    millis() - mulaiWiFi < 15000
  ) {

    delay(300);
    Serial.print(".");
  }

  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {

    Serial.print("Terhubung. IP: ");
    Serial.println(WiFi.localIP());

  } else {

    Serial.println(
      "Wi-Fi belum terhubung. Kendali lokal tetap berjalan."
    );
  }

  // Firebase.
  firebaseConfig.database_url = FIREBASE_HOST;

  firebaseConfig.signer.tokens.legacy_token =
    FIREBASE_AUTH;

  Firebase.begin(
    &firebaseConfig,
    &firebaseAuth
  );

  Firebase.reconnectWiFi(true);

  if (
    WiFi.status() == WL_CONNECTED &&
    Firebase.ready()
  ) {

    heartbeatCounter = 1;

    Firebase.setInt(
      firebaseData,
      "/inkubator/heartbeat",
      heartbeatCounter
    );
  }

  lcd.clear();

  Serial.println();
  Serial.println("================================");
  Serial.println("SISTEM PID INKUBATOR TELUR");
  Serial.println("ESP32 CORE 3.x");
  Serial.println("MAX6675 = FEEDBACK PID");
  Serial.println("DHT11 = MONITORING");
  Serial.println("RELAY ACTIVE LOW");
  Serial.println("================================");
}

// =====================================================
// 25. LOOP UTAMA
// =====================================================

void loop() {

  unsigned long now = millis();

  // A. BACA SENSOR.
  if (now - lastSensorRead >= INTERVAL_SENSOR) {

    lastSensorRead = now;

    bacaSensor();

    if (
      maxGagalBerturut >= MAX_GAGAL_MAKS &&
      !faultLatched
    ) {

      aktifkanFault("MAX6675 SENSOR ERROR");
    }

    if (dhtGagalBerturut >= DHT_GAGAL_MAKS) {

      Serial.println(
        "Peringatan: DHT11 gagal membaca."
      );
    }

    Serial.printf(
      "DHT11: %.1f C | Hum: %.1f %% | MAX6675: %.1f C\n",
      suhuDHT,
      humDHT,
      suhuMax
    );
  }

  // B. HITUNG PID.
  hitungPID();

  // C. KENDALI HEATER.
  kontrolHeaterPID();

  // D. KENDALI EXHAUST.
  kontrolExhaust();

  // E. LCD.
  static unsigned long lastLCDUpdate = 0;

  if (now - lastLCDUpdate >= 1000) {

    lastLCDUpdate = now;

    tampilkanLCD(
      suhuDHT,
      humDHT,
      statusAlarm
    );
  }

  // F. FIREBASE.
  if (now - lastFirebaseSync >= INTERVAL_FIREBASE) {

    lastFirebaseSync = now;

    if (
      WiFi.status() == WL_CONNECTED &&
      Firebase.ready()
    ) {

      sinkronFirebase();

    } else {

      Serial.println(
        "Firebase/Wi-Fi belum siap."
      );
    }
  }

  // G. SERIAL MONITOR.
  static unsigned long lastSerialPrint = 0;

  if (now - lastSerialPrint >= 3000) {

    lastSerialPrint = now;

    Serial.println("----------------------------");

    Serial.print("Setpoint: ");
    Serial.print(setpointSuhu);
    Serial.println(" C");

    Serial.print("Suhu MAX6675: ");
    Serial.print(suhuMax);
    Serial.println(" C");

    Serial.print("Output PID: ");
    Serial.print(pidOutput);
    Serial.println("%");

    Serial.print("Heater CH1: ");
    Serial.println(statusHeater ? "ON" : "OFF");

    Serial.print("Kipas 12V CH2: ");
    Serial.println(statusHeater ? "ON" : "OFF");

    Serial.print("Exhaust 5V: ");
    Serial.print(speedKipasAktual);
    Serial.println("%");

    Serial.print("Alarm: ");
    Serial.println(statusAlarm ? "YA" : "TIDAK");

    Serial.print("Fault: ");
    Serial.println(faultLatched ? "YA" : "TIDAK");

    Serial.println("----------------------------");
  }
}
