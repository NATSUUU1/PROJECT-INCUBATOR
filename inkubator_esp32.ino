/*
  =====================================================================
  SISTEM KENDALI SUHU INKUBATOR TELUR - ESP32 (sesuai wiring REV. 5)
  =====================================================================
  Komponen:
    - DHT11             -> GPIO 4            (loop kendali utama)
    - MAX6675 (K-Type)  -> SCK 18, CS 5, SO 19   (ikut kendali, bukan cuma failsafe)
    - LCD I2C 16x2      -> SDA 21, SCL 22
    - Relay CH1 Heater  -> GPIO 26
    - Relay CH2 Kipas DC 12V -> GPIO 25 (ikut status heater: ON/OFF bareng)
    - Buzzer/LED        -> GPIO 27
    - L298N (kipas DC 5V)-> ENA 32 (PWM), IN1 33, IN2 14

  Library yang perlu diinstal lewat Library Manager:
    - DHT sensor library (Adafruit)
    - Adafruit Unified Sensor
    - MAX6675 library (by Adafruit)
    - LiquidCrystal I2C (by Frank de Brabander / Marco Schwartz)
    - Firebase ESP32 Client (by Mobizt)

  Firebase: pakai Database Secret (legacy token).
  =====================================================================
*/

#include <WiFi.h>
#include <DHT.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <max6675.h>
#include <FirebaseESP32.h>

// ------------------- KONFIGURASI WIFI -------------------
#define WIFI_SSID     "Cah Ndeso"
#define WIFI_PASSWORD "putuneeyangsuro131"

// ------------------- KONFIGURASI FIREBASE -------------------
#define FIREBASE_HOST "project-incubator-e66a2-default-rtdb.firebaseio.com"
#define FIREBASE_AUTH "oLOMh7rY9SjMC03w7gmjrcBf7dHxUPs5faTkVd40"

FirebaseData   firebaseData;
FirebaseConfig firebaseConfig;
FirebaseAuth   firebaseAuth;

// ------------------- PIN -------------------
#define PIN_DHT       4
#define PIN_MAX_SCK   18
#define PIN_MAX_CS    5
#define PIN_MAX_SO    19
#define PIN_RELAY     26   // Relay CH1 - Heater
#define PIN_BUZZER    27
#define PIN_ENA       32   // PWM kecepatan kipas DC 5V
#define PIN_IN1       33   // L298N IN1
#define PIN_IN2       14   // L298N IN2
#define PIN_SDA_LCD   21   // I2C LCD - SDA
#define PIN_SCL_LCD   22   // I2C LCD - SCL
#define PIN_RELAY2    25   // Relay CH2 - kipas DC 12V ON/OFF (ikut status heater)

// ------------------- TIPE MODUL RELAY -------------------
// Banyak modul relay 5V umum bertipe ACTIVE-LOW (LOW = relay ON/nyambung).
const bool RELAY_ACTIVE_LOW = true;
const int  RELAY_ON  = RELAY_ACTIVE_LOW ? LOW  : HIGH;
const int  RELAY_OFF = RELAY_ACTIVE_LOW ? HIGH : LOW;

// ------------------- OBJEK SENSOR / LCD -------------------
DHT dht(PIN_DHT, DHT11);
MAX6675 thermocouple(PIN_MAX_SCK, PIN_MAX_CS, PIN_MAX_SO);
LiquidCrystal_I2C lcd(0x27, 16, 2);   // ganti ke 0x3F jika layar blank

// ------------------- PARAMETER KENDALI -------------------
const float HISTERESIS   = 0.5;   // agar heater tidak kedip-kedip
const float MARGIN_ALARM = 3.0;   // jarak ekstra di atas setpoint untuk ALARM beneran (bukan cuma OFF normal)

float setpointSuhu   = 37.5;  // default, ditimpa nilai dari Firebase
int   speedKipasWeb  = 60;    // default persen (0-100), ditimpa nilai dari Firebase
const int SPEED_MIN_PERCENT = 30;   // kipas DC 5V tidak pernah benar-benar berhenti

bool statusHeater = false;
bool statusAlarm  = false;
int  dhtGagalBerturut = 0;
const int DHT_GAGAL_MAKS = 5;
float gSuhuDHT = 0, gHumDHT = 0, gSuhuMax = 0;

int heartbeatCounter = 0;

unsigned long lastSensorRead   = 0;
unsigned long lastFirebaseSync = 0;
const unsigned long INTERVAL_SENSOR   = 2000;
const unsigned long INTERVAL_FIREBASE = 3000;

const int PWM_FREQ = 1000;
const int PWM_RES  = 8;

void tampilkanLCD(float suhu, float hum, bool alarm);

void setup() {
  Serial.begin(115200);

  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_RELAY2, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  digitalWrite(PIN_RELAY, RELAY_OFF);
  digitalWrite(PIN_RELAY2, RELAY_OFF);
  digitalWrite(PIN_BUZZER, LOW);

  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);

  ledcAttach(PIN_ENA, PWM_FREQ, PWM_RES);

  dht.begin();

  Wire.begin(PIN_SDA_LCD, PIN_SCL_LCD);
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("Inkubator ESP32");
  lcd.setCursor(0, 1);
  lcd.print("Menghubungkan...");

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Menghubungkan ke WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Terhubung, IP: ");
  Serial.println(WiFi.localIP());

  firebaseConfig.database_url = FIREBASE_HOST;
  firebaseConfig.signer.tokens.legacy_token = FIREBASE_AUTH;
  Firebase.begin(&firebaseConfig, &firebaseAuth);
  Firebase.reconnectWiFi(true);

  if (Firebase.ready()) {
    heartbeatCounter = 1;
    Firebase.setInt(firebaseData, "/inkubator/heartbeat", heartbeatCounter);
  }

  lcd.clear();
}

void loop() {
  unsigned long now = millis();

  // =========================================================
  // 1) BACA SENSOR + LOGIKA KENDALI
  // =========================================================
  if (now - lastSensorRead >= INTERVAL_SENSOR) {
    lastSensorRead = now;

    float suhuDHT = dht.readTemperature();
    float humDHT  = dht.readHumidity();
    float suhuMax = thermocouple.readCelsius();

    bool dhtValid  = !isnan(suhuDHT);
    bool maxValid  = !isnan(suhuMax);

    if (dhtValid) dhtGagalBerturut = 0; else dhtGagalBerturut++;
    bool keduaSensorGagal = (!dhtValid && !maxValid);

    bool dhtMelebihi = dhtValid && (suhuDHT >= (setpointSuhu + HISTERESIS));
    bool maxMelebihi = maxValid && (suhuMax >= (setpointSuhu + HISTERESIS));

    bool dhtAlarm = dhtValid && (suhuDHT >= (setpointSuhu + MARGIN_ALARM));
    bool maxAlarm = maxValid && (suhuMax >= (setpointSuhu + MARGIN_ALARM));

    bool dhtDingin = dhtValid && (suhuDHT < (setpointSuhu - HISTERESIS));
    bool maxDingin = maxValid && (suhuMax < (setpointSuhu - HISTERESIS));

    if (dhtAlarm || maxAlarm) {
      digitalWrite(PIN_RELAY, RELAY_OFF);
      statusHeater = false;
      statusAlarm  = true;
      ledcWrite(PIN_ENA, 255);
      digitalWrite(PIN_BUZZER, HIGH);
    }
    else if (dhtMelebihi || maxMelebihi) {
      digitalWrite(PIN_RELAY, RELAY_OFF);
      statusHeater = false;
      statusAlarm  = false;
      digitalWrite(PIN_BUZZER, LOW);

      int speedPakai = max(speedKipasWeb, SPEED_MIN_PERCENT);
      ledcWrite(PIN_ENA, map(speedPakai, 0, 100, 0, 255));
    }
    else if (dhtDingin && maxDingin) {
      digitalWrite(PIN_RELAY, RELAY_ON);
      statusHeater = true;
      statusAlarm  = false;
      digitalWrite(PIN_BUZZER, LOW);

      int speedPakai = max(speedKipasWeb, SPEED_MIN_PERCENT);
      ledcWrite(PIN_ENA, map(speedPakai, 0, 100, 0, 255));
    }
    else if (keduaSensorGagal && dhtGagalBerturut >= DHT_GAGAL_MAKS) {
      digitalWrite(PIN_RELAY, RELAY_OFF);
      statusHeater = false;
      Serial.println("!! Kedua sensor gagal berkali-kali -> heater dipaksa OFF demi keamanan !!");
    }
    else {
      statusAlarm = false;
      digitalWrite(PIN_BUZZER, LOW);
      int speedPakai = max(speedKipasWeb, SPEED_MIN_PERCENT);
      ledcWrite(PIN_ENA, statusHeater ? map(speedPakai, 0, 100, 0, 255) : 255);
    }

    // ---- Relay CH2 (kipas DC 12V) mengikuti status heater ----
    digitalWrite(PIN_RELAY2, statusHeater ? RELAY_ON : RELAY_OFF);

    tampilkanLCD(suhuDHT, humDHT, statusAlarm);

    Serial.printf("DHT11: %.1fC%s | MAX6675: %.1fC%s | Setpoint: %.1fC | Heater: %s | Kipas12V(CH2): %s | Alarm: %s\n",
                  suhuDHT, dhtValid ? "" : "(NaN)",
                  suhuMax, maxValid ? "" : "(NaN)",
                  setpointSuhu,
                  statusHeater ? "ON" : "OFF",
                  statusHeater ? "ON" : "OFF",
                  statusAlarm ? "YA" : "tidak");

    gSuhuDHT = suhuDHT;
    gHumDHT  = humDHT;
    gSuhuMax = suhuMax;
  }

  // =========================================================
  // 2) SINKRON FIREBASE
  // =========================================================
  if (now - lastFirebaseSync >= INTERVAL_FIREBASE) {
    lastFirebaseSync = now;

    if (WiFi.status() == WL_CONNECTED && Firebase.ready()) {
      if (Firebase.getFloat(firebaseData, "/inkubator/setpoint_suhu")) {
        setpointSuhu = firebaseData.floatData();
      }
      if (Firebase.getInt(firebaseData, "/inkubator/speed_kipas")) {
        speedKipasWeb = firebaseData.intData();
      }

      if (!isnan(gSuhuDHT)) {
        Firebase.setFloat(firebaseData, "/inkubator/suhu_dht", gSuhuDHT);
      }
      if (!isnan(gHumDHT)) {
        Firebase.setFloat(firebaseData, "/inkubator/kelembapan", gHumDHT);
      }
      if (!isnan(gSuhuMax)) {
        Firebase.setFloat(firebaseData, "/inkubator/suhu_thermocouple", gSuhuMax);
      }
      Firebase.setBool(firebaseData, "/inkubator/status_heater", statusHeater);
      Firebase.setBool(firebaseData, "/inkubator/alarm", statusAlarm);

      heartbeatCounter = (heartbeatCounter + 1) % 1000000;
      Firebase.setInt(firebaseData, "/inkubator/heartbeat", heartbeatCounter);
    } else {
      Serial.println("Firebase/WiFi belum siap (cek koneksi/token).");
    }
  }
}

// ------------------- FUNGSI TAMPIL LCD -------------------
void tampilkanLCD(float suhu, float hum, bool alarm) {
  lcd.setCursor(0, 0);
  if (alarm) {
    lcd.print("!! OVERHEAT !!  ");
  } else {
    lcd.print("T:");
    lcd.print(isnan(suhu) ? 0 : suhu, 1);
    lcd.print("C H:");
    lcd.print(isnan(hum) ? 0 : hum, 0);
    lcd.print("%   ");
  }

  lcd.setCursor(0, 1);
  lcd.print("Htr:");
  lcd.print(statusHeater ? "ON " : "OFF");
  lcd.print(" SP:");
  lcd.print(setpointSuhu, 1);
  lcd.print(" ");
}
