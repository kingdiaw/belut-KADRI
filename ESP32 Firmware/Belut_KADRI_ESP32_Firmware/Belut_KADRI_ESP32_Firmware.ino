#include "Arduino.h"
#include "PCF8575.h"
#include <LiquidCrystal_I2C.h>  // by Frank de Brabander ver 1.1.2
#include <WiFi.h>
#include <time.h>
#include <sys/time.h>
#include <WebServer.h>
#include <Preferences.h>
#include <PubSubClient.h>  // by Nick O'Leary ver 2.8
#include <ModbusMaster.h>  //by Doc Walker

// --- Modbus RTU Hardware Pin Configuration ---
#define MAX485_DE_RE 4
#define RX_PIN 16
#define TX_PIN 17

// --- S-pH-01 Modbus Settings ---
#define BAUD_RATE 9600
#define TEMP_REGISTER 0x0000  // INT16, divide by 100
#define PH_REGISTER 0x0001    // UINT16, divide by 100
#define SLAVE_ID_1 12
#define SLAVE_ID_2 13

ModbusMaster node12;
ModbusMaster node13;

// Julat pH sasaran & tempoh buang air
const float PH_MIN_OK = 6.6;
const float PH_MAX_OK = 7.5;
const float PH_DRY_MIN = 8.0;                       // Bacaan sensor kering (bawah)
const float PH_DRY_MAX = 8.9;                       // Bacaan sensor kering (atas)
const unsigned long T_REPLACE_WATER_SEC = 10 * 60;  // 10 minit (600 saat)
const unsigned long T_PIPE_DRAIN_SEC = 30;          // 30 saat untuk kosongkan paip

// ==========================================
// RUANGAN DEFINE MASA DEFAULT (Format 24-jam)
// Nilai ini digunakan jika tiada tetapan disimpan lagi
// ==========================================
#define DEFAULT_POOL_ID "P01"  // Boleh ubah dari "P01" hingga "P16"
#define DEFAULT_TASK1_HOUR 8   // Jam 8:00 AM
#define DEFAULT_TASK1_MIN 0

#define DEFAULT_TASK2_HOUR 16  // Jam 4:00 PM (16:00)
#define DEFAULT_TASK2_MIN 0
// ==========================================

LiquidCrystal_I2C lcd(0x27, 20, 4);

// Objek Web Server (port 80) & Preferences (simpan kekal)
WebServer server(80);
Preferences prefs;
WiFiClient espClient;
PubSubClient mqttClient(espClient);

// Set i2c address of the PCF8575
PCF8575 pcf1(0x20);
PCF8575 pcf2(0x21);
PCF8575 pcf3(0x22);

const int T_OPEN = 10 * 1000;
const int T_CLOSE = 10 * 1000;
const byte T_WATER_RELEASE = 1;  // 1 minute
const byte T_CLEAN_SENSOR = 1;   // 2 minute
const byte NUM_RELAYS = 20;
const int PIN[16] = { P0, P1, P2, P3, P4, P5, P6, P7, P8, P9, P10, P11, P12, P13, P14, P15 };
char inputBuffer[32];
size_t bufferIndex = 0;

const uint8_t RELAY_ON = HIGH;  // Change to HIGH for Active High
const uint8_t RELAY_OFF = LOW;  // Change to LOW for Active High

// Struktur pemetaan setiap injap MBV (PCF mana, pin buka, pin tutup)
struct ValveMap {
	PCF8575 *pcf;
	byte openPin;
	byte closePin;
};

// Jadual pemetaan untuk MBV 1 hingga 20
const ValveMap MBV_MAP[20] = {
	{ &pcf1, 8, 9 },    // MBV 1
	{ &pcf1, 10, 11 },  // MBV 2
	{ &pcf1, 12, 13 },  // MBV 3
	{ &pcf1, 14, 15 },  // MBV 4
	{ &pcf1, 7, 6 },    // MBV 5
	{ &pcf1, 5, 4 },    // MBV 6
	{ &pcf1, 3, 2 },    // MBV 7
	{ &pcf1, 1, 0 },    // MBV 8
	{ &pcf2, 8, 9 },    // MBV 9
	{ &pcf2, 10, 11 },  // MBV 10
	{ &pcf2, 12, 13 },  // MBV 11
	{ &pcf2, 14, 15 },  // MBV 12
	{ &pcf3, 8, 9 },    // MBV 13
	{ &pcf3, 10, 11 },  // MBV 14
	{ &pcf3, 12, 13 },  // MBV 15
	{ &pcf3, 14, 15 },  // MBV 16
	{ &pcf2, 7, 6 },    // MBV 17
	{ &pcf2, 5, 4 },    // MBV 18
	{ &pcf2, 3, 2 },    // MBV 19
	{ &pcf2, 1, 0 }     // MBV 20
};

// Tetapan NTP (Malaysia UTC+8) dengan 3 pelayan sandaran
const char *NTP_SERVER_1 = "my.pool.ntp.org";  // Pool khas Malaysia
const char *NTP_SERVER_2 = "mst.sirim.my";     // Waktu Piawai Malaysia (SIRIM)
const char *NTP_SERVER_3 = "time.google.com";  // Sandaran global (laju & stabil)
const long GMT_OFFSET_SEC = 8 * 3600;          // 8 jam x 3600 saat
const int DAYLIGHT_OFFSET_SEC = 0;

// Tetapan WiFi & MQTT
const char *WIFI_SSID = "CPE-5D95";
const char *WIFI_PASS = "1234567890";
// const char *WIFI_SSID = "ITDC-TP1";
// const char *WIFI_PASS = "123456789";
const char *MQTT_BROKER = "broker.hivemq.com";
const int MQTT_PORT = 1883;

// Tetapan MQTT Alive (Heartbeat) setiap 15 minit
const unsigned long ALIVE_INTERVAL = 15UL * 60UL * 1000UL;  // 15 minit dalam milisaat
unsigned long lastAliveTime = 0;

// Topik MQTT untuk status hidup sistem (ubah jika perlu)
const char *TOPIC_SYS_ALIVE = "eelfarm/K01/sys/alive";

// Pemboleh ubah status WiFi & NTP
bool ntpSynced = false;
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 15000;  // Had masa tunggu WiFi di setup() (15 saat)

// Pemboleh ubah aktif & Mod Testing/Commissioning
bool testMode = true;                 // true = Testing (1 kolam), false = Normal (P01-P14)
String testPoolId = DEFAULT_POOL_ID;  // Kolam pilihan untuk mod testing
String poolId = DEFAULT_POOL_ID;      // Kolam aktif semasa penghantaran MQTT

// Fungsi untuk membina topik secara dinamik berdasarkan poolId
String getTopicPH() {
	return "eelfarm/K01/" + poolId + "/ph/value";
}

String getTopicTemp() {
	return "eelfarm/K01/" + poolId + "/temperature/value";
}

// Fungsi bantuan ringkas untuk paparan LCD 4 baris (20x4)
void showLcd(const char *line1, const char *line2 = "", const char *line3 = "", const char *line4 = "") {
	lcd.clear();
	lcd.setCursor(0, 0);
	lcd.print(line1);
	if (line2[0] != '\0') {
		lcd.setCursor(0, 1);
		lcd.print(line2);
	}
	if (line3[0] != '\0') {
		lcd.setCursor(0, 2);
		lcd.print(line3);
	}
	if (line4[0] != '\0') {
		lcd.setCursor(0, 3);
		lcd.print(line4);
	}
}

// Updated countdown: runs exactly totalSeconds (no extra 1-second delay)
void countdownLcd(byte row, const char *label, unsigned long totalSeconds) {
	char buf[21];
	for (long s = totalSeconds; s > 0; s--) {
		int mins = s / 60;
		int secs = s % 60;
		snprintf(buf, sizeof(buf), "%-11s %02d:%02d   ", label, mins, secs);
		lcd.setCursor(0, row);
		lcd.print(buf);
		delay(1000);
	}
	// Show 00:00 at the end without extra delay
	snprintf(buf, sizeof(buf), "%-11s 00:00   ", label);
	lcd.setCursor(0, row);
	lcd.print(buf);
}

// Pemboleh ubah pemasa non-blocking
unsigned long lastLcdUpdate = 0;
unsigned long lastClockUpdate = 0;
unsigned long lastReconnectAttempt = 0;
const unsigned long LCD_INTERVAL = 500;          // Animasi WiFi setiap 500ms
const unsigned long CLOCK_INTERVAL = 1000;       // Kemas kini jam LCD setiap 1 saat
const unsigned long RECONNECT_INTERVAL = 10000;  // Cuba sambung semula setiap 10 saat

// Pemboleh ubah status
int dotCount = 0;
bool wasConnected = false;
unsigned long connectStartTime = 0;

// Pemboleh ubah jadual aktif (boleh diubah melalui Web Server)
int task1Hour = DEFAULT_TASK1_HOUR;
int task1Min = DEFAULT_TASK1_MIN;
int task2Hour = DEFAULT_TASK2_HOUR;
int task2Min = DEFAULT_TASK2_MIN;

// Pemboleh ubah penjejak jadual (simpan hari ke-berapa dalam setahun: 0-365)
int lastTask1Day = -1;
int lastTask2Day = -1;

// Array global untuk menyimpan status terkini kesemua 20 MBV (0 = Close, 1 = Open)
byte mbvStates[20] = { 0 };

void setup() {
	Serial.begin(115200);
	pinMode(12, OUTPUT);  //Buzzer

	// Muat turun tetapan waktu Task 1, Task 2, Mod & Pool ID dari memori kekal
	loadSchedulePrefs();

	// Initialize LCD
	lcd.init();
	lcd.init();
	lcd.backlight();

	// Set pin P0-P15 to OUTPUT mode
	for (byte i = 0; i <= 15; i++) { pcf1.pinMode(PIN[i], OUTPUT); }
	for (byte i = 0; i <= 15; i++) { pcf2.pinMode(PIN[i], OUTPUT); }
	for (byte i = 0; i <= 15; i++) { pcf3.pinMode(PIN[i], OUTPUT); }

	if (!pcf1.begin()) Serial.println("PCF1 not found");
	if (!pcf2.begin()) Serial.println("PCF2 not found");
	if (!pcf3.begin()) Serial.println("PCF3 not found");
	for (byte i = 0; i <= 15; i++) pcf1.digitalWrite(PIN[i], RELAY_OFF);
	for (byte i = 0; i <= 15; i++) pcf2.digitalWrite(PIN[i], RELAY_OFF);
	for (byte i = 0; i <= 15; i++) pcf3.digitalWrite(PIN[i], RELAY_OFF);
	
	//init mbv state 
	active_sys_auto();

	//init sensor protocol
	initModbus();

	beep(1);

	Serial.println(F("Ready. Commands: MBV | MANUAL | AUTO | <1..20>,<0|1>"));
	Serial.println(F("Ready. Send <relay>,<state> (e.g., 1,1 or 1,0)"));

	// Sambungan ke WiFi
	showLcd("ESP32 WiFi Init", "SSID: CPE-5D95");

	WiFi.mode(WIFI_STA);
	WiFi.setAutoReconnect(true);
	WiFi.begin(WIFI_SSID, WIFI_PASS);

	connectStartTime = millis();

	// 1) Cuba sambung WiFi sehingga berjaya ATAU tamat tempoh 15 saat
	while (!handleWiFiAndLCD()) {
		if (millis() - connectStartTime >= WIFI_CONNECT_TIMEOUT_MS) {
			Serial.println("WiFi timeout! Sistem diteruskan dalam mod STANDALONE.");
			showLcd("WiFi Timeout!       ", "Standalone Mode ON  ", "Serial & MBV Ready  ");
			delay(2000);
			break;
		}
		yield();  // Elak Watchdog Timer (WDT) reset pada ESP32
	}

	// 2) Segerak masa NTP hanya jika WiFi berjaya disambung
	if (WiFi.status() == WL_CONNECTED) {
		syncNTPAndLCD();
	}

	// 3) Tetapan pelayan MQTT
	mqttClient.setServer(MQTT_BROKER, MQTT_PORT);

	// 4) Mulakan Web Server
	setupWebServer();
	beep(2);
}

void loop() {
	// Uruskan permintaan dari pelayar web telefon secara non-blocking
	server.handleClient();

	bool isConnected = handleWiFiAndLCD();

	// Semak jadual masa & kemas kini paparan jam setiap 1 saat
	unsigned long currentMillis = millis();
	if (currentMillis - lastClockUpdate >= CLOCK_INTERVAL) {
		lastClockUpdate = currentMillis;
		checkScheduleAndUpdateClock(isConnected);
	}

	// Hantar isyarat sys_alive ke MQTT setiap 15 minit
	if (isConnected && (currentMillis - lastAliveTime >= ALIVE_INTERVAL)) {
		lastAliveTime = currentMillis;
		sys_alive();
	}

	readSerialInput();
}

// ==========================================
// FUNGSI UTAMA: BACA SENSOR & PUBLISH MQTT
// ==========================================
void readAndPublishSensors(const char *taskLabel) {
	Serial.printf(">>> [%s] Membaca & menstabilkan sensor...\n", taskLabel);

	// 1. Baca sensor (ambil nombor kolam dari taskLabel, cth: "P01" -> 1)
	byte tankNum = (byte)atoi(taskLabel + 1);
	float phVal = 0.0, tempVal = 0.0;
	read_ph(tankNum, &phVal, &tempVal);

	Serial.printf("Bacaan -> pH: %.2f | Suhu: %.2f C\n", phVal, tempVal);

	// 2. Semak jika WiFi bersambung sebelum cuba sambung ke MQTT
	if (WiFi.status() != WL_CONNECTED) {
		Serial.println("WiFi tidak bersambung. Batal penghantaran MQTT.");
		lcd.setCursor(0, 1);
		lcd.print("WiFi Down! No MQTT  ");
		delay(1500);
		return;
	}

	// Bina Client ID unik berdasarkan alamat MAC/Chip ID ESP32
	uint64_t chipId = ESP.getEfuseMac();
	String clientId = "ESP32-EelFarm-" + String((uint32_t)(chipId >> 32), HEX) + String((uint32_t)chipId, HEX);

	lcd.setCursor(0, 3);
	lcd.print("Connecting MQTT...  ");
	Serial.print("Menyambung ke MQTT broker sebagai: ");
	Serial.println(clientId);

	if (mqttClient.connect(clientId.c_str())) {
		Serial.println("MQTT berjaya disambungkan!");

		// 3. Bina payload JSON dalam format {"val":6.7}
		char phPayload[32];
		char tempPayload[32];
		snprintf(phPayload, sizeof(phPayload), "{\"val\":%.1f}", phVal);
		snprintf(tempPayload, sizeof(tempPayload), "{\"val\":%.1f}", tempVal);

		// Publish pH & Temperature
		String TOPIC_PH = getTopicPH();
		String TOPIC_TEMP = getTopicTemp();
		bool okPh = mqttClient.publish(TOPIC_PH.c_str(), phPayload);
		bool okTemp = mqttClient.publish(TOPIC_TEMP.c_str(), tempPayload);

		Serial.printf("Publish %s -> %s (%s)\n", TOPIC_PH.c_str(), phPayload, okPh ? "OK" : "GAGAL");
		Serial.printf("Publish %s -> %s (%s)\n", TOPIC_TEMP.c_str(), tempPayload, okTemp ? "OK" : "GAGAL");

		// Pastikan paket TCP benar-benar keluar sebelum disconnect
		mqttClient.loop();
		delay(500);

		// Putuskan sambungan MQTT secara bersih
		mqttClient.disconnect();
		Serial.println("MQTT diputuskan secara bersih.");

		// Papar ringkasan seketika pada LCD
		char lcdBuf[21];
		snprintf(lcdBuf, sizeof(lcdBuf), "pH:%.1f  T:%.1fC      ", phVal, tempVal);
		showLcd("MQTT Published OK!  ", lcdBuf);
		delay(2000);
	} else {
		Serial.printf("Gagal sambung MQTT, rc=%d\n", mqttClient.state());
		lcd.setCursor(0, 3);
		lcd.print("MQTT Connect Failed ");
		delay(2000);
	}

	// 3. Jalankan semakan & buang air jika pH di luar julat (6.8 - 7.2)
	replace_water(tankNum, phVal);
}

// ==========================================
// FUNGSI SIMPAN / MUAT TETAPAN (Preferences)
// ==========================================
void loadSchedulePrefs() {
	prefs.begin("schedule", true);  // Mod baca sahaja
	testMode = prefs.getBool("testMode", true);
	testPoolId = prefs.getString("poolId", DEFAULT_POOL_ID);
	poolId = testPoolId;
	task1Hour = prefs.getInt("t1h", DEFAULT_TASK1_HOUR);
	task1Min = prefs.getInt("t1m", DEFAULT_TASK1_MIN);
	task2Hour = prefs.getInt("t2h", DEFAULT_TASK2_HOUR);
	task2Min = prefs.getInt("t2m", DEFAULT_TASK2_MIN);
	prefs.end();

	Serial.printf("Jadual dimuatkan -> Mod: %s | Pool: %s | Task 1: %02d:%02d | Task 2: %02d:%02d\n",
	              testMode ? "TESTING" : "NORMAL", testPoolId.c_str(),
	              task1Hour, task1Min, task2Hour, task2Min);
}

void saveSchedulePrefs() {
	prefs.begin("schedule", false);  // Mod tulis
	prefs.putBool("testMode", testMode);
	prefs.putString("poolId", testPoolId);
	prefs.putInt("t1h", task1Hour);
	prefs.putInt("t1m", task1Min);
	prefs.putInt("t2h", task2Hour);
	prefs.putInt("t2m", task2Min);
	prefs.end();
}

// ==========================================
// FUNGSI WEB SERVER (Antara Muka Telefon)
// ==========================================
void setupWebServer() {
	server.on("/", HTTP_GET, handleRoot);
	server.on("/save", HTTP_POST, handleSave);
	server.on("/test-now", HTTP_POST, handleTestNow);
	server.on("/set-time", HTTP_POST, handleSetTime);  // <--- TAMBAH BARIS INI
	server.begin();
	Serial.print("Web Server aktif! Buka alamat ini di telefon: http://");
	Serial.println(WiFi.localIP());
}

void handleSetTime() {
	if (server.hasArg("dt")) {
		String dt = server.arg("dt");  // Format: YYYY-MM-DDTHH:MM
		if (dt.length() >= 16) {
			struct tm t = {0};
			t.tm_year = dt.substring(0, 4).toInt() - 1900;
			t.tm_mon  = dt.substring(5, 7).toInt() - 1;
			t.tm_mday = dt.substring(8, 10).toInt();
			t.tm_hour = dt.substring(11, 13).toInt();
			t.tm_min  = dt.substring(14, 16).toInt();
			t.tm_sec  = 0;

			time_t epoch = mktime(&t);
			struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
			settimeofday(&tv, NULL);

			ntpSynced = true;  // Tandakan masa sudah diset
			lastTask1Day = -1; // Reset supaya jadual tetap boleh jalan hari ini
			lastTask2Day = -1;

			Serial.printf("Masa manual dikemas kini: %s\n", dt.c_str());

			String resp = "<!DOCTYPE html><html lang='ms'><head><meta charset='UTF-8'>";
			resp += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
			resp += "<meta http-equiv='refresh' content='2;url=/'>";
			resp += "<style>body{font-family:Arial;text-align:center;padding:40px;background:#f4f6f9;}</style></head>";
			resp += "<body><h2 style='color:#d97706;'>Masa Berjaya Dikemas Kini!</h2>";
			resp += "<p>Masa baharu: <b>" + dt + "</b></p>";
			resp += "<p>Kembali ke halaman utama...</p></body></html>";
			server.send(200, "text/html", resp);
			return;
		}
	}
	server.send(400, "text/plain", "Format tarikh/masa tidak sah.");
}


void handleRoot() {
	char currentTimeStr[25] = "Belum disegerak";
	struct tm timeinfo;
	if (getLocalTime(&timeinfo, 10)) {
		strftime(currentTimeStr, sizeof(currentTimeStr), "%d/%m/%Y %H:%M:%S", &timeinfo);
	}

	char t1Val[6], t2Val[6];
	snprintf(t1Val, sizeof(t1Val), "%02d:%02d", task1Hour, task1Min);
	snprintf(t2Val, sizeof(t2Val), "%02d:%02d", task2Hour, task2Min);

String html = "<!DOCTYPE html><html lang='ms'><head>";
	html += "<meta charset='UTF-8'>";
	html += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
	html += "<title>Jadual & Testing ESP32</title>";
	html += "<style>";
	html += "body{font-family:Arial,sans-serif;background:#f4f6f9;margin:0;padding:20px;display:flex;justify-content:center;}";
	html += ".card{background:#fff;padding:24px;border-radius:12px;box-shadow:0 4px 12px rgba(0,0,0,0.1);max-width:360px;width:100%;}";
	html += "h2{margin-top:0;color:#2c3e50;text-align:center;}";
	html += ".time-box{background:#eef4ff;padding:10px;border-radius:8px;text-align:center;color:#1a56db;font-weight:bold;margin-bottom:16px;}";
	html += "label{display:block;font-weight:bold;margin:12px 0 6px;color:#333;}";
	html += "input[type='time'],input[type='datetime-local'],select{width:100%;padding:12px;font-size:16px;border:1px solid #ccc;border-radius:8px;box-sizing:border-box;background:#fff;}";
	html += "button{width:100%;padding:14px;margin-top:18px;background:#1a56db;color:#fff;border:none;border-radius:8px;font-size:16px;font-weight:bold;cursor:pointer;}";
	html += "button:hover{background:#1644b0;}";
	html += ".btn-test{background:#0d9488;margin-top:10px;}";
	html += ".btn-test:hover{background:#0f766e;}";
	html += ".btn-time{background:#d97706;margin-top:10px;}";
	html += ".btn-time:hover{background:#b45309;}";
	html += "hr{margin:20px 0;border:none;border-top:1px solid #ddd;}";
	html += "h3{margin:0 0 8px;color:#2c3e50;text-align:center;font-size:16px;}";
	html += "</style></head><body><div class='card'>";
	html += "<h2>Tetapan & Commissioning</h2>";
	html += "<div class='time-box'>Masa Semasa: " + String(currentTimeStr) + "</div>";

	html += "<form action='/save' method='POST'>";
	html += "<label for='mode'>Mod Operasi:</label>";
	html += "<select id='mode' name='mode'>";
	html += "<option value='1'" + String(testMode ? " selected" : "") + ">Testing (1 Kolam Sahaja)</option>";
	html += "<option value='0'" + String(!testMode ? " selected" : "") + ">Normal (Semua Kolam P01-P15)</option>";
	html += "</select>";

	html += "<label for='pool'>Pilih Kolam Ujian (Pool ID):</label>";
	html += "<select id='pool' name='pool'>";
	for (byte i = 1; i <= 15; i++) {
		String pid = (i <= 9) ? ("P0" + String(i)) : ("P" + String(i));
		html += "<option value='" + pid + "'" + (testPoolId == pid ? " selected" : "") + ">" + pid + "</option>";
	}
	html += "</select>";

	html += "<label for='t1'>Waktu Task 1:</label>";
	html += "<input type='time' id='t1' name='t1' value='" + String(t1Val) + "' required>";
	html += "<label for='t2'>Waktu Task 2:</label>";
	html += "<input type='time' id='t2' name='t2' value='" + String(t2Val) + "' required>";
	html += "<button type='submit'>Simpan Tetapan</button>";
	html += "</form>";

	html += "<form action='/test-now' method='POST'>";
	html += "<button type='submit' class='btn-test'>Uji Kolam " + testPoolId + " Sekarang</button>";
	html += "</form>";

	html += "<hr>";
	html += "<h3>Set Masa Manual (Jika NTP Gagal)</h3>";
	html += "<form action='/set-time' method='POST'>";
	html += "<label for='dt'>Tarikh & Masa:</label>";
	html += "<input type='datetime-local' id='dt' name='dt' required>";
	html += "<button type='submit' class='btn-time'>Kemaskini Masa Manual</button>";
	html += "</form>";

	html += "<script>";
	html += "var now=new Date();";
	html += "now.setMinutes(now.getMinutes()-now.getTimezoneOffset());";
	html += "document.getElementById('dt').value=now.toISOString().slice(0,16);";
	html += "</script>";

	html += "</div></body></html>";

	server.send(200, "text/html", html);
}

void handleSave() {
	if (server.hasArg("t1") && server.hasArg("t2") && server.hasArg("pool") && server.hasArg("mode")) {
		String t1 = server.arg("t1");
		String t2 = server.arg("t2");
		String pool = server.arg("pool");
		int mode = server.arg("mode").toInt();

		int h1 = t1.substring(0, 2).toInt();
		int m1 = t1.substring(3, 5).toInt();
		int h2 = t2.substring(0, 2).toInt();
		int m2 = t2.substring(3, 5).toInt();

		if (h1 >= 0 && h1 <= 23 && m1 >= 0 && m1 <= 59 && h2 >= 0 && h2 <= 23 && m2 >= 0 && m2 <= 59) {
			testMode = (mode == 1);
			testPoolId = pool;
			poolId = pool;
			task1Hour = h1;
			task1Min = m1;
			task2Hour = h2;
			task2Min = m2;

			// Reset supaya waktu baharu tetap boleh jalan pada hari yang sama
			lastTask1Day = -1;
			lastTask2Day = -1;

			saveSchedulePrefs();

			Serial.printf("Disimpan -> Mod: %s | Pool: %s | Task 1: %02d:%02d | Task 2: %02d:%02d\n",
			              testMode ? "TESTING" : "NORMAL", testPoolId.c_str(),
			              task1Hour, task1Min, task2Hour, task2Min);

			String resp = "<!DOCTYPE html><html lang='ms'><head><meta charset='UTF-8'>";
			resp += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
			resp += "<meta http-equiv='refresh' content='2;url=/'>";
			resp += "<style>body{font-family:Arial;text-align:center;padding:40px;background:#f4f6f9;}</style></head>";
			resp += "<body><h2 style='color:green;'>Berjaya Disimpan!</h2>";
			resp += "<p>Mod: <b>" + String(testMode ? "TESTING" : "NORMAL") + "</b> | Pool: <b>" + testPoolId + "</b></p>";
			resp += "<p>Task 1: " + t1 + " | Task 2: " + t2 + "</p>";
			resp += "<p>Kembali ke halaman utama...</p></body></html>";
			server.send(200, "text/html", resp);
			return;
		}
	}
	server.send(400, "text/plain", "Input tidak sah.");
}

void handleTestNow() {
	String resp = "<!DOCTYPE html><html lang='ms'><head><meta charset='UTF-8'>";
	resp += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
	resp += "<meta http-equiv='refresh' content='2;url=/'>";
	resp += "<style>body{font-family:Arial;text-align:center;padding:40px;background:#f4f6f9;}</style></head>";
	resp += "<body><h2 style='color:#0d9488;'>Menjalankan Ujian...</h2>";
	resp += "<p>Kolam: <b>" + testPoolId + "</b></p>";
	resp += "<p>Kembali ke halaman utama...</p></body></html>";
	server.send(200, "text/html", resp);

	// Jalankan ujian segera untuk kolam terpilih
	poolId = testPoolId;
	readAndPublishSensors(poolId.c_str());
}

// ==========================================
// FUNGSI TUGAS (TASK 1 & TASK 2)
// ==========================================
void task1() {
	Serial.printf(">>> [%02d:%02d] Menjalankan TASK 1 (Mod: %s)...\n",
	              task1Hour, task1Min, testMode ? "TESTING" : "NORMAL");
	lcd.setCursor(0, 1);
	lcd.print("Running TASK 1...   ");

	if (testMode) {
		poolId = testPoolId;
		readAndPublishSensors(poolId.c_str());
	} else {
		for (byte i = 1; i <= 7; i++) {  //7 half, 14 full
			poolId = (i <= 9) ? ("P0" + String(i)) : ("P" + String(i));
			readAndPublishSensors(poolId.c_str());
			delay(1000);
		}
	}
}

void task2() {
	Serial.printf(">>> [%02d:%02d] Menjalankan TASK 2 (Mod: %s)...\n",
	              task2Hour, task2Min, testMode ? "TESTING" : "NORMAL");
	lcd.setCursor(0, 1);
	lcd.print("Running TASK 2...   ");

	if (testMode) {
		poolId = testPoolId;
		readAndPublishSensors(poolId.c_str());
	} else {
		for (byte i = 1; i <= 7; i++) {  //7 half , 14 full
			poolId = (i <= 9) ? ("P0" + String(i)) : ("P" + String(i));
			readAndPublishSensors(poolId.c_str());
			delay(1000);
		}
	}
}

// Fungsi semak jadual masa & papar jam langsung pada LCD
void checkScheduleAndUpdateClock(bool isConnected) {
	struct tm timeinfo;
	if (!getLocalTime(&timeinfo, 10)) {
		return;
	}

	// TASK 1
	if (timeinfo.tm_hour == task1Hour && timeinfo.tm_min == task1Min && lastTask1Day != timeinfo.tm_yday) {
		lastTask1Day = timeinfo.tm_yday;
		task1();
	}

	// TASK 2
	if (timeinfo.tm_hour == task2Hour && timeinfo.tm_min == task2Min && lastTask2Day != timeinfo.tm_yday) {
		lastTask2Day = timeinfo.tm_yday;
		task2();
	}

	// Papar tarikh & masa masa nyata pada LCD jika WiFi sedang bersambung
	// Papar tarikh, masa, IP & status mod pada LCD 20x4 jika WiFi sedang bersambung
	if (isConnected) {
		char dateBuf[21];
		char timeBuf[21];
		char ipBuf[21];
		char modeBuf[21];

		strftime(dateBuf, sizeof(dateBuf), "Date: %d/%m/%Y    ", &timeinfo);
		strftime(timeBuf, sizeof(timeBuf), "Time: %H:%M:%S      ", &timeinfo);
		snprintf(ipBuf, sizeof(ipBuf), "IP: %-16s", WiFi.localIP().toString().c_str());
		snprintf(modeBuf, sizeof(modeBuf), "Mode: %-4s Pool: %s ", testMode ? "TEST" : "NORM", testPoolId.c_str());

		lcd.setCursor(0, 0);
		lcd.print(dateBuf);
		lcd.setCursor(0, 1);
		lcd.print(timeBuf);
		lcd.setCursor(0, 2);
		lcd.print(ipBuf);
		lcd.setCursor(0, 3);
		lcd.print(modeBuf);
	}
}


// Helper: run MBV with exact timing & optional custom duration (seconds)
void mbvWithCountdown(byte number, byte state, byte lcdRow, const char *label, unsigned long customSeconds = 0) {
	if (number < 1 || number > 20) return;

	const ValveMap &v = MBV_MAP[number - 1];
	byte activePin = state ? v.openPin : v.closePin;
	byte inactivePin = state ? v.closePin : v.openPin;
	unsigned long runSeconds = (customSeconds > 0) ? customSeconds : ((state ? T_OPEN : T_CLOSE) / 1000UL);

	v.pcf->digitalWrite(PIN[activePin], RELAY_ON);
	v.pcf->digitalWrite(PIN[inactivePin], RELAY_OFF);
	countdownLcd(lcdRow, label, runSeconds);
	v.pcf->digitalWrite(PIN[activePin], RELAY_OFF);
}

// Function Seq prog 1: read pH value (Starts directly at SEQ 1 -> SEQ 13)
void read_ph(byte tank, float *phValue, float *temperatureValue) {
	if (tank < 1 || tank > 15) return;

	// Pemetaan injap mengikut kumpulan kolam & jadual kebenaran baharu
	byte val = tank;
	byte vSample = 8;    // Default (tank 1-7)
	byte vRinseOut = 9;  // Default (tank 1-7)
	byte vRinseIn = 10;  // Default (tank 1-7)

	if (tank >= 8 && tank <= 14) {
		val = tank + 3;
		vSample = 18;
		vRinseOut = 19;
		vRinseIn = 20;
	}

	// SEQ 5: Dynamic delay based on tank position
	unsigned long sampleWaitSec = 0;
	switch (tank) {
		case 1: sampleWaitSec = 30; break;
		case 2: sampleWaitSec = 25; break;
		case 3: sampleWaitSec = 20; break;
		case 4: sampleWaitSec = 15; break;
		case 5: sampleWaitSec = 10; break;
		case 6: sampleWaitSec = 5; break;
		case 7: sampleWaitSec = 0; break;  // No delay needed
		default: sampleWaitSec = 0; break;
	}

	// SEQ 9: Fixed drain delay (3-7 seconds)
	const unsigned long DRAIN_DELAY_SEC = 5;

	char header[21];
	char lineBuf[21];
	char vLabel[12];
	snprintf(header, sizeof(header), "AUTO SEQ | POOL: P%02d", tank);

	// SEQ 1: Close vRinseOut
	snprintf(lineBuf, sizeof(lineBuf), "V%02d -> CLOSE", vRinseOut);
	showLcd(header, "1/13: CLOSE RINSEOUT", lineBuf, "");
	snprintf(vLabel, sizeof(vLabel), "V%02d CLOSE:", vRinseOut);
	mbvWithCountdown(vRinseOut, 0, 3, vLabel);  //10sec

	// SEQ 2: Open vSample
	snprintf(lineBuf, sizeof(lineBuf), "V%02d -> OPEN", vSample);
	showLcd(header, "2/13: OPEN SAMPLE", lineBuf, "");
	snprintf(vLabel, sizeof(vLabel), "V%02d OPEN:", vSample);
	mbvWithCountdown(vSample, 1, 3, vLabel);  //10sec

	// SEQ 3: Open val (fill sample tank)
	snprintf(lineBuf, sizeof(lineBuf), "V%02d -> OPEN", val);
	showLcd(header, "3/13: FILL SAMPLE", lineBuf, "");
	snprintf(vLabel, sizeof(vLabel), "V%02d OPEN:", val);
	mbvWithCountdown(val, 1, 3, vLabel, 20);  //5sec

	// SEQ 4: Close val
	snprintf(lineBuf, sizeof(lineBuf), "V%02d -> CLOSE", val);
	showLcd(header, "4/13: CLOSE TANK", lineBuf, "");
	snprintf(vLabel, sizeof(vLabel), "V%02d CLOSE:", val);
	mbvWithCountdown(val, 0, 3, vLabel);  //10sec

	// SEQ 5: Dynamic countdown delay based on tank position
	if (sampleWaitSec > 0) {
		showLcd(header, "5/13: SAMPLE WAIT", "", "STATUS: STABILIZING");
		countdownLcd(2, "WAIT LEFT:", sampleWaitSec);  //3s
	}

	// SEQ 6: Close vSample
	snprintf(lineBuf, sizeof(lineBuf), "V%02d -> CLOSE", vSample);
	showLcd(header, "6/13: CLOSE SAMPLE", lineBuf, "");
	snprintf(vLabel, sizeof(vLabel), "V%02d CLOSE:", vSample);
	mbvWithCountdown(vSample, 0, 3, vLabel, 20);  //15sec

	// SEQ 7: Read Sensor Value
	showLcd(header, "7/13: SENSOR READING", "PROBES: pH & TEMP", "STATUS: MEASURING...");

	float tempVal = 0.0, phVal = 0.0;
	bool readOk = false;

	if (tank <= 7) {
		readOk = readSensorData(node12, tempVal, phVal);
		if (readOk) {
			Serial.printf("[ID 12] Temp: %.2f C | pH: %.2f\n", tempVal, phVal);
		} else {
			Serial.println("[ID 12] Read failed / tidak stabil");
		}
	} else {
		readOk = readSensorData(node13, tempVal, phVal);
		if (readOk) {
			Serial.printf("[ID 13] Temp: %.2f C | pH: %.2f\n", tempVal, phVal);
		} else {
			Serial.println("[ID 13] Read failed / tidak stabil");
		}
	}

	if (readOk) {
		*phValue = phVal;
		*temperatureValue = tempVal;
		snprintf(lineBuf, sizeof(lineBuf), "pH:%.2f  T:%.1fC", *phValue, *temperatureValue);
		showLcd(header, "7/13: READING DONE", lineBuf, "STATUS: OK");
	} else {
		*phValue = 0.0;
		*temperatureValue = 0.0;
		showLcd(header, "7/13: READING FAIL", "pH:--.--  T:--.-C", "STATUS: MODBUS ERR");
	}
	delay(1500);

	// SEQ 8: Open vRinseOut (drain sample)
	snprintf(lineBuf, sizeof(lineBuf), "V%02d -> OPEN", vRinseOut);
	showLcd(header, "8/13: DRAIN SAMPLE", lineBuf, "");
	snprintf(vLabel, sizeof(vLabel), "V%02d OPEN:", vRinseOut);
	mbvWithCountdown(vRinseOut, 1, 3, vLabel);  //10sec

	// SEQ 9: Fixed delay 3-7s with countdown
	showLcd(header, "9/13: DRAIN WAIT", "", "STATUS: DRAINING...");
	countdownLcd(2, "DRAIN LEFT:", DRAIN_DELAY_SEC);  //5sec

	// SEQ 10: Close vRinseOut
	snprintf(lineBuf, sizeof(lineBuf), "V%02d -> CLOSE", vRinseOut);
	showLcd(header, "10/13: CLOSE DRAIN", lineBuf, "");
	snprintf(vLabel, sizeof(vLabel), "V%02d CLOSE:", vRinseOut);
	mbvWithCountdown(vRinseOut, 0, 3, vLabel);

	// SEQ 11: Open vRinseIn (fill rinse water for 7 seconds)
	snprintf(lineBuf, sizeof(lineBuf), "V%02d -> OPEN (7s)", vRinseIn);
	showLcd(header, "11/13: RINSE FILL", lineBuf, "");
	snprintf(vLabel, sizeof(vLabel), "V%02d OPEN:", vRinseIn);
	mbvWithCountdown(vRinseIn, 1, 3, vLabel, 7);

	// SEQ 12: Close vRinseIn
	snprintf(lineBuf, sizeof(lineBuf), "V%02d -> CLOSE", vRinseIn);
	showLcd(header, "12/13: CLOSE RINSE", lineBuf, "");
	snprintf(vLabel, sizeof(vLabel), "V%02d CLOSE:", vRinseIn);
	mbvWithCountdown(vRinseIn, 0, 3, vLabel);

	// SEQ 13: Open vRinseOut (final drain / standby)
	snprintf(lineBuf, sizeof(lineBuf), "V%02d -> OPEN", vRinseOut);
	showLcd(header, "13/13: FINAL DRAIN", lineBuf, "");
	snprintf(vLabel, sizeof(vLabel), "V%02d OPEN:", vRinseOut);
	mbvWithCountdown(vRinseOut, 1, 3, vLabel);

	showLcd(header, "SEQ COMPLETE", "READY FOR NEXT POOL", "STATUS: STANDBY");
}

// Function to control Motorized Ball Valve (MBV)
// mbv(number, state); number: 1-20, state: 0-Close, 1-Open
void mbv(byte number, byte state) {
	if (number < 1 || number > 20) return;

	const ValveMap &v = MBV_MAP[number - 1];
	byte activePin = state ? v.openPin : v.closePin;
	byte inactivePin = state ? v.closePin : v.openPin;
	int runTime = state ? T_OPEN : T_CLOSE;

	v.pcf->digitalWrite(PIN[activePin], RELAY_ON);
	v.pcf->digitalWrite(PIN[inactivePin], RELAY_OFF);
	delay(runTime);
	v.pcf->digitalWrite(PIN[activePin], RELAY_OFF);
}

// Fungsi menyelaraskan masa NTP dan memaparkannya pada LCD
void syncNTPAndLCD() {
	showLcd("Syncing NTP Time... ", "Server: my.pool.ntp ");

	configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, NTP_SERVER_1, NTP_SERVER_2, NTP_SERVER_3);

	struct tm timeinfo;
	int retry = 0;
	const int maxRetries = 15;
	bool synced = false;

	while (retry < maxRetries) {
		if (getLocalTime(&timeinfo, 1000)) {
			synced = true;
			break;
		}
		retry++;
		Serial.printf("Mencuba NTP... (%d/%d)\n", retry, maxRetries);
		lcd.setCursor(16, 0);
		if (retry < 10) lcd.print(" ");
		lcd.print(retry);
		lcd.print("s");
	}

	if (!synced) {
		Serial.println("Gagal mendapatkan masa NTP! Semak internet / DNS / UDP 123.");
		showLcd("NTP Sync Failed!    ", "Check internet conn ");
		delay(2000);
		return;
	}

	ntpSynced = true;

	char dateBuf[21];
	char timeBuf[21];
	strftime(dateBuf, sizeof(dateBuf), "Date: %d/%m/%Y    ", &timeinfo);
	strftime(timeBuf, sizeof(timeBuf), "Time: %H:%M:%S      ", &timeinfo);

	Serial.println(&timeinfo, "Masa RTC dikemas kini: %d/%m/%Y %H:%M:%S");

	showLcd(dateBuf, timeBuf);
	delay(2000);
}

// Fungsi mengurus WiFi & LCD (return true = connected, false = disconnected)
bool handleWiFiAndLCD() {
	unsigned long currentMillis = millis();
	wl_status_t status = WiFi.status();

	if (status == WL_CONNECTED) {
		if (!wasConnected) {
			wasConnected = true;
			lcd.clear();
			lcd.setCursor(0, 0);
			lcd.print("WiFi Connected!     ");
			lcd.setCursor(0, 1);
			lcd.print("IP: ");
			lcd.print(WiFi.localIP());

			Serial.println("\nBerjaya disambungkan!");
			Serial.print("IP Address: ");
			Serial.println(WiFi.localIP());

			// Jika semasa boot tadi WiFi gagal dan masa belum disegerak, segerak sekarang
			// if (!ntpSynced) {
			// 	syncNTPAndLCD();
			// }
		}
		return true;
	} else {
		if (wasConnected) {
			wasConnected = false;
			connectStartTime = currentMillis;
			lcd.clear();
			Serial.println("WiFi terputus! Mencuba sambung semula...");
		}

		if (currentMillis - lastLcdUpdate >= LCD_INTERVAL) {
			lastLcdUpdate = currentMillis;

			unsigned long elapsedSec = (currentMillis - connectStartTime) / 1000;
			lcd.setCursor(0, 0);
			lcd.print("Connecting");

			dotCount = (dotCount + 1) % 4;
			for (int i = 0; i < 3; i++) {
				lcd.print(i < dotCount ? "." : " ");
			}
			lcd.print("   ");

			lcd.setCursor(16, 0);
			if (elapsedSec < 100) lcd.print(" ");
			if (elapsedSec < 10) lcd.print(" ");
			lcd.print(elapsedSec);
			lcd.print("s");

			lcd.setCursor(0, 1);
			lcd.print(getWiFiStatusText(status));
		}

		if (currentMillis - lastReconnectAttempt >= RECONNECT_INTERVAL) {
			lastReconnectAttempt = currentMillis;
			Serial.println("Mencuba semula WiFi.reconnect()...");
			WiFi.disconnect();
			WiFi.begin(WIFI_SSID, WIFI_PASS);
		}
		return false;
	}
}

// Fungsi bantuan untuk menukar kod status WiFi kepada teks tepat 20 aksara
const char *getWiFiStatusText(wl_status_t status) {
	switch (status) {
		case WL_NO_SSID_AVAIL: return "SSID Not Found      ";
		case WL_CONNECT_FAILED: return "Connection Failed   ";
		case WL_DISCONNECTED: return "Searching network...";
		case WL_IDLE_STATUS: return "Status: Idle...     ";
		default: return "SSID: CPE-5D95      ";
	}
}

void beep(byte x) {
	for (; x > 0; x--) {
		digitalWrite(12, HIGH);
		delay(70);
		digitalWrite(12, LOW);
		delay(70);
	}
}

//==================
void saveMbvStates() {
	prefs.begin("mbv_state", false);
	prefs.putBytes("states", mbvStates, sizeof(mbvStates));
	prefs.end();
}

void loadMbvStates() {
	prefs.begin("mbv_state", true);
	if (prefs.isKey("states")) {
		prefs.getBytes("states", mbvStates, sizeof(mbvStates));
	}
	prefs.end();
}

// Upgraded shared engine: Aktifkan semua 20 MBV SERENTAK & stop selepas 10 saat
void applySystemValveProfile(const char *modeTitle, const char *warningLine2, const byte targetStates[20]) {
	const byte TOTAL_MBV = 20;
	const unsigned long runSeconds = T_OPEN / 1000UL;  // 10 saat

	// 1. Aktifkan semua 20 MBV serentak mengikut targetStates
	showLcd(modeTitle, "ALL 20 MBV ACTIVE", "SYNC OPEN / CLOSE...", "");

	for (byte i = 0; i < TOTAL_MBV; i++) {
		const ValveMap &v = MBV_MAP[i];
		byte targetState = targetStates[i];
		byte activePin = targetState ? v.openPin : v.closePin;
		byte inactivePin = targetState ? v.closePin : v.openPin;

		v.pcf->digitalWrite(PIN[activePin], RELAY_ON);
		v.pcf->digitalWrite(PIN[inactivePin], RELAY_OFF);

		// Kemas kini array status
		mbvStates[i] = targetState;
		Serial.printf("MBV-%02d -> %s (ON)\n", i + 1, targetState ? "OPEN" : "CLOSE");
	}

	// 2. Tunggu 10 saat dengan paparan kiraan detik pada LCD
	countdownLcd(3, "ALL MBV:", runSeconds);

	// 3. Matikan kesemua pin (OPEN & CLOSE) pada ketiga-tiga PCF8575 serentak
	for (byte i = 0; i < TOTAL_MBV; i++) {
		const ValveMap &v = MBV_MAP[i];
		v.pcf->digitalWrite(PIN[v.openPin], RELAY_OFF);
		v.pcf->digitalWrite(PIN[v.closePin], RELAY_OFF);
	}

	// 4. Simpan status terkini ke memori flash
	saveMbvStates();

	showLcd(modeTitle, "ALL 20 MBV STOPPED", "ALL STATES SAVED", "STATUS: COMPLETE");
	Serial.printf(">>> %s selesai (serentak). Semua status MBV disimpan ke flash.\n", modeTitle);
	delay(2000);
}

// Truth table: All OPEN (1) except MBV-10 & MBV-20 = CLOSE (0)
void active_sys_manual() {
	const byte MANUAL_PROFILE[20] = {
		1, 1, 1, 1, 1, 1, 1, 1, 1, 0,  // MBV 1-10
		1, 1, 1, 1, 1, 1, 1, 1, 1, 0   // MBV 11-20
	};
	applySystemValveProfile("ACTIVE SYS MANUAL", "CLOSE ALL MANUAL VLV", MANUAL_PROFILE);
}

// Truth table: All CLOSE (0) except MBV-9 & MBV-19 = OPEN (1)
void active_sys_auto() {
	const byte AUTO_PROFILE[20] = {
		0, 0, 0, 0, 0, 0, 0, 0, 1, 0,  // MBV 1-10
		0, 0, 0, 0, 0, 0, 0, 0, 1, 0   // MBV 11-20
	};
	applySystemValveProfile("ACTIVE SYS AUTO", "CONFIRM AUTO MODE!", AUTO_PROFILE);
}

// Utility: display current MBV states (1-20) on Serial Monitor
void printMbvStates() {
	// Ensure latest values are loaded from flash memory
	loadMbvStates();

	Serial.println(F("\n========= CURRENT MBV STATES ========="));
	for (byte i = 0; i < 20; i++) {
		Serial.printf("MBV-%02d: %-5s", i + 1, mbvStates[i] ? "OPEN" : "CLOSE");
		if ((i + 1) % 4 == 0) {
			Serial.println();  // 4 valves per row for compact reading
		} else {
			Serial.print(F(" | "));
		}
	}
	Serial.println(F("======================================\n"));
}

// Helper: parse & execute <number>,<state> (e.g., 1,1 or 10,0) and save to flash
void handleManualValveToggle(char *line) {
	char *comma = strchr(line, ',');
	if (comma == nullptr) {
		Serial.println(F("Unknown command. Use: MBV | MANUAL | AUTO | <1..20>,<0|1>"));
		return;
	}

	*comma = '\0';
	char *numberToken = line;
	char *stateToken = comma + 1;

	char *numberEnd = nullptr;
	char *stateEnd = nullptr;
	long rawNumber = strtol(numberToken, &numberEnd, 10);
	long rawState = strtol(stateToken, &stateEnd, 10);

	while (numberEnd && (*numberEnd == ' ' || *numberEnd == '\t')) numberEnd++;
	while (stateEnd && (*stateEnd == ' ' || *stateEnd == '\t')) stateEnd++;

	if (numberToken == numberEnd || (numberEnd && *numberEnd != '\0') || stateToken == stateEnd || (stateEnd && *stateEnd != '\0')) {
		Serial.println(F("Error: invalid number or state"));
		return;
	}

	if (rawNumber < 1 || rawNumber > NUM_RELAYS || rawNumber > 255) {
		Serial.printf("Error: number out of range (1..%d)\n", NUM_RELAYS);
		return;
	}

	if (rawState != 0 && rawState != 1) {
		Serial.println(F("Error: state must be 0 or 1"));
		return;
	}

	byte number = (byte)rawNumber;
	byte state = (byte)rawState;

	mbv(number, state);

	// Update & save latest state to flash memory
	mbvStates[number - 1] = state;
	saveMbvStates();

	Serial.printf("MBV-%02d -> %s (saved to flash)\n", number, state ? "OPEN" : "CLOSE");
}

// Unified Serial Command Router
void handleSerialCommand(char *line) {
	// Trim leading spaces/tabs
	while (*line == ' ' || *line == '\t') line++;
	if (*line == '\0') return;

	// Trim trailing spaces/tabs
	int len = strlen(line);
	while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t')) {
		line[--len] = '\0';
	}

	// Named Commands (case-insensitive)
	if (strcasecmp(line, "MBV") == 0) {
		printMbvStates();
		return;
	}
	if (strcasecmp(line, "MANUAL") == 0) {
		active_sys_manual();
		return;
	}
	if (strcasecmp(line, "AUTO") == 0) {
		active_sys_auto();
		return;
	}

	// Delegate <number>,<state> commands
	handleManualValveToggle(line);
}

void readSerialInput() {
	while (Serial.available() > 0) {
		char c = (char)Serial.read();

		if (c == '\r') continue;  // Ignore carriage return

		if (c == '\n') {                     // 1. User pressed Enter (newline)
			inputBuffer[bufferIndex] = '\0';   // 2. End the string with a null terminator
			handleSerialCommand(inputBuffer);  // 3. <-- HOOK: passes the full text here
			bufferIndex = 0;                   // 4. Reset buffer for the next command
		} else if (bufferIndex < sizeof(inputBuffer) - 1) {
			inputBuffer[bufferIndex++] = c;  // Collect each character one by one
		} else {
			bufferIndex = 0;
			while (Serial.available() > 0 && Serial.read() != '\n') {}
			Serial.println(F("Error: input line too long"));
		}
	}
}

//===========================
//modbus rtu

void preTransmission() {
	digitalWrite(MAX485_DE_RE, HIGH);
}

void postTransmission() {
	Serial2.flush();
	delayMicroseconds(500);
	digitalWrite(MAX485_DE_RE, LOW);
}

// 1. Initialize Modbus for Slave ID 12 and 13
void initModbus() {
	pinMode(MAX485_DE_RE, OUTPUT);
	digitalWrite(MAX485_DE_RE, LOW);

	Serial2.begin(BAUD_RATE, SERIAL_8N1, RX_PIN, TX_PIN);

	node12.begin(SLAVE_ID_1, Serial2);
	node12.preTransmission(preTransmission);
	node12.postTransmission(postTransmission);

	node13.begin(SLAVE_ID_2, Serial2);
	node13.preTransmission(preTransmission);
	node13.postTransmission(postTransmission);
}

// Helper: sort small float array (ascending)
void sortFloats(float *arr, int n) {
	for (int i = 0; i < n - 1; i++) {
		for (int j = i + 1; j < n; j++) {
			if (arr[j] < arr[i]) {
				float tmp = arr[i];
				arr[i] = arr[j];
				arr[j] = tmp;
			}
		}
	}
}

// Upgraded: Multi-sample + strict range validation + dynamic trimmed mean + stability retry
bool readSensorData(ModbusMaster &node, float &temperature, float &ph) {
	const int NUM_SAMPLES = 9;           // Jumlah sampel sah setiap pusingan
	const int MAX_ATTEMPTS = 18;         // Maksimum percubaan Modbus setiap pusingan
	const int SAMPLE_DELAY_MS = 1000;    // Jarak 1 saat antara bacaan
	const float MAX_PH_SPREAD = 0.30;    // Had beza pH yang dibenarkan (kestabilan)
	const int MAX_STABILITY_ROUNDS = 2;  // Bilangan pusingan ulang jika bacaan belum stabil

	float tempSamples[NUM_SAMPLES];
	float phSamples[NUM_SAMPLES];

	// Buang 1 bacaan awal (dummy read) selepas pensuisan injap
	node.readHoldingRegisters(TEMP_REGISTER, 2);
	delay(500);

	for (int round = 1; round <= MAX_STABILITY_ROUNDS; round++) {
		int validCount = 0;

		for (int attempt = 0; attempt < MAX_ATTEMPTS && validCount < NUM_SAMPLES; attempt++) {
			uint8_t result = node.readHoldingRegisters(TEMP_REGISTER, 2);

			if (result == node.ku8MBSuccess) {
				float t = ((int16_t)node.getResponseBuffer(0)) / 100.0;
				float p = node.getResponseBuffer(1) / 100.0;

				// Sanity / range check ketat mengikut realiti air kolam
				if (p >= 3.0 && p <= 11.0 && t >= 15.0 && t <= 45.0) {
					tempSamples[validCount] = t;
					phSamples[validCount] = p;
					validCount++;
				} else {
					Serial.printf("[Modbus] Sampel ditolak (di luar julat) -> pH: %.2f | T: %.2f C\n", p, t);
				}
			} else {
				Serial.printf("[Modbus] Ralat bacaan (kod: 0x%02X) percubaan %d/%d\n", result, attempt + 1, MAX_ATTEMPTS);
			}

			if (validCount < NUM_SAMPLES) {
				delay(SAMPLE_DELAY_MS);
			}
		}

		// Minimum 3 bacaan sah diperlukan
		if (validCount < 3) {
			Serial.printf("[Modbus] Pusingan %d gagal: hanya %d sampel sah diperolehi.\n", round, validCount);
			if (round < MAX_STABILITY_ROUNDS) {
				delay(3000);
				continue;
			}
			return false;
		}

		sortFloats(tempSamples, validCount);
		sortFloats(phSamples, validCount);

		// Buang 2 kiri & 2 kanan jika validCount >= 7, selain itu buang 1 kiri & 1 kanan
		int trimCount = (validCount >= 7) ? 2 : 1;
		int startIdx = trimCount;
		int endIdx = validCount - trimCount;

		// Semakan kestabilan (spread check) pada sampel tengah
		float phSpread = phSamples[endIdx - 1] - phSamples[startIdx];
		if (phSpread <= MAX_PH_SPREAD) {
			// Bacaan STABIL -> kira purata (trimmed mean)
			float tempSum = 0.0, phSum = 0.0;
			int used = 0;
			for (int i = startIdx; i < endIdx; i++) {
				tempSum += tempSamples[i];
				phSum += phSamples[i];
				used++;
			}

			temperature = tempSum / used;
			ph = phSum / used;

			Serial.printf("[Modbus] STABIL (Pusingan %d, %d sampel sah, %d diguna, spread: %.2f) -> pH: %.2f | T: %.2f C\n",
			              round, validCount, used, phSpread, ph, temperature);
			return true;
		}

		// Jika belum stabil, log amaran & tunggu 3 saat sebelum pusingan ulang
		Serial.printf("[Modbus] AMARAN: Bacaan belum stabil (Pusingan %d/%d, spread pH: %.2f > %.2f)\n",
		              round, MAX_STABILITY_ROUNDS, phSpread, MAX_PH_SPREAD);
		if (round < MAX_STABILITY_ROUNDS) {
			Serial.println("[Modbus] Menunggu 3 saat sebelum bacaan semula...");
			delay(3000);
		}
	}

	// Kedua-dua pusingan gagal mencapai kestabilan
	Serial.println("[Modbus] GAGAL: Bacaan pH kekal tidak stabil selepas ulangan maksimum.");
	return false;
}

// Fungsi buang air kolam jika pH di luar julat (6.8 - 7.2) selama 10 minit
// Dilengkapi perlindungan sensor gagal (<= 0.0) & sensor kering (8.0 - 8.2)
void replace_water(byte tank, float phValue) {
	if (tank < 1 || tank > 14) return;

	char header[21];
	char lineBuf[21];
	snprintf(header, sizeof(header), "REPLACE WATER | P%02d", tank);

	// 1. Elak buang air jika bacaan sensor gagal (0.00 atau negatif)
	if (phValue <= 0.0) {
		Serial.printf("[P%02d] Bacaan pH tidak sah (%.2f). Abaikan replace_water.\n", tank, phValue);
		return;
	}

	// 2. Elak buang air jika bacaan sepadan dengan sensor kering / tidak dicelup (8.0 - 8.2)
	if (phValue >= PH_DRY_MIN && phValue <= PH_DRY_MAX) {
		Serial.printf("[P%02d] AMARAN: pH %.2f dikesan sebagai sensor kering (%.1f-%.1f). Batal drain!\n",
		              tank, phValue, PH_DRY_MIN, PH_DRY_MAX);
		snprintf(lineBuf, sizeof(lineBuf), "pH:%.2f (DRY RANGE)", phValue);
		showLcd(header, lineBuf, "CHECK WATER/PROBE!", "DRAIN CANCELLED");
		delay(2000);
		return;
	}

	// 3. Semak jika pH dalam julat selamat (6.8 - 7.2)
	if (phValue >= PH_MIN_OK && phValue <= PH_MAX_OK) {
		Serial.printf("[P%02d] pH %.2f normal (%.1f-%.1f). Tiada drain diperlukan.\n",
		              tank, phValue, PH_MIN_OK, PH_MAX_OK);
		return;
	}

	// Pemetaan injap mengikut kumpulan kolam (sama seperti read_ph)
	byte val = tank;
	byte vSample = 8;  // Default (tank 1-7)
	if (tank >= 8 && tank <= 14) {
		val = tank + 3;
		vSample = 18;
	}

	char vLabel[12];
	snprintf(lineBuf, sizeof(lineBuf), "pH:%.2f OUT OF RANGE", phValue);

	Serial.printf(">>> [P%02d] pH %.2f di luar julat (%.1f-%.1f)! Memulakan drain 10 minit (V%02d, Sample V%02d)...\n",
	              tank, phValue, PH_MIN_OK, PH_MAX_OK, val, vSample);

	// 4. Buka vSample terlebih dahulu
	showLcd(header, lineBuf, "OPENING vSample...", "");
	snprintf(vLabel, sizeof(vLabel), "V%02d OPEN:", vSample);
	mbvWithCountdown(vSample, 1, 3, vLabel);

	// 5. Buka injap kolam (val)
	showLcd(header, lineBuf, "OPENING VALVE...", "");
	snprintf(vLabel, sizeof(vLabel), "V%02d OPEN:", val);
	mbvWithCountdown(val, 1, 3, vLabel);

	// 6. Tunggu 10 minit untuk buang air
	showLcd(header, lineBuf, "STATUS: DRAINING...", "");
	countdownLcd(3, "DRAIN LEFT:", T_REPLACE_WATER_SEC);

	// 7. Tutup semula injap kolam (val) & tunggu 30 saat untuk kosongkan saluran paip
	showLcd(header, lineBuf, "CLOSING VALVE...", "");
	snprintf(vLabel, sizeof(vLabel), "V%02d CLOSE:", val);
	mbvWithCountdown(val, 0, 3, vLabel);

	showLcd(header, lineBuf, "FLUSHING PIPE...", "");
	countdownLcd(3, "PIPE WAIT:", T_PIPE_DRAIN_SEC);

	// 8. Tutup semula vSample
	showLcd(header, lineBuf, "CLOSING vSample...", "");
	snprintf(vLabel, sizeof(vLabel), "V%02d CLOSE:", vSample);
	mbvWithCountdown(vSample, 0, 3, vLabel);

	showLcd(header, "DRAIN COMPLETE", "VALVES CLOSED", "STATUS: STANDBY");
	Serial.printf(">>> [P%02d] replace_water selesai.\n", tank);
	delay(1500);
}

// ==========================================
// FUNGSI HEARTBEAT: Hantar status alive ke MQTT
// ==========================================
void sys_alive() {
	// Semak jika WiFi bersambung
	if (WiFi.status() != WL_CONNECTED) {
		Serial.println("[SYS_ALIVE] WiFi tidak bersambung. Batal penghantaran.");
		return;
	}

	// Bina Client ID unik berdasarkan Chip ID ESP32
	uint64_t chipId = ESP.getEfuseMac();
	String clientId = "ESP32-Alive-" + String((uint32_t)(chipId >> 32), HEX) + String((uint32_t)chipId, HEX);

	Serial.print("[SYS_ALIVE] Menyambung ke MQTT sebagai: ");
	Serial.println(clientId);

	if (mqttClient.connect(clientId.c_str())) {
		const char *ALIVE_PAYLOAD = "{\"val\":\"ok\"}";  // Format JSON sah
		// const char *ALIVE_PAYLOAD = "{val:'ok'}";     // Guna ini jika wajib petikan tunggal

		bool ok = mqttClient.publish(TOPIC_SYS_ALIVE, ALIVE_PAYLOAD);
		Serial.printf("[SYS_ALIVE] Publish %s -> %s (%s)\n",
		              TOPIC_SYS_ALIVE, ALIVE_PAYLOAD, ok ? "OK" : "GAGAL");

		// Pastikan paket TCP keluar sebelum putuskan sambungan
		mqttClient.loop();
		delay(200);
		mqttClient.disconnect();
	} else {
		Serial.printf("[SYS_ALIVE] Gagal sambung MQTT, rc=%d\n", mqttClient.state());
	}
}