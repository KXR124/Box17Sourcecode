#include <Wire.h>
#include <SI470X.h>
#include <LiquidCrystal.h>
#include <IRremote.hpp>
#include "SparkFunHTU21D.h"

// ================== PINS ==================
#define RESET_PIN 2

#define CLK 3
#define DT  4
#define SW  9

#define TRIG_PIN A0
#define ECHO_PIN A1

#define IR_PIN 12

// PCF8563 RTC I2C address
#define PCF8563_ADDR 0x51

LiquidCrystal lcd(10, 11, 5, 6, 7, 8);

// ================== IR BUTTONS ==================
// These are the decoded command values from the IR remote buttons
#define IR_VOL_UP   0x18
#define IR_VOL_DOWN 0x52
#define IR_NEXT     0x5A
#define IR_PREV     0x08
#define IR_MODE     0x1C

// ================== OBJECTS ==================
SI470X rx;
HTU21D sensor;

// ================== RADIO ==================
const int stationFreqs[] = {10460, 9640}; // Stored as frequency x100, e.g. 10460 = 104.60 MHz
const char* stationNames[] = {"BBC Surrey", "Eagle Radio"};
const int stationCount = 2;

int stationIndex = 0;
int lastTunedStation = -1; // Used to avoid retuning if the station has not actually changed

int volume = 8;

int mode = 0;
// 0 = Radio
// 1 = Volume
// 2 = Distance
// 3 = Temp/Humidity
// 4 = Time/Date

// ================== TIMING ==================
int lastCLK;

unsigned long lastTurnTime = 0;
unsigned long lastButtonPress = 0;
unsigned long lastDistanceUpdate = 0;
unsigned long lastSensorUpdate = 0;
unsigned long lastTimeUpdate = 0;

bool pendingTune = false; // Lets the encoder select a station first, then tunes shortly after
unsigned long tuneRequestTime = 0;

// ================== RTC STRUCT ==================
// Stores RTC values together so the time/date can be passed around cleanly
struct RTCDateTime {
  int seconds;
  int minutes;
  int hours;
  int day;
  int month;
  int year;
  bool valid;
};

// ================== RTC HELPERS ==================
// PCF8563 stores time as BCD, so this converts it into normal decimal numbers
byte bcdToDec(byte val) {
  return ((val >> 4) * 10) + (val & 0x0F);
}

RTCDateTime readRTC() {
  RTCDateTime t;

  t.valid = false;
  t.seconds = 0;
  t.minutes = 0;
  t.hours = 0;
  t.day = 0;
  t.month = 0;
  t.year = 0;

  // Start reading from register 0x02, where PCF8563 time/date data begins
  Wire.beginTransmission(PCF8563_ADDR);
  Wire.write(0x02);
  Wire.endTransmission();

  Wire.requestFrom(PCF8563_ADDR, 7);

  if (Wire.available() == 7) {
    byte secRaw   = Wire.read();
    byte minRaw   = Wire.read();
    byte hourRaw  = Wire.read();
    byte dayRaw   = Wire.read();
    byte weekRaw  = Wire.read();
    byte monthRaw = Wire.read();
    byte yearRaw  = Wire.read();

    // Masking removes status/control bits that are stored inside the same RTC registers
    t.seconds = bcdToDec(secRaw & 0x7F);
    t.minutes = bcdToDec(minRaw & 0x7F);
    t.hours   = bcdToDec(hourRaw & 0x3F);
    t.day     = bcdToDec(dayRaw & 0x3F);
    t.month   = bcdToDec(monthRaw & 0x1F);
    t.year    = bcdToDec(yearRaw);

    // Basic sanity check so invalid RTC values do not get displayed as real time
    if (t.hours >= 0 && t.hours <= 23 &&
        t.minutes >= 0 && t.minutes <= 59 &&
        t.seconds >= 0 && t.seconds <= 59 &&
        t.day >= 1 && t.day <= 31 &&
        t.month >= 1 && t.month <= 12) {
      t.valid = true;
    }
  }

  return t;
}

// ================== DISTANCE ==================
float readDistanceCM() {
  // HC-SR04 needs a short HIGH pulse on TRIG to start measuring
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // pulseIn measures how long ECHO stays HIGH; timeout prevents the code getting stuck
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  if (duration == 0) return -1;

  // Sound speed conversion: duration is there-and-back, so divide by 2
  return duration * 0.034 / 2;
}

// ================== LCD MODES ==================
void showRadioLCD() {
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print(stationNames[stationIndex]);

  lcd.setCursor(0, 1);
  lcd.print("Freq: ");
  lcd.print(stationFreqs[stationIndex] / 100.0, 1);
  lcd.print(" MHz");
}

void showSelectedLCD() {
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("Selected:");

  lcd.setCursor(0, 1);
  lcd.print(stationNames[stationIndex]);
}

void showVolumeLCD() {
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("Mode: Volume");

  lcd.setCursor(0, 1);
  lcd.print("Vol: ");
  lcd.print(volume);
  lcd.print("/15");
}

void showDistanceLCD() {
  float distance = readDistanceCM();

  lcd.setCursor(0, 0);
  lcd.print("Distance       ");

  lcd.setCursor(0, 1);

  if (distance < 0) {
    lcd.print("No Signal      ");
  } else {
    lcd.print(distance, 1);
    lcd.print(" cm      ");
  }
}

void showTempHumidityLCD() {
  float temp = sensor.readTemperature();
  float hum = sensor.readHumidity();

  lcd.setCursor(0, 0);
  lcd.print("Temp & Humidity");

  lcd.setCursor(0, 1);

  if (temp < -40 || temp > 100 || hum < 0 || hum > 100) {
    lcd.print("Sensor Error   ");
  } else {
    lcd.print(temp, 1);
    lcd.print((char)223); // LCD degree symbol
    lcd.print("C ");
    lcd.print(hum, 0);
    lcd.print("%     ");
  }
}

void showTimeLCD() {
  RTCDateTime t = readRTC();

  lcd.setCursor(0, 0);

  if (!t.valid) {
    lcd.print("RTC Error       ");
    lcd.setCursor(0, 1);
    lcd.print("Check PCF8563   ");
    return;
  }

  // Line 1: date
  lcd.print("Date ");
  if (t.day < 10) lcd.print("0");
  lcd.print(t.day);
  lcd.print("/");
  if (t.month < 10) lcd.print("0");
  lcd.print(t.month);
  lcd.print("/20");
  if (t.year < 10) lcd.print("0");
  lcd.print(t.year);
  lcd.print(" ");

  // Line 2: time
  lcd.setCursor(0, 1);
  lcd.print("Time ");
  if (t.hours < 10) lcd.print("0");
  lcd.print(t.hours);
  lcd.print(":");
  if (t.minutes < 10) lcd.print("0");
  lcd.print(t.minutes);
  lcd.print(":");
  if (t.seconds < 10) lcd.print("0");
  lcd.print(t.seconds);
  lcd.print("   ");
}

// ================== RADIO FUNCTIONS ==================
void tuneToCurrentStation() {
  int frequency = stationFreqs[stationIndex];

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("Tuning...");

  lcd.setCursor(0, 1);
  lcd.print(frequency / 100.0, 1);
  lcd.print(" MHz");

  // Actually commands the Si4703 to change station
  rx.setFrequency(frequency);
  delay(1000);

  rx.setVolume(volume);

  lastTunedStation = stationIndex;

  showRadioLCD();

  Serial.print("Tuned to: ");
  Serial.print(stationNames[stationIndex]);
  Serial.print(" ");
  Serial.print(frequency / 100.0, 1);
  Serial.println(" MHz");
}

void nextStation() {
  stationIndex++;
  if (stationIndex >= stationCount) stationIndex = 0;

  showSelectedLCD();

  // Delays the actual tune slightly so fast encoder movement does not spam the radio chip
  pendingTune = true;
  tuneRequestTime = millis();
}

void previousStation() {
  stationIndex--;
  if (stationIndex < 0) stationIndex = stationCount - 1;

  showSelectedLCD();

  pendingTune = true;
  tuneRequestTime = millis();
}

void changeVolume(int amount) {
  volume += amount;

  if (volume > 15) volume = 15;
  if (volume < 0) volume = 0;

  rx.setVolume(volume);
  showVolumeLCD();

  Serial.print("Volume: ");
  Serial.println(volume);
}

void changeMode() {
  mode++;
  if (mode > 4) mode = 0;

  lcd.clear();

  if (mode == 0) showRadioLCD();
  else if (mode == 1) showVolumeLCD();
  else if (mode == 2) showDistanceLCD();
  else if (mode == 3) showTempHumidityLCD();
  else if (mode == 4) showTimeLCD();

  Serial.print("Mode: ");
  Serial.println(mode);
}

// ================== SETUP ==================
void setup() {
  Serial.begin(9600);
  Wire.begin();

  pinMode(CLK, INPUT);
  pinMode(DT, INPUT);
  pinMode(SW, INPUT_PULLUP);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(IR_PIN, INPUT);

  lastCLK = digitalRead(CLK);

  lcd.begin(16, 2);
  lcd.clear();
  lcd.print("System Ready");
  delay(1000);
  lcd.clear();

  // FM radio initialisation
  rx.setup(RESET_PIN, A4);
  delay(500);
  rx.setVolume(volume);
  tuneToCurrentStation();

  // HTU21D temperature/humidity sensor initialisation
  sensor.begin();

  // IR receiver initialisation
  IrReceiver.begin(IR_PIN);

  showRadioLCD();

  Serial.println("System Ready");
}

// ================== LOOP ==================
void loop() {

  // ================= IR CONTROL =================
  if (IrReceiver.decode()) {
    int code = IrReceiver.decodedIRData.command;

    Serial.print("IR Command: 0x");
    Serial.println(code, HEX);

    if (code == IR_VOL_UP) {
      changeVolume(1);
    }
    else if (code == IR_VOL_DOWN) {
      changeVolume(-1);
    }
    else if (code == IR_NEXT) {
      nextStation();
    }
    else if (code == IR_PREV) {
      previousStation();
    }
    else if (code == IR_MODE) {
      changeMode();
    }

    IrReceiver.resume(); // Prepares the receiver for the next button press
  }

  // ================= SERIAL CONTROL =================
  // Useful for testing without touching the hardware controls
  if (Serial.available()) {
    char cmd = Serial.read();

    if (cmd == '+') changeVolume(1);
    else if (cmd == '-') changeVolume(-1);
    else if (cmd == 'u') nextStation();
    else if (cmd == 'd') previousStation();
    else if (cmd == 'm') changeMode();
  }

  // ================= ROTARY ENCODER =================
  int currentCLK = digitalRead(CLK);

  // Detects one edge of the encoder signal to decide when a click/step happened
  if (currentCLK != lastCLK && currentCLK == LOW) {
    if (millis() - lastTurnTime > 5) {

      // DT compared with CLK tells rotation direction
      if (digitalRead(DT) != currentCLK) {
        if (mode == 0) nextStation();
        else if (mode == 1) changeVolume(1);
      } else {
        if (mode == 0) previousStation();
        else if (mode == 1) changeVolume(-1);
      }

      lastTurnTime = millis();
    }
  }

  lastCLK = currentCLK;

  // ================= DELAYED RADIO TUNE =================
  // Only retunes after a short wait, preventing repeated rapid setFrequency calls
  if (pendingTune && millis() - tuneRequestTime > 400) {
    pendingTune = false;

    if (stationIndex != lastTunedStation) {
      tuneToCurrentStation();
    }
  }

  // ================= MODE BUTTON =================
  if (digitalRead(SW) == LOW) {
    if (millis() - lastButtonPress > 300) {
      changeMode();
      lastButtonPress = millis();
    }
  }

  // ================= AUTO-UPDATING MODES =================
  // These modes need live updates, unlike radio/volume screens
  if (mode == 2 && millis() - lastDistanceUpdate > 500) {
    showDistanceLCD();
    lastDistanceUpdate = millis();
  }

  if (mode == 3 && millis() - lastSensorUpdate > 1000) {
    showTempHumidityLCD();
    lastSensorUpdate = millis();
  }

  if (mode == 4 && millis() - lastTimeUpdate > 500) {
    showTimeLCD();
    lastTimeUpdate = millis();
  }

  delay(5);
}