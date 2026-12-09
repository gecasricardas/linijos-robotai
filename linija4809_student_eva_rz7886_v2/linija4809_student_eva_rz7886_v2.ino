#include <EEPROM.h>

// MUX-based sensor reading for LGT8F328P robot
const uint8_t AppSensorCount = 16;
const uint8_t HwSensorCount = 16;
uint16_t sensorValues[AppSensorCount];
uint16_t sensorRaw[HwSensorCount];
uint16_t sensorCal[HwSensorCount];
uint16_t calMin[HwSensorCount];
uint16_t calMax[HwSensorCount];
uint16_t lastPosition = 0;
bool lineVisible = false;
uint8_t lastDetectedSide = 0;
bool outModeEnabled = false;
uint16_t maxOutTimeMs = 300;
bool outActive = false;
uint32_t outStartMs = 0;
bool liveMode = false;

float KP, KD, G, GP, EDF;
float KPbase, KDbase, Gbase, GPbase, EDFbase;
float RP, SLO, KOR;
float RPbase, SLObase, KORbase;
int16_t KPslider, KDslider, Gslider, GPslider, EDFslider;
int16_t RPslider, SLOslider, KORslider;

// EEPROM adresas - saugoti kaip INTEGER (×1,000,000) tam, kad išvengti float corruption
#define ADDR_KPBASE 0
#define ADDR_RPBASE 4
#define ADDR_KDBASE 8
#define ADDR_GBASE 12
#define ADDR_GPBASE 16
#define ADDR_EDFBASE 20
#define ADDR_KPSLIDER 24    // Slider padėtis 0-100%
#define ADDR_RPSLIDER 26
#define ADDR_KDSLIDER 28
#define ADDR_GSLIDER 30
#define ADDR_GPSLIDER 32
#define ADDR_EDFSLIDER 34
#define ADDR_SLOBASE 36
#define ADDR_SLOSLIDER 38
#define ADDR_KORBASE 40
#define ADDR_KORSLIDER 42
#define ADDR_INIT_FLAG 44
#define ADDR_CALIB_FLAG 46
#define ADDR_CALIB_MIN 48
#define ADDR_CALIB_MAX (ADDR_CALIB_MIN + (HwSensorCount * 2))
#define ADDR_THPCT (ADDR_CALIB_MAX + (HwSensorCount * 2))
#define ADDR_OUTMODE (ADDR_THPCT + 2)
#define ADDR_OUTTIME (ADDR_OUTMODE + 2)
#define ADDR_MODE (ADDR_OUTTIME + 2)
#define ADDR_STEERINV (ADDR_MODE + 2)

// ------------------------------------------------------------
// Student robot profile (Android app compatible)
// 1) Set motor/EDF/LED pins for this robot
// 2) If no EDF, set USE_EDF to 0 (app still works; EDF slider ignored)
// ------------------------------------------------------------
#define USE_EDF 1
#define ROBOT_ID "Julius"

#ifndef LED_PIN
#define LED_PIN 13
#endif

#ifndef impeler
#define impeler 10
#endif

#ifndef IN1
#define IN1 3
#endif
#ifndef PWM1
#define PWM1 6
#endif
#ifndef IN2
#define IN2 11
#endif
#ifndef PWM2
#define PWM2 5
#endif
#define MOTOR_DEADBAND 15

#define BTN1_PIN 9
#define BTN2_PIN 8
#define MUX_S0 A3
#define MUX_S1 A2
#define MUX_S2 A4
#define MUX_S3 A5
#define MUX_COM A1
#define OBSTACLE_PIN A0
#define MODE_ADV 0
#define MODE_BASIC 1

bool start = false;
bool edfReady = false;
int currentEDF = 0;
int lastError = 0;
bool hasCalibration = false;
bool ramping = false;
uint32_t startMs = 0;
uint16_t rampTime = 0;
int G_min = 0;
int cornerErr = 0;
bool dragMode = false;
bool dragStopping = false;
uint32_t dragStopMs = 0;
uint32_t dragStartMs = 0;
uint16_t dragDecelTime = 300;
bool motorTestActive = false;
bool edfTestActive = false;
uint32_t motorTestStartMs = 0;
uint32_t edfTestLastMs = 0;
int edfTestCurrent = 0;
const uint16_t dragBlackThreshold = 180;
const uint16_t dragStartDelayMs = 5000;
const int CENTER_POS = ((int)HwSensorCount - 1) * 1000 / 2;
uint8_t thresholdPercent = 75;
uint8_t currentMode = MODE_ADV;
bool steerInvert = false;

// Function prototypes
void initializeEEPROM();
void loadSettings();
void saveSettings();
void loadCalibration();
void saveCalibration();
void sendValues();
void updateDerived();
void forward(int m1, int m2);
void handleCommand(const String &symbol);
void blinkSOS();
void adjustCalibrationForLift();
uint16_t readLinePosition();
void resetCalibration();
void calibrateSensors(uint16_t cycles, uint16_t waitMs);
void readSensors();
uint16_t readMuxSensor(uint8_t idx);
uint16_t mapCal(uint16_t raw, uint16_t mn, uint16_t mx);
const char* modeToken();
void setModeFromToken(const String &token);

void setup() {
  Serial.begin(9600);

  pinMode(LED_PIN, OUTPUT);
  pinMode(impeler, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(PWM1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(PWM2, OUTPUT);
  pinMode(BTN1_PIN, INPUT);
  pinMode(BTN2_PIN, INPUT);
  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  digitalWrite(impeler, 0);
  lastPosition = (uint16_t)CENTER_POS;

  // Tikrinti ar EEPROM inicijuotas
  byte initFlag;
  EEPROM.get(ADDR_INIT_FLAG, initFlag);
  
  if (initFlag != 0xAC) {
    // EEPROM neinicijuotas - nustatyti default values
    initializeEEPROM();
  }
  
  blinkSOS();
  loadSettings();
  loadCalibration();
  delay(500);
}

void initializeEEPROM() {
  // Nustatyti default parametrus
  KPbase = 0.5;   KDbase = 0.2;
  Gbase = 150.0;  GPbase = 200.0; EDFbase = 80.0;
  RPbase = 400.0; SLObase = 100.0; KORbase = 3000.0;
  
  // Slider padetis 100% (full value)
  KPslider = 100;  KDslider = 100;
  Gslider = 100;   GPslider = 100;  EDFslider = 100;
  RPslider = 100;  SLOslider = 100; KORslider = 100;
  thresholdPercent = 75;
  outModeEnabled = false;
  maxOutTimeMs = 300;
  currentMode = MODE_ADV;
  
  // Apskaiciuoti koeficientus
  KP = KPbase * KPslider / 100.0;
  KD = KDbase * KDslider / 100.0;
  G = Gbase * Gslider / 100.0;
  GP = GPbase * GPslider / 100.0;
  EDF = EDFbase * EDFslider / 100.0;
  RP = RPbase * RPslider / 100.0;
  SLO = SLObase * SLOslider / 100.0;
  KOR = KORbase * KORslider / 100.0;
  updateDerived();
  
  // Issaugoti i EEPROM
  saveSettings();
  
  // Pazymeti inicializuota - turi buti po saveSettings()
  EEPROM.put(ADDR_INIT_FLAG, 0xAC);
  
  // Rodoti indikatoriu
  for (int i = 0; i < 5; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(100);
    digitalWrite(LED_PIN, LOW);
    delay(100);
  }
  digitalWrite(LED_PIN, LOW);
}

void loop() {
  static String input;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') continue;
    if (c == ';') {
      String symbol = input;
      input = "";
      symbol.trim();
      if (symbol.length() > 0) {
        handleCommand(symbol);
      }
    } else {
      if (input.length() < 200) {
        input += c;
      } else {
        input = "";
      }
    }
  }
  if (liveMode) {
    uint16_t position = readLinePosition();
    if (!lineVisible) {
      position = lastDetectedSide ? (uint16_t)((HwSensorCount - 1) * 1000U) : 0;
    }
    outActive = false;
    for (uint8_t i = 0; i < AppSensorCount; i++) {
      sensorValues[i] = (i < HwSensorCount) ? sensorCal[i] : 0;
    }
    Serial.print("LIVE:");
    for (uint8_t i = 0; i < AppSensorCount; i++) {
      Serial.print(sensorValues[i]);
      Serial.print(" ");
    }
    Serial.print("POS:");
    Serial.print(position);
    Serial.print(';');
    delay(100);
    return;
  }

  if (motorTestActive) {
    int sp = constrain((int)G, 0, (int)GP);
    if (sp < 30) sp = 30;
    uint32_t phase = ((millis() - motorTestStartMs) / 3000UL) % 2UL;
    if (phase == 0) forward(sp, sp);
    else forward(-sp, -sp);
    if (USE_EDF) analogWrite(impeler, 0);
    return;
  }

  if (edfTestActive) {
    forward(0, 0);
    if (!USE_EDF) return;
    int target = constrain((int)EDF, 0, 255);
    if (target <= 0) {
      edfTestCurrent = 0;
      analogWrite(impeler, 0);
      return;
    }
    uint16_t useRamp = (rampTime > 0) ? rampTime : 150;
    uint16_t stepIntervalMs = 10;
    uint16_t steps = (useRamp + stepIntervalMs - 1) / stepIntervalMs;
    if (steps == 0) steps = 1;
    int step = (target + steps - 1) / steps;
    if (step < 1) step = 1;
    if (millis() - edfTestLastMs >= stepIntervalMs) {
      edfTestLastMs = millis();
      edfTestCurrent += step;
      if (edfTestCurrent > target) edfTestCurrent = target;
    }
    analogWrite(impeler, edfTestCurrent);
    return;
  }

  if (start && !edfReady) {
    if (!USE_EDF) {
      edfReady = true;
      startMs = millis();
      ramping = (rampTime > 0);
      return;
    }
    if (dragMode && dragStartMs != 0 && (millis() - dragStartMs) < dragStartDelayMs) {
      forward(0, 0);
      if (USE_EDF) analogWrite(impeler, 0);
      return;
    }

    int edfTarget = USE_EDF ? constrain((int)EDF, 0, 255) : 0;
    if (edfTarget <= 0) {
      currentEDF = 0;
      if (USE_EDF) analogWrite(impeler, 0);
      edfReady = true;
      startMs = millis();
      ramping = (rampTime > 0);
      return;
    }

    const uint16_t edfRampMs = 120; // very short EDF spin-up
    const uint16_t stepIntervalMs = 10;
    uint16_t steps = (edfRampMs + stepIntervalMs - 1) / stepIntervalMs;
    if (steps == 0) steps = 1;

    int step = (edfTarget + steps - 1) / steps;
    if (step < 1) step = 1;

    currentEDF += step;
    if (currentEDF > edfTarget) currentEDF = edfTarget;
    if (USE_EDF) analogWrite(impeler, currentEDF);

    if (currentEDF >= edfTarget) {
      edfReady = true;
      startMs = millis();
      ramping = (rampTime > 0);
    }

    delay(stepIntervalMs);
    return;
  }

  if (start && edfReady) {
    bool advMode = (currentMode == MODE_ADV);
    if (!USE_EDF) {
      currentEDF = 0;
    }
    if (dragMode && dragStartMs != 0 && (millis() - dragStartMs) < dragStartDelayMs) {
      forward(0, 0);
      return;
    }
    uint16_t position = readLinePosition();
    if (!lineVisible) {
      position = lastDetectedSide ? (uint16_t)((HwSensorCount - 1) * 1000U) : 0;
    }
    for (uint8_t i = 0; i < AppSensorCount; i++) {
      sensorValues[i] = (i < HwSensorCount) ? sensorCal[i] : 0;
    }

    if (advMode && outModeEnabled && !lineVisible) {
      if (!outActive) {
        outActive = true;
        outStartMs = millis();
      }
      if (maxOutTimeMs > 0 && (millis() - outStartMs) >= maxOutTimeMs) {
        forward(0, 0);
        if (USE_EDF) analogWrite(impeler, 0);
        start = false;
        outActive = false;
        return;
      }
      int outSpeed = (int)GP;
      if (outSpeed < 0) outSpeed = -outSpeed;
      if (outSpeed > 255) outSpeed = 255;
      int m1 = lastDetectedSide ? outSpeed : -outSpeed;
      int m2 = lastDetectedSide ? -outSpeed : outSpeed;
      forward(m1, m2);
      return;
    } else {
      outActive = false;
    }

    int error = position - CENTER_POS;

    int motorSpeed = KP * error + KD * (error - lastError);
    if (steerInvert) motorSpeed = -motorSpeed;
    lastError = error;

    if (dragMode && !dragStopping) {
      int centerCount = 0;
      uint8_t c0 = (HwSensorCount >= 4) ? (HwSensorCount / 2 - 2) : 0;
      for (uint8_t i = c0; i < c0 + 4 && i < HwSensorCount; i++) {
        if (sensorValues[i] > dragBlackThreshold) centerCount++;
      }
      bool allWhite = true;
      for (uint8_t i = 0; i < HwSensorCount; i++) {
        if (sensorValues[i] > dragBlackThreshold) {
          allWhite = false;
          break;
        }
      }
      if (centerCount >= 4 || allWhite) {
        dragStopping = true;
        dragStopMs = millis();
      }
    }

    if (dragStopping) {
      uint32_t t = millis() - dragStopMs;
      if (t >= dragDecelTime) {
        forward(0, 0);
        if (USE_EDF) analogWrite(impeler, 0);
        start = false;
        dragStopping = false;
        return;
      }
      float x = (float)t / (float)dragDecelTime;
      float s = x * x * (3.0f - 2.0f * x);
      int G_brake = (int)((float)G * (1.0f - s));
      int m1Speed = G_brake - motorSpeed;
      int m2Speed = G_brake + motorSpeed;
      m1Speed = constrain(m1Speed, -GP, GP);
      m2Speed = constrain(m2Speed, -GP, GP);
      forward(m1Speed, m2Speed);
      return;
    }

    int G_eff = (int)G;
    if (advMode && ramping) {
      if (rampTime == 0) {
        ramping = false;
      } else {
        uint32_t t = millis() - startMs;
        if (t >= rampTime) {
          ramping = false;
        } else {
          float x = (float)t / (float)rampTime;
          float s = x * x * (3.0f - 2.0f * x);
          G_eff = (int)((float)G * s);
        }
      }
    }

    int aerr = abs(error);
    if (advMode && cornerErr > 0 && aerr > cornerErr && cornerErr < CENTER_POS) {
      long aa = constrain((long)aerr, cornerErr, CENTER_POS);
      G_eff = (int)G - (int)(((long)((int)G - (int)G_min) * (aa - cornerErr)) / (CENTER_POS - cornerErr));
      if (G_eff < G_min) G_eff = G_min;
    }

    int m1Speed = G_eff - motorSpeed;
    int m2Speed = G_eff + motorSpeed;

    m1Speed = constrain(m1Speed, -GP, GP);
    m2Speed = constrain(m2Speed, -GP, GP);

    forward(m1Speed, m2Speed);
  }
}

void handleCommand(const String &symbol) {
  if (symbol == "START") {
    motorTestActive = false;
    edfTestActive = false;
    start = true;
    edfReady = false;
    currentEDF = 0;
    liveMode = false;
    ramping = true;
    startMs = 0;
    dragStopping = false;
    dragStartMs = millis();
    outActive = false;
  } else if (symbol == "STOP") {
    motorTestActive = false;
    edfTestActive = false;
    start = false;
    edfReady = false;
    forward(0, 0);
    if (USE_EDF) analogWrite(impeler, 0);
    digitalWrite(LED_PIN, LOW);
    liveMode = false;
    ramping = false;
    lastError = 0;
    dragStopping = false;
    dragStartMs = 0;
    outActive = false;
  } else if (symbol == "CALIBRATE") {
    Serial.print("CAL:START;");
    resetCalibration();
    for (uint16_t i = 0; i < 100; i++) {
      readSensors();
      for (uint8_t s = 0; s < HwSensorCount; s++) {
        uint16_t v = sensorRaw[s];
        if (v < calMin[s]) calMin[s] = v;
        if (v > calMax[s]) calMax[s] = v;
      }
      digitalWrite(LED_PIN, HIGH);
      delay(50);
      digitalWrite(LED_PIN, LOW);
      delay(50);
      if ((i % 10) == 0) {
        int pct = (int)((i * 100UL) / 99);
        Serial.print("CAL:PROG:");
        Serial.print(pct);
        Serial.print(";");
      }
    }
    hasCalibration = true;
    adjustCalibrationForLift();
    Serial.print("CAL:DONE;");
    
    Serial.print("MIN:");
    for (uint8_t i = 0; i < AppSensorCount; i++) {
      Serial.print((i < HwSensorCount) ? calMin[i] : 0);
      Serial.print(" ");
    }
    Serial.print(";");

    Serial.print("MAX:");
    for (uint8_t i = 0; i < AppSensorCount; i++) {
      Serial.print((i < HwSensorCount) ? calMax[i] : 0);
      Serial.print(" ");
    }
    Serial.print(";");
  } else if (symbol == "LIVE_ON") {
    if (!start) {
      liveMode = true;
    }
  } else if (symbol == "LIVE_OFF") {
    liveMode = false;
  } else if (symbol == "DRAG_ON") {
    dragMode = true;
    dragStopping = false;
  } else if (symbol == "DRAG_OFF") {
    dragMode = false;
    dragStopping = false;
  } else if (symbol == "SAVE") {
    saveSettings();
    if (hasCalibration) {
      saveCalibration();
    }
  } else if (symbol == "GV") {
    sendValues();
  } else if (symbol == "GET") {
    sendValues();
  } else if (symbol == "SET") {
    saveSettings();
  } else if (symbol.startsWith("MODE:")) {
    setModeFromToken(symbol.substring(5));
    Serial.print("OK:MODE;");
  } else if (symbol == "MTEST_ON") {
    motorTestActive = true;
    edfTestActive = false;
    start = false;
    edfReady = false;
    dragStopping = false;
    liveMode = false;
    forward(0, 0);
    if (USE_EDF) analogWrite(impeler, 0);
    motorTestStartMs = millis();
    Serial.print("OK:MTEST_ON;");
  } else if (symbol == "MTEST_OFF") {
    motorTestActive = false;
    forward(0, 0);
    Serial.print("OK:MTEST_OFF;");
  } else if (symbol == "EDFTEST_ON") {
    edfTestActive = true;
    motorTestActive = false;
    start = false;
    edfReady = false;
    dragStopping = false;
    liveMode = false;
    forward(0, 0);
    edfTestCurrent = 0;
    edfTestLastMs = millis();
    Serial.print("OK:EDFTEST_ON;");
  } else if (symbol == "EDFTEST_OFF") {
    edfTestActive = false;
    edfTestCurrent = 0;
    if (USE_EDF) analogWrite(impeler, 0);
    Serial.print("OK:EDFTEST_OFF;");
  } else {
        // Priimti tik bazines reiksmes ir slider padetis
    if (symbol.startsWith("KPBASE:")) {
      KPbase = symbol.substring(7).toFloat();
    } else if (symbol.startsWith("KDBASE:")) {
      KDbase = symbol.substring(7).toFloat();
    } else if (symbol.startsWith("GBASE:")) {
      Gbase = symbol.substring(6).toFloat();
    } else if (symbol.startsWith("GPBASE:")) {
      GPbase = symbol.substring(7).toFloat();
    } else if (symbol.startsWith("EDFBASE:")) {
      EDFbase = symbol.substring(8).toFloat();
    } else if (symbol.startsWith("RPBASE:")) {
      RPbase = symbol.substring(7).toFloat();
    } else if (symbol.startsWith("SLOBASE:")) {
      SLObase = symbol.substring(8).toFloat();
    } else if (symbol.startsWith("KORBASE:")) {
      KORbase = symbol.substring(8).toFloat();
    } else if (symbol.startsWith("THPCT:")) {
      thresholdPercent = (uint8_t)constrain(symbol.substring(6).toInt(), 0, 100);
    } else if (symbol.startsWith("OUTMODE:")) {
      outModeEnabled = symbol.substring(8).toInt() != 0;
    } else if (symbol.startsWith("OUTTIME:")) {
      maxOutTimeMs = (uint16_t)constrain(symbol.substring(8).toInt(), 0, 5000);
    } else if (symbol.startsWith("STEERINV:")) {
      steerInvert = (symbol.substring(9).toInt() != 0);
    }
    // Slider padetis (0-100%)
    else if (symbol.startsWith("KPSLIDER:")) {
      KPslider = symbol.substring(9).toInt();
    } else if (symbol.startsWith("KDSLIDER:")) {
      KDslider = symbol.substring(9).toInt();
    } else if (symbol.startsWith("GSLIDER:")) {
      Gslider = symbol.substring(8).toInt();
    } else if (symbol.startsWith("GPSLIDER:")) {
      GPslider = symbol.substring(9).toInt();
    } else if (symbol.startsWith("EDFSLIDER:")) {
      EDFslider = symbol.substring(10).toInt();
    } else if (symbol.startsWith("RPSLIDER:")) {
      RPslider = symbol.substring(9).toInt();
    } else if (symbol.startsWith("SLOSLIDER:")) {
      SLOslider = symbol.substring(10).toInt();
    } else if (symbol.startsWith("KORSLIDER:")) {
      KORslider = symbol.substring(10).toInt();
    }
    
    // Apskaiciuoti koeficientus is baziniu reiksmiu ir slider padeties
    KP = KPbase * KPslider / 100.0;
    KD = KDbase * KDslider / 100.0;
    G = Gbase * Gslider / 100.0;
    GP = GPbase * GPslider / 100.0;
    EDF = EDFbase * EDFslider / 100.0;
    RP = RPbase * RPslider / 100.0;
    SLO = SLObase * SLOslider / 100.0;
    KOR = KORbase * KORslider / 100.0;
    updateDerived();
  }
}

void forward(int m1, int m2) {
  if (abs(m1) < MOTOR_DEADBAND) m1 = 0;
  if (abs(m2) < MOTOR_DEADBAND) m2 = 0;

  if (m1 == 0) {
    // Hard brake: abu isejimai aktyvus stabdymui
    digitalWrite(IN1, HIGH);
    digitalWrite(PWM1, HIGH);
  } else if (m1 > 0) {
    digitalWrite(IN1, LOW);
    analogWrite(PWM1, m1);
  } else {
    digitalWrite(PWM1, LOW);
    analogWrite(IN1, -m1);
  }

  if (m2 == 0) {
    // Hard brake: abu isejimai aktyvus stabdymui
    digitalWrite(IN2, HIGH);
    digitalWrite(PWM2, HIGH);
  } else if (m2 > 0) {
    digitalWrite(IN2, LOW);
    analogWrite(PWM2, m2);
  } else {
    digitalWrite(PWM2, LOW);
    analogWrite(IN2, -m2);
  }
}

void sendValues() {
  // Siunciame TIK bazines reiksmes ir slider padetis (0-100%)
  Serial.print("ROBOT:");
  Serial.print(ROBOT_ID);
  Serial.print(";");
  Serial.print("MODE:");
  Serial.print(modeToken());
  Serial.print(";");

  Serial.print("HAS_EDF:1;");

  Serial.print("SC:");
  Serial.print(HwSensorCount);
  Serial.print(";");

  Serial.print("KPBASE:");
  Serial.print(KPbase, 6);
  Serial.print(";");
  
  Serial.print("KDBASE:");
  Serial.print(KDbase, 6);
  Serial.print(";");
  
  Serial.print("GBASE:");
  Serial.print((int)Gbase);
  Serial.print(";");
  
  Serial.print("GPBASE:");
  Serial.print((int)GPbase);
  Serial.print(";");
  
  Serial.print("EDFBASE:");
  Serial.print((int)EDFbase);
  Serial.print(";");

  Serial.print("RPBASE:");
  Serial.print((int)RPbase);
  Serial.print(";");

  Serial.print("SLOBASE:");
  Serial.print((int)SLObase);
  Serial.print(";");

  Serial.print("KORBASE:");
  Serial.print((int)KORbase);
  Serial.print(";");

  Serial.print("KPSLIDER:");
  Serial.print(KPslider);
  Serial.print(";");
  
  Serial.print("KDSLIDER:");
  Serial.print(KDslider);
  Serial.print(";");
  
  Serial.print("GSLIDER:");
  Serial.print(Gslider);
  Serial.print(";");
  
  Serial.print("GPSLIDER:");
  Serial.print(GPslider);
  Serial.print(";");
  
  Serial.print("EDFSLIDER:");
  Serial.print(EDFslider);
  Serial.print(";");

  Serial.print("RPSLIDER:");
  Serial.print(RPslider);
  Serial.print(";");

  Serial.print("SLOSLIDER:");
  Serial.print(SLOslider);
  Serial.print(";");

  Serial.print("KORSLIDER:");
  Serial.print(KORslider);
  Serial.print(";");

  Serial.print("THPCT:");
  Serial.print((int)thresholdPercent);
  Serial.print(";");

  Serial.print("OUTMODE:");
  Serial.print(outModeEnabled ? 1 : 0);
  Serial.print(";");

  Serial.print("OUTTIME:");
  Serial.print((int)maxOutTimeMs);
  Serial.print(";");

  Serial.print("STEERINV:");
  Serial.print(steerInvert ? 1 : 0);
  Serial.print(";");
}

void updateDerived() {
  rampTime = (uint16_t)constrain((int)RP, 0, 600);
  cornerErr = constrain((int)KOR, 0, CENTER_POS);

  float slo = SLO;
  if (slo < 0.0) slo = 0.0;
  if (slo > 100.0) slo = 100.0;
  float gminPct = 100.0f - (slo * 0.5f);
  G_min = (int)(G * gminPct / 100.0f);
  if (G_min < 0) G_min = 0;
  if (G_min > (int)GP) G_min = (int)GP;

  // Drag stop time is tied to SLO: 0..100 -> 150..600 ms
  dragDecelTime = (uint16_t)constrain((int)(150 + (slo * 4.5f)), 150, 600);
}

void blinkSOS() {
  auto dot = []() {
    digitalWrite(LED_PIN, HIGH);
    delay(150);
    digitalWrite(LED_PIN, LOW);
    delay(150);
  };
  auto dash = []() {
    digitalWrite(LED_PIN, HIGH);
    delay(450);
    digitalWrite(LED_PIN, LOW);
    delay(150);
  };

  // SOS: ... --- ...
  for (int i = 0; i < 3; i++) dot();
  delay(300);
  for (int i = 0; i < 3; i++) dash();
  delay(300);
  for (int i = 0; i < 3; i++) dot();
  delay(600);
}

void saveCalibration() {
  EEPROM.put(ADDR_CALIB_FLAG, (byte)0xAC);
  for (uint8_t i = 0; i < HwSensorCount; i++) {
    int addrMin = ADDR_CALIB_MIN + (i * 2);
    int addrMax = ADDR_CALIB_MAX + (i * 2);
    EEPROM.put(addrMin, calMin[i]);
    EEPROM.put(addrMax, calMax[i]);
  }
}

void loadCalibration() {
  byte calibFlag = 0;
  EEPROM.get(ADDR_CALIB_FLAG, calibFlag);
  if (calibFlag != 0xAC) return;

  for (uint8_t i = 0; i < HwSensorCount; i++) {
    int addrMin = ADDR_CALIB_MIN + (i * 2);
    int addrMax = ADDR_CALIB_MAX + (i * 2);
    EEPROM.get(addrMin, calMin[i]);
    EEPROM.get(addrMax, calMax[i]);
  }
  adjustCalibrationForLift();
  hasCalibration = true;
}

void adjustCalibrationForLift() {
  // EVA-style: keep calibration as measured.
}

uint16_t readMuxSensor(uint8_t idx) {
  digitalWrite(MUX_S0, (idx & 0x01) ? HIGH : LOW);
  digitalWrite(MUX_S1, (idx & 0x02) ? HIGH : LOW);
  digitalWrite(MUX_S2, (idx & 0x04) ? HIGH : LOW);
  digitalWrite(MUX_S3, (idx & 0x08) ? HIGH : LOW);
  delayMicroseconds(50);
  analogRead(MUX_COM);  // Dummy read after channel switch (settling)
  delayMicroseconds(50);

  uint16_t acc = 0;
  for (uint8_t k = 0; k < 4; k++) {
    acc += (uint16_t)analogRead(MUX_COM);
  }
  return (uint16_t)((acc / 4) >> 2);  // 10-bit -> 8-bit
}

void readSensors() {
  for (uint8_t i = 0; i < HwSensorCount; i++) {
    sensorRaw[i] = readMuxSensor(i);
  }
}

uint16_t mapCal(uint16_t raw, uint16_t mn, uint16_t mx) {
  if (mx <= mn) return 0;
  uint16_t range = (uint16_t)(mx - mn);
  // THPCT=0 -> disable thresholding, use full calibrated range.
  if (thresholdPercent == 0) {
    if (raw <= mn) return 0;
    if (raw >= mx) return 255;
    uint32_t v0 = ((uint32_t)(raw - mn) * 255U) / (uint32_t)range;
    if (v0 > 255U) v0 = 255U;
    return (uint16_t)v0;
  }
  uint16_t th = mn + (uint16_t)(((uint32_t)range * (uint32_t)thresholdPercent) / 100U);
  if (th >= mx) th = (mx > 0) ? (mx - 1) : 0;
  if (raw <= th) return 0;
  uint16_t denom = (uint16_t)(mx - th);
  if (denom == 0) return 255;
  uint32_t v = ((uint32_t)(raw - th) * 255U) / (uint32_t)denom;
  if (v > 255U) v = 255U;
  return (uint16_t)v;
}

uint16_t readLinePosition() {
  readSensors();

  uint32_t total = 0;
  uint32_t weighted = 0;
  for (uint8_t i = 0; i < HwSensorCount; i++) {
    uint16_t cv = mapCal(sensorRaw[i], calMin[i], calMax[i]);
    sensorCal[i] = cv;
    total += cv;
    weighted += (uint32_t)cv * (uint32_t)(i * 1000U);
  }

  lineVisible = (total != 0);
  if (lineVisible) {
    if (sensorCal[0] || sensorCal[1]) {
      lastDetectedSide = 0;
    } else if (sensorCal[HwSensorCount - 1] || sensorCal[HwSensorCount - 2]) {
      lastDetectedSide = 1;
    }
  }
  if (total == 0) return 0;
  lastPosition = (uint16_t)(weighted / total);
  return lastPosition;
}

void resetCalibration() {
  for (uint8_t i = 0; i < HwSensorCount; i++) {
    calMin[i] = 255;
    calMax[i] = 0;
  }
}

void calibrateSensors(uint16_t cycles, uint16_t waitMs) {
  resetCalibration();
  for (uint16_t i = 0; i < cycles; i++) {
    readSensors();
    for (uint8_t s = 0; s < HwSensorCount; s++) {
      uint16_t v = sensorRaw[s];
      if (v < calMin[s]) calMin[s] = v;
      if (v > calMax[s]) calMax[s] = v;
    }
    delay(waitMs);
  }
}

void saveSettings() {
  // Saugoti bazines reiksmes ir slider padetis
  int32_t kpbase_int = (int32_t)(KPbase * 1000000);
  int32_t kdbase_int = (int32_t)(KDbase * 1000000);
  int16_t gbase_int = (int16_t)Gbase;
  int16_t gpbase_int = (int16_t)GPbase;
  int16_t edfbase_int = (int16_t)EDFbase;
  int16_t rpbase_int = (int16_t)RPbase;
  int16_t slobase_int = (int16_t)SLObase;
  int16_t korbase_int = (int16_t)KORbase;
  
  // Slider padetis (0-100%)
  int16_t kpslider_int = (int16_t)KPslider;
  int16_t kdslider_int = (int16_t)KDslider;
  int16_t gslider_int = (int16_t)Gslider;
  int16_t gpslider_int = (int16_t)GPslider;
  int16_t edfslider_int = (int16_t)EDFslider;
  int16_t rpslider_int = (int16_t)RPslider;
  int16_t sloslider_int = (int16_t)SLOslider;
  int16_t korslider_int = (int16_t)KORslider;
  int16_t thpct_int = (int16_t)thresholdPercent;
  int16_t outmode_int = (int16_t)(outModeEnabled ? 1 : 0);
  int16_t outtime_int = (int16_t)maxOutTimeMs;
  int16_t mode_int = (int16_t)currentMode;
  int16_t steerinv_int = (int16_t)(steerInvert ? 1 : 0);
  
  EEPROM.put(ADDR_KPBASE, kpbase_int);
  EEPROM.put(ADDR_KDBASE, kdbase_int);
  EEPROM.put(ADDR_GBASE, gbase_int);
  EEPROM.put(ADDR_GPBASE, gpbase_int);
  EEPROM.put(ADDR_EDFBASE, edfbase_int);
  EEPROM.put(ADDR_RPBASE, rpbase_int);
  EEPROM.put(ADDR_SLOBASE, slobase_int);
  EEPROM.put(ADDR_KORBASE, korbase_int);
  EEPROM.put(ADDR_KPSLIDER, kpslider_int);
  EEPROM.put(ADDR_KDSLIDER, kdslider_int);
  EEPROM.put(ADDR_GSLIDER, gslider_int);
  EEPROM.put(ADDR_GPSLIDER, gpslider_int);
  EEPROM.put(ADDR_EDFSLIDER, edfslider_int);
  EEPROM.put(ADDR_RPSLIDER, rpslider_int);
  EEPROM.put(ADDR_SLOSLIDER, sloslider_int);
  EEPROM.put(ADDR_KORSLIDER, korslider_int);
  EEPROM.put(ADDR_THPCT, thpct_int);
  EEPROM.put(ADDR_OUTMODE, outmode_int);
  EEPROM.put(ADDR_OUTTIME, outtime_int);
  EEPROM.put(ADDR_MODE, mode_int);
  EEPROM.put(ADDR_STEERINV, steerinv_int);
}

void loadSettings() {
  // Nuskaityti bazinius ir slider padetis
  int32_t kpbase_int, kdbase_int;
  int16_t gbase_int, gpbase_int, edfbase_int;
  int16_t rpbase_int, slobase_int, korbase_int;
  int16_t kpslider_int, kdslider_int;
  int16_t gslider_int, gpslider_int, edfslider_int;
  int16_t rpslider_int, sloslider_int, korslider_int;
  int16_t thpct_int;
  int16_t outmode_int;
  int16_t outtime_int;
  int16_t mode_int;
  int16_t steerinv_int;
  
  EEPROM.get(ADDR_KPBASE, kpbase_int);
  EEPROM.get(ADDR_KDBASE, kdbase_int);
  EEPROM.get(ADDR_GBASE, gbase_int);
  EEPROM.get(ADDR_GPBASE, gpbase_int);
  EEPROM.get(ADDR_EDFBASE, edfbase_int);
  EEPROM.get(ADDR_RPBASE, rpbase_int);
  EEPROM.get(ADDR_SLOBASE, slobase_int);
  EEPROM.get(ADDR_KORBASE, korbase_int);
  EEPROM.get(ADDR_KPSLIDER, kpslider_int);
  EEPROM.get(ADDR_KDSLIDER, kdslider_int);
  EEPROM.get(ADDR_GSLIDER, gslider_int);
  EEPROM.get(ADDR_GPSLIDER, gpslider_int);
  EEPROM.get(ADDR_EDFSLIDER, edfslider_int);
  EEPROM.get(ADDR_RPSLIDER, rpslider_int);
  EEPROM.get(ADDR_SLOSLIDER, sloslider_int);
  EEPROM.get(ADDR_KORSLIDER, korslider_int);
  EEPROM.get(ADDR_THPCT, thpct_int);
  EEPROM.get(ADDR_OUTMODE, outmode_int);
  EEPROM.get(ADDR_OUTTIME, outtime_int);
  EEPROM.get(ADDR_MODE, mode_int);
  EEPROM.get(ADDR_STEERINV, steerinv_int);
  
  KPbase = kpbase_int / 1000000.0;
  KDbase = kdbase_int / 1000000.0;
  Gbase = gbase_int;
  GPbase = gpbase_int;
  EDFbase = edfbase_int;
  RPbase = rpbase_int;
  SLObase = slobase_int;
  KORbase = korbase_int;
  KPslider = kpslider_int;
  KDslider = kdslider_int;
  Gslider = gslider_int;
  GPslider = gpslider_int;
  EDFslider = edfslider_int;
  RPslider = rpslider_int;
  SLOslider = sloslider_int;
  KORslider = korslider_int;
  thresholdPercent = (thpct_int >= 0 && thpct_int <= 100) ? (uint8_t)thpct_int : 75;
  outModeEnabled = (outmode_int != 0);
  maxOutTimeMs = (outtime_int >= 0 && outtime_int <= 5000) ? (uint16_t)outtime_int : 300;
  currentMode = (mode_int == MODE_BASIC) ? MODE_BASIC : MODE_ADV;
  steerInvert = (steerinv_int != 0);
  
  // Apskaiciuoti koeficientus
  KP = KPbase * KPslider / 100.0;
  KD = KDbase * KDslider / 100.0;
  G = Gbase * Gslider / 100.0;
  GP = GPbase * GPslider / 100.0;
  EDF = EDFbase * EDFslider / 100.0;
  RP = RPbase * RPslider / 100.0;
  SLO = SLObase * SLOslider / 100.0;
  KOR = KORbase * KORslider / 100.0;
  updateDerived();
}

const char* modeToken() {
  if (currentMode == MODE_BASIC) return "BASIC";
  return "ADV";
}

void setModeFromToken(const String &token) {
  String t = token;
  t.trim();
  t.toUpperCase();
  currentMode = (t == "BASIC") ? MODE_BASIC : MODE_ADV;
  saveSettings();
}

