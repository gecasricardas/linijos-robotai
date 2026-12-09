// student_8_leila_outreact_nano (2026-12-09)
// Mokyklinis robotas: Arduino Nano (ATmega328P), 8 jutikliai A5,A4,A3,A2,A1,A0,A7,A6, RZ7886 + turbina.
// Pagrindas: Leila/leila_multi_eva_4809_outreact_v2 (pilnas RGlinijajava programeles protokolas,
// OUTREACT, OUTTIME ir kt.). Pakeista tik: SensorCount=8, pinai (IN1=9, PWM1=5, IN2=3, PWM2=6,
// impeler=10, LED=13), ADC skaitymas (ATmega328P ADCH, 8 bitai) ir ROBOT_ID.
// Experimental branch for faster EVA-style sensor reading without MUX and without QTR library.
//
// v2 (2026-10-21) pataisymai, palyginti su leila_multi_eva_4809_outreact:
//  1. OUTTIME dabar tikrai riboja sukimąsi vietoje: pasibaigus laikui robotas
//     nebesisuka iš naujo, o važiuoja PID'u link paskutinės pusės, kol vėl pamato liniją.
//  2. KP/KD > 32.7 nebeperpildo 16 bitų int (anksčiau virsdavo šiukšlėmis / 0).
//  3. Saugiklis: įprastame važiavime linijos nematant LINE_LOST_STOP_MS (1 s) robotas sustoja.
//     Jei įjungtas Out Mode, riba ne mažesnė nei OUTTIME + OUTACTMS + 300 ms.
//  4. OUTREACT = 1 (Stop) dabar tikrai stabdo (hardStopMotors), o ne laisva eiga.
//  5. OUTREACT reakcijos metu skaitomi jutikliai: pamačius liniją reakcija baigiama anksčiau.
//  6. Po sukimosi / reakcijos / starto D dalis pradedama iš naujo (be šuolio).
// Protokolas su programėle ir EEPROM išdėstymas nepakeisti.
#include <EEPROM.h>

const uint8_t SensorCount = 8;
uint16_t sensorValues[SensorCount];
uint16_t sensorRawEva[SensorCount];
uint16_t calMinEva[SensorCount];
uint16_t calMaxEva[SensorCount];
const uint8_t sensorPinsEva[SensorCount] = {
  A5, A4, A3, A2, A1, A0, A7, A6
};
bool liveMode = false;
uint8_t thresholdPercent = 75;
uint16_t lastPosition = 0;
bool lineVisible = false;
uint8_t lastDetectedSide = 0;
bool outModeEnabled = false;
uint16_t maxOutTimeMs = 300;
bool outActive = false;
uint32_t outStartMs = 0;
uint8_t outReactionMode = 0;
uint16_t outActionTimeMs = 70;
uint8_t outReverseSpeed = 90;
uint16_t straightDetectTimeMs = 250;
uint16_t straightErrorLimit = 800;
bool outActionActive = false;
uint32_t outActionStartMs = 0;
bool straightTracking = false;
bool wasStraightQualified = false;
uint32_t straightStartMs = 0;
uint32_t lastStraightQualifiedMs = 0;
const uint16_t straightQualifiedMemoryMs = 250;

// --- v2 ---
bool outTimedOut = false;                 // OUTTIME baigėsi – nebesisukti, kol vėl pamatysim liniją
bool resetDerivative = true;              // kitame PID žingsnyje lastError = error (be D šuolio)
uint32_t lineLostStartMs = 0;             // nuo kada linija nematoma (0 = matoma)
const uint16_t LINE_LOST_STOP_MS = 1000;  // saugiklis: tiek ms nematant linijos – stabdyti (0 = išjungta)

float KP, KD, G, GP, EDF;
float KPbase, KDbase, Gbase, GPbase, EDFbase;
float RP, SLO, KOR;
float RPbase, SLObase, KORbase;
int16_t KPslider, KDslider, Gslider, GPslider, EDFslider;
int16_t RPslider, SLOslider, KORslider;
int16_t KP_x1000 = 0;
int16_t KD_x1000 = 0;
int16_t G_i = 0;
int16_t GP_i = 0;
int16_t EDF_i = 0;
int16_t SLO_i = 0;
int16_t KOR_i = 0;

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
#define ADDR_CALIB_MAX (ADDR_CALIB_MIN + (SensorCount * 2))
#define ADDR_THPCT (ADDR_CALIB_MAX + (SensorCount * 2))
#define ADDR_OUTMODE (ADDR_THPCT + 2)
#define ADDR_OUTTIME (ADDR_OUTMODE + 2)
#define ADDR_DRAGSTART (ADDR_OUTTIME + 2)
#define ADDR_MODE (ADDR_DRAGSTART + 2)
#define ADDR_STEERINV (ADDR_MODE + 2)
#define ADDR_OUTREACT (ADDR_STEERINV + 2)
#define ADDR_OUTACTMS (ADDR_OUTREACT + 2)
#define ADDR_OUTREVSPEED (ADDR_OUTACTMS + 2)
#define ADDR_STRAIGHTMS (ADDR_OUTREVSPEED + 2)
#define ADDR_STRAIGHTSENS (ADDR_STRAIGHTMS + 2)
#define ADDR_STRAIGHTERR (ADDR_STRAIGHTSENS + 2)

#define LED_PIN 13
#define impeler 10
#define IN1 9
#define PWM1 5
#define IN2 3
#define PWM2 6
#define ROBOT_ID "Dipsis 2"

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
uint32_t dragWhiteStartMs = 0;
uint16_t dragDecelTime = 300;
bool motorTestActive = false;
bool edfTestActive = false;
uint32_t motorTestStartMs = 0;
uint32_t edfTestLastMs = 0;
int edfTestCurrent = 0;
bool hardStopActive = false;
uint32_t hardStopStartMs = 0;
const uint16_t hardStopTimeMs = 1000;
uint16_t dragStartDelayMs = 5000;
uint8_t currentMode = MODE_ADV;
bool steerInvert = false;
const uint16_t dragWhiteConfirmMs = 40;
const uint8_t dragCenterBlackMinCount = 6;

// Function prototypes
void initializeEEPROM();
void loadSettings();
void saveSettings();
void loadCalibration();
void saveCalibration();
void sendValues();
void updateDerived();
void forward(int m1, int m2);
void hardStopMotors();
void handleCommand(const String &symbol);
void blinkSOS();
void adjustCalibrationForLift();
void initEvaCalibrationDefaults();
void initADC8bit();
uint8_t readADC8(uint8_t pin);
void readRawSensorsEva(uint16_t *rawOut);
uint16_t readLineEva(const uint16_t *raw, uint16_t *scaledOut);
uint16_t mapEva(uint16_t raw, uint16_t mn, uint16_t mx);
const char* modeToken();
void setModeFromToken(const String &token);
bool isCenteredOnLine(const uint16_t *scaledOut, int error);

void setup() {
  Serial.begin(9600);

  pinMode(LED_PIN, OUTPUT);
  pinMode(impeler, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(PWM1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(PWM2, OUTPUT);
  digitalWrite(impeler, 0);

  initADC8bit();
  initEvaCalibrationDefaults();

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
  outReactionMode = 0;
  outActionTimeMs = 70;
  outReverseSpeed = 90;
  straightDetectTimeMs = 250;
  straightErrorLimit = 800;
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
  if (hardStopActive) {
    hardStopMotors();
    analogWrite(impeler, currentEDF);
    if (millis() - hardStopStartMs >= hardStopTimeMs) {
      hardStopActive = false;
      analogWrite(impeler, 0);
      digitalWrite(LED_PIN, LOW);
    }
    return;
  }
  if (outActionActive) {
    // v2: reakcijos metu skaityti jutiklius – pamačius liniją reakciją baigti anksčiau
    readRawSensorsEva(sensorRawEva);
    readLineEva(sensorRawEva, sensorValues);
    if (lineVisible) {
      outActionActive = false;
      outActive = false;
      resetDerivative = true;
    } else if ((millis() - outActionStartMs) >= outActionTimeMs) {
      outActionActive = false;
      outActive = true;
      outStartMs = millis();
    } else {
      if (outReactionMode == 1) {
        hardStopMotors();   // v2: tikras stabdymas, ne laisva eiga
      } else if (outReactionMode == 2) {
        int reverseSpeed = constrain((int)outReverseSpeed, 0, 255);
        forward(-reverseSpeed, -reverseSpeed);
      } else {
        outActionActive = false;
      }
      analogWrite(impeler, currentEDF);
      digitalWrite(LED_PIN, HIGH);
      if (outActionActive) return;
    }
  }
  if (liveMode) {
    uint16_t posValues[SensorCount];
    readRawSensorsEva(sensorRawEva);
    uint16_t position = readLineEva(sensorRawEva, posValues);
    Serial.print("LIVE:");
    for (int i = 0; i < SensorCount; i++) {
      Serial.print(posValues[i]);
      Serial.print(" ");
    }
    Serial.print("POS:");
    Serial.print(position);
    Serial.print(';');
    delay(100);
    return;
  }

  if (motorTestActive) {
    int sp = constrain((int)G_i, 0, (int)GP_i);
    if (sp < 30) sp = 30;
    uint32_t phase = ((millis() - motorTestStartMs) / 3000UL) % 2UL;
    if (phase == 0) forward(sp, sp);
    else forward(-sp, -sp);
    analogWrite(impeler, 0);
    return;
  }

  if (edfTestActive) {
    forward(0, 0);
    int target = constrain((int)EDF_i, 0, 255);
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
    if (dragMode && dragStartMs != 0 && (millis() - dragStartMs) < dragStartDelayMs) {
      forward(0, 0);
      analogWrite(impeler, 0);
      return;
    }

    int edfTarget = constrain((int)EDF_i, 0, 255);
    if (edfTarget <= 0) {
      currentEDF = 0;
      analogWrite(impeler, 0);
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
    analogWrite(impeler, currentEDF);

    if (currentEDF >= edfTarget) {
      edfReady = true;
      startMs = millis();
      ramping = (rampTime > 0);
    }

    delay(stepIntervalMs);
    return;
  }

  if (start && edfReady) {
    if (dragMode && dragStartMs != 0 && (millis() - dragStartMs) < dragStartDelayMs) {
      forward(0, 0);
      return;
    }
    readRawSensorsEva(sensorRawEva);
    uint16_t position = readLineEva(sensorRawEva, sensorValues);
    int center = (((int)SensorCount - 1) * 1000 / 2);

    // v2: saugiklis – ilgai nematant linijos robotas sustoja
    if (lineVisible) {
      lineLostStartMs = 0;
    } else if (LINE_LOST_STOP_MS > 0) {
      if (lineLostStartMs == 0) lineLostStartMs = millis();
      uint32_t lostLimit = LINE_LOST_STOP_MS;
      if (currentMode == MODE_ADV && outModeEnabled && maxOutTimeMs > 0) {
        uint32_t outLimit = (uint32_t)maxOutTimeMs + (uint32_t)outActionTimeMs + 300UL;
        if (outLimit > lostLimit) lostLimit = outLimit;
      }
      if ((millis() - lineLostStartMs) >= lostLimit) {
        start = false;
        outActive = false;
        outActionActive = false;
        lineLostStartMs = 0;
        hardStopActive = true;
        hardStopStartMs = millis();
        hardStopMotors();
        analogWrite(impeler, currentEDF);
        digitalWrite(LED_PIN, HIGH);
        return;
      }
    }

    if (lineVisible) {
      int visibleError = (int)position - center;
      bool centeredNow = isCenteredOnLine(sensorValues, visibleError);
      if (centeredNow) {
        if (!straightTracking) {
          straightTracking = true;
          straightStartMs = millis();
        }
        if ((millis() - straightStartMs) >= straightDetectTimeMs) {
          wasStraightQualified = true;
          lastStraightQualifiedMs = millis();
        }
      } else {
        straightTracking = false;
      }
    } else {
      straightTracking = false;
    }
    if (!lineVisible) {
      position = lastDetectedSide ? (uint16_t)((SensorCount - 1) * 1000U) : 0;
    }
    if (currentMode == MODE_ADV && outModeEnabled && !lineVisible && !outTimedOut) {
      bool straightQualifiedRecently = wasStraightQualified &&
        (millis() - lastStraightQualifiedMs) <= straightQualifiedMemoryMs;
      bool shouldUseOutAction = straightQualifiedRecently && outReactionMode != 0 && outActionTimeMs > 0;
      if (shouldUseOutAction && !outActionActive && !outActive) {
        outActionActive = true;
        outActionStartMs = millis();
        wasStraightQualified = false;
        lastStraightQualifiedMs = 0;
        resetDerivative = true;
        if (outReactionMode == 1) {
          hardStopMotors();   // v2: tikras stabdymas, ne laisva eiga
        } else if (outReactionMode == 2) {
          int reverseSpeed = constrain((int)outReverseSpeed, 0, 255);
          forward(-reverseSpeed, -reverseSpeed);
        }
        analogWrite(impeler, currentEDF);
        digitalWrite(LED_PIN, HIGH);
        return;
      }
      if (!outActive) {
        outActive = true;
        outStartMs = millis();
      }
      if (maxOutTimeMs > 0 && (millis() - outStartMs) >= maxOutTimeMs) {
        outActive = false;
        outTimedOut = true;   // v2: nebesisukti iš naujo, kol vėl pamatysim liniją
        resetDerivative = true;
      } else {
        int outSpeed = GP_i;
        if (outSpeed < 0) outSpeed = -outSpeed;
        if (outSpeed > 255) outSpeed = 255;
        int m1 = lastDetectedSide ? -outSpeed : outSpeed;
        int m2 = lastDetectedSide ? outSpeed : -outSpeed;
        if (steerInvert) {
          m1 = -m1;
          m2 = -m2;
        }
        forward(m1, m2);
        resetDerivative = true;
        return;
      }
    } else {
      outActive = false;
      if (lineVisible) {
        outActionActive = false;
        outTimedOut = false;
      }
    }
    if (!lineVisible) {
      position = lastDetectedSide ? (uint16_t)((SensorCount - 1) * 1000U) : 0;
    }
    int error = position - center;

    // v2: po sukimosi / reakcijos / starto D dalį pradėti be šuolio
    if (resetDerivative) {
      lastError = error;
      resetDerivative = false;
    }
    int deltaError = error - lastError;
    long pidTerm = (long)KP_x1000 * (long)error + (long)KD_x1000 * (long)deltaError;
    int motorSpeed = (int)(pidTerm / 1000L);
    if (steerInvert) motorSpeed = -motorSpeed;
    lastError = error;

    if (dragMode && !dragStopping) {
      bool allWhite = true;
      uint8_t centerBlackCount = 0;
      for (uint8_t i = 0; i < SensorCount; i++) {
        if (sensorValues[i] > 0) {
          allWhite = false;
          break;
        }
      }
      for (uint8_t i = 3; i <= 10; i++) {
        if (sensorValues[i] > 0) {
          centerBlackCount++;
        }
      }
      bool centerBlackDetected = centerBlackCount >= dragCenterBlackMinCount;
      if (centerBlackDetected) {
        start = false;
        dragStopping = false;
        dragWhiteStartMs = 0;
        hardStopActive = true;
        hardStopStartMs = millis();
        hardStopMotors();
        analogWrite(impeler, currentEDF);
        digitalWrite(LED_PIN, HIGH);
        return;
      }
      if (allWhite) {
        if (dragWhiteStartMs == 0) dragWhiteStartMs = millis();
      } else {
        dragWhiteStartMs = 0;
      }
      if (dragWhiteStartMs != 0 && (millis() - dragWhiteStartMs) >= dragWhiteConfirmMs) {
        start = false;
        dragStopping = false;
        dragWhiteStartMs = 0;
        hardStopActive = true;
        hardStopStartMs = millis();
        hardStopMotors();
        analogWrite(impeler, currentEDF);
        digitalWrite(LED_PIN, HIGH);
        return;
      }
    }

    if (dragStopping) {
      uint32_t t = millis() - dragStopMs;
      if (t >= dragDecelTime) {
        forward(0, 0);
        analogWrite(impeler, 0);
        start = false;
        dragStopping = false;
        return;
      }
      float x = (float)t / (float)dragDecelTime;
      float s = x * x * (3.0f - 2.0f * x);
      int G_brake = (int)((float)G_i * (1.0f - s));
      int m1Speed = G_brake - motorSpeed;
      int m2Speed = G_brake + motorSpeed;
      m1Speed = constrain(m1Speed, -GP_i, GP_i);
      m2Speed = constrain(m2Speed, -GP_i, GP_i);
      forward(m1Speed, m2Speed);
      return;
    }

    int G_eff = G_i;
    if (currentMode != MODE_BASIC && ramping) {
      if (rampTime == 0) {
        ramping = false;
      } else {
        uint32_t t = millis() - startMs;
        if (t >= rampTime) {
          ramping = false;
        } else {
          float x = (float)t / (float)rampTime;
          float s = x * x * (3.0f - 2.0f * x);
          G_eff = (int)((float)G_i * s);
        }
      }
    }

    int aerr = abs(error);
    if (currentMode != MODE_BASIC && cornerErr > 0 && aerr > cornerErr && cornerErr < 6500) {
      long aa = constrain((long)aerr, cornerErr, 6500);
      G_eff = G_i - (int)(((long)(G_i - G_min) * (aa - cornerErr)) / (6500 - cornerErr));
      if (G_eff < G_min) G_eff = G_min;
    }

    int m1Speed = G_eff - motorSpeed;
    int m2Speed = G_eff + motorSpeed;

    m1Speed = constrain(m1Speed, -GP_i, GP_i);
    m2Speed = constrain(m2Speed, -GP_i, GP_i);

    forward(m1Speed, m2Speed);
  }
}

void handleCommand(const String &symbol) {
  if (symbol == "START") {
    motorTestActive = false;
    edfTestActive = false;
    hardStopActive = false;
    outActionActive = false;
    straightTracking = false;
    wasStraightQualified = false;
    lastStraightQualifiedMs = 0;
    start = true;
    edfReady = false;
    currentEDF = 0;
    liveMode = false;
    ramping = true;
    startMs = 0;
    dragStopping = false;
    dragStartMs = millis();
    dragWhiteStartMs = 0;
    outActive = false;
    outTimedOut = false;
    resetDerivative = true;
    lineLostStartMs = 0;
  } else if (symbol == "STOP") {
    bool wasActive = start || motorTestActive || edfTestActive || hardStopActive;
    motorTestActive = false;
    edfTestActive = false;
    start = false;
    edfReady = false;
    outActionActive = false;
    straightTracking = false;
    wasStraightQualified = false;
    lastStraightQualifiedMs = 0;
    if (hardStopActive) {
      hardStopActive = false;
      forward(0, 0);
      analogWrite(impeler, 0);
      digitalWrite(LED_PIN, LOW);
    } else if (wasActive) {
      hardStopActive = true;
      hardStopStartMs = millis();
      hardStopMotors();
      analogWrite(impeler, currentEDF);
      digitalWrite(LED_PIN, HIGH);
    } else {
      forward(0, 0);
      analogWrite(impeler, 0);
      digitalWrite(LED_PIN, LOW);
    }
    liveMode = false;
    ramping = false;
    lastError = 0;
    dragStopping = false;
    dragStartMs = 0;
    dragWhiteStartMs = 0;
    outActive = false;
    outTimedOut = false;
    resetDerivative = true;
    lineLostStartMs = 0;
  } else if (symbol == "CALIBRATE") {
    Serial.print("CAL:START;");
    initEvaCalibrationDefaults();
    for (uint16_t i = 0; i < 100; i++) {
      readRawSensorsEva(sensorRawEva);
      for (uint8_t s = 0; s < SensorCount; s++) {
        uint16_t v = sensorRawEva[s];
        if (v < calMinEva[s]) calMinEva[s] = v;
        if (v > calMaxEva[s]) calMaxEva[s] = v;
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
    for (uint8_t i = 0; i < SensorCount; i++) {
      Serial.print(calMinEva[i]);
      Serial.print(" ");
    }
    Serial.print(";");

    Serial.print("MAX:");
    for (uint8_t i = 0; i < SensorCount; i++) {
      Serial.print(calMaxEva[i]);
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
    dragWhiteStartMs = 0;
  } else if (symbol == "DRAG_OFF") {
    dragMode = false;
    dragStopping = false;
    dragWhiteStartMs = 0;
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
    analogWrite(impeler, 0);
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
    analogWrite(impeler, 0);
    Serial.print("OK:EDFTEST_OFF;");
  } else {
        // Priimti tik bazines reiksmes ir slider padetis
    if (symbol.startsWith("KPBASE:")) {
      KPbase = constrain(symbol.substring(7).toFloat(), 0.0f, 100.0f);
    } else if (symbol.startsWith("KDBASE:")) {
      KDbase = constrain(symbol.substring(7).toFloat(), 0.0f, 100.0f);
    } else if (symbol.startsWith("GBASE:")) {
      Gbase = constrain(symbol.substring(6).toFloat(), 0.0f, 255.0f);
    } else if (symbol.startsWith("GPBASE:")) {
      GPbase = constrain(symbol.substring(7).toFloat(), 0.0f, 255.0f);
    } else if (symbol.startsWith("EDFBASE:")) {
      EDFbase = constrain(symbol.substring(8).toFloat(), 0.0f, 255.0f);
    } else if (symbol.startsWith("RPBASE:")) {
      RPbase = constrain(symbol.substring(7).toFloat(), 0.0f, 600.0f);
    } else if (symbol.startsWith("SLOBASE:")) {
      SLObase = constrain(symbol.substring(8).toFloat(), 0.0f, 100.0f);
    } else if (symbol.startsWith("KORBASE:")) {
      KORbase = constrain(symbol.substring(8).toFloat(), 0.0f, 6500.0f);
    } else if (symbol.startsWith("THPCT:")) {
      thresholdPercent = (uint8_t)constrain(symbol.substring(6).toInt(), 0, 100);
    } else if (symbol.startsWith("OUTMODE:")) {
      outModeEnabled = symbol.substring(8).toInt() != 0;
    } else if (symbol.startsWith("OUTTIME:")) {
      maxOutTimeMs = (uint16_t)constrain(symbol.substring(8).toInt(), 0, 5000);
    } else if (symbol.startsWith("OUTREACT:")) {
      outReactionMode = (uint8_t)constrain(symbol.substring(9).toInt(), 0, 2);
    } else if (symbol.startsWith("OUTACTMS:")) {
      outActionTimeMs = (uint16_t)constrain(symbol.substring(9).toInt(), 0, 1000);
    } else if (symbol.startsWith("OUTREVSPEED:")) {
      outReverseSpeed = (uint8_t)constrain(symbol.substring(12).toInt(), 0, 255);
    } else if (symbol.startsWith("STRAIGHTMS:")) {
      straightDetectTimeMs = (uint16_t)constrain(symbol.substring(11).toInt(), 0, 2000);
    } else if (symbol.startsWith("STRAIGHTERR:")) {
      straightErrorLimit = (uint16_t)constrain(symbol.substring(12).toInt(), 0, 6500);
    } else if (symbol.startsWith("DRAGSTART:")) {
      dragStartDelayMs = (uint16_t)constrain(symbol.substring(10).toInt(), 0, 10000);
    } else if (symbol.startsWith("STEERINV:")) {
      steerInvert = (symbol.substring(9).toInt() != 0);
    }
    // Slider padetis (0-100%)
    else if (symbol.startsWith("KPSLIDER:")) {
      KPslider = constrain(symbol.substring(9).toInt(), 0, 100);
    } else if (symbol.startsWith("KDSLIDER:")) {
      KDslider = constrain(symbol.substring(9).toInt(), 0, 100);
    } else if (symbol.startsWith("GSLIDER:")) {
      Gslider = constrain(symbol.substring(8).toInt(), 0, 100);
    } else if (symbol.startsWith("GPSLIDER:")) {
      GPslider = constrain(symbol.substring(9).toInt(), 0, 100);
    } else if (symbol.startsWith("EDFSLIDER:")) {
      EDFslider = constrain(symbol.substring(10).toInt(), 0, 100);
    } else if (symbol.startsWith("RPSLIDER:")) {
      RPslider = constrain(symbol.substring(9).toInt(), 0, 100);
    } else if (symbol.startsWith("SLOSLIDER:")) {
      SLOslider = constrain(symbol.substring(10).toInt(), 0, 100);
    } else if (symbol.startsWith("KORSLIDER:")) {
      KORslider = constrain(symbol.substring(10).toInt(), 0, 100);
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
  if (m1 > 0) {
    digitalWrite(IN1, LOW);
    analogWrite(PWM1, m1);
  } else {
    digitalWrite(PWM1, LOW);
    analogWrite(IN1, -m1);
  }

  if (m2 > 0) {
    digitalWrite(IN2, LOW);
    analogWrite(PWM2, m2);
  } else {
    digitalWrite(PWM2, LOW);
    analogWrite(IN2, -m2);
  }
}

void hardStopMotors() {
  digitalWrite(IN1, HIGH);
  digitalWrite(PWM1, HIGH);
  digitalWrite(IN2, HIGH);
  digitalWrite(PWM2, HIGH);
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
  Serial.print(SensorCount);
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

  Serial.print("OUTREACT:");
  Serial.print((int)outReactionMode);
  Serial.print(";");

  Serial.print("OUTACTMS:");
  Serial.print((int)outActionTimeMs);
  Serial.print(";");

  Serial.print("OUTREVSPEED:");
  Serial.print((int)outReverseSpeed);
  Serial.print(";");

  Serial.print("STRAIGHTMS:");
  Serial.print((int)straightDetectTimeMs);
  Serial.print(";");

  Serial.print("STRAIGHTERR:");
  Serial.print((int)straightErrorLimit);
  Serial.print(";");

  Serial.print("DRAGSTART:");
  Serial.print((int)dragStartDelayMs);
  Serial.print(";");

  Serial.print("STEERINV:");
  Serial.print(steerInvert ? 1 : 0);
  Serial.print(";");
}

void updateDerived() {
  // v2: long, kad KP/KD > 32.7 neperpildytų 16 bitų int
  KP_x1000 = (int16_t)constrain((long)(KP * 1000.0f), 0L, 32767L);
  KD_x1000 = (int16_t)constrain((long)(KD * 1000.0f), 0L, 32767L);
  G_i = constrain((int)G, 0, 255);
  GP_i = constrain((int)GP, 0, 255);
  if (GP_i < G_i) GP_i = G_i;
  EDF_i = constrain((int)EDF, 0, 255);
  SLO_i = constrain((int)SLO, 0, 100);
  KOR_i = constrain((int)KOR, 0, 6500);
  rampTime = (uint16_t)constrain((int)RP, 0, 600);
  cornerErr = KOR_i;
  G_min = (G_i * (200 - SLO_i)) / 200;
  if (G_min < 0) G_min = 0;
  if (G_min > GP_i) G_min = GP_i;

  // Drag stop time is tied to SLO: 0..100 -> 150..600 ms
  dragDecelTime = (uint16_t)constrain(150 + (SLO_i * 9) / 2, 150, 600);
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
  for (uint8_t i = 0; i < SensorCount; i++) {
    int addrMin = ADDR_CALIB_MIN + (i * 2);
    int addrMax = ADDR_CALIB_MAX + (i * 2);
    EEPROM.put(addrMin, calMinEva[i]);
    EEPROM.put(addrMax, calMaxEva[i]);
  }
}

void loadCalibration() {
  byte calibFlag = 0;
  EEPROM.get(ADDR_CALIB_FLAG, calibFlag);
  if (calibFlag != 0xAC) return;
  for (uint8_t i = 0; i < SensorCount; i++) {
    int addrMin = ADDR_CALIB_MIN + (i * 2);
    int addrMax = ADDR_CALIB_MAX + (i * 2);
    EEPROM.get(addrMin, calMinEva[i]);
    EEPROM.get(addrMax, calMaxEva[i]);
  }
  adjustCalibrationForLift();
  hasCalibration = true;
}

void adjustCalibrationForLift() {
  // EVA-style: keep calibration values as measured.
}

uint16_t mapEva(uint16_t raw, uint16_t mn, uint16_t mx) {
  if (mx <= mn) return 0;
  uint16_t range = (uint16_t)(mx - mn);
  uint16_t th = mn + (uint16_t)(((uint32_t)range * (uint32_t)thresholdPercent) / 100U);
  if (th >= mx) th = (mx > 0) ? (mx - 1) : 0;
  if (raw <= th) return 0;
  uint16_t denom = (uint16_t)(mx - th);
  if (denom == 0) return 255;
  uint32_t v = ((uint32_t)(raw - th) * 255U) / (uint32_t)denom;
  if (v > 255U) v = 255U;
  return (uint16_t)v;
}

uint16_t readLineEva(const uint16_t *raw, uint16_t *scaledOut) {
  uint32_t weighted = 0;
  uint32_t total = 0;
  for (uint8_t i = 0; i < SensorCount; i++) {
    uint16_t v = mapEva(raw[i], calMinEva[i], calMaxEva[i]);
    scaledOut[i] = v;
    total += v;
    weighted += (uint32_t)v * (uint32_t)(i * 1000U);
  }
  lineVisible = (total != 0);
  if (lineVisible) {
    if (scaledOut[0] || scaledOut[1]) {
      lastDetectedSide = 0;
    } else if (scaledOut[SensorCount - 1] || scaledOut[SensorCount - 2]) {
      lastDetectedSide = 1;
    }
  }
  if (total == 0) return 0;
  lastPosition = (uint16_t)(weighted / total);
  return lastPosition;
}

bool isCenteredOnLine(const uint16_t *scaledOut, int error) {
  if (abs(error) > (int)straightErrorLimit) return false;
  for (uint8_t i = 0; i < SensorCount; i++) {
    if (scaledOut[i] > 0) return true;
  }
  return false;
}

void initEvaCalibrationDefaults() {
  for (uint8_t i = 0; i < SensorCount; i++) {
    calMinEva[i] = 255;
    calMaxEva[i] = 0;
  }
}

void initADC8bit() {
  // AVcc reference, left-adjust so ADCH holds the 8-bit result.
  ADMUX = (1 << REFS0) | (1 << ADLAR);
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1);
  ADCSRB = 0;
}

uint8_t readADC8(uint8_t pin) {
  uint8_t ch = (pin >= A0) ? (uint8_t)(pin - A0) : (pin & 0x0F);
  ADMUX = (ADMUX & 0xF0) | (ch & 0x0F);

  // First conversion after channel switch is discarded for settling.
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC)) {}

  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC)) {}
  return ADCH;
}

void readRawSensorsEva(uint16_t *rawOut) {
  for (uint8_t i = 0; i < SensorCount; i++) {
    rawOut[i] = (uint16_t)readADC8(sensorPinsEva[i]);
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
  int16_t outreact_int = (int16_t)outReactionMode;
  int16_t outactms_int = (int16_t)outActionTimeMs;
  int16_t outrevspeed_int = (int16_t)outReverseSpeed;
  int16_t straightms_int = (int16_t)straightDetectTimeMs;
  int16_t straighterr_int = (int16_t)straightErrorLimit;
  int16_t dragstart_int = (int16_t)dragStartDelayMs;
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
  EEPROM.put(ADDR_OUTREACT, outreact_int);
  EEPROM.put(ADDR_OUTACTMS, outactms_int);
  EEPROM.put(ADDR_OUTREVSPEED, outrevspeed_int);
  EEPROM.put(ADDR_STRAIGHTMS, straightms_int);
  EEPROM.put(ADDR_STRAIGHTERR, straighterr_int);
  EEPROM.put(ADDR_DRAGSTART, dragstart_int);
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
  int16_t outreact_int;
  int16_t outactms_int;
  int16_t outrevspeed_int;
  int16_t straightms_int;
  int16_t straighterr_int;
  int16_t dragstart_int;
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
  EEPROM.get(ADDR_OUTREACT, outreact_int);
  EEPROM.get(ADDR_OUTACTMS, outactms_int);
  EEPROM.get(ADDR_OUTREVSPEED, outrevspeed_int);
  EEPROM.get(ADDR_STRAIGHTMS, straightms_int);
  EEPROM.get(ADDR_STRAIGHTERR, straighterr_int);
  EEPROM.get(ADDR_DRAGSTART, dragstart_int);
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
  outReactionMode = (outreact_int >= 0 && outreact_int <= 2) ? (uint8_t)outreact_int : 0;
  outActionTimeMs = (outactms_int >= 0 && outactms_int <= 1000) ? (uint16_t)outactms_int : 70;
  outReverseSpeed = (outrevspeed_int >= 0 && outrevspeed_int <= 255) ? (uint8_t)outrevspeed_int : 90;
  straightDetectTimeMs = (straightms_int >= 0 && straightms_int <= 2000) ? (uint16_t)straightms_int : 250;
  straightErrorLimit = (straighterr_int >= 0 && straighterr_int <= 6500) ? (uint16_t)straighterr_int : 800;
  dragStartDelayMs = (dragstart_int >= 0 && dragstart_int <= 10000) ? (uint16_t)dragstart_int : 5000;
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
  if (t == "BASIC") currentMode = MODE_BASIC;
  else currentMode = MODE_ADV;
  saveSettings();
}

