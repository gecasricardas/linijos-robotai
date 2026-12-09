// Jutiklių testas 16 jutiklių per multiplekserį (Arduino Nano)
// Išvestis tokia pati kaip QTRSensors pavyzdyje "QTRAAnalogExample":
//  1) kalibravimas ~10 s (LED dega) - per tą laiką pastumdyk robotą per liniją,
//  2) atspausdinami kalibravimo min ir max,
//  3) kas 250 ms spausdinamos kalibruotos reikšmės (0..1000) ir linijos pozicija.
//
// Pinai:
//   MUX COM -> A5
//   MUX S0  -> A2
//   MUX S1  -> A3
//   MUX S2  -> A1
//   MUX S3  -> A0
//
// Serial Monitor: 115200 baud

#define MUX_COM A1
#define MUX_S0  A3
#define MUX_S1  A2
#define MUX_S2  A4
#define MUX_S3  A5

const uint8_t SensorCount = 16;
const uint8_t SamplesPerSensor = 4;   // kiek kartų matuoti vieną jutiklį (vidurkis)
const bool LineBlack = true;          // true - juoda linija baltame fone; false - balta linija

uint16_t sensorValues[SensorCount];   // kalibruotos reikšmės 0..1000
uint16_t calMin[SensorCount];
uint16_t calMax[SensorCount];

uint16_t readMux(uint8_t ch) {
  digitalWrite(MUX_S0, (ch & 0x01) ? HIGH : LOW);
  digitalWrite(MUX_S1, (ch & 0x02) ? HIGH : LOW);
  digitalWrite(MUX_S2, (ch & 0x04) ? HIGH : LOW);
  digitalWrite(MUX_S3, (ch & 0x08) ? HIGH : LOW);
  delayMicroseconds(10);              // palaukiam, kol multiplekseris persijungs
  analogRead(MUX_COM);                // tuščias skaitymas po kanalo keitimo
  uint32_t sum = 0;
  for (uint8_t i = 0; i < SamplesPerSensor; i++) sum += analogRead(MUX_COM);
  return sum / SamplesPerSensor;      // 0..1023
}

void resetCalibration() {
  for (uint8_t i = 0; i < SensorCount; i++) {
    calMin[i] = 1023;
    calMax[i] = 0;
  }
}

void calibrate() {
  for (uint8_t i = 0; i < SensorCount; i++) {
    uint16_t v = readMux(i);
    if (v < calMin[i]) calMin[i] = v;
    if (v > calMax[i]) calMax[i] = v;
  }
}

// Nuskaito visus jutiklius ir paverčia į 0..1000 (kaip QTR readCalibrated)
void readCalibrated() {
  for (uint8_t i = 0; i < SensorCount; i++) {
    int32_t v = readMux(i);
    int32_t range = (int32_t)calMax[i] - calMin[i];
    int32_t x = 0;
    if (range > 0) x = (v - (int32_t)calMin[i]) * 1000L / range;
    if (x < 0) x = 0;
    if (x > 1000) x = 1000;
    sensorValues[i] = x;
  }
}

// Linijos pozicija 0..(SensorCount-1)*1000 (kaip QTR readLineBlack / readLineWhite)
uint16_t readLine() {
  readCalibrated();
  uint32_t avg = 0, sum = 0;
  bool onLine = false;
  static uint16_t lastPos = 0;
  for (uint8_t i = 0; i < SensorCount; i++) {
    uint16_t v = sensorValues[i];
    if (!LineBlack) v = 1000 - v;     // balta linija: apverčiam
    if (v > 200) onLine = true;
    if (v > 50) {
      avg += (uint32_t)v * (i * 1000UL);
      sum += v;
    }
  }
  if (!onLine) {
    // linija prarasta - grąžinam kraštinę poziciją, kur ji buvo paskutinį kartą
    lastPos = (lastPos < (SensorCount - 1) * 1000UL / 2) ? 0 : (SensorCount - 1) * 1000UL;
    return lastPos;
  }
  lastPos = avg / sum;
  return lastPos;
}

void setup() {
  Serial.begin(115200);
  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_COM, INPUT);
  pinMode(LED_BUILTIN, OUTPUT);

  resetCalibration();

  Serial.println(F("Kalibravimas ~10 s. Pastumdyk robota per linija..."));
  digitalWrite(LED_BUILTIN, HIGH);
  for (uint16_t i = 0; i < 400; i++) {
    calibrate();
    delay(25);
  }
  digitalWrite(LED_BUILTIN, LOW);

  // kalibravimo minimumai
  Serial.println(F("MIN:"));
  for (uint8_t i = 0; i < SensorCount; i++) {
    Serial.print(calMin[i]);
    Serial.print('\t');
  }
  Serial.println();
  // kalibravimo maksimumai
  Serial.println(F("MAX:"));
  for (uint8_t i = 0; i < SensorCount; i++) {
    Serial.print(calMax[i]);
    Serial.print('\t');
  }
  Serial.println();
  Serial.println();
  delay(1000);
}

void loop() {
  uint16_t position = readLine();

  // kalibruotos reikšmės 0..1000 kiekvienam jutikliui
  for (uint8_t i = 0; i < SensorCount; i++) {
    Serial.print(sensorValues[i]);
    Serial.print('\t');
  }
  // linijos pozicija 0..15000
  Serial.println(position);

  delay(250);
}
