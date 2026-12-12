// ============================================================
//  LINIJĄ SEKANTIS ROBOTAS (Arduino Nano + TB6612FNG + 8 jutikliai A0–A7)
//  v10_ramp: + įsibėgėjimas nuo 0 iki G per 500 ms (ISBEGIMO_LAIKAS)
//  v9: BE mygtuko, BE rankinio kalibravimo, BE EEPROM
// ============================================================
//  Kas vyksta ĮJUNGUS robotą:
//     1) 2 s pauzė (spėkite padėti robotą ant trasos);
//     2) KALIBRAVIMAS (apie 8 s): LED greitai mirksi, robotą lėtai stumdykite
//        virš linijos ir virš baltų grindų;
//     3) LED dega nemirksėdamas 3 s;
//     4) robotas pradeda važiuoti. Sustabdyti – išjungti maitinimą.
// ============================================================

// ---------------- Jutikliai ----------------
const int SensorCount = 8;                                              // kiek jutiklių turime
const int sensorPins[SensorCount] = {A0, A1, A2, A3, A4, A5, A6, A7};   // prie kokių kontaktų prijungti

int sensorMin[SensorCount];    // mažiausia reikšmė kiekvienam jutikliui (ant baltos)
int sensorMax[SensorCount];    // didžiausia reikšmė kiekvienam jutikliui (ant juodos)
int sensorValues[SensorCount]; // kalibruotos reikšmės: 0 (balta) ... 1000 (juoda)
int lastPosition = 0;          // paskutinė žinoma linijos padėtis (jei linija dingtų)

// ---------------- Variklių kontaktai ----------------
// Dešinysis variklis (TB6612: A kanalas)
const int var_d_pin1 = 3;        // AIN1
const int var_d_pin2 = 4;        // AIN2
const int var_d_enablepin = 5;   // PWMA
// Kairysis variklis (TB6612: B kanalas)
const int var_k_pin1 = 8;        // BIN1
const int var_k_pin2 = 7;        // BIN2
const int var_k_enablepin = 6;   // PWMB

// ---------------- LED ----------------
const int led = 13;              // LED ant Arduino plokštės

const unsigned long KALIBRAVIMO_LAIKAS = 8000;    // kiek ms trunka kalibravimas
const unsigned long PAUZE_PRIES_KALIBRAVIMA = 2000;  // v9: pauzė po įjungimo
const unsigned long PAUZE_PO_KALIBRAVIMO = 3000;     // v9: LED dega, tada startuoja

// ---------------- PD reguliatorius ----------------
int lastError = 0;     // praėjusi klaida
int proportional = 0;  // P dalis
int derivative = 0;    // D dalis

double KP = 0.065;  // kiek stipriai reaguojame į klaidą // 0.045 0.55
double KD = 0.45;  // kiek stipriai slopiname svyravimą // 0.4

// ---------------- Greitis ----------------
int G = 130;    // bazinis greitis (iki 255) 120 130
int GP = 175;  // didžiausias leidžiamas greitis (iki 255) 140 160

// v10: įsibėgėjimas – nuo 0 iki G per tiek ms (kad robotas, startuodamas iš vietos, neperkrautų baterijos ir neperkrautų plokštės)
const unsigned long ISBEGIMO_LAIKAS = 500;   // ms
unsigned long startoLaikas = 0;              // kada robotas pradėjo važiuoti


// ============================================================
//  setup() – paleidžiama vieną kartą įjungus robotą
// ============================================================
void setup()
{
  pinMode(led, OUTPUT);
  pinMode(var_k_pin1, OUTPUT);
  pinMode(var_k_pin2, OUTPUT);
  pinMode(var_d_pin1, OUTPUT);
  pinMode(var_d_pin2, OUTPUT);
  pinMode(var_k_enablepin, OUTPUT);
  pinMode(var_d_enablepin, OUTPUT);

  forward(0, 0);   // variklius sustabdome

  // Pradinės reikšmės (kol dar nėra kalibravimo)
  for (int i = 0; i < SensorCount; i++)
  {
    sensorMin[i] = 0;
    sensorMax[i] = 1023;
  }


  // v9: automatinis startas – pauzė, kalibravimas, 3 s LED, važiavimas
  delay(PAUZE_PRIES_KALIBRAVIMA);
  kalibruoti();                      // LED greitai mirksi, po jo dega 3 s
  lastError = 0;
  lastPosition = 3500;
  startoLaikas = millis();   // v10: nuo čia skaičiuojamas įsibėgėjimas
}


// ============================================================
//  loop() – kartojasi be perstojo: važiuojame paskui liniją
// ============================================================
void loop()
{
  // 1) Kur yra linija? (0 ... 7000, vidurys 3500)
  int position = readLineBlack();

  // 2) Klaida: kiek linija nutolusi nuo vidurio
  int error = position - 3500;

  // 3) PD reguliatorius
  proportional = error;
  derivative = error - lastError;
  int motorSpeed = KP * proportional + KD * derivative;
  lastError = error;

  // 4) Greitis: pradžioje didėja nuo 0 iki G per ISBEGIMO_LAIKAS (v10)
  int greitis = G;
  unsigned long praejo = millis() - startoLaikas;
  if (praejo < ISBEGIMO_LAIKAS)
  {
    greitis = (long)G * praejo / ISBEGIMO_LAIKAS;
  }

  // 5) Variklių greičiai
  int m1Speed = greitis - motorSpeed;   // kairysis variklis
  int m2Speed = greitis + motorSpeed;   // dešinysis variklis

  // 6) Neleidžiame viršyti ribų
  if (GP < G) GP = G;
  if (m1Speed < -GP) m1Speed = -GP;
  if (m2Speed < -GP) m2Speed = -GP;
  if (m1Speed > GP) m1Speed = GP;
  if (m2Speed > GP) m2Speed = GP;

  // 7) Siunčiame varikliams
  forward(m1Speed, m2Speed);
}


// ============================================================
//  kalibruoti() – kalibravimas apie 8 s, LED greitai mirksi (nesaugomas)
// ============================================================
void kalibruoti()
{

  // Pradžioje min nustatome į didžiausią, max į mažiausią galimą reikšmę
  for (int i = 0; i < SensorCount; i++)
  {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }

  unsigned long pradzia = millis();
  while (millis() - pradzia < KALIBRAVIMO_LAIKAS)
  {
    calibrate();   // vienas matavimas

    // v9: LED mirksi greitai (kas 100 ms)
    if ((millis() % 200) < 100) digitalWrite(led, HIGH);
    else digitalWrite(led, LOW);
  }
  digitalWrite(led, LOW);

  // Kalibravimo pabaiga: LED dega nemirksėdamas 3 s
  digitalWrite(led, HIGH);
  delay(PAUZE_PO_KALIBRAVIMO);
  digitalWrite(led, LOW);
}


// ============================================================
//  readRaw(i) – perskaito vieną jutiklį (neapdorotą reikšmę 0–1023)
//  Skaitome 4 kartus ir imame vidurkį, kad triukšmas mažiau trukdytų.
// ============================================================
int readRaw(int i)
{
  int sum = 0;
  for (int k = 0; k < 4; k++)
  {
    sum = sum + analogRead(sensorPins[i]);
  }
  return sum / 4;
}


// ============================================================
//  calibrate() – vienas kalibravimo matavimas
//  Perskaito visus jutiklius ir įsimena mažiausią bei didžiausią reikšmę.
// ============================================================
void calibrate()
{
  for (int i = 0; i < SensorCount; i++)
  {
    int v = readRaw(i);
    if (v < sensorMin[i]) sensorMin[i] = v;   // naujas mažiausias
    if (v > sensorMax[i]) sensorMax[i] = v;   // naujas didžiausias
  }
}


// ============================================================
//  readLineBlack() – grąžina linijos padėtį nuo 0 iki 7000
//  (apie 3500 – linija per vidurį). Linija turi būti juoda, o grindys šviesios.
//
//  1) Kiekvieno jutiklio reikšmė perskaičiuojama į 0...1000
//     (0 – balta, 1000 – juoda) pagal kalibravimo min ir max.
//  2) Padėtis = svertinis vidurkis: jutiklis Nr. i turi "svorį" i*1000,
//     o jo "balsas" yra reikšmė (kuo juodesnis, tuo labiau lemia).
// ============================================================
int readLineBlack()
{
  long suma = 0;      // visų jutiklių reikšmių suma
  long svorine = 0;   // reikšmė * jutiklio svoris, sudėta
  int matoLinija = 0; // 1 – bent vienas jutiklis tikrai mato liniją

  for (int i = 0; i < SensorCount; i++)
  {
    int raw = readRaw(i);
    int skirtumas = sensorMax[i] - sensorMin[i];
    int value = 0;
    if (skirtumas > 0)
    {
      value = (long)(raw - sensorMin[i]) * 1000 / skirtumas;   // į 0...1000
    }
    if (value < 0) value = 0;
    if (value > 1000) value = 1000;
    sensorValues[i] = value;

    if (value > 200) matoLinija = 1;       // jutiklis tikrai mato juodą
    if (value > 50)                        // labai silpnų reikšmių nenaudojame (triukšmas)
    {
      svorine = svorine + (long)value * (i * 1000);
      suma = suma + value;
    }
  }

  if (matoLinija == 0)
  {
    // Linijos nematome – grąžiname kraštą, į kurį linija buvo pabėgusi.
    if (lastPosition < (SensorCount - 1) * 1000 / 2) return 0;
    return (SensorCount - 1) * 1000;
  }

  lastPosition = svorine / suma;
  return lastPosition;
}


// ============================================================
//  forward(m1s, m2s) – valdo abu variklius
//  m1s – kairiojo variklio greitis, m2s – dešiniojo
//  Teigiama reikšmė – pirmyn, neigiama – atgal,
//  (-10 ... +10) – variklis stabdomas.
// ============================================================
void forward(int m1s, int m2s)
{
  // ----- Kairysis variklis -----
  if (m1s < -10) {
    digitalWrite(var_k_pin1, LOW);
    digitalWrite(var_k_pin2, HIGH);
    analogWrite(var_k_enablepin, abs(m1s));
  }
  else if (m1s > 10) {
    digitalWrite(var_k_pin1, HIGH);
    digitalWrite(var_k_pin2, LOW);
    analogWrite(var_k_enablepin, m1s);
  }
  else {
    digitalWrite(var_k_pin1, HIGH);
    digitalWrite(var_k_pin2, HIGH);
    analogWrite(var_k_enablepin, abs(m1s));
  }

  // ----- Dešinysis variklis -----
  if (m2s < -10) {
    digitalWrite(var_d_pin1, LOW);
    digitalWrite(var_d_pin2, HIGH);
    analogWrite(var_d_enablepin, abs(m2s));
  }
  else if (m2s > 10) {
    digitalWrite(var_d_pin1, HIGH);
    digitalWrite(var_d_pin2, LOW);
    analogWrite(var_d_enablepin, m2s);
  }
  else {
    digitalWrite(var_d_pin1, HIGH);
    digitalWrite(var_d_pin2, HIGH);
    analogWrite(var_d_enablepin, abs(m2s));
  }
}
