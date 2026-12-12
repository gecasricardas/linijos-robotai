// ============================================================
//  MOKINIŲ TURBO LINIJOS ROBOTAS (be Bluetooth, be programėlės)
//  Plokštė LGT8F328 + 8 jutikliai + 2 varikliai (RZ7886) + turbina
// ============================================================
//  Kas vyksta ĮJUNGUS robotą:
//     0) 2 s PAUZĖ (LED nedega) – spėkite padėti robotą ant trasos.
//     1) KALIBRAVIMAS (8 s): LED mirksi (lėtai). Per tą laiką robotą ranka
//        lėtai stumdykite virš linijos ir virš baltų grindų, kad kiekvienas
//        jutiklis pamatytų ir juodą, ir baltą.
//     2) LED 3 s mirksi GREITAI – ruoškitės, padėkite robotą ant linijos.
//     3) Įsijungia turbina ir robotas pradeda važiuoti.
//
//  Sustabdyti: išjungti maitinimą. Robotas sustoja pats, jei 1 s nemato linijos.
//  Kalibravimas nesaugomas: kiekvieną kartą įjungus kalibruojama iš naujo.
//  Visi nustatymai (KP, KD, greitis, turbina) yra kodo pradžioje.
//
//  Bluetooth modulio nereikia. Įkeliant programą jį (D0/D1) reikia atjungti.
//
//  LGT8F328:
//   - Arduino IDE: Įrankiai → Plokštė → LGT8F328 (iš „LGT8fx“ paketo).
//   - Nekeiskite ADC skiriamosios gebos į 12 bitų: kodas tikisi 0 ... 1023.
//   - Jei A6 ar A7 jutiklio reikšmė visada 0 / nesikeičia, patikrinkite, ar
//     jūsų plokštė tuos pinus išveda (kai kuriose LGT plokštėse jų nėra).
//   - Plokštė veikia greičiau nei Nano (gali būti 32 MHz), todėl gali tekti
//     perderinti KP, KD ir greitį G.
// ============================================================

// ---------------- Pinai ----------------
const int SensorCount = 8;
const int sensorPins[SensorCount] = {A5, A4, A3, A2, A1, A0, A7, A6};   // 1 ... 8 jutiklis

const int IN1 = 9;       // 1 variklis
const int PWM1 = 5;
const int IN2 = 3;       // 2 variklis
const int PWM2 = 6;
const int turbina = 10;  // turbinos ESC / tranzistorius
const int led = 13;

// ---------------- Nustatymai (keiskite čia) ----------------
float KP = 0.5;          // kiek stipriai reaguojame į klaidą
float KD = 0.2;          // kiek stipriai slopiname svyravimą
int G = 150;             // bazinis greitis (0 ... 255)
int GP = 200;            // didžiausias leidžiamas greitis (0 ... 255)
int TURBINA = 80;        // turbinos galia (0 ... 255)

int SLENKSTIS = 75;      // kiek % tarp balto ir juodo laikoma linija
int POSUKIO_RIBA = 3000; // kai klaida didesnė – robotas lėtina (staigus posūkis)
int POSUKIO_GREITIS = 50;// kiek % greičio G lieka staigiame posūkyje

const unsigned long PAUZE_PRIES_KALIBRAVIMA = 2000; // ms, v2: pauzė po įjungimo, tada prasideda kalibravimas
const unsigned long KALIBRAVIMO_LAIKAS = 8000;   // ms
const unsigned long PAUZE_PRIES_START = 3000;    // ms, LED greitai mirksi
const unsigned long ISBEGIMO_LAIKAS = 400;       // ms, kiek laiko greitis didėja nuo 0 iki G
const unsigned long LINIJOS_NERA_STOP = 1000;    // ms, tiek nematant linijos – stop
const int TURBINOS_ZINGSNIS_MS = 10;             // turbinos įsisukimo žingsnis

// ---------------- Kintamieji ----------------
int sensorMin[SensorCount];     // mažiausia reikšmė (ant baltos)
int sensorMax[SensorCount];     // didžiausia reikšmė (ant juodos)
int sensorRaw[SensorCount];     // 0 ... 255
int sensorValue[SensorCount];   // po kalibravimo: 0 (balta) ... 255 (juoda)

int linijaMatoma = 0;           // 1 – bent vienas jutiklis mato liniją
int paskutineSkale = 0;         // 0 – linija pabėgo į kairę (1 jutiklio pusę), 1 – į dešinę
int lastError = 0;
unsigned long startoLaikas = 0;
unsigned long linijosNeraNuo = 0;
int stoveja = 0;                // 1 – robotas sustabdytas (nematė linijos)


// ============================================================
//  setup() – paleidžiama vieną kartą įjungus robotą
// ============================================================
void setup()
{
  pinMode(led, OUTPUT);
  pinMode(turbina, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(PWM1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(PWM2, OUTPUT);
  digitalWrite(turbina, LOW);
  stabdyti();

  delay(PAUZE_PRIES_KALIBRAVIMA);   // v2: 2 s pauzė prieš kalibravimą
  kalibruoti();           // 8 s, LED mirksi lėtai
  greitasMirksejimas();   // 3 s, LED mirksi greitai
  paleistiTurbina();      // turbina įsisuka

  lastError = 0;
  startoLaikas = millis();
}


// ============================================================
//  loop() – kartojasi be perstojo: važiuojame paskui liniją
// ============================================================
void loop()
{
  if (stoveja == 1)
  {
    return;   // robotas sustojo, laukiame, kol išjungs maitinimą
  }

  // 1) Kur yra linija? (0 ... 7000, vidurys 3500)
  int position = skaitytiLinija();
  int center = (SensorCount - 1) * 1000 / 2;

  // 2) Linijos nematome: bėgame į paskutinę pusę, o jei per ilgai – stop
  if (linijaMatoma == 0)
  {
    if (linijosNeraNuo == 0) linijosNeraNuo = millis();
    if (millis() - linijosNeraNuo >= LINIJOS_NERA_STOP)
    {
      stabdyti();
      analogWrite(turbina, 0);
      digitalWrite(led, HIGH);
      stoveja = 1;
      return;
    }
    if (paskutineSkale == 0) position = 0;
    else position = (SensorCount - 1) * 1000;
  }
  else
  {
    linijosNeraNuo = 0;
  }

  // 3) Klaida: kiek linija nutolusi nuo vidurio
  int error = position - center;

  // 4) PD reguliatorius
  int deltaError = error - lastError;
  int motorSpeed = KP * error + KD * deltaError;
  lastError = error;

  // 5) Greitis: išbėgimas pradžioje ir lėtinimas staigiame posūkyje
  int greitis = G;
  unsigned long praejo = millis() - startoLaikas;
  if (praejo < ISBEGIMO_LAIKAS)
  {
    greitis = (long)G * praejo / ISBEGIMO_LAIKAS;
  }
  int absError = error;
  if (absError < 0) absError = -absError;
  if (absError > POSUKIO_RIBA)
  {
    int mazesnis = G * POSUKIO_GREITIS / 100;
    if (greitis > mazesnis) greitis = mazesnis;
  }

  // 6) Variklių greičiai
  int m1Speed = greitis - motorSpeed;
  int m2Speed = greitis + motorSpeed;
  m1Speed = constrain(m1Speed, -GP, GP);
  m2Speed = constrain(m2Speed, -GP, GP);

  // 7) Siunčiame varikliams
  forward(m1Speed, m2Speed);
}


// ============================================================
//  skaityti(i) – vieno jutiklio reikšmė 0 ... 255
//  Pirmas skaitymas atmetamas: po kanalo pakeitimo ADC įtampa dar nusistovi.
// ============================================================
int skaityti(int i)
{
  analogRead(sensorPins[i]);
  return analogRead(sensorPins[i]) / 4;
}


// ============================================================
//  kalibruoti() – 8 s, LED mirksi lėtai, ieškome min ir max
// ============================================================
void kalibruoti()
{
  for (int i = 0; i < SensorCount; i++)
  {
    sensorMin[i] = 255;
    sensorMax[i] = 0;
  }

  unsigned long pradzia = millis();
  while (millis() - pradzia < KALIBRAVIMO_LAIKAS)
  {
    for (int i = 0; i < SensorCount; i++)
    {
      int v = skaityti(i);   // 0 ... 255
      if (v < sensorMin[i]) sensorMin[i] = v;
      if (v > sensorMax[i]) sensorMax[i] = v;
    }

    // LED mirksi lėtai (kas 300 ms)
    if ((millis() % 600) < 300) digitalWrite(led, HIGH);
    else digitalWrite(led, LOW);
  }
  digitalWrite(led, LOW);
}


// ============================================================
//  greitasMirksejimas() – 3 s LED mirksi greitai (kas 80 ms)
// ============================================================
void greitasMirksejimas()
{
  unsigned long pradzia = millis();
  while (millis() - pradzia < PAUZE_PRIES_START)
  {
    if ((millis() % 160) < 80) digitalWrite(led, HIGH);
    else digitalWrite(led, LOW);
  }
  digitalWrite(led, LOW);
}


// ============================================================
//  paleistiTurbina() – turbina įsisuka palaipsniui
// ============================================================
void paleistiTurbina()
{
  int galia = TURBINA;
  if (galia > 255) galia = 255;
  if (galia < 0) galia = 0;

  for (int i = 0; i <= galia; i = i + 8)
  {
    analogWrite(turbina, i);
    delay(TURBINOS_ZINGSNIS_MS);
  }
  analogWrite(turbina, galia);
}


// ============================================================
//  skaitytiLinija() – grąžina linijos padėtį 0 ... 7000
//  (jutiklis Nr. i turi "svorį" i*1000; kuo juodesnis, tuo labiau lemia)
// ============================================================
int skaitytiLinija()
{
  long suma = 0;
  long svorine = 0;

  for (int i = 0; i < SensorCount; i++)
  {
    sensorRaw[i] = skaityti(i);   // 0 ... 255

    // Į 0 ... 255 pagal kalibravimą: žemiau slenksčio – 0 (balta)
    int mn = sensorMin[i];
    int mx = sensorMax[i];
    int v = 0;
    if (mx > mn)
    {
      int slenkstis = mn + (mx - mn) * SLENKSTIS / 100;
      if (slenkstis >= mx) slenkstis = mx - 1;
      if (sensorRaw[i] > slenkstis)
      {
        v = (long)(sensorRaw[i] - slenkstis) * 255 / (mx - slenkstis);
        if (v > 255) v = 255;
      }
    }
    sensorValue[i] = v;

    suma = suma + v;
    svorine = svorine + (long)v * (i * 1000);
  }

  if (suma == 0)
  {
    linijaMatoma = 0;
    return 0;
  }

  linijaMatoma = 1;

  // Kuri pusė paskutinė matė liniją (kraštiniai jutikliai)
  if (sensorValue[0] > 0 || sensorValue[1] > 0) paskutineSkale = 0;
  else if (sensorValue[SensorCount - 1] > 0 || sensorValue[SensorCount - 2] > 0) paskutineSkale = 1;

  return svorine / suma;
}


// ============================================================
//  forward(m1, m2) – valdo abu variklius (teigiama – pirmyn, neigiama – atgal)
// ============================================================
void forward(int m1, int m2)
{
  if (m1 > 0)
  {
    digitalWrite(IN1, LOW);
    analogWrite(PWM1, m1);
  }
  else
  {
    digitalWrite(PWM1, LOW);
    analogWrite(IN1, -m1);
  }

  if (m2 > 0)
  {
    digitalWrite(IN2, LOW);
    analogWrite(PWM2, m2);
  }
  else
  {
    digitalWrite(PWM2, LOW);
    analogWrite(IN2, -m2);
  }
}


// ============================================================
//  stabdyti() – abu varikliai stabdomi (visi išėjimai HIGH)
// ============================================================
void stabdyti()
{
  digitalWrite(IN1, HIGH);
  digitalWrite(PWM1, HIGH);
  digitalWrite(IN2, HIGH);
  digitalWrite(PWM2, HIGH);
}
