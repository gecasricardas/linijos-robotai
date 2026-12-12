# Linijos sekimo robotai (Arduino Nano)

Kiekvienas aplankas yra atskiras Arduino sketch'as (aplanko ir .ino failo pavadinimai sutampa).

- `student_8_leila_outreact_nano` – mokyklinis robotas, 8 jutikliai (A5..A0, A7, A6), Leila outreact_v2 protokolas, suderinamas su Android programele (OUTREACT ir kt.). Plokstė: Arduino Nano. Sukompiliuota: 23404 B flash, 1003 B RAM.
- `linija4809_student_eva_rz7886_v2` – 16 jutikliu per MUX, pinai pritaikyti naujai roboto plokstei (IN2=D11, BTN1=D9).
- `sensoriu_testas_qtr_nano_rz7886_v2` – 16 jutikliu MUX reiksmiu testas (COM A1, S0 A3, S1 A2, S2 A4, S3 A5).
- `leila_multi_eva_4809_outreact_v2` – naujausias originalus Leila robotas (ATmega4809 / Nano Every, OUTREACT, 2026-10-21). Is sio kodo pritaikytas `student_8_leila_outreact_nano`.
- `JJG_linija_2024_paprastas_v9` – mokinių linijos robotas BE turbo, BE Bluetooth (Arduino Nano + TB6612FNG, 8 jutikliai A0–A7, PD valdymas). Po įjungimo: 2 s pauzė, ~8 s kalibravimas, 3 s LED, važiuoja.
- `student_turbo_be_bluetooth` – mokinių TURBO linijos robotas BE Bluetooth (Arduino Nano, 8 jutikliai, 2 varikliai RZ7886, turbina). Po įjungimo: ~8 s kalibravimas, 3 s greitas LED mirksėjimas, tada važiuoja; sustoja, jei 1 s nemato linijos.
- `student_turbo_be_bluetooth_v2` – kaip `student_turbo_be_bluetooth`, bet po įjungimo 2 s pauzė prieš kalibravimą (Arduino Nano).
- `student_turbo_lgt8f328_be_bluetooth_v2` – kaip `student_turbo_lgt8f328_be_bluetooth`, bet po įjungimo 2 s pauzė prieš kalibravimą (LGT8F328).
- `JJG_linija_2024_paprastas_v10_ramp` – kaip `JJG_linija_2024_paprastas_v9` (be turbo, be Bluetooth), bet su įsibėgėjimu nuo 0 iki G per 500 ms (ISBEGIMO_LAIKAS), kad startuojant iš vietos robotas neatsistatytų.
- `android_app` – Android programele (Android Studio / Gradle projektas, MainActivity.java) ir surinktas `RGlinija-app-debug.apk` (2026-10-24), skirta robotams valdyti per Bluetooth.
