// ===============================
// Tostatore.h — Menu & Display System  v3.0
// Coffee Roaster Control System
// LCD 16x2 I2C + 5 Pulsanti
// ===============================
#ifndef TOSTATORE_H
#define TOSTATORE_H

#include <Arduino.h>

// ---------- Compensazione RPM ----------
// Fattore di compensazione calcolato da: densità g/L, batch, processo, quota
extern float tostatoreCompPercent;  // compensazione totale in % (es. +8.7)

// ---------- Cooling mode ----------
// Quando true, main.cpp deve:
//   - usare tostatoreCoolingFanRpm come rpmTarget (ignora fanUI)
//   - forzare SSR = 0 (ignora comandi OT1 da Artisan)
extern bool tostatoreCoolingActive;   // true = cooling attivo
extern int  tostatoreCoolingFanRpm;   // RPM ventola durante cooling

// ---------- Trim RPM tempo reale ----------
// Offset RPM regolabile da display UP/DOWN durante tostatura (-500..+500)
extern int tostatoreRpmTrim;

// ---------- Profile PID mode ----------
// Quando true, main.cpp deve:
//   - usare tostatoreProfileFanRpm come rpmTarget
//   - usare tostatoreProfileSSR come ssrPower
//   - ignorare fanUI e comandi OT1 da Artisan
extern bool tostatoreProfileActive;
extern int  tostatoreProfileFanRpm;
extern int  tostatoreProfileSSR;

// ---------- Profile Monitor-Only mode ----------
// Quando priorità = Profile, Artisan può solo monitorare (READ).
// I comandi CHAN/OT1/ARM/STOP vengono ignorati.
extern bool tostatoreProfileMonitorOnly;

// ---------- Funzioni ----------
void tostatoreSetup();
void tostatoreLoop();

// Invia un singolo carattere di comando debug al menu Tostatore
// (chiamato da main.cpp per comandi seriali a singolo carattere)
void tostatoreSerialChar(char c);

// Applica compensazione densità + quota a un valore RPM
int tostatoreApplyCompensation(int rpm);

// ...existing code...
// (tutto il contenuto di Tostatore.h originale, identico a quello letto da TostatoreSDWiFi)
// ...existing code...
#endif
