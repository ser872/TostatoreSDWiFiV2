// ===============================
// SDProfile.h — SD Card + CSV Profiles + PID
// Coffee Roaster Control System
// ===============================
#ifndef SDPROFILE_H
#define SDPROFILE_H

#include <Arduino.h>

#define SD_CS_PIN         5
#define MAX_PROFILE_PTS   900
#define MAX_PROFILE_FILES 20
#define PROFILE_NAME_LEN  24

// Punto profilo (8 byte, nessun padding)
struct ProfilePt {
    float    bt;        // target BT °C
    uint16_t sec;       // secondi dall'inizio
    uint16_t fanRpm;    // target RPM ventola
};

// Inizializza SD card. Ritorna true se OK.
bool sdInit();

// Scansiona root SD per file .csv. Ritorna conteggio trovati.
int sdScanProfiles(char files[][PROFILE_NAME_LEN], int maxFiles);

// Carica profilo CSV da SD. Ritorna numero punti (0 = errore).
int sdLoadProfile(const char* filename, ProfilePt* pts, int maxPts);

// Reset stato PID (chiamare prima di ogni tostatura)
void pidReset();

// Calcola output PID. Ritorna SSR% (0-100)
int pidCompute(float actualBT, float targetBT, float kp, float ki, float kd, int derSec);

// --- Roast Log su SD (formato Artisan Scope) ---
// Apre un nuovo file di log. Ritorna true se OK.
bool sdLogOpen();
// Scrive una riga di log in formato Artisan (tab-separated)
void sdLogWrite(unsigned long sec, float et, float bt, float fan, float heat,
                float targetBT, const char* event);
// Scrive l'intestazione finale con gli eventi e chiude il file
void sdLogClose(unsigned long chargeSec, unsigned long tpSec,
                unsigned long fcsSec, unsigned long dropSec,
                unsigned long coolSec, unsigned long totalSec);

#endif
