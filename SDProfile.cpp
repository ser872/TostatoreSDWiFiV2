// ===============================================
// SDProfile.cpp — SD Card, CSV Parser, PID Controller
// Coffee Roaster Control System
// ===============================================

#include "SDProfile.h"
#include <SPI.h>
#include "FS.h"
#include "SD.h"

// Aggiunta per diagnostica avanzata
void print_sd_status() {
  Serial.println("--- Inizio Diagnostica SD Card ---");
  
  // Controlla tipo di scheda
  uint8_t cardType = SD.cardType();
  if(cardType == CARD_NONE){
      Serial.println("Nessuna scheda SD rilevata.");
  } else {
    Serial.print("Tipo Scheda SD: ");
    if(cardType == CARD_MMC){
        Serial.println("MMC");
    } else if(cardType == CARD_SD){
        Serial.println("SDSC");
    } else if(cardType == CARD_SDHC){
        Serial.println("SDHC");
    } else {
        Serial.println("SCONOSCIUTO");
    }
  }

  // Controlla dimensione
  if(cardType != CARD_NONE){
    uint64_t cardSize = SD.cardSize() / (1024 * 1024);
    Serial.printf("Dimensione Scheda: %lluMB\n", cardSize);
  }

  Serial.println("--- Fine Diagnostica SD Card ---");
}


bool sdInit() {
    // Assicura che MAX31856 CS (GPIO27) sia HIGH (disattivo) durante SD init
    pinMode(27, OUTPUT);
    digitalWrite(27, HIGH);

    // Inizializza SPI esplicitamente sui pin di default
    SPI.begin(18, 19, 23, SD_CS_PIN);

    Serial.print("# SD: Tentativo init su CS=GPIO");
    Serial.println(SD_CS_PIN);

    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("# SD: Init FALLITO — controlla cablaggio:");
        Serial.println("#   Pin1(CS)→GPIO5, Pin2(MOSI)→GPIO23");
        Serial.println("#   Pin5(CLK)→GPIO18, Pin7(MISO)→GPIO19");
        Serial.println("#   Pin3+Pin6(GND)→GND, Pin4(VDD)→3.3V");
        print_sd_status(); // Esegui diagnostica al fallimento
        return false;
    }
    Serial.println("# SD: OK");
    print_sd_status(); // Esegui diagnostica al successo
    return true;
}

int sdScanProfiles(char files[][PROFILE_NAME_LEN], int maxFiles) {
    File root = SD.open("/");
    if (!root) {
        Serial.println("# SD: Errore apertura root");
        return 0;
    }

    int count = 0;
    while (count < maxFiles) {
        File entry = root.openNextFile();
        if (!entry) break;
        if (entry.isDirectory()) { entry.close(); continue; }

        const char* name = entry.name();
        // Su ESP32 SD, entry.name() può includere "/" iniziale
        if (name[0] == '/') name++;
        int len = strlen(name);

        if (len > 4 && len < PROFILE_NAME_LEN &&
            strcasecmp(name + len - 4, ".csv") == 0) {
            strncpy(files[count], name, PROFILE_NAME_LEN - 1);
            files[count][PROFILE_NAME_LEN - 1] = '\0';
            count++;
        }
        entry.close();
    }
    root.close();

    // Ordina alfabeticamente (bubble sort)
    for (int i = 0; i < count - 1; i++)
        for (int j = i + 1; j < count; j++)
            if (strcasecmp(files[i], files[j]) > 0) {
                char tmp[PROFILE_NAME_LEN];
                memcpy(tmp, files[i], PROFILE_NAME_LEN);
                memcpy(files[i], files[j], PROFILE_NAME_LEN);
                memcpy(files[j], tmp, PROFILE_NAME_LEN);
            }

    return count;
}

int sdLoadProfile(const char* filename, ProfilePt* pts, int maxPts) {
    char path[48];
    snprintf(path, sizeof(path), "/%s", filename);

    File f = SD.open(path, FILE_READ);
    if (!f) {
        Serial.print("# SD: Errore apertura ");
        Serial.println(path);
        return 0;
    }

    // Salta 2 righe di intestazione
    if (f.available()) f.readStringUntil('\n');
    if (f.available()) f.readStringUntil('\n');

    int count = 0;
    while (f.available() && count < maxPts) {
        String line = f.readStringUntil('\n');
        if (line.length() < 5) continue;

        // Tab-separated:
        // Col 0: Time1 (MM:SS)
        // Col 1: Time2
        // Col 2: ET
        // Col 3: BT        ← target temperatura
        // Col 4: Event
        // Col 5: Fan speed  ← kRPMx100 (es. 1470 = 14700 RPM)
        // Col 6: Heat

        int col = 0;
        int start = 0;
        char timeBuf[8] = "";
        float bt = 0;
        float fan = 0;

        for (int i = 0; i <= (int)line.length(); i++) {
            if (i == (int)line.length() || line[i] == '\t') {
                String field = line.substring(start, i);
                field.trim();
                switch (col) {
                    case 0:
                        field.toCharArray(timeBuf, sizeof(timeBuf));
                        break;
                    case 3:
                        bt = field.toFloat();
                        break;
                    case 5:
                        fan = field.toFloat();
                        break;
                }
                col++;
                start = i + 1;
            }
        }

        // Parse MM:SS
        int mn = 0, sc = 0;
        sscanf(timeBuf, "%d:%d", &mn, &sc);

        pts[count].sec    = (uint16_t)(mn * 60 + sc);
        pts[count].bt     = bt;
        // Fan speed: valore CSV × 10 = RPM (es. 1470.0 × 10 = 14700)
        pts[count].fanRpm = (uint16_t)constrain((int)(fan * 10.0f), 0, 20000);
        count++;
    }
    f.close();

    // Log
    Serial.print("# SD: Caricato ");
    Serial.print(filename);
    Serial.print(" — ");
    Serial.print(count);
    Serial.print(" punti");
    if (count > 0) {
        Serial.print(", durata ");
        Serial.print(pts[count - 1].sec);
        Serial.print("s, BT ");
        Serial.print(pts[0].bt, 1);
        Serial.print("->");
        float maxBT = 0;
        for (int i = 0; i < count; i++)
            if (pts[i].bt > maxBT) maxBT = pts[i].bt;
        Serial.print(maxBT, 1);
        Serial.print("C, Fan ");
        Serial.print(pts[0].fanRpm);
        Serial.print("->");
        Serial.print(pts[count - 1].fanRpm);
        Serial.print(" RPM");
    }
    Serial.println();

    return count;
}

// ==================== PID CONTROLLER ====================

static float _pidIntegral  = 0;
static float _pidLastError = 0;
static unsigned long _pidLastMs = 0;
#define PID_MAX_INTEGRAL 5000.0f

// Circular buffer for windowed derivative
#define PID_ERR_BUF_SIZE 64
static float _pidErrBuf[PID_ERR_BUF_SIZE];
static unsigned long _pidErrTs[PID_ERR_BUF_SIZE];
static int _pidErrHead  = 0;
static int _pidErrCount = 0;

void pidReset() {
    _pidIntegral  = 0;
    _pidLastError = 0;
    _pidLastMs    = 0;
    _pidErrHead   = 0;
    _pidErrCount  = 0;
}

int pidCompute(float actualBT, float targetBT, float kp, float ki, float kd, int derSec) {
    unsigned long now = millis();
    float dt = (_pidLastMs > 0) ? (float)(now - _pidLastMs) / 1000.0f : 0.1f;
    if (dt < 0.01f) dt = 0.01f;
    if (dt > 2.0f)  dt = 2.0f;
    _pidLastMs = now;

    float error = targetBT - actualBT;

    _pidIntegral += error * dt;
    _pidIntegral = constrain(_pidIntegral, -PID_MAX_INTEGRAL, PID_MAX_INTEGRAL);

    // Store current error in circular buffer
    _pidErrBuf[_pidErrHead] = error;
    _pidErrTs[_pidErrHead]  = now;
    _pidErrHead = (_pidErrHead + 1) % PID_ERR_BUF_SIZE;
    if (_pidErrCount < PID_ERR_BUF_SIZE) _pidErrCount++;

    // Windowed derivative: find error ~derSec seconds ago
    float derivative;
    if (_pidErrCount > 1) {
        unsigned long windowMs = (unsigned long)derSec * 1000UL;
        float oldError = error;
        float elapsed  = dt;
        for (int i = 1; i < _pidErrCount; i++) {
            int idx = (_pidErrHead - 1 - i + PID_ERR_BUF_SIZE) % PID_ERR_BUF_SIZE;
            unsigned long e = now - _pidErrTs[idx];
            if (e >= windowMs || i == _pidErrCount - 1) {
                oldError = _pidErrBuf[idx];
                elapsed  = e / 1000.0f;
                if (elapsed < 0.01f) elapsed = 0.01f;
                break;
            }
        }
        derivative = (error - oldError) / elapsed;
    } else {
        derivative = (error - _pidLastError) / dt;
    }
    _pidLastError = error;

    float output = kp * error + ki * _pidIntegral + kd * derivative;
    return constrain((int)output, 0, 100);
}

// ==================== ROAST LOG (formato Artisan Scope) ====================

static File _logFile;
static bool _logOpen = false;
static char _logPath[24];
static unsigned long _logChargeSec = 0;

bool sdLogOpen() {
    if (_logOpen) sdLogClose(0, 0, 0, 0, 0, 0);

    // Trova il prossimo numero di log disponibile
    for (int i = 1; i <= 999; i++) {
        snprintf(_logPath, sizeof(_logPath), "/LOG_%03d.csv", i);
        if (!SD.exists(_logPath)) break;
        if (i == 999) {
            Serial.println("# LOG: Troppi file di log (max 999)");
            return false;
        }
    }

    _logFile = SD.open(_logPath, FILE_WRITE);
    if (!_logFile) {
        Serial.print("# LOG: Errore apertura ");
        Serial.println(_logPath);
        return false;
    }

    _logOpen = true;
    _logChargeSec = 0;

    // Riga 1: placeholder — verrà riscritta alla chiusura con i dati reali
    // Per ora scriviamo un header minimo che verrà sovrascritto
    // Artisan richiede la riga metadati come prima riga
    // Poiché non possiamo riscrivere su SD, scriviamo i metadati alla fine
    // e usiamo un formato che Artisan può comunque leggere

    // Riga 1: metadati (scriveremo valori placeholder, Artisan li legge)
    _logFile.println("Date:\tUnit:C");

    // Riga 2: intestazioni colonne (tab-separated, identiche ad Artisan)
    _logFile.println("Time1\tTime2\tET\tBT\tEvent\tFAN\tHeat");
    _logFile.flush();

    Serial.print("# LOG: Aperto ");
    Serial.println(_logPath);
    return true;
}

void sdLogWrite(unsigned long sec, float et, float bt, float fan, float heat,
                float targetBT, const char* event) {
    if (!_logOpen) return;

    char time1[8], time2[8];
    snprintf(time1, sizeof(time1), "%02lu:%02lu", sec / 60, sec % 60);

    // Time2: tempo dal CHARGE (vuoto prima del CHARGE)
    if (_logChargeSec > 0 && sec >= _logChargeSec) {
        unsigned long t2 = sec - _logChargeSec;
        snprintf(time2, sizeof(time2), "%02lu:%02lu", t2 / 60, t2 % 60);
    } else {
        time2[0] = '\0';
    }

    // Se evento è CHARGE, segna il timestamp
    if (event && strcmp(event, "CHARGE") == 0) {
        _logChargeSec = sec;
        snprintf(time2, sizeof(time2), "00:00");
    }

    // Scrivi riga tab-separated (formato Artisan standard 7 colonne)
    char line[128];
    if (event && event[0] != '\0') {
        snprintf(line, sizeof(line), "%s\t%s\t%.1f\t%.1f\t%s\t%.1f\t%.1f",
                 time1, time2, et, bt, event, fan, heat);
    } else {
        snprintf(line, sizeof(line), "%s\t%s\t%.1f\t%.1f\t\t%.1f\t%.1f",
                 time1, time2, et, bt, fan, heat);
    }
    _logFile.println(line);

    // Flush ogni 10 secondi
    if (sec % 10 == 0) _logFile.flush();
}

void sdLogClose(unsigned long chargeSec, unsigned long tpSec,
                unsigned long fcsSec, unsigned long dropSec,
                unsigned long coolSec, unsigned long totalSec) {
    if (!_logOpen) return;
    _logFile.flush();
    _logFile.close();
    _logOpen = false;

    // Riscrivi la prima riga con i metadati degli eventi
    // Apri il file originale in lettura e scrivi in un file temporaneo
    File src = SD.open(_logPath, FILE_READ);
    if (!src) {
        Serial.println("# LOG: Errore riapertura per metadati");
        return;
    }

    const char* tmpPath = "/LOG_TMP.csv";
    File dst = SD.open(tmpPath, FILE_WRITE);
    if (!dst) {
        src.close();
        Serial.println("# LOG: Errore creazione file temporaneo");
        return;
    }

    // Scrivi la riga metadati reale
    char meta[256];
    char chBuf[8] = "", tpBuf[8] = "", fcBuf[8] = "", drBuf[8] = "", coBuf[8] = "", tiBuf[8] = "";
    if (chargeSec > 0) snprintf(chBuf, 8, "%02lu:%02lu", chargeSec/60, chargeSec%60);
    if (tpSec > 0)     snprintf(tpBuf, 8, "%02lu:%02lu", tpSec/60, tpSec%60);
    if (fcsSec > 0)    snprintf(fcBuf, 8, "%02lu:%02lu", fcsSec/60, fcsSec%60);
    if (dropSec > 0)   snprintf(drBuf, 8, "%02lu:%02lu", dropSec/60, dropSec%60);
    if (coolSec > 0)   snprintf(coBuf, 8, "%02lu:%02lu", coolSec/60, coolSec%60);
    if (totalSec > 0)  snprintf(tiBuf, 8, "%02lu:%02lu", totalSec/60, totalSec%60);

    snprintf(meta, sizeof(meta),
             "Date:\tUnit:C\tCHARGE:%s\tTP:%s\tDRYe:\tFCs:%s\tFCe:\tSCs:\tSCe:\tDROP:%s\tCOOL:%s\tTime:%s",
             chBuf, tpBuf, fcBuf, drBuf, coBuf, tiBuf);
    dst.println(meta);

    // Salta la prima riga del file originale (header placeholder)
    if (src.available()) src.readStringUntil('\n');

    // Copia tutto il resto
    while (src.available()) {
        String line = src.readStringUntil('\n');
        dst.println(line);
    }

    src.close();
    dst.flush();
    dst.close();

    // Sostituisci il file originale col temporaneo
    SD.remove(_logPath);
    SD.rename(tmpPath, _logPath);

    Serial.print("# LOG: File chiuso con metadati → ");
    Serial.println(_logPath);
}
