// ===============================================
// Tostatore.cpp — Menu & Display per Coffee Roaster
// Coffee Roaster Control System  —  v4.0 SD+PID
// LCD 16x2 I2C (0x27) + 5 Pulsanti + SD Card
// ===============================================
//
// HARDWARE:
//   LCD I2C 16x2 ............. SDA=GPIO16, SCL=GPIO17, addr 0x27
//   BTN UP ................... GPIO 14
//   BTN DOWN ................. GPIO 13
//   BTN OK / Start ........... GPIO 25
//   BTN Profile (Home) ....... GPIO 26  (singolo=torna a HOME, doppio=FC mark)
//   BTN Menu ................. GPIO 12  (entra/scorre menu)
//   SD Card (SPI) ............ CS=GPIO4, SCK=18, MISO=19, MOSI=23
//
// NUOVO v4.0:
//   - Lettura profili CSV da micro SD
//   - Browser profili su LCD con 5 pulsanti
//   - PID controller per seguire curva BT del profilo
//   - Parametri PID (Kp, Ki, Kd) configurabili da menu
//   - Triplo CONFIRM dalla schermata principale per avviare
//   - Doppio FC/BACK per fermare e andare in cooling
//
// ===============================================

#include "Tostatore.h"
#include <Wire.h>
#include <LiquidCrystal_PCF8574.h>
#include <Preferences.h>
#include <Adafruit_MAX31856.h>
#include "SDProfile.h"

// ========== PIN ==========
#define I2C_SDA_PIN   16
#define I2C_SCL_PIN   17

// ========== PULSANTI ==========
#define BTN_UP      14
#define BTN_DOWN    13
#define BTN_OK      25
#define BTN_PROFILE 26
#define BTN_MENU    12
#define BTN_DEBOUNCE_MS 200

// ========== LCD ==========
static LiquidCrystal_PCF8574 lcd(0x27);
static Preferences nvs;

// ========== COMPENSAZIONE (visibili da main.cpp) ==========
float tostatoreCompPercent = 0.0f;
static float compFactor = 1.0f;

// ========== COOLING (visibili da main.cpp) ==========
bool tostatoreCoolingActive = false;
int  tostatoreCoolingFanRpm = 14000;

// ========== TRIM RPM TEMPO REALE (visibile da main.cpp) ==========
int tostatoreRpmTrim = 0;
static unsigned long trimFlashEnd = 0;
#define TRIM_FLASH_MS 2000

// ========== PROFILE PID MODE (visibili da main.cpp) ==========
bool tostatoreProfileActive = false;
int  tostatoreProfileFanRpm = 0;
int  tostatoreProfileSSR    = 0;

// ========== PROFILE MONITOR-ONLY MODE ==========
// Quando priorità = Profile, Artisan può leggere (READ) ma i comandi
// CHAN/OT1/ARM/STOP vengono ignorati. Il tostatore segue solo il profilo SD.
bool tostatoreProfileMonitorOnly = false;

// ========== PROFILE DATA ==========
static ProfilePt profileData[MAX_PROFILE_PTS];
static int  profileLen = 0;
static char profileName[PROFILE_NAME_LEN] = "";
static bool profileLoaded = false;
static bool sdOk = false;

// ========== PROFILE BROWSER ==========
static char profileFiles[MAX_PROFILE_FILES][PROFILE_NAME_LEN];
static int  profileFileCount = 0;
static int  profileBrowseIdx = 0;

// ========== PID MULTI-SEGMENTO (Artisan Style) ==========
// 3 segmenti: ognuno con soglia SV e propri Kp/Ki/Kd
// Valori ×1000 per 3 decimali (1.300 → 1300)
#define PID_SEGS 3
static int pidSV [PID_SEGS] = { 800, 1300, 1850};   // SV×10:  80.0, 130.0, 185.0 °C
static int pidKp [PID_SEGS] = {1300, 1500, 1400};   // Kp×1000: 1.300, 1.500, 1.400
static int pidKi [PID_SEGS] = {  50,   35,   40};   // Ki×1000: 0.050, 0.035, 0.040
static int pidKd [PID_SEGS] = {4500, 4400, 4350};   // Kd×1000: 4.500, 4.400, 4.350

// Editing PID
static int pidSegIdx   = 0;   // segmento corrente 0..2
static int pidParamIdx = 0;   // 0=SV 1=Kp 2=Ki 3=Kd 4=DerWin

// ========== PID ROAST STATE ==========
static unsigned long profileStartMs = 0;
static float pidTargetBT = 0.0f;
static int   pidTargetFanRpm = 0;
static bool  profilePreheatActive = false;
static bool  profilePreheatBlendActive = false;
static unsigned long profilePreheatBlendStartMs = 0;
static int   profilePreheatFixedSSR = 0;
#define HEATER_NOMINAL_W 1600

// ========== ARTISAN EVENT TIMESTAMPS (sec dal profileStart) ==========
static unsigned long evChargeSec = 0;
static unsigned long evTpSec     = 0;
static unsigned long evFcsSec    = 0;
static unsigned long evDropSec   = 0;
static unsigned long evCoolSec   = 0;
static float         tpMinBT     = 999.0f;  // per rilevare il turning point

// ========== TRIPLE-PRESS PLAY ==========
static int playPressCount = 0;
static unsigned long playFirstMs = 0;
static unsigned long playFlashEnd = 0;
#define PLAY_WINDOW_MS 3000
#define PLAY_FLASH_MS  1500

// ========== DOUBLE-PRESS OK (START) ==========
static bool okWaiting = false;
static unsigned long okFirstMs = 0;
#define OK_DOUBLE_WINDOW_MS 600  // finestra doppio click OK
#define OK_DOUBLE_MIN_GAP_MS 80  // gap minimo tra i due click

// ========== CONFIGURAZIONE SALVABILE ==========
static int cfgDensityX10   = 680;
static int cfgBatchSize    = 100;
static int cfgProcess      = 0;
static int cfgAltitude     = 0;
static int dtrTargetX10    = 98;
static int cfgPriority     = 0;
static int cfgCoolingRpm   = 14000;
static int cfgCoolingTimeSec = 180;
static int cfgFcTempX10    = 2100;
static int cfgPreheatEnabled    = 1;
static int cfgPreheatPowerW     = 1050;
static int cfgPreheatUntilBTx10 = 1200;
static int cfgPreheatMaxSec     = 60;
static int cfgPreheatBlendSec   = 6;
static int cfgPreheatGuardX10   = 30;

// ========== PROFILE SUB-MODE ==========
// Sottomenu configurazione modalità Profile
#define PROF_MODE_DTR     0   // FC manuale (doppio click) → DTR countdown
#define PROF_MODE_FC      1   // FC automatico (BT >= soglia) → DTR countdown
#define PROF_MODE_MANUAL  2   // FC manuale, DTR crescente, cooling manuale (doppio BACK)
static int cfgProfMode        = PROF_MODE_DTR;  // sotto-modalità Profile
static int cfgProfDtrX10      = 98;             // DTR target per Profile (1.0-30.0%, ×10)
static int cfgProfFcTempX10   = 2050;           // FC temp per Profile-FC (195.0-215.0°C, ×10)
static const char* profModeNames[3] = { "DTR", "FC", "Manuale" };
static const char* profModeShort[3] = { "DTR", "FC", "Man" };

#define PRIO_ARTISAN  0
#define PRIO_PROFILE  1

static const char* prioNames[2] = { "Artisan", "Profilo" };
static const char* processNames[3] = { "Washed", "Honey", "Natural" };
static const char* processShort[3] = { "Wash", "Hon", "Nat" };

// ========== FC & DTR ==========
static bool  fcMarked     = false;
static unsigned long fcElapsed = 0;
static float fcBT         = 0.0f;
static float currentDTR   = 0.0f;
static bool  dtrReached   = false;

// ========== COOLING STATE ==========
static unsigned long coolingStart   = 0;
static bool          coolingEndReq  = false;

// ========== EXTERN DA main.cpp ==========
extern volatile int fanUI;
extern int fanReal;
extern int rpmReal;
extern int rpmTarget;
extern volatile int ssrPower;
extern bool escArmed;
extern Adafruit_MAX31856 maxthermo;
extern void readFilteredTemperatures(float &bt, float &et);

// ========== MENU STATE MACHINE ==========
enum Screen {
    SCR_MAIN,
    SCR_MENU,
    SCR_EDIT,
    SCR_INFO,
    SCR_CONFIRM,
    SCR_PREFS,
    SCR_PRIO,       // Selezione priorità: Artisan / Profilo
    SCR_COFFEE,
    SCR_PROFILE,    // Browser profili SD
    SCR_PREHEAT,    // Config startup open-loop profilo
    SCR_PID,        // Editor PID multi-segmento
    SCR_PROF_CFG    // Configurazione modalità Profile
};
static Screen screen = SCR_MAIN;

// ========== MENU PRINCIPALE ==========
#define MI_PROFILE  0
#define MI_PREFS    1
#define MI_COFFEE   2
#define MI_PREHEAT  3
#define MI_PID      4
#define MI_INFO     5
#define MI_EXIT     6
#define MI_COUNT    7

static const char* menuLabels[MI_COUNT] = {
    "Profilo SD",
    "Preferenze",
    "Caffe",
    "Preheat",
    "PID Value",
    "Info Sistema",
    "X Esci"
};

static int menuIdx = 0;

// ========== INFO SISTEMA ==========
#define INFO_MOTOR   0
#define INFO_HEATER  1
#define INFO_ESP     2
#define INFO_BACK    3
#define INFO_COUNT   4

static const char* infoLabels[INFO_COUNT] = {
    "Ore Motore",
    "Ore Resistenza",
    "Ore ESP32",
    "< Indietro"
};

static int infoIdx  = 0;
static bool confirmYes = false;

// ========== PREFERENZE ==========
#define PREF_PRIORITY   0
#define PREF_QUOTA      1
#define PREF_COOL_FAN   2
#define PREF_COOL_TIME  3
#define PREF_BACK       4
#define PREF_COUNT      5

static const char* prefLabels[PREF_COUNT] = {
    "Priorita",
    "Quota (m slm)",
    "Cooling Fan",
    "Cooling Time",
    "< Indietro"
};

// ========== PREHEAT / STARTUP OPEN-LOOP ==========
#define PH_ENABLE  0
#define PH_POWER   1
#define PH_BT      2
#define PH_TIME    3
#define PH_BLEND   4
#define PH_GUARD   5
#define PH_BACK    6
#define PH_COUNT   7

static const char* phLabels[PH_COUNT] = {
    "Attivo",
    "Power W",
    "PID da BT",
    "Max Time",
    "Blend Sec",
    "Guard +C",
    "< Indietro"
};
static int phIdx = 0;

// ========== PID PARAM LABELS ==========
#define PIDP_SV   0
#define PIDP_KP   1
#define PIDP_KI   2
#define PIDP_KD   3
#define PIDP_DER  4
#define PIDP_COUNT 5
static const char* pidParamLabels[PIDP_COUNT] = {
    "SV", "Kp", "Ki", "Kd", "DerWin"
};
static int cfgPidDerSec = 8;  // finestra derivata PID (secondi)

static int prefIdx = 0;
static int prioSelIdx = 0;  // 0=Artisan, 1=Profilo (cursore SCR_PRIO)

// ========== SOTTOMENU PROFILE CONFIG ==========
#define PCFG_DTR      0
#define PCFG_FC       1
#define PCFG_MAN      2
#define PCFG_BACK     3
#define PCFG_COUNT    4

static const char* pcfgLabels[PCFG_COUNT] = {
    "DTR",
    "FC Temp",
    "Manual",
    "< Indietro"
};
static int pcfgIdx = 0;

// ========== SOTTOMENU CAFFE ==========
#define COFFEE_DENSITY   0
#define COFFEE_BATCH     1
#define COFFEE_PROCESS   2
#define COFFEE_BACK      3
#define COFFEE_COUNT     4

static const char* coffeeLabels[COFFEE_COUNT] = {
    "Densita",
    "Batch Size",
    "Processo",
    "< Indietro"
};

static int coffeeIdx = 0;

// ========== EDITING GENERICO ==========
static int    editVal            = 0;
static int    editMin            = 0;
static int    editMax            = 0;
static int    editStep           = 1;
static Screen editReturnScreen   = SCR_MENU;
static int*   editTargetVar      = nullptr;
static char   editLabel_[17]     = "";
static bool   editX10            = false;
static char   editUnit_[4]       = "";

// ========== DEBOUNCE PULSANTI ==========
static unsigned long btnDebounce[5] = {0};
static bool          btnPrevLow[5]  = {false}; // edge-trigger: evita ripetizioni col tasto tenuto

// ========== DOPPIO PRESS GPIO26 (FC) ==========
static unsigned long btn26FirstMs  = 0;
static bool          btn26Waiting  = false;
#define DOUBLE_PRESS_MS 700

static bool          btn26PrevState   = HIGH;
static unsigned long btn26DebounceMs  = 0;
#define BTN26_EDGE_DEBOUNCE_MS 60

// ========== TIMING ==========
static unsigned long lcdTime  = 0;
static unsigned long tempTime = 0;
#define LCD_INTERVAL   500
#define TEMP_INTERVAL  500

// ========== TEMPERATURA CACHE ==========
static float cBT = 0.0f;
static float cET = 0.0f;

// ========== RoR (Rate of Rise °C/min) ==========
// Buffer circolare 60 campioni × 0.5 s = finestra 30 secondi
#define ROR_BUF_SIZE   61
#define ROR_WINDOW_SEC 30
static float         rorBtBuf[ROR_BUF_SIZE]  = {0};
static unsigned long rorTsBuf[ROR_BUF_SIZE]  = {0};
static int           rorHead   = 0;
static int           rorCount  = 0;
static float         currentRoR = 0.0f;  // °C/min, visibile globalmente

static void rorReset() {
    memset(rorBtBuf, 0, sizeof(rorBtBuf));
    memset(rorTsBuf, 0, sizeof(rorTsBuf));
    rorHead  = 0;
    rorCount = 0;
    currentRoR = 0.0f;
}

// Aggiunge una lettura e ricalcola RoR sulla finestra disponibile
static void rorUpdate(float bt, unsigned long nowMs) {
    if (bt < 10.0f) return;               // ignora letture spurie prima del CHARGE
    rorBtBuf[rorHead] = bt;
    rorTsBuf[rorHead] = nowMs;
    rorHead = (rorHead + 1) % ROR_BUF_SIZE;
    if (rorCount < ROR_BUF_SIZE) rorCount++;

    if (rorCount < 2) { currentRoR = 0.0f; return; }

    // Indice del campione più vecchio nella finestra 30s
    int oldest = (rorHead - rorCount + ROR_BUF_SIZE) % ROR_BUF_SIZE;

    // Trova il campione più vecchio entro la finestra di ROR_WINDOW_SEC
    int   wStart = oldest;
    int   wCount = rorCount;
    for (int i = 0; i < rorCount - 1; i++) {
        int idx = (oldest + i) % ROR_BUF_SIZE;
        int newest = (rorHead - 1 + ROR_BUF_SIZE) % ROR_BUF_SIZE;
        unsigned long dtMs = rorTsBuf[newest] - rorTsBuf[idx];
        if (dtMs <= (unsigned long)ROR_WINDOW_SEC * 1000) {
            wStart = idx;
            wCount = rorCount - i;
            break;
        }
    }

    // Regressione lineare minima quadratica sulla finestra
    // (più robusta del semplice delta begin→end con rumore)
    int newest = (rorHead - 1 + ROR_BUF_SIZE) % ROR_BUF_SIZE;
    float sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0;
    float t0 = (float)rorTsBuf[wStart] / 1000.0f; // secondi base
    int n = 0;
    for (int i = 0; i < wCount; i++) {
        int idx = (wStart + i) % ROR_BUF_SIZE;
        float x = (float)rorTsBuf[idx] / 1000.0f - t0;
        float y = rorBtBuf[idx];
        sumX  += x; sumY  += y;
        sumXY += x * y; sumX2 += x * x;
        n++;
    }
    if (n < 2) { currentRoR = 0.0f; return; }
    float denom = (float)n * sumX2 - sumX * sumX;
    if (fabsf(denom) < 1e-6f) { currentRoR = 0.0f; return; }
    float slopePerSec = ((float)n * sumXY - sumX * sumY) / denom;
    currentRoR = slopePerSec * 60.0f;  // converti in °C/min
}

// ========== DTR LOG PERIODICO ==========
static unsigned long dtrLogTime = 0;
#define DTR_LOG_INTERVAL 5000

// ========== LCD ANTI-FLICKER CACHE ==========
static char lcdCache[2][17] = { {0}, {0} };

// ========== TIMER TOSTATURA ==========
static unsigned long roastStart = 0;
static bool roastOn = false;
#define ROAST_START_RPM 14000

// ========== CONTATORI ORE ==========
static unsigned long totalMotorSec  = 0;
static unsigned long totalHeaterSec = 0;
static unsigned long totalEspSec    = 0;
static unsigned long lastAccumTime  = 0;
#define ACCUM_SAVE_INTERVAL 60000

static unsigned long lastHoursSave  = 0;
static bool hoursDirty = false;

// ========== FORWARD DECLARATIONS ==========
static void serialHelp();
static void startCooling();
static void stopCooling();

// ==========================================================
// FUNZIONI HELPER
// ==========================================================

static void recalc() {
    float altFactor = 1.0f + (float)cfgAltitude * 0.00005f;
    float densFactor = 1.0f + (float)(cfgDensityX10 - 680) * 0.0005f;
    float batchFactor = 0.95f + ((float)cfgBatchSize / 100.0f) * 0.05f;
    static const float processFactors[] = { 1.000f, 1.005f, 1.010f };
    float procFactor = processFactors[constrain(cfgProcess, 0, 2)];
    compFactor = altFactor * densFactor * batchFactor * procFactor;
    tostatoreCompPercent = (compFactor - 1.0f) * 100.0f;
    tostatoreCoolingFanRpm = cfgCoolingRpm;
}

static int preheatPowerToSSR(int watts) {
    return constrain((watts * 100 + HEATER_NOMINAL_W / 2) / HEATER_NOMINAL_W, 0, 100);
}

static void endProfilePreheat(const char* reason) {
    if (!profilePreheatActive) return;
    profilePreheatActive = false;
    pidReset();
    if (cfgPreheatBlendSec > 0 && profilePreheatFixedSSR > 0) {
        profilePreheatBlendActive = true;
        profilePreheatBlendStartMs = millis();
    } else {
        profilePreheatBlendActive = false;
    }
    Serial.print("# Profile Preheat -> PID (reason=");
    Serial.print(reason);
    Serial.print(", BT=");
    Serial.print(cBT, 1);
    Serial.print("C, t=");
    Serial.print((millis() - profileStartMs) / 1000UL);
    Serial.println("s)");
}

static void cfgSave() {
    nvs.begin("Tostatore", false);
    nvs.putInt("dg",  cfgDensityX10);
    nvs.putInt("bs",  cfgBatchSize);
    nvs.putInt("pc",  cfgProcess);
    nvs.putInt("a",   cfgAltitude);
    nvs.putInt("dt",  dtrTargetX10);
    nvs.putInt("pr",  cfgPriority);
    nvs.putInt("cr",  cfgCoolingRpm);
    nvs.putInt("ct",  cfgCoolingTimeSec);
    nvs.putInt("ft",  cfgFcTempX10);
    nvs.putInt("pm",  cfgProfMode);
    nvs.putInt("pd",  cfgProfDtrX10);
    nvs.putInt("pf",  cfgProfFcTempX10);
    nvs.putInt("phe", cfgPreheatEnabled);
    nvs.putInt("php", cfgPreheatPowerW);
    nvs.putInt("phb", cfgPreheatUntilBTx10);
    nvs.putInt("pht", cfgPreheatMaxSec);
    nvs.putInt("phl", cfgPreheatBlendSec);
    nvs.putInt("phg", cfgPreheatGuardX10);
    // PID 3 segmenti
    for (int s = 0; s < PID_SEGS; s++) {
        char k[6];
        snprintf(k, 6, "sv%d", s); nvs.putInt(k, pidSV[s]);
        snprintf(k, 6, "kp%d", s); nvs.putInt(k, pidKp[s]);
        snprintf(k, 6, "ki%d", s); nvs.putInt(k, pidKi[s]);
        snprintf(k, 6, "kd%d", s); nvs.putInt(k, pidKd[s]);
    }
    nvs.putInt("pds", cfgPidDerSec);
    nvs.end();
}

static void cfgLoad() {
    nvs.begin("Tostatore", true);
    cfgDensityX10    = nvs.getInt("dg", 680);
    cfgBatchSize     = nvs.getInt("bs", 100);
    cfgProcess       = nvs.getInt("pc", 0);
    cfgAltitude      = nvs.getInt("a",  0);
    dtrTargetX10     = nvs.getInt("dt", 98);
    cfgPriority      = constrain(nvs.getInt("pr", PRIO_ARTISAN), 0, 1);
    cfgCoolingRpm    = nvs.getInt("cr", 14000);
    cfgCoolingTimeSec= nvs.getInt("ct", 180);
    cfgFcTempX10     = nvs.getInt("ft", 2100);
    cfgProfMode      = constrain(nvs.getInt("pm", PROF_MODE_DTR), 0, 2);
    cfgProfDtrX10    = constrain(nvs.getInt("pd", 98), 10, 300);
    cfgProfFcTempX10 = constrain(nvs.getInt("pf", 2050), 1950, 2150);
    cfgPreheatEnabled = constrain(nvs.getInt("phe", 1), 0, 1);
    cfgPreheatPowerW = constrain(nvs.getInt("php", 1050), 0, 1400);
    cfgPreheatUntilBTx10 = constrain(nvs.getInt("phb", 1200), 900, 1600);
    cfgPreheatMaxSec = constrain(nvs.getInt("pht", 60), 5, 180);
    cfgPreheatBlendSec = constrain(nvs.getInt("phl", 6), 0, 30);
    cfgPreheatGuardX10 = constrain(nvs.getInt("phg", 30), 0, 100);
    // PID 3 segmenti
    int defSV[PID_SEGS]  = { 800, 1300, 1850};
    int defKp[PID_SEGS]  = {1300, 1500, 1400};
    int defKi[PID_SEGS]  = {  50,   35,   40};
    int defKd[PID_SEGS]  = {4500, 4400, 4350};
    for (int s = 0; s < PID_SEGS; s++) {
        char k[6];
        snprintf(k, 6, "sv%d", s); pidSV[s] = nvs.getInt(k, defSV[s]);
        snprintf(k, 6, "kp%d", s); pidKp[s] = nvs.getInt(k, defKp[s]);
        snprintf(k, 6, "ki%d", s); pidKi[s] = nvs.getInt(k, defKi[s]);
        snprintf(k, 6, "kd%d", s); pidKd[s] = nvs.getInt(k, defKd[s]);
    }
    cfgPidDerSec = constrain(nvs.getInt("pds", 8), 1, 30);
    if (cfgFcTempX10 < 1000) cfgFcTempX10 *= 10;
    cfgDensityX10 = constrain(cfgDensityX10, 600, 800);
    cfgBatchSize  = constrain(cfgBatchSize, 50, 110);
    cfgProcess    = constrain(cfgProcess, 0, 2);
    for (int s = 0; s < PID_SEGS; s++) {
        pidSV[s] = constrain(pidSV[s], 0, 2500);
        pidKp[s] = constrain(pidKp[s], 0, 9999);
        pidKi[s] = constrain(pidKi[s], 0, 9999);
        pidKd[s] = constrain(pidKd[s], 0, 9999);
    }
    nvs.end();
    recalc();
    // Forza priorità Artisan (WiFi/Modbus) finché display/pulsanti sono staccati
    cfgPriority = PRIO_ARTISAN;
    tostatoreProfileMonitorOnly = false;
}

static void hoursSave() {
    nvs.begin("Tostatore", false);
    nvs.putULong("fm", totalMotorSec);
    nvs.putULong("hs", totalHeaterSec);
    nvs.putULong("es", totalEspSec);
    nvs.end();
    hoursDirty = false;
    Serial.println("# Tostatore: Ore salvate in NVS");
}

static void hoursLoad() {
    nvs.begin("Tostatore", true);
    totalMotorSec  = nvs.getULong("fm", 0);
    totalHeaterSec = nvs.getULong("hs", 0);
    totalEspSec    = nvs.getULong("es", 0);
    nvs.end();
}

static void fmtHours(char* buf, int bufLen, unsigned long totalSec) {
    unsigned long h = totalSec / 3600;
    unsigned long m = (totalSec % 3600) / 60;
    snprintf(buf, bufLen, "%luh %02lum", h, m);
}

static void fmtTime(char* buf, int bufLen, unsigned long sec) {
    snprintf(buf, bufLen, "%02lu:%02lu", sec / 60, sec % 60);
}

static void fmtDtrCountdown(char* buf, int bufLen, const char* timeBuf, float dtrRemaining) {
    snprintf(buf, bufLen, "%s D-%04.1f%%", timeBuf, dtrRemaining);
}

static void printRow(int row, const char* s) {
    char buf[17];
    strncpy(buf, s, 16);
    buf[16] = '\0';
    int len = (int)strlen(buf);
    for (int i = len; i < 16; i++) buf[i] = ' ';
    buf[16] = '\0';
    for (int i = 0; i < 16; i++) {
        if (buf[i] != lcdCache[row][i]) {
            lcd.setCursor(i, row);
            lcd.write(buf[i]);
            lcdCache[row][i] = buf[i];
        }
    }
}

// ==========================================================
// INPUT — PULSANTI
// ==========================================================

static bool btnPressed(int pin, int idx) {
    bool isLow = (digitalRead(pin) == LOW);
    if (!isLow) {
        btnPrevLow[idx] = false;    // reset: pronto per il prossimo press
        return false;
    }
    if (btnPrevLow[idx]) return false;  // tenuto premuto: non ripetere
    if (millis() - btnDebounce[idx] < BTN_DEBOUNCE_MS) return false;  // debounce bounce
    btnPrevLow[idx]   = true;
    btnDebounce[idx]  = millis();
    return true;
}

static bool detectDoubleOK(bool pressed) {
    unsigned long now = millis();
    // Scade la finestra
    if (okWaiting && (now - okFirstMs > OK_DOUBLE_WINDOW_MS)) {
        okWaiting = false;
    }
    if (!pressed) return false;
    if (!okWaiting) {
        okWaiting = true;
        okFirstMs = now;
        Serial.println("# Tostatore: OK click 1/2 per avvio");
        return false;
    } else {
        if (now - okFirstMs < OK_DOUBLE_MIN_GAP_MS) return false;
        okWaiting = false;
        Serial.println("# Tostatore: DOPPIO OK rilevato! Avvio tostatura...");
        return true;
    }
}

static bool readBtn26Edge() {
    bool reading = digitalRead(BTN_PROFILE);
    if (millis() - btn26DebounceMs < BTN26_EDGE_DEBOUNCE_MS) return false;
    if (reading == LOW && btn26PrevState == HIGH) {
        btn26PrevState  = LOW;
        btn26DebounceMs = millis();
        return true;
    }
    if (reading == HIGH && btn26PrevState == LOW) {
        btn26PrevState  = HIGH;
        btn26DebounceMs = millis();
    }
    return false;
}

#define DOUBLE_MIN_GAP_MS 120
static bool detectDoubleFC(bool rawPress) {
    unsigned long now = millis();
    if (btn26Waiting && (now - btn26FirstMs >= DOUBLE_PRESS_MS)) {
        btn26Waiting = false;
    }
    if (!rawPress) return false;
    if (!btn26Waiting) {
        btn26Waiting = true;
        btn26FirstMs = now;
        return false;
    } else {
        if (now - btn26FirstMs < DOUBLE_MIN_GAP_MS) return false;
        btn26Waiting = false;
        Serial.println("# GPIO26: DOPPIO PRESS confermato!");
        return true;
    }
}

// ==========================================================
// COOLING
// ==========================================================

static void startCooling() {
    tostatoreCoolingActive  = true;
    tostatoreCoolingFanRpm  = cfgCoolingRpm;
    coolingStart          = millis();
    coolingEndReq         = false;
    ssrPower              = 0;
    profilePreheatActive = false;
    profilePreheatBlendActive = false;
    Serial.println("# Tostatore: COOLING AVVIATO");
    Serial.print("#   Fan="); Serial.print(cfgCoolingRpm);
    Serial.print("RPM  Durata="); Serial.print(cfgCoolingTimeSec);
    Serial.println("s");
}

static void stopCooling() {
    tostatoreCoolingActive = false;
    tostatoreCoolingFanRpm = 0;
    // Ferma il motore
    fanUI = 0;
    ssrPower = 0;
    // Reset stato tostatura
    roastOn = false;
    fcMarked = false;
    currentDTR = 0.0f;
    dtrReached = false;
    tostatoreRpmTrim = 0;
    // Registra evento COOL
    if (profileStartMs > 0)
        evCoolSec = (millis() - profileStartMs) / 1000;
    unsigned long totalSec = evCoolSec > 0 ? evCoolSec : evDropSec;
    // Chiudi log se ancora aperto (con tutti i timestamp)
    sdLogClose(evChargeSec, evTpSec, evFcsSec, evDropSec, evCoolSec, totalSec);
    Serial.println("# Tostatore: COOLING TERMINATO — Sistema pronto");
}

// ==========================================================
// PROFILE PID — Lookup & Start/Stop
// ==========================================================

static void profileLookup(unsigned long elapsedSec) {
    if (profileLen == 0) return;

    // Oltre la fine del profilo
    if (elapsedSec >= profileData[profileLen - 1].sec) {
        pidTargetBT     = profileData[profileLen - 1].bt;
        pidTargetFanRpm = profileData[profileLen - 1].fanRpm;
        return;
    }

    // Interpolazione lineare tra punti
    for (int i = 0; i < profileLen - 1; i++) {
        if (elapsedSec >= profileData[i].sec && elapsedSec < profileData[i + 1].sec) {
            float t = (float)(elapsedSec - profileData[i].sec) /
                      (float)(profileData[i + 1].sec - profileData[i].sec);
            pidTargetBT = profileData[i].bt +
                          t * (profileData[i + 1].bt - profileData[i].bt);
            pidTargetFanRpm = profileData[i].fanRpm +
                              (int)(t * (float)(profileData[i + 1].fanRpm -
                                                profileData[i].fanRpm));
            return;
        }
    }

    pidTargetBT     = profileData[0].bt;
    pidTargetFanRpm = profileData[0].fanRpm;
}

static void startProfile() {
    tostatoreProfileActive = true;
    profileStartMs = millis();
    roastOn    = true;
    roastStart = profileStartMs;
    pidReset();
    pidTargetBT = profileData[0].bt;
    pidTargetFanRpm = profileData[0].fanRpm;
    tostatoreProfileFanRpm = pidTargetFanRpm;
    profilePreheatFixedSSR = preheatPowerToSSR(cfgPreheatPowerW);
    profilePreheatActive = (cfgPreheatEnabled && profilePreheatFixedSSR > 0 && cfgPreheatMaxSec > 0);
    profilePreheatBlendActive = false;
    profilePreheatBlendStartMs = 0;
    tostatoreProfileSSR = profilePreheatActive ? profilePreheatFixedSSR : 0;
    playPressCount = 0;
    // Reset event timestamps
    evChargeSec = 0;
    evTpSec     = 0;
    evFcsSec    = 0;
    evDropSec   = 0;
    evCoolSec   = 0;
    tpMinBT     = 999.0f;
    rorReset();  // Reset buffer RoR all'avvio tostatura
    // Apri file di log su SD
    if (sdOk) {
        sdLogOpen();
        // Scrivi prima riga con evento CHARGE
        sdLogWrite(0, cET, cBT, 0.0f, 0.0f, pidTargetBT, "CHARGE");
    }
    Serial.println("# ===== PROFILO PID AVVIATO =====");
    Serial.print("#   File: "); Serial.println(profileName);
    Serial.print("#   Punti: "); Serial.println(profileLen);
    Serial.print("#   Durata: "); Serial.print(profileData[profileLen - 1].sec); Serial.println("s");
    if (profilePreheatActive) {
        Serial.print("#   Preheat: ON ");
        Serial.print(cfgPreheatPowerW); Serial.print("W -> ");
        Serial.print(cfgPreheatUntilBTx10 / 10.0f, 1); Serial.print("C / ");
        Serial.print(cfgPreheatMaxSec); Serial.print("s blend=");
        Serial.print(cfgPreheatBlendSec); Serial.print("s guard=+");
        Serial.print(cfgPreheatGuardX10 / 10.0f, 1); Serial.println("C");
    } else {
        Serial.println("#   Preheat: OFF");
    }
    for (int s = 0; s < PID_SEGS; s++) {
        Serial.print("#   Seg"); Serial.print(s + 1);
        Serial.print(" SV="); Serial.print(pidSV[s] / 10.0f, 1);
        Serial.print(" Kp="); Serial.print(pidKp[s] / 1000.0f, 3);
        Serial.print(" Ki="); Serial.print(pidKi[s] / 1000.0f, 3);
        Serial.print(" Kd="); Serial.println(pidKd[s] / 1000.0f, 3);
    }
}

static void stopProfile() {
    tostatoreProfileActive = false;
    tostatoreProfileFanRpm = 0;
    tostatoreProfileSSR = 0;
    profilePreheatActive = false;
    profilePreheatBlendActive = false;
    // Registra evento DROP
    if (profileStartMs > 0)
        evDropSec = (millis() - profileStartMs) / 1000;
    unsigned long totalSec = evDropSec;
    // Scrivi ultima riga con evento DROP
    sdLogWrite(evDropSec, cET, cBT, 0.0f, 0.0f, pidTargetBT, "DROP");
    sdLogClose(evChargeSec, evTpSec, evFcsSec, evDropSec, evCoolSec, totalSec);
    Serial.println("# ===== PROFILO PID FERMATO =====");
}

// ==========================================================
// SCHERMATE LCD
// ==========================================================

static void drawMain() {
    char r0[17], r1[17];
    unsigned long elapsedSec = roastOn ? (millis() - roastStart) / 1000 : 0;
    char timeBuf[8];
    fmtTime(timeBuf, sizeof(timeBuf), elapsedSec);

    // Flash overlay: trim
    if (millis() < trimFlashEnd) {
        snprintf(r0, 17, "BT:%5.1f  R%5d", cBT, rpmReal);
        snprintf(r1, 17, "  Trim: %+4d RPM", tostatoreRpmTrim);
        printRow(0, r0);
        printRow(1, r1);
        return;
    }

    // Flash overlay: triple-press PLAY
    if (millis() < playFlashEnd) {
        if (playPressCount >= 3) {
            printRow(0, " AVVIO PROFILO!");
            printRow(1, "   >>> GO! <<<");
        } else {
            snprintf(r0, 17, "  Avvio Profilo");
            snprintf(r1, 17, "   PLAY %d/3", playPressCount);
            printRow(0, r0);
            printRow(1, r1);
        }
        return;
    }

    char rP = (tostatoreRpmTrim != 0) ? 'T' : 'R';

    if (tostatoreCoolingActive) {
        // ---- COOLING ----
        unsigned long remaining = 0;
        unsigned long elapsed   = (millis() - coolingStart) / 1000;
        if (elapsed < (unsigned long)cfgCoolingTimeSec)
            remaining = (unsigned long)cfgCoolingTimeSec - elapsed;
        char remBuf[8];
        fmtTime(remBuf, sizeof(remBuf), remaining);
        snprintf(r0, 17, "BT:%5.1f COOL", cBT);
        snprintf(r1, 17, "%c%5d  -%s", rP, rpmReal, remBuf);

    } else if (!roastOn) {
        // ---- IDLE ----
        snprintf(r0, 17, "BT:%5.1f ET%4.1f", cBT, cET);
        if (profileLoaded && cfgPriority == PRIO_PROFILE) {
            // Modalità Profile: prefisso compatto + nome scorrevole dx→sx
            static uint32_t lastScrollMs = 0;
            static int scrollPos = 0;
            uint32_t now = millis();
            if (now - lastScrollMs >= 350) {
                lastScrollMs = now;
                scrollPos++;
            }
            // Nome puro senza estensione
            char pureName[17];
            strncpy(pureName, profileName, 16);
            pureName[16] = '\0';
            char* dotPtr = strrchr(pureName, '.');
            if (dotPtr) *dotPtr = '\0';
            int nameLen = (int)strlen(pureName);
            char prefix[8];
            int scrollWidth = 9;
            switch (cfgProfMode) {
                case PROF_MODE_FC:
                    snprintf(prefix, sizeof(prefix), "F%05.1f", cfgProfFcTempX10 / 10.0f);
                    scrollWidth = 10;
                    break;
                case PROF_MODE_DTR:
                    snprintf(prefix, sizeof(prefix), "D%04.1f", cfgProfDtrX10 / 10.0f);
                    scrollWidth = 11;
                    break;
                default: // PROF_MODE_MANUAL
                    snprintf(prefix, sizeof(prefix), "Man");
                    scrollWidth = 13;
                    break;
            }
            int totalLen = scrollWidth + nameLen;
            int pos = scrollPos % totalLen;
            // Finestra scorrevole: scrollWidth spazi iniziali + nome
            char scrollBuf[14];
            for (int i = 0; i < scrollWidth; i++) {
                int textIdx = pos + i;
                if (textIdx < scrollWidth)                        scrollBuf[i] = ' ';
                else if (textIdx < scrollWidth + nameLen)         scrollBuf[i] = pureName[textIdx - scrollWidth];
                else                                              scrollBuf[i] = ' ';
            }
            scrollBuf[scrollWidth] = '\0';
            snprintf(r1, 17, "%s%s", prefix, scrollBuf);
        } else if (profileLoaded) {
            // Altre priorità: mostra nome + hint triplo CONFIRM
            char nameBuf[11];
            strncpy(nameBuf, profileName, 10);
            nameBuf[10] = '\0';
            char* dot = strrchr(nameBuf, '.');
            if (dot) *dot = '\0';
            snprintf(r1, 17, "SD:%.8s >>x3", nameBuf);
        } else {
            snprintf(r1, 17, "%c%5d  SSR:%3d%%", rP, rpmReal, ssrPower);
        }

    } else {
        // ---- IN TOSTATURA (profilo PID o classica) ----
        // Riga 0: BT + RoR (°C/min) — la metrica chiave della tostatura specialty
        char rorSign = (currentRoR >= 0) ? '+' : '-';
        float rorAbs = fabsf(currentRoR);
        snprintf(r0, 17, "BT:%5.1f %c%4.1f'", cBT, rorSign, rorAbs);

        // Calcola DTR se FC segnato
        float dtrRemaining = 0.0f;
        if (fcMarked) {
            unsigned long totalMs = millis() - roastStart;
            if (totalMs > 0) {
                unsigned long devMs = totalMs - fcElapsed;
                currentDTR = (float)devMs / (float)totalMs * 100.0f;
            }
            float targetDTR = (float)cfgProfDtrX10 / 10.0f;
            dtrRemaining = targetDTR - currentDTR;
            if (dtrRemaining < 0.0f) dtrRemaining = 0.0f;
        }

        // Calcola tempo FC per display Manuale (mm:ss da FC)
        char fcTimeBuf[8] = "";
        if (fcMarked) {
            unsigned long fcMs = millis() - roastStart - fcElapsed;
            fmtTime(fcTimeBuf, sizeof(fcTimeBuf), fcMs / 1000);
        }

        // Riga 1: tempo + RPM + info priorità
        switch (cfgPriority) {
            case PRIO_ARTISAN:
                if (tostatoreProfileActive && profilePreheatActive)
                    snprintf(r1, 17, "%s PH%4dW", timeBuf, cfgPreheatPowerW);
                else if (tostatoreProfileActive)
                    snprintf(r1, 17, "%s %c%5d>%4.0f", timeBuf, rP, rpmReal, pidTargetBT);
                else
                    snprintf(r1, 17, "%s %c%5d %3d%%", timeBuf, rP, rpmReal, ssrPower);
                break;
            case PRIO_PROFILE:
                switch (cfgProfMode) {
                    case PROF_MODE_DTR:
                        if (profilePreheatActive)
                            snprintf(r1, 17, "%s PH%4dW", timeBuf, cfgPreheatPowerW);
                        else if (fcMarked)
                            fmtDtrCountdown(r1, sizeof(r1), timeBuf, dtrRemaining);
                        else
                            snprintf(r1, 17, "%s DTR%4.1f%%", timeBuf, cfgProfDtrX10 / 10.0f);
                        break;
                    case PROF_MODE_FC:
                        if (profilePreheatActive)
                            snprintf(r1, 17, "%s PH%4dW", timeBuf, cfgPreheatPowerW);
                        else if (fcMarked)
                            fmtDtrCountdown(r1, sizeof(r1), timeBuf, dtrRemaining);
                        else
                            snprintf(r1, 17, "%s FC>%5.1f", timeBuf, cfgProfFcTempX10 / 10.0f);
                        break;
                    case PROF_MODE_MANUAL:
                        if (profilePreheatActive)
                            snprintf(r1, 17, "%s PH%4dW", timeBuf, cfgPreheatPowerW);
                        else if (fcMarked)
                            snprintf(r1, 17, "%s D%4.1f%% %s", timeBuf, currentDTR, fcTimeBuf);
                        else
                            snprintf(r1, 17, "%s %c%5d Man", timeBuf, rP, rpmReal);
                        break;
                }
                break;
        }
    }
    printRow(0, r0);
    printRow(1, r1);
}

static void drawMenu() {
    char buf[17];
    snprintf(buf, 17, ">%s", menuLabels[menuIdx]);
    printRow(0, buf);
    switch (menuIdx) {
        case MI_PROFILE:
            if (profileLoaded)
                snprintf(buf, 17, " [%.14s]", profileName);
            else if (!sdOk)
                snprintf(buf, 17, " No SD Card");
            else
                snprintf(buf, 17, " OK=sfoglia");
            break;
        case MI_PREFS:
            snprintf(buf, 17, " OK=entra");
            break;
        case MI_COFFEE:
            snprintf(buf, 17, " %.1f/%dg %s", cfgDensityX10 / 10.0f,
                     cfgBatchSize, processShort[cfgProcess]);
            break;
        case MI_PREHEAT:
            if (cfgPreheatEnabled)
                snprintf(buf, 17, " ON %4dW @%.0fC", cfgPreheatPowerW,
                         cfgPreheatUntilBTx10 / 10.0f);
            else
                snprintf(buf, 17, " OFF");
            break;
        case MI_PID:
            snprintf(buf, 17, " OK=3 segmenti");
            break;
        case MI_INFO:
            snprintf(buf, 17, " Ore & contatori");
            break;
        case MI_EXIT:
            snprintf(buf, 17, " OK=esci");
            break;
        default:
            buf[0] = '\0';
    }
    printRow(1, buf);
}

static void drawEdit() {
    char buf[17];
    printRow(0, editLabel_);
    if (editX10)
        snprintf(buf, 17, "  <<%5.1f%s>>", editVal / 10.0f, editUnit_);
    else
        snprintf(buf, 17, "  <<%4d%s >>", editVal, editUnit_);
    printRow(1, buf);
}

static void drawInfo() {
    char buf[17];
    char hbuf[12];
    snprintf(buf, 17, ">%s", infoLabels[infoIdx]);
    printRow(0, buf);
    switch (infoIdx) {
        case INFO_MOTOR:
            fmtHours(hbuf, sizeof(hbuf), totalMotorSec);
            snprintf(buf, 17, " %s", hbuf);
            break;
        case INFO_HEATER:
            fmtHours(hbuf, sizeof(hbuf), totalHeaterSec);
            snprintf(buf, 17, " %s", hbuf);
            break;
        case INFO_ESP:
            fmtHours(hbuf, sizeof(hbuf), totalEspSec);
            snprintf(buf, 17, " %s", hbuf);
            break;
        case INFO_BACK:
            snprintf(buf, 17, " OK=indietro");
            break;
        default:
            buf[0] = '\0';
    }
    printRow(1, buf);
}

static void drawConfirm() {
    char buf[17];
    snprintf(buf, 17, "Azzerare %s?",
             (infoIdx == INFO_MOTOR)  ? "Mot" :
             (infoIdx == INFO_HEATER) ? "SSR" : "ESP");
    printRow(0, buf);
    snprintf(buf, 17, confirmYes ? " [Si]     No " : "  Si     [No]");
    printRow(1, buf);
}

static void drawPrefs() {
    char buf[17];
    char tbuf[8];
    snprintf(buf, 17, ">%s", prefLabels[prefIdx]);
    printRow(0, buf);
    switch (prefIdx) {
        case PREF_PRIORITY:
            snprintf(buf, 17, cfgPriority == PRIO_ARTISAN ? "[Artisan]Profil" : "Artisan[Profil]");
            break;
        case PREF_QUOTA:
            snprintf(buf, 17, "<<%4dm     >>", cfgAltitude);
            break;
        case PREF_COOL_FAN:
            snprintf(buf, 17, "<<%5d RPM>>", cfgCoolingRpm);
            break;
        case PREF_COOL_TIME:
            fmtTime(tbuf, sizeof(tbuf), (unsigned long)cfgCoolingTimeSec);
            snprintf(buf, 17, "<<  %s   >>", tbuf);
            break;
        case PREF_BACK:
            snprintf(buf, 17, " OK=salva");
            break;
    }
    printRow(1, buf);
}

static void drawPrio() {
    char buf[17];
    snprintf(buf, 17, ">%s", prioSelIdx == 0 ? "Artisan" : "Profilo");
    printRow(0, buf);
    snprintf(buf, 17, prioSelIdx == 0 ? "[Artisan] Prof." : " Artisan[Prof.]");
    printRow(1, buf);
}

static void drawPreheat() {
    char buf[17];
    snprintf(buf, 17, ">%s", phLabels[phIdx]);
    printRow(0, buf);
    switch (phIdx) {
        case PH_ENABLE:
            snprintf(buf, 17, cfgPreheatEnabled ? "[ON]      OFF" : " ON      [OFF]");
            break;
        case PH_POWER:
            snprintf(buf, 17, "<<%4d W    >>", cfgPreheatPowerW);
            break;
        case PH_BT:
            snprintf(buf, 17, "<<%5.1f C   >>", cfgPreheatUntilBTx10 / 10.0f);
            break;
        case PH_TIME:
            snprintf(buf, 17, "<< %3ds     >>", cfgPreheatMaxSec);
            break;
        case PH_BLEND:
            snprintf(buf, 17, "<< %3ds     >>", cfgPreheatBlendSec);
            break;
        case PH_GUARD:
            snprintf(buf, 17, "<< +%3.1f C  >>", cfgPreheatGuardX10 / 10.0f);
            break;
        case PH_BACK:
            snprintf(buf, 17, " OK=salva");
            break;
    }
    printRow(1, buf);
}

static void drawPid() {
    char buf[17];
    int s = pidSegIdx;
    snprintf(buf, 17, "PID %s %d\xDF", pidParamLabels[pidParamIdx], s + 1);
    printRow(0, buf);
    switch (pidParamIdx) {
        case PIDP_SV:
            snprintf(buf, 17, "<<%5.1f C   >>", pidSV[s] / 10.0f);
            break;
        case PIDP_KP:
            snprintf(buf, 17, "<< Kp=%5.3f >>", pidKp[s] / 1000.0f);
            break;
        case PIDP_KI:
            snprintf(buf, 17, "<< Ki=%5.3f >>", pidKi[s] / 1000.0f);
            break;
        case PIDP_KD:
            snprintf(buf, 17, "<< Kd=%5.3f >>", pidKd[s] / 1000.0f);
            break;
        case PIDP_DER:
            snprintf(buf, 17, "<< DerW=%3ds >>", cfgPidDerSec);
            break;
    }
    printRow(1, buf);
}

static void drawProfCfg() {
    char buf[17];
    snprintf(buf, 17, ">%s", pcfgLabels[pcfgIdx]);
    printRow(0, buf);
    switch (pcfgIdx) {
        case PCFG_DTR:
            if (cfgProfMode == PROF_MODE_DTR)
                snprintf(buf, 17, "[OK] %.1f%%", cfgProfDtrX10 / 10.0f);
            else
                snprintf(buf, 17, " OK  %.1f%%", cfgProfDtrX10 / 10.0f);
            break;
        case PCFG_FC:
            if (cfgProfMode == PROF_MODE_FC)
                snprintf(buf, 17, "[OK] %.1f C", cfgProfFcTempX10 / 10.0f);
            else
                snprintf(buf, 17, " OK  %.1f C", cfgProfFcTempX10 / 10.0f);
            break;
        case PCFG_MAN:
            snprintf(buf, 17, cfgProfMode == PROF_MODE_MANUAL ? "[Selezionato]  " : " OK=seleziona");
            break;
        case PCFG_BACK:
            snprintf(buf, 17, " OK=salva");
            break;
    }
    printRow(1, buf);
}

// pcfgChangeValue removed — valori ora gestiti direttamente nel handler SCR_PROF_CFG

static void drawCoffee() {
    char buf[17];
    snprintf(buf, 17, ">%s", coffeeLabels[coffeeIdx]);
    printRow(0, buf);
    switch (coffeeIdx) {
        case COFFEE_DENSITY:
            snprintf(buf, 17, "<<%5.1fg/100ml>>", cfgDensityX10 / 10.0f);
            break;
        case COFFEE_BATCH:
            snprintf(buf, 17, "<<  %3dg     >>", cfgBatchSize);
            break;
        case COFFEE_PROCESS:
            switch (cfgProcess) {
                case 0: snprintf(buf, 17, "[Wash] Hon  Nat"); break;
                case 1: snprintf(buf, 17, " Wash [Hon] Nat"); break;
                case 2: snprintf(buf, 17, " Wash  Hon [Nat]"); break;
            }
            break;
        case COFFEE_BACK:
            snprintf(buf, 17, " Comp:%+.1f%%", tostatoreCompPercent);
            break;
    }
    printRow(1, buf);
}

static void drawProfile() {
    char buf[17];
    if (!sdOk) {
        printRow(0, "Profilo SD");
        printRow(1, " No SD Card!");
        return;
    }
    if (profileFileCount == 0) {
        printRow(0, "Profilo SD");
        printRow(1, " Nessun .csv");
        return;
    }
    snprintf(buf, 17, "SD File  %d/%d", profileBrowseIdx + 1, profileFileCount);
    printRow(0, buf);
    snprintf(buf, 17, ">%.15s", profileFiles[profileBrowseIdx]);
    printRow(1, buf);
}

// ==========================================================
// LOGICA MENU
// ==========================================================

static void enterEdit() {
    switch (menuIdx) {
        case MI_PROFILE:
            if (sdOk) {
                profileFileCount = sdScanProfiles(profileFiles, MAX_PROFILE_FILES);
                profileBrowseIdx = 0;
                screen = SCR_PROFILE;
            }
            break;
        case MI_PREFS:
            prefIdx = 0;
            screen  = SCR_PREFS;
            break;
        case MI_COFFEE:
            coffeeIdx = 0;
            screen    = SCR_COFFEE;
            break;
        case MI_PREHEAT:
            phIdx = 0;
            screen = SCR_PREHEAT;
            break;
        case MI_PID:
            pidSegIdx   = 0;
            pidParamIdx = 0;
            screen      = SCR_PID;
            break;
        case MI_INFO:
            infoIdx = 0;
            screen  = SCR_INFO;
            break;
        case MI_EXIT:
            screen = SCR_MAIN;
            break;
    }
}

static void confirmEdit() {
    if (editTargetVar != nullptr) *editTargetVar = editVal;
    recalc();
    cfgSave();
    screen = editReturnScreen;
    Serial.print("# Saved "); Serial.print(editLabel_); Serial.print("=");
    if (editX10) { Serial.print(editVal / 10.0f, 1); Serial.println(editUnit_); }
    else         { Serial.print(editVal); Serial.println(editUnit_); }
}

static void confirmReset() {
    if (confirmYes) {
        switch (infoIdx) {
            case INFO_MOTOR:   totalMotorSec  = 0; Serial.println("# Tostatore: Ore Motore azzerate");     break;
            case INFO_HEATER:  totalHeaterSec = 0; Serial.println("# Tostatore: Ore Resistenza azzerate"); break;
            case INFO_ESP:     totalEspSec    = 0; Serial.println("# Tostatore: Ore ESP32 azzerate");      break;
        }
        hoursSave();
    }
    screen = SCR_INFO;
}

static void prefChangeValue(int delta) {
    switch (prefIdx) {
        case PREF_QUOTA:
            cfgAltitude = constrain(cfgAltitude + delta * 5, 0, 700);
            recalc();
            Serial.print("# Pref Quota: "); Serial.print(cfgAltitude); Serial.println("m");
            break;
        case PREF_COOL_FAN:
            cfgCoolingRpm = constrain(cfgCoolingRpm + delta * 200, 10000, 17000);
            Serial.print("# Pref CoolingFan: "); Serial.println(cfgCoolingRpm);
            break;
        case PREF_COOL_TIME:
            cfgCoolingTimeSec = constrain(cfgCoolingTimeSec + delta * 10, 0, 240);
            Serial.print("# Pref CoolingTime: "); Serial.println(cfgCoolingTimeSec);
            break;
    }
}

static void preheatChangeValue(int delta) {
    switch (phIdx) {
        case PH_ENABLE:
            cfgPreheatEnabled = 1 - cfgPreheatEnabled;
            Serial.print("# Preheat "); Serial.println(cfgPreheatEnabled ? "ON" : "OFF");
            break;
        case PH_POWER:
            cfgPreheatPowerW = constrain(cfgPreheatPowerW + delta * 25, 0, 1400);
            Serial.print("# Preheat Power="); Serial.print(cfgPreheatPowerW); Serial.println("W");
            break;
        case PH_BT:
            cfgPreheatUntilBTx10 = constrain(cfgPreheatUntilBTx10 + delta * 10, 900, 1600);
            Serial.print("# Preheat ToPID="); Serial.print(cfgPreheatUntilBTx10 / 10.0f, 1); Serial.println("C");
            break;
        case PH_TIME:
            cfgPreheatMaxSec = constrain(cfgPreheatMaxSec + delta * 5, 5, 180);
            Serial.print("# Preheat MaxTime="); Serial.print(cfgPreheatMaxSec); Serial.println("s");
            break;
        case PH_BLEND:
            cfgPreheatBlendSec = constrain(cfgPreheatBlendSec + delta, 0, 30);
            Serial.print("# Preheat Blend="); Serial.print(cfgPreheatBlendSec); Serial.println("s");
            break;
        case PH_GUARD:
            cfgPreheatGuardX10 = constrain(cfgPreheatGuardX10 + delta * 5, 0, 100);
            Serial.print("# Preheat Guard=+"); Serial.print(cfgPreheatGuardX10 / 10.0f, 1); Serial.println("C");
            break;
    }
}

static void pidChangeValue(int delta) {
    int s = pidSegIdx;
    switch (pidParamIdx) {
        case PIDP_SV:
            pidSV[s] = constrain(pidSV[s] + delta * 5, 0, 2500);   // step 0.5°C
            Serial.print("# PID Seg"); Serial.print(s+1);
            Serial.print(" SV="); Serial.println(pidSV[s] / 10.0f, 1);
            break;
        case PIDP_KP:
            pidKp[s] = constrain(pidKp[s] + delta, 0, 9999);        // step 0.001
            Serial.print("# PID Seg"); Serial.print(s+1);
            Serial.print(" Kp="); Serial.println(pidKp[s] / 1000.0f, 3);
            break;
        case PIDP_KI:
            pidKi[s] = constrain(pidKi[s] + delta, 0, 9999);        // step 0.001
            Serial.print("# PID Seg"); Serial.print(s+1);
            Serial.print(" Ki="); Serial.println(pidKi[s] / 1000.0f, 3);
            break;
        case PIDP_KD:
            pidKd[s] = constrain(pidKd[s] + delta, 0, 9999);        // step 0.001
            Serial.print("# PID Seg"); Serial.print(s+1);
            Serial.print(" Kd="); Serial.println(pidKd[s] / 1000.0f, 3);
            break;
        case PIDP_DER:
            cfgPidDerSec = constrain(cfgPidDerSec + delta, 1, 30);  // step 1s
            Serial.print("# PID DerWin="); Serial.print(cfgPidDerSec); Serial.println("s");
            break;
    }
}

static void coffeeChangeValue(int delta) {
    switch (coffeeIdx) {
        case COFFEE_DENSITY:
            cfgDensityX10 = constrain(cfgDensityX10 + delta, 600, 800);  // step 0.1 g/100ml
            break;
        case COFFEE_BATCH:
            cfgBatchSize = constrain(cfgBatchSize + delta * 5, 50, 110);
            break;
        case COFFEE_PROCESS:
            cfgProcess = (cfgProcess + 3 + delta) % 3;
            break;
    }
    recalc();
}

// ==========================================================
// ACCUMULO ORE
// ==========================================================

static void accumulateHours(unsigned long now) {
    if (lastAccumTime == 0) { lastAccumTime = now; return; }
    unsigned long elapsed = (now - lastAccumTime) / 1000;
    if (elapsed == 0) return;
    lastAccumTime += elapsed * 1000;

    totalEspSec += elapsed;
    if (fanUI > 0 || tostatoreCoolingActive || tostatoreProfileActive) totalMotorSec += elapsed;
    if (ssrPower > 0) totalHeaterSec += elapsed;
    hoursDirty = true;

    if (hoursDirty && (now - lastHoursSave >= ACCUM_SAVE_INTERVAL)) {
        lastHoursSave = now;
        hoursSave();
    }
}

// ==========================================================
// SETUP
// ==========================================================

void tostatoreSetup() {
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

    lcd.begin(16, 2);
    lcd.setBacklight(255);
    lcd.clear();
    printRow(0, "Tostatore v4.0");
    printRow(1, "SD + PID Coffee");
    delay(1500);

    memset(lcdCache, ' ', sizeof(lcdCache));
    lcdCache[0][16] = '\0';
    lcdCache[1][16] = '\0';

    cfgLoad();
    hoursLoad();

    pinMode(BTN_UP,      INPUT_PULLUP);
    pinMode(BTN_DOWN,    INPUT_PULLUP);
    pinMode(BTN_OK,      INPUT_PULLUP);
    pinMode(BTN_PROFILE, INPUT_PULLUP);
    pinMode(BTN_MENU,    INPUT_PULLUP);
    // BTN_CONFIRM (GPIO27) rimosso: conflitto con MAX_CS del MAX31856

    // SD Card
    sdOk = sdInit();
    if (sdOk) {
        int n = sdScanProfiles(profileFiles, MAX_PROFILE_FILES);
        Serial.print("# SD: "); Serial.print(n); Serial.println(" profili CSV trovati");
    }

    lcd.clear();
    screen        = SCR_MAIN;
    lastAccumTime = millis();
    lastHoursSave = millis();

    Serial.println("# Tostatore v4.0 SD+PID: inizializzato");
    Serial.println("# --- Compensazione Caffe ---");
    Serial.print("#   Densita:  "); Serial.print(cfgDensityX10 / 10.0f, 1); Serial.println(" g/100ml");
    Serial.print("#   Batch:    "); Serial.print(cfgBatchSize); Serial.println("g");
    Serial.print("#   Processo: "); Serial.println(processNames[cfgProcess]);
    Serial.print("#   Quota tostatura: "); Serial.print(cfgAltitude); Serial.println("m s.l.m.");
    Serial.print("#   Compensazione totale: ");
    if (tostatoreCompPercent >= 0) Serial.print("+");
    Serial.print(tostatoreCompPercent, 1); Serial.println("%");
    Serial.println("# --- Tostatura ---");
    Serial.print("# Priorita="); Serial.println(prioNames[cfgPriority]);
    Serial.print("# DTR target="); Serial.print((float)dtrTargetX10 / 10.0f, 1); Serial.println("%");
    Serial.print("# CoolingFan="); Serial.print(cfgCoolingRpm);
    Serial.print("RPM  CoolingTime="); Serial.print(cfgCoolingTimeSec); Serial.println("s");
    Serial.print("# FC Temp="); Serial.print(cfgFcTempX10 / 10.0f, 1); Serial.println(" C");
    for (int s = 0; s < PID_SEGS; s++) {
        Serial.print("# PID Seg"); Serial.print(s + 1);
        Serial.print(" SV="); Serial.print(pidSV[s] / 10.0f, 1);
        Serial.print(" Kp="); Serial.print(pidKp[s] / 1000.0f, 3);
        Serial.print(" Ki="); Serial.print(pidKi[s] / 1000.0f, 3);
        Serial.print(" Kd="); Serial.println(pidKd[s] / 1000.0f, 3);
    }

    char hbuf[12];
    fmtHours(hbuf, sizeof(hbuf), totalMotorSec);
    Serial.print("# Ore Motore=");    Serial.println(hbuf);
    fmtHours(hbuf, sizeof(hbuf), totalHeaterSec);
    Serial.print("# Ore Resistenza="); Serial.println(hbuf);
    fmtHours(hbuf, sizeof(hbuf), totalEspSec);
    Serial.print("# Ore ESP32=");      Serial.println(hbuf);

    serialHelp();
}

// ==========================================================
// SERIAL MONITOR COMMANDS
// ==========================================================

static void serialHelp() {
    Serial.println("===== Tostatore Serial Commands (v4 SD+PID) =====");
    Serial.println("  u/U = UP       d/D = DOWN");
    Serial.println("  o/O = OK       b/B = BACK");
    Serial.println("  f/F = FC       x/X = FC x2 (doppio press)");
    Serial.println("  c/C = CONFIRM  ? = HELP");
    Serial.println("--- Profilo PID ---");
    Serial.println("  Carica profilo da menu > Profilo SD");
    Serial.println("  CONFIRM x3 da schermata principale = PLAY");
    Serial.println("  FC x2 durante PID = STOP + Cooling");
    Serial.println("=================================================");
}

static bool serUp = false, serDown = false, serOk = false;
static bool serFc = false, serConfirm = false, serFcDouble = false;

void tostatoreSerialChar(char c) {
    switch (c) {
        case 'u': case 'U': serUp      = true; Serial.println("# SER: UP");      break;
        case 'd': case 'D': serDown    = true; Serial.println("# SER: DOWN");    break;
        case 'o': case 'O': serOk      = true; Serial.println("# SER: OK");      break;
        case 'b': case 'B': serFc      = true; Serial.println("# SER: BACK");    break;
        case 'f': case 'F': serFc      = true; Serial.println("# SER: FC");      break;
        case 'x': case 'X': serFcDouble= true; Serial.println("# SER: FC x2");   break;
        case 'c': case 'C': serConfirm = true; Serial.println("# SER: CONFIRM"); break;
        case '?':           serialHelp();   break;
        default: break;
    }
}

// ==========================================================
// LOOP
// ==========================================================

void tostatoreLoop() {
    unsigned long now = millis();

    // --- Gestione Input Pulsanti ---
    bool up       = btnPressed(BTN_UP, 0);
    bool down     = btnPressed(BTN_DOWN, 1);
    bool ok       = btnPressed(BTN_OK, 2);
    bool profile  = btnPressed(BTN_PROFILE, 3); // singolo: torna a HOME
    bool menu     = btnPressed(BTN_MENU, 4);     // entra/scorre menu
    bool fcDouble = detectDoubleFC(readBtn26Edge()); // doppio GPIO26 = FC mark
    bool confirm  = false;

    // --- Gestione Avvio Tostatura con Doppio Click OK ---
    if (screen == SCR_MAIN && !roastOn && !tostatoreProfileActive && ok) {
        if (detectDoubleOK(ok)) {
            if (profileLoaded) {
                startProfile();
            } else {
                Serial.println("# Tostatore: Nessun profilo caricato. Impossibile avviare.");
                playFlashEnd = millis() + PLAY_FLASH_MS;
            }
        }
        ok = false; // consumato sempre (1° e 2° press) — evita entrata menu
    }

    // --- Gestione fine cooling automatica ---
    if (tostatoreCoolingActive) {
        unsigned long coolingElapsed = (now - coolingStart) / 1000;
        if (coolingEndReq || coolingElapsed >= (unsigned long)cfgCoolingTimeSec) {
            stopCooling();
        }
    }

    // --- Logica Schermate ---
    switch (screen) {
        case SCR_MAIN:
            // UP/DOWN: trim RPM (ventola attiva, no cooling, no profile)
            if ((up || down) && (fanUI > 0 || tostatoreProfileActive) && !tostatoreCoolingActive) {
                if (up)   tostatoreRpmTrim = constrain(tostatoreRpmTrim + 5, -500, 500);
                if (down) tostatoreRpmTrim = constrain(tostatoreRpmTrim - 5, -500, 500);
                trimFlashEnd = now + TRIM_FLASH_MS;
                Serial.print("# Tostatore: Trim RPM = ");
                Serial.println(tostatoreRpmTrim);
            }

            // Menu: entra nel menu (non durante tostatura o cooling)
            if (menu && !roastOn && !tostatoreCoolingActive) {
                screen  = SCR_MENU;
                menuIdx = 0;
            }

            // Profile (D26): deseleziona se profilo caricato; entra in selezione profilo se libero
            if (profile && !roastOn && !tostatoreCoolingActive) {
                if (profileLoaded) {
                    profileLoaded = false;
                    profileName[0] = '\0';
                    profileLen = 0;
                    Serial.println("# Tostatore: Profilo deselezionato");
                } else if (sdOk) {
                    profileFileCount = sdScanProfiles(profileFiles, MAX_PROFILE_FILES);
                    profileBrowseIdx = 0;
                    screen = SCR_PROFILE;
                    Serial.println("# Tostatore: Entrata rapida selezione profilo");
                }
            }

            // Doppio GPIO26 (Profile long/double):
            if (fcDouble) {
                if (tostatoreCoolingActive) {
                    coolingEndReq = true;
                    Serial.println("# Tostatore: Fine cooling anticipata (x2 GPIO26)");
                } else if (roastOn && cfgPriority == PRIO_PROFILE && !fcMarked) {
                    // Segna First Crack → avvia countdown DTR
                    fcMarked  = true;
                    fcElapsed = now - roastStart;
                    fcBT      = cBT;
                    currentDTR = 0.0f;
                    dtrReached = false;
                    if (profileStartMs > 0)
                        evFcsSec = (now - profileStartMs) / 1000;
                    char tbuf[8]; fmtTime(tbuf, sizeof(tbuf), fcElapsed / 1000);
                    Serial.print("# Tostatore: FIRST CRACK segnato a ");
                    Serial.print(tbuf); Serial.print("  BT="); Serial.println(fcBT, 1);
                    Serial.print("#   DTR target="); Serial.print((float)cfgProfDtrX10 / 10.0f, 1); Serial.println("%");
                } else if (roastOn) {
                    // Stop tostatura → cooling (profilo o classica)
                    if (tostatoreProfileActive) stopProfile();
                    startCooling();
                    Serial.println("# Tostatura fermata (x2 GPIO26) → Cooling");
                }
            }
            break;

        case SCR_MENU:
            if (up)   { menuIdx--; if (menuIdx < 0) menuIdx = MI_COUNT - 1; }
            if (down) { menuIdx++; if (menuIdx >= MI_COUNT) menuIdx = 0; }
            if (menu) { menuIdx = (menuIdx + 1) % MI_COUNT; }   // Menu: avanza voce
            if (ok)   enterEdit();
            if (profile) screen = SCR_MAIN;
            break;

        case SCR_EDIT:
            if (up)   { editVal = constrain(editVal + editStep, editMin, editMax); }
            if (down) { editVal = constrain(editVal - editStep, editMin, editMax); }
            if (ok || menu) confirmEdit();
            if (profile) screen = SCR_MAIN;  // Profile: annulla edit, torna a HOME
            break;

        case SCR_INFO:
            if (up)   { infoIdx--; if (infoIdx < 0) infoIdx = INFO_COUNT - 1; }
            if (down) { infoIdx++; if (infoIdx >= INFO_COUNT) infoIdx = 0; }
            if (menu) { infoIdx = (infoIdx + 1) % INFO_COUNT; }  // Menu: avanza voce
            if (ok) {
                if (infoIdx == INFO_BACK) {
                    screen = SCR_MENU;
                } else {
                    confirmYes = false;
                    screen     = SCR_CONFIRM;
                }
            }
            if (profile) screen = SCR_MAIN;
            break;

        case SCR_CONFIRM:
            if (up || down) confirmYes = !confirmYes;
            if (menu) confirmYes = !confirmYes;
            if (ok) confirmReset();
            if (profile) screen = SCR_MAIN;
            break;

        case SCR_PREFS:
            if (up)   prefChangeValue(+1);
            if (down) prefChangeValue(-1);
            if (menu) prefIdx = (prefIdx + 1) % PREF_COUNT;
            if (ok) {
                if (prefIdx == PREF_PRIORITY) {
                    prioSelIdx = cfgPriority;
                    screen = SCR_PRIO;
                } else if (prefIdx >= PREF_BACK) {
                    recalc();
                    cfgSave();
                    screen = SCR_MENU;
                    Serial.println("# Tostatore: Preferenze salvate");
                } else {
                    prefIdx++;
                }
            }
            if (profile) {
                recalc();
                cfgSave();
                screen = SCR_MAIN;
                Serial.println("# Tostatore: Preferenze salvate");
            }
            break;

        case SCR_PRIO:
            if (up || down) prioSelIdx = 1 - prioSelIdx;
            if (menu) prioSelIdx = 1 - prioSelIdx;
            if (ok) {
                cfgPriority = prioSelIdx;
                tostatoreProfileMonitorOnly = (cfgPriority == PRIO_PROFILE);
                Serial.print("# Tostatore: Priorita = "); Serial.println(prioNames[cfgPriority]);
                if (cfgPriority == PRIO_PROFILE) {
                    pcfgIdx = 0;
                    screen  = SCR_PROF_CFG;
                } else {
                    cfgSave();
                    screen = SCR_PREFS;
                }
            }
            if (profile) { cfgSave(); screen = SCR_MAIN; }
            break;

        case SCR_PREHEAT:
            if (up)   preheatChangeValue(+1);
            if (down) preheatChangeValue(-1);
            if (menu) phIdx = (phIdx + 1) % PH_COUNT;
            if (ok) {
                if (phIdx >= PH_BACK) {
                    cfgSave();
                    screen = SCR_MENU;
                    Serial.println("# Preheat salvato");
                } else {
                    phIdx++;
                }
            }
            if (profile) {
                cfgSave();
                screen = SCR_MAIN;
                Serial.println("# Preheat salvato");
            }
            break;

        case SCR_PID:
            if (up)   pidChangeValue(+1);
            if (down) pidChangeValue(-1);
            if (menu || ok) {
                // Avanza al prossimo parametro / segmento
                if (pidParamIdx < PIDP_COUNT - 1) {
                    pidParamIdx++;
                } else if (pidSegIdx < PID_SEGS - 1) {
                    pidSegIdx++; pidParamIdx = 0;
                    Serial.print("# PID → Segmento "); Serial.println(pidSegIdx + 1);
                }
                // All'ultimo param dell'ultimo segmento: rimane fermo, D26 per uscire
            }
            if (profile) {
                cfgSave();
                screen = SCR_MAIN;
                Serial.println("# PID salvato");
            }
            break;

        case SCR_COFFEE:
            if (up)   coffeeChangeValue(+1);
            if (down) coffeeChangeValue(-1);
            if (menu) { coffeeIdx = (coffeeIdx + 1) % COFFEE_COUNT; }  // Menu: avanza voce
            if (ok) {
                if (coffeeIdx >= COFFEE_BACK) {
                    recalc();
                    cfgSave();
                    screen = SCR_MENU;
                    Serial.print("# Tostatore: Caffe salvato — ");
                    Serial.print(cfgDensityX10 / 10.0f, 1); Serial.print("g/100ml ");
                    Serial.print(cfgBatchSize); Serial.print("g ");
                    Serial.print(processNames[cfgProcess]);
                    Serial.print(" Comp:");
                    if (tostatoreCompPercent >= 0) Serial.print("+");
                    Serial.print(tostatoreCompPercent, 1); Serial.println("%");
                } else {
                    coffeeIdx++;
                }
            }
            if (profile) {
                recalc();
                cfgSave();
                screen = SCR_MAIN;
                Serial.println("# Tostatore: Caffe salvato");
            }
            break;

        case SCR_PROFILE:
            if (up)   { profileBrowseIdx--; if (profileBrowseIdx < 0) profileBrowseIdx = profileFileCount - 1; }
            if (down) { profileBrowseIdx++; if (profileBrowseIdx >= profileFileCount) profileBrowseIdx = 0; }
            if (menu) { profileBrowseIdx = (profileBrowseIdx + 1) % (profileFileCount > 0 ? profileFileCount : 1); }
            if (ok) {
                if (profileFileCount > 0) {
                    strncpy(profileName, profileFiles[profileBrowseIdx], PROFILE_NAME_LEN);
                    profileLen = sdLoadProfile(profileName, profileData, MAX_PROFILE_PTS);
                    profileLoaded = (profileLen > 0);
                    if (profileLoaded) {
                        Serial.print("# Tostatore: Profilo caricato: "); Serial.println(profileName);
                    } else {
                        Serial.print("# Tostatore: ERRORE caricamento profilo: "); Serial.println(profileName);
                    }
                }
                screen = SCR_MAIN;
            }
            if (profile) {
                screen = SCR_MAIN;
            }
            break;

        case SCR_PROF_CFG:
            if (up)   { pcfgIdx--; if (pcfgIdx < 0) pcfgIdx = PCFG_COUNT - 1; }
            if (down) { pcfgIdx++; if (pcfgIdx >= PCFG_COUNT) pcfgIdx = 0; }
            if (menu) { pcfgIdx = (pcfgIdx + 1) % PCFG_COUNT; }  // Menu: avanza voce
            if (ok) {
                switch (pcfgIdx) {
                    case PCFG_DTR:
                        cfgProfMode = PROF_MODE_DTR;
                        strncpy(editLabel_, "Target DTR%", 16); editLabel_[16]='\0';
                        editTargetVar = &cfgProfDtrX10;
                        editVal  = cfgProfDtrX10;
                        editMin  = 10; editMax = 300; editStep = 1;
                        editX10  = true; strncpy(editUnit_, "%", 3);
                        editReturnScreen = SCR_PROF_CFG;
                        screen = SCR_EDIT;
                        break;
                    case PCFG_FC:
                        cfgProfMode = PROF_MODE_FC;
                        strncpy(editLabel_, "FC Temp", 16); editLabel_[16]='\0';
                        editTargetVar = &cfgProfFcTempX10;
                        editVal  = cfgProfFcTempX10;
                        editMin  = 1950; editMax = 2150; editStep = 1;
                        editX10  = true; strncpy(editUnit_, " C", 3);
                        editReturnScreen = SCR_PROF_CFG;
                        screen = SCR_EDIT;
                        break;
                    case PCFG_MAN:
                        cfgProfMode = PROF_MODE_MANUAL;
                        cfgSave();
                        Serial.println("# Prof mode: Manual");
                        break;
                    case PCFG_BACK:
                        cfgSave();
                        screen = SCR_PRIO;
                        break;
                }
            }
            if (profile) {
                cfgSave();
                screen = SCR_MAIN;
            }
            break;
    }

    // --- Lettura temperatura periodica ---
    if (now - tempTime >= TEMP_INTERVAL) {
        tempTime = now;
        readFilteredTemperatures(cBT, cET);
        rorUpdate(cBT, now);  // aggiorna RoR ad ogni lettura

        // --- PID Profile Update (ogni lettura temperatura) ---
        if (tostatoreProfileActive && profileLen > 0) {
            unsigned long elapsedSec = (now - profileStartMs) / 1000;

            // Lookup target BT e Fan dal profilo
            profileLookup(elapsedSec);

            // Aggiorna Fan RPM dal profilo
            tostatoreProfileFanRpm = pidTargetFanRpm;

            if (profilePreheatActive) {
                if (cfgPreheatGuardX10 > 0 && cBT > pidTargetBT + cfgPreheatGuardX10 / 10.0f) {
                    endProfilePreheat("guard");
                } else if (cBT >= cfgPreheatUntilBTx10 / 10.0f) {
                    endProfilePreheat("bt");
                } else if (elapsedSec >= (unsigned long)cfgPreheatMaxSec) {
                    endProfilePreheat("time");
                }
            }

            if (profilePreheatActive) {
                tostatoreProfileSSR = profilePreheatFixedSSR;
            } else {
                int seg = 0;
                for (int s = 1; s < PID_SEGS; s++) {
                    if (cBT >= pidSV[s] / 10.0f) seg = s;
                }
                float kp = pidKp[seg] / 1000.0f;
                float ki = pidKi[seg] / 1000.0f;
                float kd = pidKd[seg] / 1000.0f;
                int pidSSR = pidCompute(cBT, pidTargetBT, kp, ki, kd, cfgPidDerSec);
                if (profilePreheatBlendActive && cfgPreheatBlendSec > 0) {
                    unsigned long blendMs = (unsigned long)cfgPreheatBlendSec * 1000UL;
                    unsigned long dtMs = now - profilePreheatBlendStartMs;
                    if (dtMs >= blendMs) {
                        profilePreheatBlendActive = false;
                        tostatoreProfileSSR = pidSSR;
                    } else {
                        float a = (float)dtMs / (float)blendMs;
                        float mixed = (1.0f - a) * (float)profilePreheatFixedSSR + a * (float)pidSSR;
                        tostatoreProfileSSR = constrain((int)(mixed + 0.5f), 0, 100);
                    }
                } else {
                    tostatoreProfileSSR = pidSSR;
                }
            }

            // Rileva Turning Point (BT minimo poi risale)
            const char* evtStr = "";
            if (evTpSec == 0 && cBT > 0.0f) {
                if (cBT < tpMinBT) {
                    tpMinBT = cBT;
                } else if (cBT > tpMinBT + 1.0f) {
                    // BT è risalita di almeno 1°C → Turning Point
                    evTpSec = elapsedSec;
                    evtStr = "TP";
                    Serial.print("# Tostatore: TURNING POINT a "); Serial.print(elapsedSec);
                    Serial.print("s  BT="); Serial.println(cBT, 1);
                }
            }

            // Log su SD (formato Artisan standard)
            float fanPercent = (tostatoreProfileFanRpm + tostatoreRpmTrim) / 170.0f; // RPM → % (17000=100%)
            float heatPercent = (float)tostatoreProfileSSR;
            sdLogWrite(elapsedSec, cET, cBT, fanPercent, heatPercent, pidTargetBT, evtStr);

            // === AUTO-STOP PROFILE MODE ===
            if (cfgPriority == PRIO_PROFILE && roastOn) {
                // Profile-FC: auto-detect FC quando BT >= soglia
                if (cfgProfMode == PROF_MODE_FC && !fcMarked) {
                    if (cBT >= cfgProfFcTempX10 / 10.0f) {
                        fcMarked  = true;
                        fcElapsed = now - roastStart;
                        fcBT      = cBT;
                        currentDTR = 0.0f;
                        dtrReached = false;
                        evFcsSec = elapsedSec;
                        Serial.print("# Profile-FC: AUTO FC a BT=");
                        Serial.print(cBT, 1);
                        Serial.print(" >= "); Serial.println(cfgProfFcTempX10 / 10.0f, 1);
                    }
                }

                // Profile-DTR / Profile-FC: auto-stop quando DTR raggiunge target
                if ((cfgProfMode == PROF_MODE_DTR || cfgProfMode == PROF_MODE_FC) && fcMarked) {
                    unsigned long totalMs = now - roastStart;
                    if (totalMs > 0) {
                        unsigned long devMs = totalMs - fcElapsed;
                        currentDTR = (float)devMs / (float)totalMs * 100.0f;
                    }
                    float profTarget = cfgProfDtrX10 / 10.0f;
                    if (currentDTR >= profTarget && !dtrReached) {
                        dtrReached = true;
                        Serial.print("# Profile: DTR target raggiunto! ");
                        Serial.print(currentDTR, 1); Serial.print("% >= ");
                        Serial.print(profTarget, 1); Serial.println("% → Cooling");
                        if (tostatoreProfileActive) stopProfile();
                        startCooling();
                    }
                }
                // Profile-Manual: nessun auto-stop (gestito da doppio BACK)
            }

            // Fine profilo: se superata la durata, stop → cooling
            if (elapsedSec >= profileData[profileLen - 1].sec) {
                Serial.println("# Profilo PID completato → Cooling");
                stopProfile();
                startCooling();
            }
        }
    }

    // --- Aggiorna LCD ---
    if (now - lcdTime >= LCD_INTERVAL) {
        lcdTime = now;
        switch (screen) {
            case SCR_MAIN:    drawMain();    break;
            case SCR_MENU:    drawMenu();    break;
            case SCR_EDIT:    drawEdit();    break;
            case SCR_INFO:    drawInfo();    break;
            case SCR_CONFIRM: drawConfirm(); break;
            case SCR_PREFS:   drawPrefs();   break;
            case SCR_PRIO:    drawPrio();    break;
            case SCR_COFFEE:  drawCoffee();  break;
            case SCR_PROFILE: drawProfile(); break;
            case SCR_PREHEAT: drawPreheat(); break;
            case SCR_PID:     drawPid();     break;
            case SCR_PROF_CFG: drawProfCfg(); break;
        }
    }
}

// ==========================================================
// COMPENSAZIONE RPM
// ==========================================================

int tostatoreApplyCompensation(int rpm) {
    return (int)(rpm * compFactor);
}
