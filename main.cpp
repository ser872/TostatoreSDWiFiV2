// ===============================
// ESP32 ESC + MAX31856 + Bluetooth/USB Controller
// SSR + FanTarget/FanReal pulito
// ===============================

#include <Arduino.h>
#include <Adafruit_MAX31856.h>
#include <WiFi.h>
#include <ModbusIP_ESP8266.h>
#include "Tostatore.h"
#include <SPI.h>
#include <SD.h>

// ---------- PIN ----------
#define SD_CS         5      // Chip Select per la scheda SD
#define ESC_PIN       21
#define ESC_CHANNEL   0
#define ESC_FREQ      50
#define ESC_RES       16

#define SSR_PIN       22
#define SSR_WINDOW_MS 1000   // finestra SSR 1 secondo per controllo più conservativo
#define MAX_CS    27 // Chip select del MAX31856 (spostato da GPIO5)

// MAX31856 su Software SPI (pin separati dalla SD card)
#define MAX_SCK   15
#define MAX_SDI   33  // MOSI → SDI del MAX31856
#define MAX_SDO   32  // MISO → SDO del MAX31856

// ---------- OGGETTI ----------
Adafruit_MAX31856 maxthermo(MAX_CS, MAX_SDI, MAX_SDO, MAX_SCK);

// ---------- WiFi ----------
const char* WIFI_SSID     = "TIM-36433942";       // ← Inserisci il nome della tua rete WiFi
const char* WIFI_PASSWORD = "K7y2HCSh68MH4UGaxdRp";    // ← Inserisci la password WiFi

// ---------- Modbus TCP ----------
ModbusIP mb;
static bool modbusServerStarted = false;
static bool modbusRegistersAdded = false;
static wl_status_t lastWiFiStatus = WL_IDLE_STATUS;

// Registri Input (FC04) — letti da Artisan per temperature e stato
#define IREG_BT     0   // BT (Bean Temp) × 10 — es. 205.3°C → 2053
#define IREG_ET     1   // ET (Env Temp)  × 10
#define IREG_WATTS  2   // Watt × 10
#define IREG_RPM    3   // RPM reali ventola
#define IREG_SSR    4   // SSR power readback (0-100)

// Registri Holding (FC06/FC16) — scritti da Artisan per comandi
#define HREG_OT1    0   // Potenza SSR riscaldatore (0-100)
#define HREG_OT2    1   // Ventola RPM (0-17000, Artisan slider = RPM)
#define HREG_CMD    2   // Comandi: 0=nessuno, 1=ARM, 2=STOP


// ---------- FAN / ESC ----------
// fanUI: valore ricevuto da Artisan = RPM desiderato (0-17000)
volatile int fanUI = 0;
int fanTarget = 0;             // percentuale ESC (0-100)
int fanReal = 0;               // percentuale realmente applicata
int rpmTarget = 0;             // target RPM calcolato
int rpmReal = 0;               // RPM effettivo applicato (con rampa)

// Parametri rampa graduale
unsigned long lastRampUpdate = 0;
#define RAMP_INTERVAL_MS 20        // Aggiorna rampa ogni 20ms (50 volte/sec)
#define RAMP_RPM_PER_STEP 50       // 50 RPM ogni 20ms = 2500 RPM/sec → 0-17000 in ~7s
#define SMALL_CHANGE_RPM 100       // Soglia per cambio rapido (istantaneo)
#define SOFT_START_US_STEP 10      // +10µs ogni 20ms: ~1 sec per soft-start

// Soglia minima RPM per attivazione SSR (~30% potenza motore)
// Sotto questa soglia l'SSR resta spento per garantire volume d'aria sufficiente.
// Valore indicativo da calibrare con misure reali.
#define SSR_MIN_RPM 7000
static bool softStartActive = false;  // esposto a updateSSR per blocco SSR

#define FAN_MAX_RPM 17000

// Calibrazione laser (senza ventola):
//   1611µs → 13794 RPM, 1920µs → 26500 RPM
//   Pendenza: 41.1 RPM/µs, zero: 1275µs, 17000 RPM: 1688µs
#define ESC_MIN_US    1200   // segnale arming (motore fermo)
#define ESC_RPM0_US   1275   // µs inizio rotazione (~0 RPM)
#define ESC_RPM_MAX_US 1688  // µs calibrato per 17000 RPM
#define ESC_MAX_US    2000   // limite fisico ESC

// Slider = RPM diretto (0-17000)
int fanValueToRpm(int fanValue) {
    return constrain(fanValue, 0, FAN_MAX_RPM);
}

// Mappa RPM (0-17000) su percentuale (0-100) per display
int rpmToFanPercent(int rpm) {
    rpm = constrain(rpm, 0, FAN_MAX_RPM);
    return (int)((long)rpm * 100 / FAN_MAX_RPM);
}

// ---------- SSR ----------
volatile int ssrPower = 0;     // 0–100%
unsigned long ssrWindowStart = 0;

// ---------- BUFFER ----------
#define USB_BUF_SIZE 32
char usbBuf[USB_BUF_SIZE];
uint8_t usbBufIdx = 0;
unsigned long usbLastCharTime = 0;  // timestamp ultimo carattere ricevuto
#define USB_SINGLE_CHAR_TIMEOUT 150  // ms: se un solo char nel buffer senza \n

// ---------- ESC / STATE ----------
bool escArmed = false;

void ensureModbusRegisters() {
    if (modbusRegistersAdded) {
        return;
    }
    mb.addIreg(IREG_BT, 0, 5);     // 5 input registers (BT, ET, WATTS, RPM, SSR)
    mb.addHreg(HREG_OT1, 0, 3);    // 3 holding registers (OT1, OT2, CMD)
    modbusRegistersAdded = true;
}

void startModbusServer() {
    if (modbusServerStarted || WiFi.status() != WL_CONNECTED) {
        return;
    }
    ensureModbusRegisters();
    mb.server();
    modbusServerStarted = true;
    Serial.println("# Modbus TCP: Server attivo su porta 502");
}

// ---------- FUNZIONI ESC ----------
uint32_t usToDuty(int us) {
    us = constrain(us, ESC_MIN_US, ESC_MAX_US);
    return (uint32_t)((us * 65535.0) / 20000.0);
}

void writeESCmicroseconds(int us) {
    ledcWrite(ESC_PIN, usToDuty(us));
}

// Mappa RPM → µs calibrato da misure laser
// 0 RPM → ESC_RPM0_US (1225), 17000 RPM → ESC_RPM_MAX_US (1671)
// rpm ≤ 0 → ESC_MIN_US (1200, motore fermo)
int rpmToMicroseconds(int rpm) {
    if (rpm <= 0) return ESC_MIN_US;
    rpm = constrain(rpm, 0, FAN_MAX_RPM);
    return (int)((long)rpm * (ESC_RPM_MAX_US - ESC_RPM0_US)
                 / FAN_MAX_RPM + ESC_RPM0_US);
}

void armESC() {
    Serial.println("# ESC: Armamento...");
    // Mantieni segnale al minimo assoluto: nessun segnale >ESC_MIN_US durante l'arming
    // evita qualsiasi scatto/jerk del motore.
    // La maggior parte degli ESC (BLHeli/SimonK) si armano tenendo
    // il throttle al minimo per 2-3 secondi dopo l'accensione.
    writeESCmicroseconds(ESC_MIN_US);
    delay(3000);
    escArmed = true;
    fanReal = 0;
    fanTarget = 0;
    Serial.println("# ESC: Armato!");
}

// ---------- UPDATE FAN ----------
void updateFan() {
    // Stato soft-start: rampa diretta in µs quando il motore parte da fermo
    static int  softStartUs     = 0;

    unsigned long now = millis();

    // Esegui la rampa solo ogni RAMP_INTERVAL_MS millisecondi
    if (now - lastRampUpdate < RAMP_INTERVAL_MS) {
        return;
    }
    lastRampUpdate = now;

    // Slider = RPM diretto (0-17000)
    if (tostatoreCoolingActive) {
        rpmTarget = tostatoreCoolingFanRpm;
    } else if (tostatoreProfileActive) {
        rpmTarget = tostatoreProfileFanRpm;
        rpmTarget += tostatoreRpmTrim;
        rpmTarget = constrain(rpmTarget, 0, FAN_MAX_RPM);
    } else if (fanUI < 1) {
        rpmTarget = 0;
    } else {
        rpmTarget = fanValueToRpm(fanUI);
        rpmTarget = tostatoreApplyCompensation(rpmTarget);
        rpmTarget += tostatoreRpmTrim;
        rpmTarget = constrain(rpmTarget, 0, FAN_MAX_RPM);
    }

    // Stop: azzera soft-start
    if (rpmTarget == 0) {
        softStartActive = false;
        softStartUs = 0;
    }

    // Avvio da fermo: inizia soft-start in µs (niente salto brusco a FAN_MIN_RPM)
    if (rpmReal == 0 && rpmTarget > 0 && !softStartActive) {
        softStartActive = true;
        softStartUs = ESC_MIN_US;
        Serial.println("# Soft-start avviato");
    }

    // SOFT-START attivo: rampa diretta µs → bypassato sistema RPM
    if (softStartActive) {
        int targetUs = rpmToMicroseconds(rpmTarget);
        softStartUs  = min(softStartUs + SOFT_START_US_STEP, targetUs);
        if (escArmed) writeESCmicroseconds(softStartUs);
        // Stima rpmReal da µs (inverso della calibrazione)
        if (softStartUs <= ESC_RPM0_US) {
            rpmReal = 0;
        } else {
            rpmReal = (int)((long)(softStartUs - ESC_RPM0_US) * FAN_MAX_RPM
                           / (ESC_RPM_MAX_US - ESC_RPM0_US));
        }
        fanReal  = rpmToFanPercent(rpmReal);
        fanTarget = fanReal;
        if (softStartUs >= targetUs) {
            softStartActive = false;
            Serial.println("# Soft-start completato");
        }
        return;
    }

    // RAMPA NORMALE (motore già in moto)
    int diff = abs(rpmTarget - rpmReal);
    int step = RAMP_RPM_PER_STEP;
    if (diff <= SMALL_CHANGE_RPM) step = diff;

    if (rpmReal < rpmTarget) {
        rpmReal += min(step, rpmTarget - rpmReal);
    } else if (rpmReal > rpmTarget) {
        rpmReal -= min(step, rpmReal - rpmTarget);
    }

    if (rpmTarget == 0 && rpmReal <= 0) {
        rpmReal = 0;
    }

    if (rpmReal <= 0) {
        rpmReal   = 0;
        fanTarget = 0;
        fanReal   = 0;
    } else {
        fanTarget = rpmToFanPercent(rpmReal);
        fanReal   = fanTarget;
    }

    // Scrittura ESC ad alta risoluzione: RPM → µs diretto (bypassa % 0-100)
    if (escArmed) writeESCmicroseconds(rpmToMicroseconds(rpmReal));
}

// ---------- UPDATE SSR ----------
void updateSSR() {
    unsigned long now = millis();

    // finestra SSR
    if (now - ssrWindowStart >= SSR_WINDOW_MS) ssrWindowStart += SSR_WINDOW_MS;

    // COOLING mode: SSR sempre spento, ignora comandi Artisan
    if (tostatoreCoolingActive) {
        ssrPower = 0;
        digitalWrite(SSR_PIN, LOW);
        return;
    }

    // PROFILE PID mode: SSR controllato dal PID
    if (tostatoreProfileActive) {
        ssrPower = tostatoreProfileSSR;
    }

    // PROTEZIONE: SSR spento se motore fermo, in soft-start, o sotto soglia minima RPM
    // Garantisce volume d'aria sufficiente prima di accendere la resistenza
    if (fanReal == 0 || softStartActive || rpmReal < SSR_MIN_RPM) {
        digitalWrite(SSR_PIN, LOW);
        return;
    }

    // SSR PWM finestra lenta
    unsigned long onTime = (unsigned long)ssrPower * SSR_WINDOW_MS / 100;
    if ((now - ssrWindowStart) < onTime) digitalWrite(SSR_PIN, HIGH);
    else digitalWrite(SSR_PIN, LOW);
}

// ---------- TEMPERATURA FILTRATA (anti-fault & anti-spike) ----------
static float lastValidBT = 0.0f;   // ultimo BT valido
static float lastValidET = 0.0f;   // ultimo ET valido
static unsigned long lastTempTime = 0; // timestamp ultima lettura valida
#define MAX_TEMP_RATE  50.0f  // °C/sec massimo accettabile (spike filter)
#define TEMP_READ_INTERVAL_MS 250 // intervallo minimo tra letture

// EMA (Exponential Moving Average) per anti-jitter
// BT alpha=0.3 con letture a 250ms → costante di tempo ~0.6s
// CJ alpha=0.02 → costante di tempo ~12s, ultra-stabile per compensazione BT
// ET alpha=0.08 → costante di tempo ~3s, smooth per display
#define EMA_ALPHA_BT 0.3f
#define EMA_ALPHA_CJ 0.01f   // CJ per ri-compensazione BT: ultra-lento (~25s)
#define EMA_ALPHA_ET 0.08f   // ET per display: moderatamente lento
static float emaBT = 0.0f;
static float emaET = 0.0f;
static float emaCJ = 0.0f;   // CJ filtrata per ri-compensazione BT
static bool  emaInitialized = false;

// Legge BT e ET con protezione fault + spike filter.
// Se il MAX31856 segnala un fault o il valore è NaN/spike,
// restituisce l'ultimo valore valido (Artisan non perde dati).
void readFilteredTemperatures(float &bt, float &et) {
    // Controlla fault del MAX31856
    uint8_t fault = maxthermo.readFault();
    if (fault) {
        // Fault attivo: log e restituisci ultimo valido
        Serial.print("# MAX31856 FAULT: 0x");
        Serial.println(fault, HEX);
        // Clear fault per la prossima lettura
        maxthermo.setThermocoupleType(MAX31856_TCTYPE_K);
        bt = lastValidBT;
        et = lastValidET;
        return;
    }

    float rawBT = maxthermo.readThermocoupleTemperature();
    float rawET = maxthermo.readCJTemperature();

    // Filtra NaN
    if (isnan(rawBT) || isnan(rawET)) {
        Serial.println("# TEMP: NaN rilevato, uso ultimo valido");
        bt = lastValidBT;
        et = lastValidET;
        return;
    }

    // Filtra valori fuori range (termocoppia K: -200..+1350°C)
    if (rawBT < -50.0f || rawBT > 500.0f) {
        Serial.print("# TEMP: BT fuori range: ");
        Serial.println(rawBT);
        bt = lastValidBT;
        et = lastValidET;
        return;
    }

    // Anti-spike: se la variazione è troppo rapida, ignora
    unsigned long now = millis();
    if (lastTempTime > 0) {
        float dtSec = (now - lastTempTime) / 1000.0f;
        if (dtSec > 0.01f) { // evita divisione per ~0
            float rateOfChange = abs(rawBT - lastValidBT) / dtSec;
            if (rateOfChange > MAX_TEMP_RATE && lastValidBT > 0.1f) {
                Serial.print("# TEMP: spike rilevato (");
                Serial.print(rateOfChange, 1);
                Serial.println(" C/s), uso ultimo valido");
                bt = lastValidBT;
                et = lastValidET;
                return;
            }
        }
    }

    // Tutto OK: aggiorna cache
    lastValidBT = rawBT;
    lastValidET = rawET;
    lastTempTime = now;

    // Applica filtro EMA per eliminare jitter 0.1-0.2°C
    if (!emaInitialized) {
        emaBT = rawBT;
        emaET = rawET;
        emaCJ = rawET;   // CJ = ET (sensore interno chip)
        emaInitialized = true;
    } else {
        // PRIMA: calcola BT corretto usando emaCJ VECCHIO (non ancora aggiornato)
        // Ri-compensazione: annulla la CJ rapida del chip, usa quella ultra-filtrata
        float correctedBT = rawBT - rawET + emaCJ;

        // POI: aggiorna emaCJ (ultra-lento, alpha=0.02, costante ~12s)
        emaCJ = EMA_ALPHA_CJ * rawET + (1.0f - EMA_ALPHA_CJ) * emaCJ;

        emaBT = EMA_ALPHA_BT * correctedBT + (1.0f - EMA_ALPHA_BT) * emaBT;
        emaET = EMA_ALPHA_ET * rawET + (1.0f - EMA_ALPHA_ET) * emaET;

        // Debug: logga se la correzione CJ è significativa (>0.3°C)
        float cjDelta = rawET - emaCJ;
        if (abs(cjDelta) > 0.3f) {
            Serial.print("# CJ correction: rawET=");
            Serial.print(rawET, 2);
            Serial.print(" emaCJ=");
            Serial.print(emaCJ, 2);
            Serial.print(" delta=");
            Serial.print(cjDelta, 2);
            Serial.print(" rawBT=");
            Serial.print(rawBT, 2);
            Serial.print(" corrBT=");
            Serial.println(correctedBT, 2);
        }
    }
    bt = emaBT;
    et = emaET;
}

// ---------- STIMA AMPERE E WATT ----------
// fanValue ora è RPM (0-17000)
float stimaAmpere(int fanValue) {
    if (fanValue <= 1000)  return 1.0;
    if (fanValue <= 3000)  return 2.0;
    if (fanValue <= 5000)  return 4.0;
    if (fanValue <= 8000)  return 6.0;
    if (fanValue <= 12000) return 7.0;
    if (fanValue <= 15000) return 7.5;
    return 8.0;
}

// ---------- PROCESS COMMAND ----------
void processCommand(char* buf, uint8_t len) {
    if (len == 0) return;
    buf[len] = '\0';
    String cmd = String(buf);
    cmd.trim();

    // Comandi a singolo carattere → Tostatore menu debug
    if (cmd.length() == 1) {
        tostatoreSerialChar(cmd.charAt(0));
        return;
    }

    Serial.println("CMD: " + cmd);

    // READ temperatura + watt (inclusi resistenza 1600W se SSR attiva)
    if (cmd.equals("READ")) {
        float bt, et;
        readFilteredTemperatures(bt, et);
        float amp = stimaAmpere(fanUI);
        float watt = 12.0 * amp;
        // Aggiungi la potenza della resistenza proporzionale a ssrPower
        if (ssrPower > 0) {
            watt += 1600.0 * ((float)ssrPower / 100.0); // ssrPower è 0-100%
        }
        char resp[64];
        // WATT, ET, BT, 0.0, 0.0
        snprintf(resp, sizeof(resp), "%.1f,%.1f,%.1f,0.0,0.0\r\n", watt, et, bt);
        Serial.print(resp);
        return;
    }

    // FAN / ESC (0-17000 = RPM diretto via USB serial debug)
    if (cmd.startsWith("CHAN;") || cmd.startsWith("CH1;")) {
        if (tostatoreProfileMonitorOnly) return;
        int rawVal = atoi(strchr(cmd.c_str(), ';') + 1);
        if (rawVal < 0 || rawVal > FAN_MAX_RPM) return;
        fanUI = rawVal;
        mb.Hreg(HREG_OT2, rawVal);  // sync Modbus
        if (!escArmed && fanUI > 0) armESC();
        return;
    }

    // SSR / OT1
    if (cmd.startsWith("OT1;")) {
        if (tostatoreProfileMonitorOnly) return;
        int val = constrain(atoi(strchr(cmd.c_str(), ';') + 1), 0, 100);
        ssrPower = val;
        mb.Hreg(HREG_OT1, val);  // sync Modbus
        return;
    }

    // ARM / STOP
    if (cmd.equals("ARM")) {
        if (!tostatoreProfileMonitorOnly) armESC();
        return;
    }
    if (cmd.equals("STOP")) {
        if (tostatoreProfileMonitorOnly) return;
        fanReal = 0; rpmReal = 0; rpmTarget = 0; fanUI = 0;
        mb.Hreg(HREG_OT1, 0);
        mb.Hreg(HREG_OT2, 0);
    }
}

// ---------- SETUP ----------
void setup() {
    Serial.begin(115200);
    while (!Serial) {
        delay(10); // Attendi che la porta seriale si connetta
    }

    Serial.println("\n===================================");
    Serial.println("ESP32 Tostatore Controller - Booting...");
    Serial.println("===================================");

    // SD Card viene inizializzata in tostatoreSetup() tramite sdInit()
    // Pin: CS=GPIO5, MOSI=GPIO23, SCLK=GPIO18, MISO=GPIO19

    // Inizializzazione ESC
    ledcAttach(ESC_PIN, ESC_FREQ, ESC_RES);
    writeESCmicroseconds(ESC_MIN_US);

    // SSR
    pinMode(SSR_PIN, OUTPUT);
    digitalWrite(SSR_PIN, LOW);
    ssrWindowStart = millis();

    // MAX31856 (software SPI su pin separati dalla SD)
    Serial.println("# MAX31856: init SW-SPI CS=27, SDI=33, SDO=32, SCK=15");

    // Forza CS alto prima dell'init per evitare conflitti
    pinMode(MAX_CS, OUTPUT);
    digitalWrite(MAX_CS, HIGH);
    delay(100);

    bool maxFound = false;
    for (int retry = 0; retry < 3; retry++) {
        if (maxthermo.begin()) {
            maxFound = true;
            break;
        }
        Serial.print("# MAX31856: tentativo "); Serial.print(retry + 1);
        Serial.println(" fallito, riprovo...");
        delay(500);
    }

    if (!maxFound) {
        Serial.println("# ERRORE: MAX31856 non trovato dopo 3 tentativi!");
        Serial.println("# Controlla cablaggio: CS→27, SDI→33, SDO→32, SCK→15");
        Serial.println("# Verifica alimentazione 3.3V e GND");
        while (1) delay(1000);
    }

    Serial.println("# MAX31856: trovato OK");
    maxthermo.setThermocoupleType(MAX31856_TCTYPE_K);
    delay(250);  // Stabilizzazione dopo configurazione

    // Test lettura con retry
    float testBT = 0, testET = 0;
    uint8_t testFault = 0;
    for (int i = 0; i < 3; i++) {
        testBT = maxthermo.readThermocoupleTemperature();
        testET = maxthermo.readCJTemperature();
        testFault = maxthermo.readFault();
        if (testFault == 0 && !isnan(testBT) && !isnan(testET)) {
            break;  // Lettura valida
        }
        delay(100);
    }

    Serial.print("# MAX31856 test: BT="); Serial.print(testBT);
    Serial.print(" ET="); Serial.print(testET);
    Serial.print(" Fault=0x"); Serial.println(testFault, HEX);

    if (testFault != 0) {
        Serial.println("# WARNING: MAX31856 ha fault all'avvio, proseguo comunque...");
        maxthermo.clearFault();  // Prova a pulire il fault
    }

    // WiFi
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.print("# WiFi: Connessione a ");
    Serial.print(WIFI_SSID);
    unsigned long wifiStart = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 10000) {
        delay(250);
        Serial.print(".");
    }
    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\n# WiFi: Connesso!");
        Serial.print("# IP: ");
        Serial.println(WiFi.localIP());
        lastWiFiStatus = WL_CONNECTED;
    } else {
        Serial.println("\n# WiFi: Timeout! Riproverà in background...");
        lastWiFiStatus = WiFi.status();
    }

    // Modbus TCP server (porta 502)
    ensureModbusRegisters();
    startModbusServer();

    // ARM ESC
    armESC();
    
    // Inizializza timestamp rampa
    lastRampUpdate = millis();

    Serial.println("# Sistema pronto");

    // Tostatore: Display LCD + Menu
    tostatoreSetup();
}

// ---------- LOOP ----------
void loop() {

    wl_status_t wifiStatus = WiFi.status();
    if (wifiStatus != lastWiFiStatus) {
        lastWiFiStatus = wifiStatus;
        if (wifiStatus == WL_CONNECTED) {
            Serial.println("# WiFi: riconnesso");
            Serial.print("# IP: ");
            Serial.println(WiFi.localIP());
            modbusServerStarted = false;
        } else {
            Serial.print("# WiFi: stato cambiato -> ");
            Serial.println((int)wifiStatus);
            modbusServerStarted = false;
        }
    }

    // Riconnessione WiFi automatica
    static unsigned long lastWiFiCheck = 0;
    if (millis() - lastWiFiCheck > 5000) {
        lastWiFiCheck = millis();
        if (wifiStatus != WL_CONNECTED) {
            Serial.println("# WiFi: disconnesso, riconnessione...");
            WiFi.reconnect();
        }
    }

    // Modbus TCP: gestisci richieste da Artisan
    startModbusServer();
    if (WiFi.status() == WL_CONNECTED) {
        mb.task();
    }

    // --- Aggiorna registri INPUT (ESP32 → Artisan) ---
    static unsigned long lastRegUpdate = 0;
    if (millis() - lastRegUpdate >= TEMP_READ_INTERVAL_MS) {
        lastRegUpdate = millis();
        float bt, et;
        readFilteredTemperatures(bt, et);
        mb.Ireg(IREG_BT, (uint16_t)round(bt * 10));
        mb.Ireg(IREG_ET, (uint16_t)round(et * 10));
        float amp = stimaAmpere(fanUI);
        float watt = 12.0 * amp;
        if (ssrPower > 0) watt += 1600.0 * ((float)ssrPower / 100.0);
        mb.Ireg(IREG_WATTS, (uint16_t)(watt * 10));
        mb.Ireg(IREG_RPM, (uint16_t)rpmReal);
        mb.Ireg(IREG_SSR, (uint16_t)ssrPower);
    }

    // --- Leggi registri HOLDING (Artisan → ESP32) ---
    if (!tostatoreProfileMonitorOnly) {
        int newSSR = mb.Hreg(HREG_OT1);
        int newFan = mb.Hreg(HREG_OT2);
        int cmd    = mb.Hreg(HREG_CMD);

        ssrPower = constrain(newSSR, 0, 100);

        // Modbus OT2: valore diretto = RPM (0-17000)
        int mappedFan = constrain(newFan, 0, FAN_MAX_RPM);
        if (mappedFan != fanUI) {
            Serial.print("# OT2 CHANGE: raw=");
            Serial.print(newFan);
            Serial.print(" mapped=");
            Serial.print(mappedFan);
            Serial.print(" prev=");
            Serial.print(fanUI);
            Serial.print(" rpmTarget=");
            Serial.println(fanValueToRpm(mappedFan));
            fanUI = mappedFan;
            if (!escArmed && fanUI > 0) armESC();
        }

        // Comandi (1=ARM, 2=STOP)
        if (cmd == 1) { armESC(); mb.Hreg(HREG_CMD, 0); }
        if (cmd == 2) {
            fanReal = 0; rpmReal = 0; rpmTarget = 0; fanUI = 0;
            mb.Hreg(HREG_CMD, 0);
        }
    }

    // lettura USB (debug / comandi seriali locali)
    while (Serial.available()) {
        char c = Serial.read();
        usbLastCharTime = millis();
        if (c == '\n' || c == '\r') {
            if (usbBufIdx > 0) {
                processCommand(usbBuf, usbBufIdx);
                usbBufIdx = 0;
            }
        } else if (usbBufIdx < USB_BUF_SIZE - 1) usbBuf[usbBufIdx++] = c;
    }
    // Timeout: se ci sono caratteri nel buffer senza line-ending, processali
    if (usbBufIdx > 0 && (millis() - usbLastCharTime >= USB_SINGLE_CHAR_TIMEOUT)) {
        processCommand(usbBuf, usbBufIdx);
        usbBufIdx = 0;
    }

    // aggiorna motore e SSR
    updateFan();
    updateSSR();
    tostatoreLoop();  // Tostatore: Display + Menu

    // Stampa diagnostica completa ogni 2 secondi
    static unsigned long lastPrint = 0;
    unsigned long now = millis();
    if (now - lastPrint > 2000) {
        lastPrint = now;
        Serial.print("# DIAG | SSR:");
        Serial.print(ssrPower);
        Serial.print("% FAN:");
        Serial.print(fanUI);
        Serial.print(" RPM:");
        Serial.print(rpmReal);
        Serial.print(" armed:");
        Serial.print(escArmed);
        Serial.print(" softStart:");
        Serial.print(softStartActive);
        Serial.print(" GPIO22:");
        Serial.print(digitalRead(SSR_PIN));
        Serial.print(" monitorOnly:");
        Serial.print(tostatoreProfileMonitorOnly);
        Serial.print(" OT1reg:");
        Serial.print(mb.Hreg(HREG_OT1));
        Serial.print(" OT2reg:");
        Serial.print(mb.Hreg(HREG_OT2));
        Serial.println();
    }
}
