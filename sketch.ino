define BLYNK_PRINT Serial
#define BLYNK_TEMPLATE_ID "TMPL3Tw-ditMB"
#define BLYNK_TEMPLATE_NAME "MULTI BATTERY MANAGEMENT SYSTEM"
#define BLYNK_AUTH_TOKEN "cxH4bSZzLGtxZoPyMZ1qvPUxPqAT5NIp"

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);

char blynkSsid[] = "Wokwi-GUEST";
char blynkPass[] = "";
const char blynkServer[] = "sgp1.blynk.cloud";
const uint16_t blynkPort = 80;

unsigned long lastBlynkTelemetryMs = 0;
const unsigned long BLYNK_TELEMETRY_INTERVAL_MS = 2000;
const unsigned long HEARTBEAT_INTERVAL_MS = 10000;

#define red_led 1
#define green_led 2
#define yellow_led 42
#define buzzer 40
#define relay 41
#define pot_pin 4

const int num_cells = 4;
const int cell_pins[num_cells] = {4, 5, 6, 7};

float voltage[num_cells];
int percentage[num_cells];

struct batterystatus
{
  float minvoltage;
  float maxvoltage;
  int weakest_cell;
  int strongest_cell;
  float imbalance;
  float prev_imbalance;
  float sum;
  float avg_state_of_charge;
  float adaptive_threshold;
  bool imbalance_increasing;
};

batterystatus b = {1000.0, -1000.0, 1, 1, 0.0, 0.0, 0.0, 0.0, 20.0, false};

float tripLimit = 0.35;
float recoverLimit = 0.20;

unsigned long debounceDelay = 500;
unsigned long recoveryDelay = 1500;

unsigned long faultStartTime = 0;
unsigned long recoveryStartTime = 0;

bool faultTimerStarted = false;
bool recoveryTimerStarted = false;
bool isRelayOn = true;

const int win_size = 6;
float v_window[num_cells][win_size];
int win_index[num_cells] = {0};
int win_count[num_cells] = {0};

int sameCount[num_cells] = {0};
float lastCellV[num_cells] = {0.0};
bool hasLastV[num_cells] = {false};

float minValidV = 2.50;
float maxValidV = 4.30;
float maxJumpV = 0.80;
float noiseLimitV = 0.08;

unsigned long lastCheckTime = 0;
const unsigned long checkInterval = 1000;

// ---------------- NON-BLOCKING WIFI & BLYNK STATE MACHINE ----------------
enum WifiConnState
{
  WIFI_STATE_IDLE = 0,
  WIFI_STATE_CONNECTING = 1,
  WIFI_STATE_CONNECTED = 2,
  WIFI_STATE_BACKOFF = 3
};

WifiConnState wifiState = WIFI_STATE_IDLE;
unsigned long wifiStateTimerMs = 0;
unsigned long lastWifiPollLogMs = 0;
unsigned long lastBlynkConnectTryMs = 0;
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 10000;
const unsigned long WIFI_RETRY_BACKOFF_MS = 5000;
const unsigned long BLYNK_RETRY_INTERVAL_MS = 3000;
bool blynkConfigured = false;
bool wasBlynkConnected = false;

// ---------------- OFFLINE TELEMETRY QUEUE ----------------
struct TelemetrySample
{
  float soc;
  float imbalance;
  int rssi;
  char weakStrong[16];
  char relayStr[8];
  char faultStr[16];
  char voltSummary[48];
};

const int MAX_QUEUE_SIZE = 16;
TelemetrySample offlineQueue[MAX_QUEUE_SIZE];
int queueCount = 0;
int queueHead = 0;
int queueTail = 0;

// ---------------- EVENT & ANALYTICS TRACKING (TASK 5 & 6) ----------------
struct AnalyticsState
{
  float riskScore;
  const char *riskLevel;
  unsigned long faultCount;
  char faultHistory[64];
  char recommendation[64];
};

AnalyticsState analytics = {0.0f, "LOW", 0, "NONE", "System healthy"};

float lastSentSoc = -999.0f;
float lastSentImbalance = -999.0f;
bool lastSentRelayOn = true;
int lastSentFaultSource = -1;
int lastSentQueueCount = -1;
unsigned long lastSentTimeMs = 0;
int prevLoggedFaultId = 0;

float readvoltage(int pin)
{
  int raw = analogRead(pin);
  return (raw / 4095.0) * 3.3;
}

int getpercent(float v)
{
  return constrain(map((int)(v * 100), 0, 330, 0, 100), 0, 100);
}

float getAdaptiveThreshold(float soc)
{
  if (soc <= 20.0) return 12.0;
  else if (soc <= 50.0) return 18.0;
  else if (soc <= 80.0) return 22.0;
  else return 15.0;
}

void analyzeBattery(batterystatus &info)
{
  info.sum = 0.0;
  info.minvoltage = 1000.0;
  info.maxvoltage = -1000.0;
  info.weakest_cell = 1;
  info.strongest_cell = 1;

  for (int i = 0; i < num_cells; i++)
  {
    info.sum += percentage[i];

    if (voltage[i] < info.minvoltage)
    {
      info.minvoltage = voltage[i];
      info.weakest_cell = i + 1;
    }

    if (voltage[i] > info.maxvoltage)
    {
      info.maxvoltage = voltage[i];
      info.strongest_cell = i + 1;
    }
  }

  info.avg_state_of_charge = info.sum / (float)num_cells;
  info.imbalance = info.maxvoltage - info.minvoltage;
  info.adaptive_threshold = getAdaptiveThreshold(info.avg_state_of_charge);
  info.imbalance_increasing = (info.imbalance > info.prev_imbalance);

  Serial.print("STRONGEST CELL:");
  Serial.print(info.strongest_cell);
  Serial.println("v");

  Serial.print("WEAKEST CELL:");
  Serial.print(info.weakest_cell);
  Serial.println("v");

  Serial.println(info.imbalance_increasing ? "IMBALANCING INCREASING" : "IMBALANCING DECRESING");
  info.prev_imbalance = info.imbalance;
}

float getWindowAverage(int cell_idx)
{
  if (win_count[cell_idx] == 0) return 0.0;
  float total = 0.0;
  for (int k = 0; k < win_count[cell_idx]; k++)
  {
    total += v_window[cell_idx][k];
  }
  return total / (float)win_count[cell_idx];
}

void saveToWindow(int cell_idx, float v)
{
  v_window[cell_idx][win_index[cell_idx]] = v;
  win_index[cell_idx] = (win_index[cell_idx] + 1) % win_size;
  if (win_count[cell_idx] < win_size) win_count[cell_idx]++;
}

bool hasAnyCellAnomaly()
{
  for (int i = 0; i < num_cells; i++)
  {
    float v = voltage[i];
    if (v < minValidV || v > maxValidV)
    {
      Serial.print("Cell ");
      Serial.print(i + 1);
      Serial.println(" Anomaly: Out-of-range voltage!");
      return true;
    }

    if (hasLastV[i])
    {
      float diff = fabs(v - lastCellV[i]);
      if (diff > maxJumpV)
      {
        Serial.print("Cell ");
        Serial.print(i + 1);
        Serial.println(" Anomaly: Sudden voltage jump!");
        lastCellV[i] = v;
        saveToWindow(i, v);
        return true;
      }

      if (diff < 0.001)
      {
        sameCount[i]++;
        if (sameCount[i] >= 10)
        {
          Serial.print("Cell ");
          Serial.print(i + 1);
          Serial.println(" Anomaly: Sensor frozen!");
          return true;
        }
      }
      else
      {
        sameCount[i] = 0;
      }

      float winAvg = getWindowAverage(i);
      if (win_count[i] >= 3 && fabs(v - winAvg) > noiseLimitV && diff <= maxJumpV)
      {
        Serial.print("Cell ");
        Serial.print(i + 1);
        Serial.println(" Info: Genuine rapid load change detected");
      }
    }

    lastCellV[i] = v;
    hasLastV[i] = true;
    saveToWindow(i, v);
  }
  return false;
}

void updateProtectionRelay(batterystatus &info, unsigned long now)
{
  if (info.imbalance > info.adaptive_threshold)
  {
    Serial.println("CELL IMBALANCE HIGH");
  }

  Serial.println(info.imbalance > 0.35 ? "RELAY GETS OFF DUE TO HIGH IMBALANCE" : "NORMAL CONDITION");

  if (info.imbalance > tripLimit)
  {
    recoveryTimerStarted = false;

    if (!faultTimerStarted)
    {
      faultStartTime = now;
      faultTimerStarted = true;
      Serial.println("State: Fault timer started");
    }

    if ((now - faultStartTime >= debounceDelay) && isRelayOn)
    {
      digitalWrite(relay, 1);
      isRelayOn = false;
      faultTimerStarted = false;
      Serial.println("Relay OFF");
      Serial.println("State: Relay tripped after debounce");
    }
  }
  else
  {
    faultTimerStarted = false;

    if (!isRelayOn && info.imbalance < recoverLimit)
    {
      if (!recoveryTimerStarted)
      {
        recoveryStartTime = now;
        recoveryTimerStarted = true;
        Serial.println("State: Recovery timer started");
      }

      if (now - recoveryStartTime >= recoveryDelay)
      {
        digitalWrite(relay, 0);
        isRelayOn = true;
        recoveryTimerStarted = false;
        Serial.println("Relay ON");
        Serial.println("State: Recovered to NORMAL");
      }
    }
    else if (info.imbalance >= recoverLimit)
    {
      recoveryTimerStarted = false;
    }
  }
}

void updateChargeStatus(const batterystatus &info)
{
  digitalWrite(red_led, 0);
  digitalWrite(yellow_led, 0);
  digitalWrite(green_led, 0);

  if (info.avg_state_of_charge <= 15)
  {
    Serial.println("CHARGE IMMEDIATELY");
    digitalWrite(red_led, 1);
    digitalWrite(buzzer, 1);
  }
  else if (info.avg_state_of_charge <= 50)
  {
    Serial.println("HALF CHARGED");
    digitalWrite(yellow_led, 1);
    digitalWrite(buzzer, 0);
  }
  else if (info.avg_state_of_charge <= 100)
  {
    Serial.println("FULL CHARGED");
    digitalWrite(green_led, 1);
    digitalWrite(buzzer, 0);
  }
  else
  {
    Serial.println("CHARGE EXCEEDS IMMEDIATELY PLUG OUT");
    digitalWrite(red_led, 1);
    digitalWrite(buzzer, 0);
  }
}

enum LcdPage
{
  LCD_PAGE_BATTERY = 0,
  LCD_PAGE_SYSTEM = 1,
  LCD_PAGE_TELEMETRY = 2
};

static LcdPage currentPage = LCD_PAGE_BATTERY;
static unsigned long lastPageRotateMs = 0;
static unsigned long lastRefreshMs = 0;

static const unsigned long PAGE_ROTATE_INTERVAL_MS = 2500;
static const unsigned long LCD_REFRESH_INTERVAL_MS = 200;

static bool faultScreenActive = false;
static String latchedFaultText = "";

static String prevRow0 = "                ";
static String prevRow1 = "                ";
static bool lcdReady = false;

static void initLcdIfNeeded()
{
  if (!lcdReady)
  {
    lcd.init();
    lcd.backlight();
    lcdReady = true;
  }
}

static String padTo16(const String &src)
{
  String out = src;
  if (out.length() > 16) out = out.substring(0, 16);
  while (out.length() < 16) out += ' ';
  return out;
}

static void writeChangedRow(int row, const String &next16, String &prev16)
{
  for (int col = 0; col < 16; col++)
  {
    if (next16.charAt(col) != prev16.charAt(col))
    {
      lcd.setCursor(col, row);
      lcd.write(next16.charAt(col));
      prev16.setCharAt(col, next16.charAt(col));
    }
  }
}

void triggerLcdCriticalFault(const String &faultReason)
{
  initLcdIfNeeded();
  faultScreenActive = true;
  latchedFaultText = (faultReason.length() > 0) ? faultReason.substring(0, 10) : String("FAULT");
  lastRefreshMs = millis() - LCD_REFRESH_INTERVAL_MS;
}

void updateLcdEngine(
    float avgSoc,
    float imbalance,
    int weakestCell,
    int strongestCell,
    bool imbalanceIncreasing,
    bool relayOn,
    float adaptiveThreshold,
    bool criticalFaultFlag,
    const String &faultReason,
    float minCellVoltage,
    float maxCellVoltage,
    int cellCount,
    unsigned long nowMs)
{
  initLcdIfNeeded();

  if (criticalFaultFlag) triggerLcdCriticalFault(faultReason);

  if (!faultScreenActive && (nowMs - lastPageRotateMs >= PAGE_ROTATE_INTERVAL_MS))
  {
    lastPageRotateMs = nowMs;
    currentPage = (LcdPage)(((int)currentPage + 1) % 3);
  }

  if (!faultScreenActive && (nowMs - lastRefreshMs < LCD_REFRESH_INTERVAL_MS)) return;
  lastRefreshMs = nowMs;

  String rawRow0 = "";
  String rawRow1 = "";

  if (faultScreenActive)
  {
    rawRow0 = String("!FLT:") + latchedFaultText;
    rawRow1 = "CLEAR FAULT REQ";
  }
  else if (currentPage == LCD_PAGE_BATTERY)
  {
    rawRow0 = String("SoC:") + String((int)avgSoc) + "% Imb:" + String(imbalance, 2);
    rawRow1 = String("W:C") + String(weakestCell) + " S:C" + String(strongestCell) +
              (imbalanceIncreasing ? " INC" : " DEC");
  }
  else if (currentPage == LCD_PAGE_SYSTEM)
  {
    rawRow0 = String("RLY:") + (relayOn ? "ON " : "OFF") + (faultScreenActive ? " FAULT" : " NORM ");
    rawRow1 = String("AdpThr: ") + String(adaptiveThreshold, 1) + "V";
  }
  else
  {
    rawRow0 = String("Cells:") + String(cellCount) + " Active";
    rawRow1 = String("Min:") + String(minCellVoltage, 2) + " Max:" + String(maxCellVoltage, 2);
  }

  String nextRow0 = padTo16(rawRow0);
  String nextRow1 = padTo16(rawRow1);

  writeChangedRow(0, nextRow0, prevRow0);
  writeChangedRow(1, nextRow1, prevRow1);
}

const int SYS_NORMAL = 0;
const int SYS_DEGRADED = 1;
const int SYS_FAILSAFE = 2;
const int SYS_SHUTDOWN = 3;

const int FAULT_NONE = 0;
const int FAULT_CELL = 1;
const int FAULT_RELAY = 2;
const int FAULT_COMM = 3;
const int FAULT_ADC = 4;

int currentSysState = SYS_NORMAL;
int activeFaultSource = FAULT_NONE;
int activeFaultId = 0;

int lastAdcRaw = -1;
int adcFrozenCount = 0;
const int ADC_FROZEN_LIMIT = 10;

const int relayFeedbackPin = -1;
bool commandedRelayOn = true;
bool actualRelayOn = true;
bool relayMismatchDetected = false;

unsigned long lastCommSeenMs = 0;
const unsigned long COMM_TIMEOUT_MS = 10000;
bool commFaultDetected = false;

bool recoveryVerifyStarted = false;
unsigned long recoveryVerifyStartMs = 0;
const unsigned long RECOVERY_VERIFY_MS = 2000;
int recoveryGoodChecks = 0;
const int REQUIRED_GOOD_CHECKS = 3;

const char *sysStateName(int st)
{
  switch (st)
  {
    case 0: return "NORMAL";
    case 1: return "DEGRADED";
    case 2: return "FAILSAFE";
    case 3: return "SHUTDOWN";
    default: return "UNKNOWN";
  }
}

const char *faultSourceName(int src)
{
  switch (src)
  {
    case 0: return "NONE";
    case 1: return "CELL";
    case 2: return "RELAY";
    case 3: return "COMM";
    case 4: return "ADC";
    default: return "UNKNOWN";
  }
}

void recordFaultHistory(int faultId, int src)
{
  if (faultId == 0 || src == FAULT_NONE || faultId == prevLoggedFaultId) return;

  prevLoggedFaultId = faultId;
  analytics.faultCount++;

  char entry[20];
  snprintf(entry, sizeof(entry), "#%lu:%s(%d) ", analytics.faultCount, faultSourceName(src), faultId);

  size_t curLen = strlen(analytics.faultHistory);
  size_t addLen = strlen(entry);
  if (strcmp(analytics.faultHistory, "NONE") == 0)
  {
    analytics.faultHistory[0] = '\0';
    curLen = 0;
  }

  if (curLen + addLen < sizeof(analytics.faultHistory))
  {
    strcat(analytics.faultHistory, entry);
  }
  else
  {
    memmove(analytics.faultHistory, analytics.faultHistory + addLen, curLen - addLen + 1);
    strcat(analytics.faultHistory, entry);
  }
}

void logStateTransition(unsigned long nowMs, int prevSt, int nextSt, int faultId, int src)
{
  Serial.print("[LOG] Time=");
  Serial.print(nowMs);
  Serial.print("ms | Prev=");
  Serial.print(sysStateName(prevSt));
  Serial.print(" | New=");
  Serial.print(sysStateName(nextSt));
  Serial.print(" | FaultID=");
  Serial.print(faultId);
  Serial.print(" | Source=");
  Serial.println(faultSourceName(src));

  if (faultId != 0 && src != FAULT_NONE) recordFaultHistory(faultId, src);
}

void transitionSysState(int nextSt, int faultId, int src, unsigned long nowMs)
{
  if (nextSt == currentSysState)
  {
    if (src != FAULT_NONE)
    {
      activeFaultSource = src;
      activeFaultId = faultId;
    }
    return;
  }

  int prevSt = currentSysState;
  currentSysState = nextSt;

  if (src != FAULT_NONE)
  {
    activeFaultSource = src;
    activeFaultId = faultId;
  }
  else if (nextSt == SYS_NORMAL)
  {
    activeFaultSource = FAULT_NONE;
    activeFaultId = 0;
    prevLoggedFaultId = 0;
  }

  if (nextSt != SYS_FAILSAFE)
  {
    recoveryVerifyStarted = false;
    recoveryGoodChecks = 0;
  }

  logStateTransition(nowMs, prevSt, nextSt, activeFaultId, activeFaultSource);
}

bool checkFrozenAdc(int rawAdc)
{
  if (rawAdc <= 0 || rawAdc >= 4095) adcFrozenCount++;
  else if (lastAdcRaw >= 0 && abs(rawAdc - lastAdcRaw) == 0) adcFrozenCount++;
  else adcFrozenCount = 0;

  lastAdcRaw = rawAdc;
  return (adcFrozenCount >= ADC_FROZEN_LIMIT);
}

bool checkRelayMismatch(bool cmdRelayOn, int relayPin)
{
  commandedRelayOn = cmdRelayOn;
  actualRelayOn = (relayFeedbackPin >= 0) ? (digitalRead(relayFeedbackPin) == LOW) : (digitalRead(relayPin) == LOW);
  relayMismatchDetected = (actualRelayOn != commandedRelayOn);
  return relayMismatchDetected;
}

bool checkCommHealth(unsigned long nowMs)
{
  if (Serial.available() > 0) lastCommSeenMs = nowMs;
  commFaultDetected = ((nowMs - lastCommSeenMs) > COMM_TIMEOUT_MS);
  return commFaultDetected;
}

void updateFaultStateMachine(
    unsigned long nowMs,
    int sampleAdcRaw,
    bool cellImbalanceHigh,
    bool cellCriticalFault,
    bool cmdRelayOn,
    int relayPin)
{
  bool adcFrozen = checkFrozenAdc(sampleAdcRaw);
  bool relayMismatch = checkRelayMismatch(cmdRelayOn, relayPin);
  bool commLost = checkCommHealth(nowMs);

  int detectedSource = FAULT_NONE;
  int detectedFaultId = 0;

  if (relayMismatch) { detectedSource = FAULT_RELAY; detectedFaultId = 201; }
  else if (adcFrozen) { detectedSource = FAULT_ADC; detectedFaultId = 401; }
  else if (cellCriticalFault) { detectedSource = FAULT_CELL; detectedFaultId = 102; }
  else if (cellImbalanceHigh) { detectedSource = FAULT_CELL; detectedFaultId = 101; }
  else if (commLost) { detectedSource = FAULT_COMM; detectedFaultId = 301; }

  if (currentSysState == SYS_SHUTDOWN)
  {
    if (detectedSource == FAULT_NONE && !relayMismatch && !adcFrozen && !cellCriticalFault)
    {
      transitionSysState(SYS_FAILSAFE, 0, FAULT_NONE, nowMs);
    }
    return;
  }

  if (relayMismatch || cellCriticalFault)
  {
    if (relayMismatch && cellCriticalFault) transitionSysState(SYS_SHUTDOWN, 901, FAULT_RELAY, nowMs);
    else transitionSysState(SYS_FAILSAFE, detectedFaultId, detectedSource, nowMs);
    return;
  }

  if (currentSysState == SYS_FAILSAFE)
  {
    bool conditionsSafeNow = (!adcFrozen && !cellImbalanceHigh && !cellCriticalFault && !relayMismatch);
    if (conditionsSafeNow)
    {
      if (!recoveryVerifyStarted)
      {
        recoveryVerifyStarted = true;
        recoveryVerifyStartMs = nowMs;
        recoveryGoodChecks = 1;
        Serial.println("[VERIFY] FAILSAFE recovery verification started");
      }
      else if (nowMs - recoveryVerifyStartMs >= RECOVERY_VERIFY_MS)
      {
        recoveryGoodChecks++;
        recoveryVerifyStartMs = nowMs;
        Serial.print("[VERIFY] Recovery check passed: ");
        Serial.println(recoveryGoodChecks);

        if (recoveryGoodChecks >= REQUIRED_GOOD_CHECKS)
        {
          transitionSysState(SYS_NORMAL, 0, FAULT_NONE, nowMs);
        }
      }
    }
    else
    {
      recoveryVerifyStarted = false;
      recoveryGoodChecks = 0;
    }
    return;
  }

  if (adcFrozen || cellImbalanceHigh || commLost) transitionSysState(SYS_DEGRADED, detectedFaultId, detectedSource, nowMs);
  else transitionSysState(SYS_NORMAL, 0, FAULT_NONE, nowMs);
}

void updateWifiStateMachine(unsigned long nowMs)
{
  if (WiFi.status() == WL_CONNECTED)
  {
    if (wifiState != WIFI_STATE_CONNECTED)
    {
      wifiState = WIFI_STATE_CONNECTED;
      Serial.print("[WIFI] Connected! IP=");
      Serial.print(WiFi.localIP());
      Serial.print(" RSSI=");
      Serial.println(WiFi.RSSI());
    }

    if (!blynkConfigured)
    {
      Blynk.config(BLYNK_AUTH_TOKEN, blynkServer, blynkPort);
      blynkConfigured = true;
      Serial.println("[BLYNK] Configured sgp1.blynk.cloud:80");
    }

    if (!Blynk.connected())
    {
      wasBlynkConnected = false;
      if (nowMs - lastBlynkConnectTryMs >= BLYNK_RETRY_INTERVAL_MS)
      {
        lastBlynkConnectTryMs = nowMs;
        Serial.println("[BLYNK] Connecting...");
        Blynk.connect(3000);
      }
    }
    else
    {
      if (!wasBlynkConnected)
      {
        wasBlynkConnected = true;
        Serial.println("[BLYNK] Connected & ONLINE!");
      }
      Blynk.run();
    }
    return;
  }

  wasBlynkConnected = false;

  if (nowMs - lastWifiPollLogMs >= 3000)
  {
    lastWifiPollLogMs = nowMs;
    Serial.print("[WIFI] Waiting... status=");
    Serial.print((int)WiFi.status());
    Serial.print(" state=");
    Serial.println((int)wifiState);
  }

  if (wifiState == WIFI_STATE_CONNECTED || wifiState == WIFI_STATE_IDLE)
  {
    wifiState = WIFI_STATE_CONNECTING;
    wifiStateTimerMs = nowMs;
    WiFi.begin(blynkSsid, blynkPass);
    Serial.println("[WIFI] Non-blocking connect started");
  }
  else if (wifiState == WIFI_STATE_CONNECTING)
  {
    if (nowMs - wifiStateTimerMs >= WIFI_CONNECT_TIMEOUT_MS)
    {
      WiFi.disconnect(false);
      wifiState = WIFI_STATE_BACKOFF;
      wifiStateTimerMs = nowMs;
      Serial.println("[WIFI] Timeout -> backoff before retry");
    }
  }
  else if (wifiState == WIFI_STATE_BACKOFF)
  {
    if (nowMs - wifiStateTimerMs >= WIFI_RETRY_BACKOFF_MS)
    {
      wifiState = WIFI_STATE_CONNECTING;
      wifiStateTimerMs = nowMs;
      WiFi.begin(blynkSsid, blynkPass);
      Serial.println("[WIFI] Retrying connection");
    }
  }
}

void updateAnalyticsEngine(const batterystatus &info)
{
  float imbFactor = constrain((info.imbalance / 0.50f) * 45.0f, 0.0f, 45.0f);
  float trendFactor = info.imbalance_increasing ? 15.0f : 0.0f;
  float faultFactor = constrain((float)analytics.faultCount * 8.0f, 0.0f, 25.0f);
  float socFactor = 0.0f;

  if (info.avg_state_of_charge <= 15.0f || info.avg_state_of_charge > 100.0f) socFactor = 15.0f;
  else if (info.avg_state_of_charge <= 25.0f) socFactor = 8.0f;

  float score = constrain(imbFactor + trendFactor + faultFactor + socFactor, 0.0f, 100.0f);
  analytics.riskScore = score;

  if (currentSysState == SYS_SHUTDOWN || score >= 75.0f) analytics.riskLevel = "CRITICAL";
  else if (currentSysState == SYS_FAILSAFE || score >= 50.0f) analytics.riskLevel = "HIGH";
  else if (currentSysState == SYS_DEGRADED || score >= 25.0f) analytics.riskLevel = "MEDIUM";
  else analytics.riskLevel = "LOW";

  if (activeFaultSource == FAULT_ADC) snprintf(analytics.recommendation, sizeof(analytics.recommendation), "Check ADC sensor/potentiometer wiring");
  else if (activeFaultSource == FAULT_RELAY) snprintf(analytics.recommendation, sizeof(analytics.recommendation), "Inspect relay coil & load contacts");
  else if (activeFaultSource == FAULT_CELL || info.imbalance > info.adaptive_threshold) snprintf(analytics.recommendation, sizeof(analytics.recommendation), "Balance C%d and C%d cells soon", info.weakest_cell, info.strongest_cell);
  else if (info.avg_state_of_charge <= 15.0f) snprintf(analytics.recommendation, sizeof(analytics.recommendation), "Recharge pack immediately (low SoC)");
  else if (info.avg_state_of_charge > 100.0f) snprintf(analytics.recommendation, sizeof(analytics.recommendation), "Disconnect charger immediately (over-SoC)");
  else snprintf(analytics.recommendation, sizeof(analytics.recommendation), "Pack healthy (%s); monitor normally", analytics.riskLevel);
}

void buildCurrentTelemetrySample(TelemetrySample &sample)
{
  sample.soc = b.avg_state_of_charge;
  sample.imbalance = b.imbalance;
  sample.rssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : -100;

  String weakStrongStr = "W:C" + String(b.weakest_cell) + " S:C" + String(b.strongest_cell);
  weakStrongStr.toCharArray(sample.weakStrong, sizeof(sample.weakStrong));

  snprintf(sample.relayStr, sizeof(sample.relayStr), "%s", isRelayOn ? "ON" : "OFF");

  String faultStr = (activeFaultSource == FAULT_NONE) ? "NORMAL" : String(faultSourceName(activeFaultSource));
  faultStr.toCharArray(sample.faultStr, sizeof(sample.faultStr));

  String voltSummary = "";
  for (int i = 0; i < num_cells; i++)
  {
    voltSummary += "C" + String(i + 1) + ":" + String(voltage[i], 2) + "V";
    if (i < num_cells - 1) voltSummary += " ";
  }
  voltSummary.toCharArray(sample.voltSummary, sizeof(sample.voltSummary));
}

void enqueueTelemetry(const TelemetrySample &sample)
{
  if (queueCount >= MAX_QUEUE_SIZE)
  {
    queueHead = (queueHead + 1) % MAX_QUEUE_SIZE;
    queueCount--;
  }

  offlineQueue[queueTail] = sample;
  queueTail = (queueTail + 1) % MAX_QUEUE_SIZE;
  queueCount++;

  Serial.print("[QUEUE] Buffered offline sample. Depth=");
  Serial.println(queueCount);
}

bool dequeueTelemetry(TelemetrySample &outSample)
{
  if (queueCount <= 0) return false;
  outSample = offlineQueue[queueHead];
  queueHead = (queueHead + 1) % MAX_QUEUE_SIZE;
  queueCount--;
  return true;
}

bool shouldSendEventTelemetry(const TelemetrySample &sample, unsigned long nowMs)
{
  if (lastSentTimeMs == 0) return true;
  if (fabs(sample.soc - lastSentSoc) >= 2.0f) return true;
  if (fabs(sample.imbalance - lastSentImbalance) >= 0.05f) return true;
  if (isRelayOn != lastSentRelayOn) return true;
  if (activeFaultSource != lastSentFaultSource) return true;
  if (queueCount != lastSentQueueCount) return true;
  if (nowMs - lastSentTimeMs >= HEARTBEAT_INTERVAL_MS) return true;
  return false;
}

void writeSampleToBlynk(const TelemetrySample &sample, int depthVal, const char *modeVal, unsigned long nowMs)
{
  unsigned long uptimeSec = nowMs / 1000UL;
  char execSummary[64];
  snprintf(execSummary, sizeof(execSummary), "%s | Risk:%s(%.0f)",
           sysStateName(currentSysState), analytics.riskLevel, analytics.riskScore);

  Blynk.virtualWrite(V0, sample.soc);
  Blynk.virtualWrite(V1, sample.imbalance);
  Blynk.virtualWrite(V2, sample.weakStrong);
  Blynk.virtualWrite(V3, sample.relayStr);
  Blynk.virtualWrite(V4, sample.faultStr);
  Blynk.virtualWrite(V5, depthVal);
  Blynk.virtualWrite(V6, modeVal);
  Blynk.virtualWrite(V7, sample.voltSummary);
  Blynk.virtualWrite(V8, sample.rssi);
  Blynk.virtualWrite(V9, analytics.riskScore);
  Blynk.virtualWrite(V10, uptimeSec);
  Blynk.virtualWrite(V11, analytics.faultCount);
  Blynk.virtualWrite(V12, analytics.faultHistory);
  Blynk.virtualWrite(V13, analytics.recommendation);
  Blynk.virtualWrite(V14, execSummary);
}

void sendBlynkTelemetry(unsigned long nowMs)
{
  updateAnalyticsEngine(b);

  TelemetrySample currentSample;
  buildCurrentTelemetrySample(currentSample);

  if (WiFi.status() != WL_CONNECTED || !Blynk.connected())
  {
    if (shouldSendEventTelemetry(currentSample, nowMs))
    {
      enqueueTelemetry(currentSample);
      lastSentSoc = currentSample.soc;
      lastSentImbalance = currentSample.imbalance;
      lastSentRelayOn = isRelayOn;
      lastSentFaultSource = activeFaultSource;
      lastSentQueueCount = queueCount;
      lastSentTimeMs = nowMs;
    }
    return;
  }

  if (queueCount > 0)
  {
    int pendingCount = queueCount;
    Serial.print("[QUEUE] Flushing ");
    Serial.print(pendingCount);
    Serial.println(" queued samples...");

    Blynk.virtualWrite(V5, pendingCount);
    Blynk.virtualWrite(V6, "QUEUED");

    TelemetrySample queuedItem;
    while (dequeueTelemetry(queuedItem) && Blynk.connected())
    {
      writeSampleToBlynk(queuedItem, queueCount, "QUEUED", nowMs);
      Blynk.run();
      delay(30);
    }

    writeSampleToBlynk(currentSample, 0, "LIVE", nowMs);
    lastSentSoc = currentSample.soc;
    lastSentImbalance = currentSample.imbalance;
    lastSentRelayOn = isRelayOn;
    lastSentFaultSource = activeFaultSource;
    lastSentQueueCount = 0;
    lastSentTimeMs = nowMs;
    Serial.println("[BLYNK] Queue flushed -> LIVE");
    return;
  }

  if (shouldSendEventTelemetry(currentSample, nowMs))
  {
    writeSampleToBlynk(currentSample, 0, "LIVE", nowMs);
    lastSentSoc = currentSample.soc;
    lastSentImbalance = currentSample.imbalance;
    lastSentRelayOn = isRelayOn;
    lastSentFaultSource = activeFaultSource;
    lastSentQueueCount = 0;
    lastSentTimeMs = nowMs;
    Serial.println("[BLYNK] Event telemetry V0-V14 sent (LIVE)");
  }
}

void setup()
{
  Serial.begin(115200);
  pinMode(red_led, OUTPUT);
  pinMode(green_led, OUTPUT);
  pinMode(yellow_led, OUTPUT);
  pinMode(buzzer, OUTPUT);
  pinMode(relay, OUTPUT);
  pinMode(pot_pin, INPUT);

  digitalWrite(relay, 0);
  Wire.begin(8, 18);
  lcd.init();
  lcd.backlight();
  lcdReady = true;
  lastCommSeenMs = millis();

  if (relayFeedbackPin >= 0) pinMode(relayFeedbackPin, INPUT);

  Serial.print("[INIT] State=");
  Serial.println(sysStateName(currentSysState));
  Serial.println("===MULTI BATTERY MANAGEMENT SYSTEM===");

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiState = WIFI_STATE_CONNECTING;
  wifiStateTimerMs = millis();
  lastWifiPollLogMs = millis();
  Serial.println("[WIFI] Connecting to Wokwi-GUEST...");
  WiFi.begin(blynkSsid, blynkPass);
}

void loop()
{
  unsigned long now = millis();

  for (int i = 0; i < num_cells; i++)
  {
    voltage[i] = readvoltage(cell_pins[i]);
    percentage[i] = getpercent(voltage[i]);
  }

  analyzeBattery(b);
  updateChargeStatus(b);
  updateProtectionRelay(b, now);

  if (now - lastCheckTime >= checkInterval)
  {
    lastCheckTime = now;
    bool anomaly = hasAnyCellAnomaly();
    if (!anomaly) Serial.println("All 4 cells OK - No sensor anomaly");
  }

  updateLcdEngine(
      b.avg_state_of_charge,
      b.imbalance,
      b.weakest_cell,
      b.strongest_cell,
      b.imbalance_increasing,
      isRelayOn,
      b.adaptive_threshold,
      false,
      "NONE",
      b.minvoltage,
      b.maxvoltage,
      num_cells,
      now);

  updateFaultStateMachine(
      now,
      analogRead(pot_pin),
      (b.imbalance > b.adaptive_threshold),
      (b.avg_state_of_charge > 100.0),
      isRelayOn,
      relay);

  updateWifiStateMachine(now);

  unsigned long nowBlynkMs = millis();
  if (nowBlynkMs - lastBlynkTelemetryMs >= BLYNK_TELEMETRY_INTERVAL_MS)
  {
    lastBlynkTelemetryMs = nowBlynkMs;
    sendBlynkTelemetry(nowBlynkMs);
  }
}
