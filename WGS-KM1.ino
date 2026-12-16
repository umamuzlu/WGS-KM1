#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <math.h>
#include <vector>
#include <algorithm>
#include "driver/i2s.h"
#include "esp_wifi.h"
#include "esp_sleep.h"

// Pin definitions (PCB schematic + 1.3" OLED + Rotary Encoder + UDA1334A DAC)
constexpr int PIN_PIEZO_ADC = 1;  // GPIO1 (ADC1_CH0)
constexpr int PIN_I2S_DIN   = 4;  // GPIO4 -> UDA1334A BCLK
constexpr int PIN_I2S_BCK   = 5;  // GPIO5 -> UDA1334A DIN
constexpr int PIN_I2S_LCK   = 6;  // GPIO6 -> UDA1334A WSEL (LRCLK)

constexpr int PIN_OLED_SDA  = 8;  // 1.3" OLED SDA
constexpr int PIN_OLED_SCL  = 9;  // 1.3" OLED SCL
constexpr int PIN_ENC_SW    = 11; // Rotary Encoder Button (SW, active LOW)
constexpr int PIN_ENC_DT    = 12; // Rotary Encoder DT (B)
constexpr int PIN_ENC_CLK   = 13; // Rotary Encoder CLK (A)

// Default piezo trigger, velocity, volume, and AP settings
constexpr int DEFAULT_PIEZO_THRESHOLD   = 615;   // Default hit detection threshold (0..4095)
constexpr int MIN_PIEZO_THRESHOLD       = 200;   // Most sensitive threshold
constexpr int MAX_PIEZO_THRESHOLD       = 1500;  // Least sensitive threshold
constexpr int STEP_PIEZO_THRESHOLD      = 25;    // Threshold encoder step

constexpr int DEFAULT_PIEZO_MAX_DELTA   = 2400;  // Default full velocity (1.0) peak delta
constexpr int MIN_PIEZO_MAX_DELTA       = 1000;  // Lowest full velocity peak delta
constexpr int MAX_PIEZO_MAX_DELTA       = 4000;  // Highest full velocity peak delta
constexpr int STEP_PIEZO_MAX_DELTA      = 100;   // Full velocity encoder step

constexpr uint32_t PEAK_WINDOW_MS       = 5;     // Peak capture window after hit (ms)
constexpr uint32_t RETRIGGER_LOCKOUT_MS = 80;    // Double-trigger / ringing lockout (ms)
constexpr float MIN_VELOCITY_GAIN       = 0.20f; // Minimum gain floor on softest hit (0.05..0.50)
constexpr float VELOCITY_CURVE_GAMMA    = 1.0f;  // <1.0 softer low end, >1.0 punchier hard hits

constexpr uint32_t SAMPLE_RATE          = 44100; // I2S output sample rate (Hz)
constexpr float DEFAULT_OUTPUT_GAIN     = 1.0f;  // Default master output gain (0.1 - 1.0)
constexpr size_t MAX_KICK_BYTES         = 96000; // Max mono 16-bit PCM bytes (~1s @ 44.1kHz)
constexpr size_t MAX_WAV_FILES          = 16;    // Max supported WAV files
constexpr uint32_t AP_SHUTDOWN_DELAY    = 800;   // Delay before AP shutdown after response (ms)
constexpr uint32_t BACK_HOLD_MS         = 2000;  // Hold duration to go back (ms)

constexpr uint32_t POWERON_HOLD_MS      = 5000;  // Hold duration to wake from deep sleep (ms)
constexpr uint32_t POWERON_PROMPT_MS    = 2000;  // Time when wake countdown appears (ms)

constexpr uint32_t POWER_PROMPT_MS      = 3000;  // Time when shutdown countdown starts (ms)
constexpr uint32_t COUNTDOWN_WINDOW_MS  = 3000;  // 3-2-1 countdown window (ms)
constexpr uint32_t POWEROFF_HOLD_MS     = POWER_PROMPT_MS + COUNTDOWN_WINDOW_MS; // 6000 ms

constexpr uint32_t SPLASH_DURATION_MS   = 2500;  // Boot splash duration (ms)
constexpr const char* AP_FLAG_PATH      = "/ap_done.flag";
constexpr const char* ACTIVE_WAV_PATH   = "/active_wav.txt";
constexpr const char* SETTINGS_PATH     = "/settings.cfg";

// Synthetic test kick settings (used when USE_SYNTH_KICK is enabled)
constexpr bool USE_SYNTH_KICK           = false;
constexpr float SYNTH_DURATION_SEC      = 0.22f;
constexpr float SYNTH_START_FREQ_HZ     = 130.0f;
constexpr float SYNTH_END_FREQ_HZ       = 52.0f;
constexpr float SYNTH_DECAY_RATE        = 14.0f;
constexpr float SYNTH_PEAK_AMP          = 24000.0f;

// I2S DMA buffer settings
constexpr size_t FRAME_SAMPLES          = 128;
constexpr int DMA_BUF_COUNT             = 6;
constexpr int DMA_BUF_LEN               = 128;
constexpr bool I2S_USE_APLL             = false;

const char* AP_SSID   = "KM1-SETUP";
const char* AP_PASS   = "12345678";
const char* AP_IP_STR = "192.168.4.1";

enum UiScreen {
  SCREEN_HOME = 0,
  SCREEN_MENU,
  SCREEN_SELECT_WAV,
  SCREEN_SENSITIVITY,
  SCREEN_VOLUME,
  SCREEN_INSTRUCTIONS
};

enum SensEditMode {
  SENS_PICK_PARAM = 0,
  SENS_EDIT_THRESHOLD,
  SENS_EDIT_MAX_DELTA
};

// 1.3" SH1106 128x64 I2C OLED
U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE, PIN_OLED_SCL, PIN_OLED_SDA);
WebServer server(80);
File uploadFile;

int16_t* kickSamples = nullptr;
size_t totalKickSamples = 0;
volatile size_t activeSampleCount = 0;
volatile size_t playCursor = 0;
volatile bool isPlaying = false;
volatile float currentVelocityGain = 1.0f;
volatile float outputGain = DEFAULT_OUTPUT_GAIN;

int piezoThreshold = DEFAULT_PIEZO_THRESHOLD;
int piezoMaxDelta  = DEFAULT_PIEZO_MAX_DELTA;
uint32_t lastTriggerMs = 0;
uint32_t hitCount = 0;
int lastPeakDelta = 0;
float lastVelGain = 0.0f;
int piezoBaseline = 0;

std::vector<String> wavFiles;
int activeWavIndex = -1;
int browseWavIndex = 0;
String activeWavLabel = "NONE";

UiScreen currentScreen = SCREEN_HOME;
int menuCursor = 0; // 0: Select Sound, 1: Sensitivity, 2: Volume, 3: AP Toggle, 4: Instructions
constexpr int MENU_ITEM_COUNT = 5;
constexpr int INSTRUCTION_PAGE_COUNT = 4;
int instructionPage = 0;

SensEditMode sensEditMode = SENS_PICK_PARAM;
int sensParamCursor = 0; // 0: Thresh, 1: Full Vel
int editThresholdVal = DEFAULT_PIEZO_THRESHOLD;
int editMaxDeltaVal  = DEFAULT_PIEZO_MAX_DELTA;
int editVolumePct = 100;

bool apEnabledAtBoot = false;
bool apServerRegistered = false;
bool apShutdownPending = false;
uint32_t apShutdownAtMs = 0;
bool currentFileError = false;
String currentFileName = "";
String lastUploadedPath = "";
int batchSuccessCount = 0;
String batchReport = "";

// Rotary encoder state
uint8_t lastClkState = HIGH;
bool swPressed = false;
uint32_t swPressStartMs = 0;
bool backHoldHandled = false;
bool powerOffHandled = false;
uint32_t lastEncoderStepMs = 0;
uint32_t lastDisplayMs = 0;

static uint16_t readLe16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

static uint32_t readLe32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) |
         (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

bool isApActive() {
  return apEnabledAtBoot && (WiFi.getMode() == WIFI_AP || WiFi.getMode() == WIFI_AP_STA);
}

String formatDisplayWavName(const String& rawPathOrName) {
  String name = rawPathOrName;
  int slashIdx = std::max(name.lastIndexOf('/'), name.lastIndexOf('\\'));
  if (slashIdx >= 0) {
    name = name.substring(slashIdx + 1);
  }
  String lower = name;
  lower.toLowerCase();
  if (lower.endsWith(".wav") || lower.endsWith(".tmp")) {
    name = name.substring(0, name.length() - 4);
  }
  return name;
}

String htmlEscape(const String& input) {
  String out = input;
  out.replace("&", "&amp;");
  out.replace("<", "&lt;");
  out.replace(">", "&gt;");
  out.replace("\"", "&quot;");
  return out;
}

void drawCenteredLine(int y, const char* txt) {
  int w = oled.getStrWidth(txt);
  int x = (128 - w) / 2;
  if (x < 0) x = 0;
  oled.drawStr(x, y, txt);
}

int computeShutdownCountdownValue(uint32_t elapsedMs) {
  if (elapsedMs < POWER_PROMPT_MS) {
    return 3;
  }
  uint32_t inCount = elapsedMs - POWER_PROMPT_MS;
  int step = static_cast<int>(inCount / 1000); // 0..2
  int rem = 3 - step; // 3..1
  if (rem < 1) rem = 1;
  if (rem > 3) rem = 3;
  return rem;
}

int computePowerOnCountdownValue(uint32_t elapsedMs) {
  if (elapsedMs >= POWERON_HOLD_MS) {
    return 1;
  }
  uint32_t remMs = POWERON_HOLD_MS - elapsedMs;
  int rem = static_cast<int>((remMs + 999UL) / 1000UL);
  if (rem < 1) rem = 1;
  if (rem > 5) rem = 5;
  return rem;
}

void drawCountdownScreen(const char* title, int numVal) {
  oled.setPowerSave(0);
  oled.clearBuffer();
  oled.setFont(u8g2_font_6x12_tr);
  drawCenteredLine(20, title);

  char numBuf[8];
  snprintf(numBuf, sizeof(numBuf), "%d", numVal);
  oled.setFont(u8g2_font_helvB24_tr);
  drawCenteredLine(52, numBuf);
  oled.sendBuffer();
}

void drawByeScreen() {
  oled.setPowerSave(0);
  oled.clearBuffer();
  oled.setFont(u8g2_font_helvB24_tr);
  drawCenteredLine(43, "BYE");
  oled.sendBuffer();
  delay(700);
}

void enterDeepSleepNow(bool showByeMessage) {
  if (isApActive()) {
    server.stop();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    apEnabledAtBoot = false;
  }

  noInterrupts();
  isPlaying = false;
  playCursor = activeSampleCount;
  interrupts();

  if (showByeMessage) {
    Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
    oled.begin();
    drawByeScreen();
  }

  oled.setPowerSave(1);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(PIN_ENC_SW), 0);
  Serial.flush();
  esp_deep_sleep_start();
}

bool waitForPowerOnHold() {
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  if (digitalRead(PIN_ENC_SW) != LOW) {
    return false;
  }

  bool oledReady = false;
  int lastShownRem = -1;
  uint32_t holdStart = millis();

  while (digitalRead(PIN_ENC_SW) == LOW) {
    uint32_t elapsed = static_cast<uint32_t>(millis() - holdStart);
    if (elapsed >= POWERON_PROMPT_MS) {
      if (!oledReady) {
        Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
        oled.begin();
        oledReady = true;
      }
      int remVal = computePowerOnCountdownValue(elapsed);
      if (remVal != lastShownRem) {
        lastShownRem = remVal;
        drawCountdownScreen("Starting up", remVal);
      }
    }

    if (elapsed >= POWERON_HOLD_MS) {
      return true;
    }
    delay(15);
  }

  if (oledReady) {
    oled.setPowerSave(1);
  }
  return false;
}

void saveSettings() {
  File f = LittleFS.open(SETTINGS_PATH, "w");
  if (f) {
    int volPct = static_cast<int>(lroundf(outputGain * 100.0f));
    f.printf("%d %d %d\n", piezoThreshold, volPct, piezoMaxDelta);
    f.close();
  }
}

void loadSettings() {
  if (!LittleFS.exists(SETTINGS_PATH)) return;
  File f = LittleFS.open(SETTINGS_PATH, "r");
  if (!f) return;
  String line = f.readStringUntil('\n');
  f.close();
  line.trim();

  int sp1 = line.indexOf(' ');
  if (sp1 > 0) {
    int thr = line.substring(0, sp1).toInt();
    if (thr >= MIN_PIEZO_THRESHOLD && thr <= MAX_PIEZO_THRESHOLD) {
      piezoThreshold = thr;
    }

    String rest = line.substring(sp1 + 1);
    rest.trim();
    int sp2 = rest.indexOf(' ');
    if (sp2 > 0) {
      int vol = rest.substring(0, sp2).toInt();
      int maxD = rest.substring(sp2 + 1).toInt();
      if (vol >= 10 && vol <= 100) {
        outputGain = static_cast<float>(vol) / 100.0f;
      }
      if (maxD >= MIN_PIEZO_MAX_DELTA && maxD <= MAX_PIEZO_MAX_DELTA) {
        piezoMaxDelta = maxD;
      }
    } else {
      int vol = rest.toInt();
      if (vol >= 10 && vol <= 100) {
        outputGain = static_cast<float>(vol) / 100.0f;
      }
    }
  }

  if (piezoMaxDelta < piezoThreshold + 200) {
    piezoMaxDelta = std::min(MAX_PIEZO_MAX_DELTA, piezoThreshold + 200);
  }
}

String sanitizeWavFilename(const String& rawName) {
  String base = rawName;
  int slashIdx = std::max(base.lastIndexOf('/'), base.lastIndexOf('\\'));
  if (slashIdx >= 0) {
    base = base.substring(slashIdx + 1);
  }
  if (base.endsWith(".wav") || base.endsWith(".WAV")) {
    base = base.substring(0, base.length() - 4);
  }

  String clean = "";
  for (size_t i = 0; i < base.length() && clean.length() < 20; ++i) {
    char c = base.charAt(i);
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
        (c >= '0' && c <= '9') || c == '_' || c == '-') {
      clean += c;
    } else if (c == ' ') {
      clean += '_';
    }
  }
  if (clean.length() == 0) {
    clean = "kick";
  }
  return "/" + clean + ".wav";
}

void saveActiveWavPreference(const String& path) {
  File f = LittleFS.open(ACTIVE_WAV_PATH, "w");
  if (f) {
    f.print(path);
    f.close();
  }
}

void clearActiveWavPreference() {
  if (LittleFS.exists(ACTIVE_WAV_PATH)) {
    LittleFS.remove(ACTIVE_WAV_PATH);
  }
}

String loadActiveWavPreference() {
  if (!LittleFS.exists(ACTIVE_WAV_PATH)) return "";
  File f = LittleFS.open(ACTIVE_WAV_PATH, "r");
  if (!f) return "";
  String s = f.readString();
  f.close();
  s.trim();
  return s;
}

void scanWavFiles() {
  String prevActive = (activeWavIndex >= 0 && activeWavIndex < static_cast<int>(wavFiles.size()))
                        ? wavFiles[activeWavIndex]
                        : "";
  String prevBrowse = (browseWavIndex >= 0 && browseWavIndex < static_cast<int>(wavFiles.size()))
                        ? wavFiles[browseWavIndex]
                        : "";

  wavFiles.clear();
  File root = LittleFS.open("/");
  if (!root || !root.isDirectory()) return;

  File file = root.openNextFile();
  while (file) {
    if (!file.isDirectory()) {
      String name = String(file.name());
      if (!name.startsWith("/")) {
        name = "/" + name;
      }
      String lower = name;
      lower.toLowerCase();
      if (lower.endsWith(".wav") && name != "/kick.tmp") {
        wavFiles.push_back(name);
      }
    }
    file = root.openNextFile();
  }

  std::sort(wavFiles.begin(), wavFiles.end());
  if (wavFiles.size() > MAX_WAV_FILES) {
    wavFiles.resize(MAX_WAV_FILES);
  }

  activeWavIndex = -1;
  browseWavIndex = 0;

  if (!wavFiles.empty()) {
    for (size_t i = 0; i < wavFiles.size(); ++i) {
      if (wavFiles[i] == prevActive) activeWavIndex = static_cast<int>(i);
      if (wavFiles[i] == prevBrowse) browseWavIndex = static_cast<int>(i);
    }
  }
}

float computeVelocityGain(int peakDelta) {
  if (peakDelta <= piezoThreshold) {
    return MIN_VELOCITY_GAIN;
  }
  int span = piezoMaxDelta - piezoThreshold;
  if (span <= 0) {
    return 1.0f;
  }

  float norm = static_cast<float>(peakDelta - piezoThreshold) / static_cast<float>(span);
  if (norm < 0.0f) norm = 0.0f;
  else if (norm > 1.0f) norm = 1.0f;

  float shaped = powf(norm, VELOCITY_CURVE_GAMMA);
  float gain = MIN_VELOCITY_GAIN + shaped * (1.0f - MIN_VELOCITY_GAIN);
  if (gain < MIN_VELOCITY_GAIN) gain = MIN_VELOCITY_GAIN;
  else if (gain > 1.0f) gain = 1.0f;
  return gain;
}

int capturePeakDelta(int initialDelta) {
  int peakDelta = initialDelta;
  uint32_t windowStart = millis();
  while (static_cast<uint32_t>(millis() - windowStart) < PEAK_WINDOW_MS) {
    int d = abs(analogRead(PIN_PIEZO_ADC) - piezoBaseline);
    if (d > peakDelta) {
      peakDelta = d;
    }
    yield();
  }
  return peakDelta;
}

void triggerKickPlayback(float velGain) {
  noInterrupts();
  currentVelocityGain = velGain;
  playCursor = 0;
  isPlaying = true;
  interrupts();
}

bool loadSynthKickToBuffer() {
  const size_t sampleCount = static_cast<size_t>(SAMPLE_RATE * SYNTH_DURATION_SEC);
  if (sampleCount == 0 || sampleCount * sizeof(int16_t) > MAX_KICK_BYTES) {
    return false;
  }

  int16_t* newBuf = static_cast<int16_t*>(malloc(sampleCount * sizeof(int16_t)));
  if (!newBuf) {
    return false;
  }

  float phase = 0.0f;
  const float twoPiOverFs = 2.0f * static_cast<float>(M_PI) / static_cast<float>(SAMPLE_RATE);
  const float fadeSamples = static_cast<float>(SAMPLE_RATE) * 0.008f;

  for (size_t n = 0; n < sampleCount; ++n) {
    float t = static_cast<float>(n) / static_cast<float>(SAMPLE_RATE);
    float env = expf(-SYNTH_DECAY_RATE * t);

    float attack = 1.0f;
    float attackSamples = static_cast<float>(SAMPLE_RATE) * 0.0015f;
    if (static_cast<float>(n) < attackSamples && attackSamples > 0.0f) {
      attack = static_cast<float>(n) / attackSamples;
    }

    float tailFade = 1.0f;
    float rem = static_cast<float>(sampleCount - 1 - n);
    if (rem < fadeSamples && fadeSamples > 0.0f) {
      tailFade = rem / fadeSamples;
    }

    float freq = SYNTH_END_FREQ_HZ +
                 (SYNTH_START_FREQ_HZ - SYNTH_END_FREQ_HZ) * expf(-18.0f * t);
    phase += twoPiOverFs * freq;
    if (phase > 2.0f * static_cast<float>(M_PI) * 1000.0f) {
      phase = fmodf(phase, 2.0f * static_cast<float>(M_PI));
    }

    float val = sinf(phase) * env * attack * tailFade * SYNTH_PEAK_AMP;
    if (val > 32767.0f) val = 32767.0f;
    else if (val < -32768.0f) val = -32768.0f;
    newBuf[n] = static_cast<int16_t>(lroundf(val));
  }

  noInterrupts();
  int16_t* oldBuf = kickSamples;
  kickSamples = newBuf;
  totalKickSamples = sampleCount;
  activeSampleCount = sampleCount;
  playCursor = sampleCount;
  isPlaying = false;
  interrupts();

  if (oldBuf) {
    free(oldBuf);
  }
  activeWavLabel = "SYNTH_KICK";
  return true;
}

bool markApSetupCompleted() {
  File f = LittleFS.open(AP_FLAG_PATH, "w");
  if (!f) {
    return false;
  }
  f.print("1");
  f.close();
  return true;
}

bool validateAndLoadWav(const char* path, String& errOut, const char* displayNameOverride = nullptr) {
  File f = LittleFS.open(path, "r");
  if (!f) {
    errOut = "Failed to open WAV file.";
    return false;
  }

  size_t fileSize = f.size();
  if (fileSize < 44) {
    errOut = "File is too small to be a valid WAV.";
    f.close();
    return false;
  }

  uint8_t riffHdr[12];
  if (f.read(riffHdr, 12) != 12 ||
      memcmp(riffHdr, "RIFF", 4) != 0 ||
      memcmp(riffHdr + 8, "WAVE", 4) != 0) {
    errOut = "Invalid WAV header (RIFF/WAVE missing).";
    f.close();
    return false;
  }

  bool fmtFound = false;
  bool dataFound = false;
  uint16_t audioFormat = 0;
  uint16_t numChannels = 0;
  uint32_t wavSampleRate = 0;
  uint16_t bitsPerSample = 0;
  uint32_t dataSize = 0;
  size_t dataOffset = 0;

  while (f.position() + 8 <= fileSize) {
    uint8_t chunkHdr[8];
    if (f.read(chunkHdr, 8) != 8) break;

    uint32_t chunkSize = readLe32(chunkHdr + 4);
    size_t chunkStart = f.position();

    if (memcmp(chunkHdr, "fmt ", 4) == 0) {
      if (chunkSize < 16) {
        errOut = "Invalid fmt chunk.";
        f.close();
        return false;
      }
      uint8_t fmtBuf[16];
      if (f.read(fmtBuf, 16) != 16) {
        errOut = "Unable to read fmt chunk.";
        f.close();
        return false;
      }
      audioFormat   = readLe16(fmtBuf);
      numChannels   = readLe16(fmtBuf + 2);
      wavSampleRate = readLe32(fmtBuf + 4);
      bitsPerSample = readLe16(fmtBuf + 14);
      fmtFound = true;
    } else if (memcmp(chunkHdr, "data", 4) == 0) {
      dataOffset = chunkStart;
      dataSize = chunkSize;
      dataFound = true;
      break;
    }

    size_t nextPos = chunkStart + chunkSize + (chunkSize & 1U);
    if (nextPos > fileSize) break;
    f.seek(nextPos);
  }

  if (!fmtFound || !dataFound) {
    errOut = "Missing fmt or data chunk in WAV.";
    f.close();
    return false;
  }

  if (audioFormat != 1) {
    errOut = "Only uncompressed PCM WAV is supported.";
    f.close();
    return false;
  }

  if (bitsPerSample != 16) {
    errOut = "Only 16-bit WAV is supported (got " + String(bitsPerSample) + "-bit).";
    f.close();
    return false;
  }

  if (numChannels != 1 && numChannels != 2) {
    errOut = "Only Mono (1) or Stereo (2) channels supported.";
    f.close();
    return false;
  }

  if (wavSampleRate != SAMPLE_RATE) {
    errOut = "Sample rate must be 44100 Hz (got " + String(wavSampleRate) + " Hz).";
    f.close();
    return false;
  }

  size_t availBytes = fileSize - dataOffset;
  if (dataSize > availBytes) {
    dataSize = availBytes;
  }
  if (dataSize == 0) {
    errOut = "WAV audio data is empty.";
    f.close();
    return false;
  }

  size_t monoBytesNeeded = (numChannels == 2) ? (dataSize / 2) : dataSize;
  if (monoBytesNeeded > MAX_KICK_BYTES) {
    errOut = "Kick sample is too long (" + String(monoBytesNeeded) + " bytes). Max allowed: " +
             String(MAX_KICK_BYTES) + " bytes (~1s mono 16-bit).";
    f.close();
    return false;
  }

  monoBytesNeeded &= ~1U;
  int16_t* newBuf = static_cast<int16_t*>(malloc(monoBytesNeeded));
  if (!newBuf) {
    errOut = "Not enough RAM to load sample.";
    f.close();
    return false;
  }

  f.seek(dataOffset);
  size_t sampleCount = monoBytesNeeded / sizeof(int16_t);

  if (numChannels == 1) {
    size_t r = f.read(reinterpret_cast<uint8_t*>(newBuf), monoBytesNeeded);
    if (r < 2) {
      free(newBuf);
      f.close();
      errOut = "Failed to read audio samples.";
      return false;
    }
    sampleCount = r / sizeof(int16_t);
  } else {
    int16_t pairBuf[2];
    size_t idx = 0;
    while (idx < sampleCount && f.read(reinterpret_cast<uint8_t*>(pairBuf), 4) == 4) {
      int32_t mixed = (static_cast<int32_t>(pairBuf[0]) + static_cast<int32_t>(pairBuf[1])) / 2;
      newBuf[idx++] = static_cast<int16_t>(mixed);
    }
    sampleCount = idx;
  }
  f.close();

  if (sampleCount == 0) {
    free(newBuf);
    errOut = "No valid audio samples found.";
    return false;
  }

  noInterrupts();
  int16_t* oldBuf = kickSamples;
  kickSamples = newBuf;
  totalKickSamples = sampleCount;
  activeSampleCount = sampleCount;
  playCursor = sampleCount;
  isPlaying = false;
  interrupts();

  if (oldBuf) {
    free(oldBuf);
  }

  String labelSource = (displayNameOverride != nullptr) ? String(displayNameOverride) : String(path);
  activeWavLabel = formatDisplayWavName(labelSource);

  Serial.printf("Loaded WAV (%s): %u samples (%u ms)\n",
                path,
                static_cast<unsigned>(totalKickSamples),
                static_cast<unsigned>((totalKickSamples * 1000ULL) / SAMPLE_RATE));
  return true;
}

bool selectWavByIndex(int idx, bool persistChoice = true) {
  if (idx < 0 || idx >= static_cast<int>(wavFiles.size())) {
    return false;
  }
  String err;
  if (!validateAndLoadWav(wavFiles[idx].c_str(), err, wavFiles[idx].c_str())) {
    Serial.printf("Selection error (%s): %s\n", wavFiles[idx].c_str(), err.c_str());
    return false;
  }
  activeWavIndex = idx;
  browseWavIndex = idx;
  if (persistChoice) {
    saveActiveWavPreference(wavFiles[idx]);
  }
  return true;
}

String buildWebPageHtml(const String& noticeHtml) {
  scanWavFiles();
  size_t totalBytes = LittleFS.totalBytes();
  size_t usedBytes = LittleFS.usedBytes();
  int memPct = (totalBytes > 0) ? static_cast<int>((usedBytes * 100ULL) / totalBytes) : 0;
  if (memPct > 100) memPct = 100;

  String html = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>WGS KM-1 | WAV Manager</title>
  <style>
    :root {
      --bg: #0e1014;
      --surface: #171a21;
      --surface-2: #1f2430;
      --border: #2a303d;
      --text: #eef2f7;
      --muted: #939cab;
      --accent: #38bdf8;
      --ok: #22c55e;
      --danger: #ef4444;
      --warn: #f59e0b;
    }
    * { box-sizing: border-box; }
    body {
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
      max-width: 560px;
      margin: 24px auto;
      padding: 0 16px 32px;
      background: radial-gradient(circle at top, #181d27 0%, var(--bg) 65%);
      color: var(--text);
    }
    .header {
      display: flex;
      justify-content: space-between;
      align-items: baseline;
      margin-bottom: 14px;
    }
    .brand {
      font-size: 20px;
      font-weight: 800;
      letter-spacing: 0.6px;
    }
    .brand span { color: var(--accent); }
    .chip {
      font-size: 11px;
      font-weight: 700;
      padding: 4px 9px;
      border-radius: 999px;
      background: rgba(56, 189, 248, 0.14);
      color: var(--accent);
      border: 1px solid rgba(56, 189, 248, 0.35);
    }
    .card {
      background: var(--surface);
      border: 1px solid var(--border);
      border-radius: 14px;
      padding: 16px;
      margin-bottom: 14px;
      box-shadow: 0 8px 24px rgba(0, 0, 0, 0.25);
    }
    .card-title {
      font-size: 14px;
      font-weight: 700;
      margin-bottom: 6px;
      color: var(--text);
    }
    .hint {
      font-size: 12px;
      color: var(--muted);
      line-height: 1.45;
      margin-bottom: 12px;
    }
    .meter-meta {
      display: flex;
      justify-content: space-between;
      font-size: 12px;
      color: var(--muted);
      margin-bottom: 6px;
    }
    .meter-track {
      width: 100%;
      height: 8px;
      background: var(--surface-2);
      border-radius: 999px;
      overflow: hidden;
      border: 1px solid var(--border);
    }
    .meter-fill {
      height: 100%;
      background: linear-gradient(90deg, var(--accent), var(--ok));
      border-radius: 999px;
    }
    .notice {
      background: rgba(56, 189, 248, 0.1);
      border: 1px solid rgba(56, 189, 248, 0.35);
      border-left: 4px solid var(--accent);
      border-radius: 10px;
      padding: 12px 14px;
      margin-bottom: 14px;
      font-size: 13px;
      line-height: 1.5;
      white-space: pre-line;
    }
    input[type=file] {
      width: 100%;
      padding: 10px;
      margin: 6px 0 12px;
      background: var(--surface-2);
      color: var(--text);
      border: 1px dashed var(--border);
      border-radius: 10px;
      font-size: 13px;
    }
    button {
      border: none;
      border-radius: 10px;
      padding: 11px 16px;
      font-size: 13px;
      font-weight: 700;
      cursor: pointer;
      transition: transform 0.08s ease, opacity 0.15s ease;
    }
    button:active { transform: scale(0.98); }
    .btn-primary {
      background: var(--ok);
      color: #07130b;
      width: 100%;
    }
    .btn-delete {
      background: rgba(239, 68, 68, 0.14);
      color: #fca5a5;
      border: 1px solid rgba(239, 68, 68, 0.35);
      padding: 6px 11px;
      font-size: 12px;
      border-radius: 8px;
    }
    .btn-close {
      background: rgba(245, 158, 11, 0.16);
      color: #fcd34d;
      border: 1px solid rgba(245, 158, 11, 0.4);
      width: 100%;
      padding: 13px;
      font-size: 14px;
    }
    .wav-list {
      list-style: none;
      padding: 0;
      margin: 8px 0 0;
    }
    .wav-item {
      display: flex;
      justify-content: space-between;
      align-items: center;
      gap: 10px;
      padding: 10px 12px;
      margin-bottom: 8px;
      background: var(--surface-2);
      border: 1px solid var(--border);
      border-radius: 10px;
      font-size: 13px;
    }
    .wav-item:last-child { margin-bottom: 0; }
    .wav-name {
      display: flex;
      align-items: center;
      gap: 8px;
      word-break: break-word;
    }
    .badge-active {
      font-size: 10px;
      font-weight: 800;
      letter-spacing: 0.4px;
      padding: 2px 7px;
      border-radius: 6px;
      background: rgba(34, 197, 94, 0.18);
      color: #86efac;
      border: 1px solid rgba(34, 197, 94, 0.4);
    }
    .empty {
      padding: 14px;
      text-align: center;
      color: var(--muted);
      font-size: 13px;
      background: var(--surface-2);
      border-radius: 10px;
      border: 1px solid var(--border);
    }
    .guide-list {
      margin: 8px 0 0;
      padding-left: 18px;
      color: var(--muted);
      font-size: 12px;
      line-height: 1.65;
    }
    .guide-list li strong {
      color: var(--text);
    }
    code {
      background: var(--surface-2);
      border: 1px solid var(--border);
      padding: 1px 6px;
      border-radius: 6px;
      color: var(--accent);
      font-size: 12px;
    }
  </style>
</head>
<body>
  <div class="header">
    <div class="brand">WGS <span>KM-1</span></div>
    <div class="chip">WAV MANAGER</div>
  </div>

  <div class="card">
    <div class="meter-meta">
      <span>Flash Storage: )rawliteral";

  html += String(usedBytes / 1024) + " / " + String(totalBytes / 1024) + " KB</span><span>" +
          String(wavFiles.size()) + " / " + String(MAX_WAV_FILES) + " files (" + String(memPct) + "%)</span></div>";

  html += "<div class=\"meter-track\"><div class=\"meter-fill\" style=\"width:" + String(memPct) + "%\"></div></div>";
  html += R"rawliteral(
    <div class="hint" style="margin-top:10px;margin-bottom:0;">
      Required format: Uncompressed PCM 16-bit, 44,100 Hz, Mono or Stereo, max ~1s (~96 KB mono).
    </div>
  </div>
)rawliteral";

  if (noticeHtml.length() > 0) {
    html += "<div class=\"notice\">" + htmlEscape(noticeHtml) + "</div>";
  }

  html += R"rawliteral(
  <div class="card">
    <div class="card-title">Upload Kick Samples</div>
    <div class="hint">Select one or more .wav files to load into the module.</div>
    <div class="hint">This process may take between 5 and 30 seconds; do not close the page.</div>
    <form method="POST" action="/upload" enctype="multipart/form-data">
      <input type="file" name="kick" accept=".wav,audio/wav" multiple required>
      <button type="submit" class="btn-primary">Upload Selected Files</button>
    </form>
  </div>

  <div class="card">
    <div class="card-title">Stored Sounds</div>
    <ul class="wav-list">
)rawliteral";

  if (wavFiles.empty()) {
    html += "<li class=\"empty\">No WAV files uploaded yet.</li>";
  } else {
    for (size_t i = 0; i < wavFiles.size(); ++i) {
      String fname = wavFiles[i];
      if (fname.startsWith("/")) fname = fname.substring(1);
      bool isAct = (static_cast<int>(i) == activeWavIndex);
      html += "<li class=\"wav-item\"><span class=\"wav-name\">";
      if (isAct) html += "<span class=\"badge-active\">ACTIVE</span>";
      html += htmlEscape(fname) + "</span>";
      html += "<form method=\"POST\" action=\"/delete\" style=\"margin:0\">";
      html += "<input type=\"hidden\" name=\"file\" value=\"" + htmlEscape(wavFiles[i]) + "\">";
      html += "<button type=\"submit\" class=\"btn-delete\">Delete</button></form></li>";
    }
  }

  html += R"rawliteral(
    </ul>
  </div>

  <div class="card">
    <div class="card-title">Instructions</div>
    <ul class="guide-list">
      <li><strong>Wi-Fi &amp; Setup:</strong> Connect to <code>KM1-SETUP</code> (Password: <code>12345678</code>) and open <code>http://192.168.4.1</code> in your browser.</li>
      <li><strong>WAV Format:</strong> Uncompressed 16-bit PCM WAV at 44,100 Hz (Mono or Stereo), up to ~1s (~96 KB mono).</li>
      <li><strong>Turn Rotary Knob:</strong> Browse menu items, scroll WAV files, flip guide pages, or adjust Thresh, Full Vel, and Volume.</li>
      <li><strong>Short Press:</strong> Open a menu screen, select &amp; audition a WAV sound, enter edit mode, or save changes.</li>
      <li><strong>Hold 2s (Back):</strong> Exit edit mode or return to the previous screen / Home.</li>
      <li><strong>Hold 6s (Power Off):</strong> 3-2-1 countdown starts at 3s and enters deep sleep at 6s (<code>BYE</code>).</li>
      <li><strong>Hold 5s (Power On):</strong> Countdown starts at 2s and wakes the module at 5s.</li>
    </ul>
  </div>

  <form method="POST" action="/close">
    <button type="submit" class="btn-close">Done &amp; Turn Off AP</button>
  </form>
</body>
</html>
)rawliteral";

  return html;
}

void registerWebRoutesOnce() {
  if (apServerRegistered) {
    return;
  }
  apServerRegistered = true;

  server.on("/", HTTP_GET, []() {
    server.send(200, "text/html; charset=utf-8", buildWebPageHtml(""));
  });

  server.on("/upload", HTTP_POST, []() {
    scanWavFiles();
    if (batchSuccessCount > 0 && lastUploadedPath.length() > 0) {
      for (size_t i = 0; i < wavFiles.size(); ++i) {
        if (wavFiles[i] == lastUploadedPath) {
          selectWavByIndex(static_cast<int>(i), true);
          break;
        }
      }
    }

    String summary = batchReport.length() > 0 ? batchReport : "No files selected.";
    batchSuccessCount = 0;
    batchReport = "";
    lastUploadedPath = "";

    server.send(200, "text/html; charset=utf-8", buildWebPageHtml(summary));
  }, []() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      currentFileError = false;
      currentFileName = upload.filename;

      String lower = currentFileName;
      lower.toLowerCase();
      if (!lower.endsWith(".wav")) {
        currentFileError = true;
        batchReport += "ERROR (" + currentFileName + "): File extension must be .wav.\n";
        return;
      }

      scanWavFiles();
      String target = sanitizeWavFilename(currentFileName);
      if (wavFiles.size() >= MAX_WAV_FILES && !LittleFS.exists(target.c_str())) {
        currentFileError = true;
        batchReport += "ERROR (" + currentFileName + "): Max file limit (" + String(MAX_WAV_FILES) + ") reached.\n";
        return;
      }

      if (LittleFS.exists("/kick.tmp")) {
        LittleFS.remove("/kick.tmp");
      }
      uploadFile = LittleFS.open("/kick.tmp", "w");
      if (!uploadFile) {
        currentFileError = true;
        batchReport += "ERROR (" + currentFileName + "): Unable to create temp file.\n";
      }
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      if (!currentFileError && uploadFile) {
        if (uploadFile.size() + upload.currentSize > MAX_KICK_BYTES * 2 + 256) {
          currentFileError = true;
          uploadFile.close();
          LittleFS.remove("/kick.tmp");
          batchReport += "ERROR (" + currentFileName + "): File size limit exceeded.\n";
          return;
        }
        uploadFile.write(upload.buf, upload.currentSize);
      }
    } else if (upload.status == UPLOAD_FILE_END) {
      if (uploadFile) {
        uploadFile.close();
      }
      if (currentFileError) {
        LittleFS.remove("/kick.tmp");
        return;
      }

      String target = sanitizeWavFilename(currentFileName);
      String err;
      if (!validateAndLoadWav("/kick.tmp", err, target.c_str())) {
        LittleFS.remove("/kick.tmp");
        batchReport += "ERROR (" + currentFileName + "): " + err + "\n";
        return;
      }

      if (LittleFS.exists(target.c_str())) {
        LittleFS.remove(target.c_str());
      }
      LittleFS.rename("/kick.tmp", target.c_str());
      lastUploadedPath = target;
      batchSuccessCount++;
      batchReport += "OK: " + formatDisplayWavName(target) + " uploaded.\n";

      if (!markApSetupCompleted()) {
        Serial.println("Warning: Could not write /ap_done.flag");
      }
    }
  });

  server.on("/delete", HTTP_POST, []() {
    String path = server.arg("file");
    String notice = "";
    if (path.startsWith("/") && path.endsWith(".wav") && LittleFS.exists(path.c_str())) {
      bool wasActive = (loadActiveWavPreference() == path);
      LittleFS.remove(path.c_str());
      if (wasActive) {
        clearActiveWavPreference();
      }
      scanWavFiles();
      if (wavFiles.empty()) {
        noInterrupts();
        activeSampleCount = 0;
        playCursor = 0;
        isPlaying = false;
        interrupts();
        activeWavIndex = -1;
        activeWavLabel = "NONE";
      } else if (activeWavIndex < 0) {
        selectWavByIndex(0, true);
      }
      notice = "Deleted: " + formatDisplayWavName(path);
    } else {
      notice = "File not found.";
    }
    server.send(200, "text/html; charset=utf-8", buildWebPageHtml(notice));
  });

  server.on("/close", HTTP_POST, []() {
    server.send(200, "text/html; charset=utf-8",
                "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"utf-8\">"
                "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">"
                "<title>WGS KM-1</title></head>"
                "<body style=\"font-family:-apple-system,sans-serif;background:#0e1014;color:#eef2f7;padding:28px;max-width:480px;margin:0 auto;\">"
                "<h2 style=\"margin-top:0;color:#38bdf8;\">Closing AP...</h2>"
                "<p style=\"color:#939cab;line-height:1.5;\">KM-1 is returning to performance mode.</p></body></html>");
    apShutdownPending = true;
    apShutdownAtMs = millis() + AP_SHUTDOWN_DELAY;
  });
}

void startSetupApMode() {
  apShutdownPending = false;
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(100);

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  delay(50);

  bool ok = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
  delay(100);
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
  WiFi.setTxPower(WIFI_POWER_11dBm);

  IPAddress ip = WiFi.softAPIP();
  apEnabledAtBoot = ok && (ip != IPAddress(0, 0, 0, 0));

  if (apEnabledAtBoot) {
    registerWebRoutesOnce();
    server.begin();
  }

  Serial.printf("AP: %s | SSID: %s | IP: %s\n",
                apEnabledAtBoot ? "YES" : "NO",
                AP_SSID,
                ip.toString().c_str());
}

void stopSetupApMode() {
  apShutdownPending = false;
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(50);
  apEnabledAtBoot = false;
  Serial.println("AP disabled, piezo trigger active.");
}

void setupPiezoADC() {
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_PIEZO_ADC, ADC_11db);

  long sum = 0;
  constexpr int samples = 32;
  for (int i = 0; i < samples; ++i) {
    sum += analogRead(PIN_PIEZO_ADC);
    delay(2);
  }
  piezoBaseline = static_cast<int>(sum / samples);
  Serial.printf("Piezo ADC baseline: %d | Thresh: +%d | Full Vel: +%d\n",
                piezoBaseline, piezoThreshold, piezoMaxDelta);
}

void setupI2S() {
  i2s_config_t i2s_config = {};
  i2s_config.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_TX);
  i2s_config.sample_rate = SAMPLE_RATE;
  i2s_config.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  i2s_config.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  i2s_config.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2s_config.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  i2s_config.dma_buf_count = DMA_BUF_COUNT;
  i2s_config.dma_buf_len = DMA_BUF_LEN;
  i2s_config.use_apll = I2S_USE_APLL;
  i2s_config.tx_desc_auto_clear = true;

  i2s_pin_config_t pin_config = {};
  pin_config.bck_io_num = PIN_I2S_BCK;
  pin_config.ws_io_num = PIN_I2S_LCK;
  pin_config.data_out_num = PIN_I2S_DIN;
  pin_config.data_in_num = I2S_PIN_NO_CHANGE;

  i2s_driver_install(I2S_NUM_0, &i2s_config, 0, nullptr);
  i2s_set_pin(I2S_NUM_0, &pin_config);
  i2s_zero_dma_buffer(I2S_NUM_0);
}

void showBootSplash() {
  oled.setPowerSave(0);
  oled.clearBuffer();

  // Brand mark: line - WGS - line
  oled.setFont(u8g2_font_helvB24_tr);
  const char* brand = "WGS";
  int brandW = oled.getStrWidth(brand);
  const int lineLen = 16;
  const int gap = 6;
  int totalW = lineLen + gap + brandW + gap + lineLen;
  int startX = (128 - totalW) / 2;
  if (startX < 0) startX = 0;

  int lineY = 23;
  oled.drawHLine(startX, lineY, lineLen);
  oled.drawHLine(startX, lineY + 1, lineLen);
  oled.drawStr(startX + lineLen + gap, 34, brand);
  int rightLineX = startX + lineLen + gap + brandW + gap;
  oled.drawHLine(rightLineX, lineY, lineLen);
  oled.drawHLine(rightLineX, lineY + 1, lineLen);

  // Model label: KM-1
  oled.setFont(u8g2_font_helvB14_tr);
  const char* model = "KM-1";
  int modelW = oled.getStrWidth(model);
  int modelX = (128 - modelW) / 2;
  if (modelX < 0) modelX = 0;
  oled.drawStr(modelX, 57, model);

  oled.sendBuffer();
}

void setupEncoderAndDisplay() {
  pinMode(PIN_ENC_CLK, INPUT_PULLUP);
  pinMode(PIN_ENC_DT, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  lastClkState = digitalRead(PIN_ENC_CLK);

  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  oled.begin();
  oled.setPowerSave(0);
  showBootSplash();
}

void stepEncoderValue(int dir) {
  switch (currentScreen) {
    case SCREEN_HOME:
      break;

    case SCREEN_MENU: {
      menuCursor = (menuCursor + dir + MENU_ITEM_COUNT) % MENU_ITEM_COUNT;
      break;
    }

    case SCREEN_SELECT_WAV: {
      if (!wavFiles.empty()) {
        int n = static_cast<int>(wavFiles.size());
        browseWavIndex = (browseWavIndex + dir + n) % n;
      }
      break;
    }

    case SCREEN_SENSITIVITY: {
      if (sensEditMode == SENS_PICK_PARAM) {
        sensParamCursor = (sensParamCursor + dir + 2) % 2;
      } else if (sensEditMode == SENS_EDIT_THRESHOLD) {
        editThresholdVal += dir * STEP_PIEZO_THRESHOLD;
        if (editThresholdVal < MIN_PIEZO_THRESHOLD) editThresholdVal = MIN_PIEZO_THRESHOLD;
        if (editThresholdVal > MAX_PIEZO_THRESHOLD) editThresholdVal = MAX_PIEZO_THRESHOLD;
      } else if (sensEditMode == SENS_EDIT_MAX_DELTA) {
        editMaxDeltaVal += dir * STEP_PIEZO_MAX_DELTA;
        if (editMaxDeltaVal < MIN_PIEZO_MAX_DELTA) editMaxDeltaVal = MIN_PIEZO_MAX_DELTA;
        if (editMaxDeltaVal > MAX_PIEZO_MAX_DELTA) editMaxDeltaVal = MAX_PIEZO_MAX_DELTA;
      }
      break;
    }

    case SCREEN_VOLUME: {
      editVolumePct += dir * 5;
      if (editVolumePct < 10) editVolumePct = 10;
      if (editVolumePct > 100) editVolumePct = 100;
      break;
    }

    case SCREEN_INSTRUCTIONS: {
      instructionPage = (instructionPage + dir + INSTRUCTION_PAGE_COUNT) % INSTRUCTION_PAGE_COUNT;
      break;
    }
  }
}

void handleShortPress() {
  switch (currentScreen) {
    case SCREEN_HOME:
      currentScreen = SCREEN_MENU;
      menuCursor = 0;
      break;

    case SCREEN_MENU:
      if (menuCursor == 0) {
        scanWavFiles();
        if (!wavFiles.empty()) {
          browseWavIndex = (activeWavIndex >= 0) ? activeWavIndex : 0;
          currentScreen = SCREEN_SELECT_WAV;
        }
      } else if (menuCursor == 1) {
        editThresholdVal = piezoThreshold;
        editMaxDeltaVal = piezoMaxDelta;
        sensParamCursor = 0;
        sensEditMode = SENS_PICK_PARAM;
        currentScreen = SCREEN_SENSITIVITY;
      } else if (menuCursor == 2) {
        editVolumePct = static_cast<int>(lroundf(outputGain * 100.0f));
        currentScreen = SCREEN_VOLUME;
      } else if (menuCursor == 3) {
        if (isApActive()) {
          stopSetupApMode();
        } else {
          startSetupApMode();
          currentScreen = SCREEN_HOME;
        }
      } else if (menuCursor == 4) {
        instructionPage = 0;
        currentScreen = SCREEN_INSTRUCTIONS;
      }
      break;

    case SCREEN_SELECT_WAV:
      if (!wavFiles.empty()) {
        if (selectWavByIndex(browseWavIndex, true)) {
          triggerKickPlayback(0.65f);
          currentScreen = SCREEN_HOME;
        }
      }
      break;

    case SCREEN_SENSITIVITY:
      if (sensEditMode == SENS_PICK_PARAM) {
        sensEditMode = (sensParamCursor == 0) ? SENS_EDIT_THRESHOLD : SENS_EDIT_MAX_DELTA;
      } else {
        piezoThreshold = editThresholdVal;
        piezoMaxDelta = editMaxDeltaVal;
        if (piezoMaxDelta < piezoThreshold + 200) {
          piezoMaxDelta = std::min(MAX_PIEZO_MAX_DELTA, piezoThreshold + 200);
          editMaxDeltaVal = piezoMaxDelta;
        }
        saveSettings();
        sensEditMode = SENS_PICK_PARAM;
      }
      break;

    case SCREEN_VOLUME:
      outputGain = static_cast<float>(editVolumePct) / 100.0f;
      saveSettings();
      triggerKickPlayback(0.65f);
      currentScreen = SCREEN_MENU;
      break;

    case SCREEN_INSTRUCTIONS:
      instructionPage = (instructionPage + 1) % INSTRUCTION_PAGE_COUNT;
      break;
  }
}

void handleBackHold() {
  if (currentScreen == SCREEN_SENSITIVITY && sensEditMode != SENS_PICK_PARAM) {
    editThresholdVal = piezoThreshold;
    editMaxDeltaVal = piezoMaxDelta;
    sensEditMode = SENS_PICK_PARAM;
  } else if (currentScreen == SCREEN_SELECT_WAV ||
             currentScreen == SCREEN_SENSITIVITY ||
             currentScreen == SCREEN_VOLUME ||
             currentScreen == SCREEN_INSTRUCTIONS) {
    currentScreen = SCREEN_MENU;
  } else if (currentScreen == SCREEN_MENU) {
    currentScreen = SCREEN_HOME;
  }
}

void handleRotaryEncoder() {
  uint32_t now = millis();
  uint8_t clkState = digitalRead(PIN_ENC_CLK);
  if (clkState != lastClkState && (now - lastEncoderStepMs) >= 4) {
    if (clkState == LOW) {
      int dir = (digitalRead(PIN_ENC_DT) != clkState) ? 1 : -1;
      stepEncoderValue(dir);
      lastEncoderStepMs = now;
    }
    lastClkState = clkState;
  }

  bool rawSwLow = (digitalRead(PIN_ENC_SW) == LOW);
  if (rawSwLow && !swPressed) {
    swPressed = true;
    swPressStartMs = now;
    backHoldHandled = false;
    powerOffHandled = false;
  } else if (rawSwLow && swPressed && !powerOffHandled) {
    uint32_t held = now - swPressStartMs;
    if (!backHoldHandled && held >= BACK_HOLD_MS) {
      backHoldHandled = true;
      handleBackHold();
    }
    if (held >= POWEROFF_HOLD_MS) {
      powerOffHandled = true;
      enterDeepSleepNow(true);
    }
  } else if (!rawSwLow && swPressed) {
    uint32_t held = now - swPressStartMs;
    swPressed = false;
    if (!backHoldHandled && !powerOffHandled && held >= 25) {
      handleShortPress();
    }
  }
}

void drawApInfoHomeScreen() {
  oled.setFont(u8g2_font_6x10_tr);
  drawCenteredLine(11, "Connect Wi-Fi & open");
  String ipLine = String(AP_IP_STR) + " for WAV";
  drawCenteredLine(22, ipLine.c_str());
  String ssidLine = String("Wi-Fi: ") + AP_SSID;
  String passLine = String("Pass:  ") + AP_PASS;
  drawCenteredLine(41, ssidLine.c_str());
  drawCenteredLine(55, passLine.c_str());
}

void drawInstructionsScreen() {
  oled.setFont(u8g2_font_6x12_tr);
  char header[32];
  snprintf(header, sizeof(header), "GUIDE %d/%d (2s:Back)",
           instructionPage + 1, INSTRUCTION_PAGE_COUNT);
  oled.drawStr(0, 11, header);
  oled.drawHLine(0, 14, 128);

  if (instructionPage == 0) {
    oled.drawStr(0, 28, "TURN KNOB:");
    oled.drawStr(0, 40, "Browse & adjust vals");
    oled.drawStr(0, 56, "PRESS: Select / Save");
  } else if (instructionPage == 1) {
    oled.drawStr(0, 28, "HOLD 2s (BACK):");
    oled.drawStr(0, 40, "Return to prev screen");
    oled.drawStr(0, 56, "or exit edit mode");
  } else if (instructionPage == 2) {
    oled.drawStr(0, 28, "HOLD 6s (POWER OFF):");
    oled.drawStr(0, 40, "3-2-1 count at 3s");
    oled.drawStr(0, 56, "Sleeps at 6s -> BYE");
  } else {
    oled.drawStr(0, 28, "HOLD 5s (POWER ON):");
    oled.drawStr(0, 40, "Count starts at 2s");
    oled.drawStr(0, 56, "Turn:Page 2s:Menu");
  }
}

void updateDisplay() {
  oled.setPowerSave(0);
  oled.clearBuffer();

  if (swPressed && !powerOffHandled) {
    uint32_t held = static_cast<uint32_t>(millis() - swPressStartMs);
    if (held >= POWER_PROMPT_MS) {
      drawCountdownScreen("Shutting down", computeShutdownCountdownValue(held));
      return;
    }
  }

  if (currentScreen == SCREEN_HOME) {
    bool apOn = isApActive();
    if (apOn) {
      drawApInfoHomeScreen();
    } else if (wavFiles.empty() && !USE_SYNTH_KICK) {
      oled.setFont(u8g2_font_6x10_tr);
      drawCenteredLine(14, "Connect Wi-Fi & open");
      String ipLine = String(AP_IP_STR) + " to upload WAV";
      drawCenteredLine(26, ipLine.c_str());
      drawCenteredLine(47, "Enable AP in menu");
    } else {
      oled.setFont(u8g2_font_helvB14_tr);
      String title = formatDisplayWavName(activeWavLabel);
      drawCenteredLine(35, title.c_str());

      oled.setFont(u8g2_font_6x12_tr);
      char sub[24];
      snprintf(sub, sizeof(sub), "Volume:%d%%",
               static_cast<int>(lroundf(outputGain * 100.0f)));
      drawCenteredLine(60, sub);
    }
  } else if (currentScreen == SCREEN_MENU) {
    oled.setFont(u8g2_font_6x10_tr);
    oled.drawStr(0, 9, "MENU (2s: Back)");

    const char* labels[MENU_ITEM_COUNT] = {
      "Select Sound",
      "Sensitivity",
      "Volume",
      isApActive() ? "Disable AP" : "Enable AP",
      "Instructions"
    };

    int startIdx = 0;
    if (menuCursor >= 4) {
      startIdx = menuCursor - 3;
    }
    for (int rowIdx = 0; rowIdx < 4; ++rowIdx) {
      int itemIdx = startIdx + rowIdx;
      if (itemIdx >= MENU_ITEM_COUNT) break;
      int y = 21 + rowIdx * 13;
      char row[28];
      snprintf(row, sizeof(row), "%s %s", (itemIdx == menuCursor) ? ">" : " ", labels[itemIdx]);
      oled.drawStr(0, y, row);
    }
  } else if (currentScreen == SCREEN_SELECT_WAV) {
    oled.setFont(u8g2_font_6x12_tr);
    oled.drawStr(0, 12, "SELECT SOUND (2s:Back)");

    if (wavFiles.empty()) {
      oled.drawStr(0, 34, "No WAV files");
    } else {
      String fname = formatDisplayWavName(wavFiles[browseWavIndex]);
      char idxBuf[28];
      snprintf(idxBuf, sizeof(idxBuf), "[%d/%d] %s",
               browseWavIndex + 1, static_cast<int>(wavFiles.size()), fname.c_str());
      oled.drawStr(0, 32, idxBuf);
      oled.drawStr(0, 52, (browseWavIndex == activeWavIndex) ? "Status: Active" : "Press: Select & Play");
    }
  } else if (currentScreen == SCREEN_SENSITIVITY) {
    oled.setFont(u8g2_font_6x12_tr);

    char line1[32];
    char line2[32];
    const char* p1 = (sensParamCursor == 0) ? ">" : " ";
    const char* p2 = (sensParamCursor == 1) ? ">" : " ";

    if (sensEditMode == SENS_EDIT_THRESHOLD) {
      snprintf(line1, sizeof(line1), "> Thresh: [%d]", editThresholdVal);
    } else {
      snprintf(line1, sizeof(line1), "%s Thresh: %d", p1, editThresholdVal);
    }

    if (sensEditMode == SENS_EDIT_MAX_DELTA) {
      snprintf(line2, sizeof(line2), "> Full Vel: [%d]", editMaxDeltaVal);
    } else {
      snprintf(line2, sizeof(line2), "%s Full Vel: %d", p2, editMaxDeltaVal);
    }

    oled.drawStr(0, 11, line1);
    oled.drawStr(0, 24, line2);

    char peakTxt[24];
    snprintf(peakTxt, sizeof(peakTxt), "P:%d", lastPeakDelta);
    oled.drawStr(0, 40, peakTxt);

    constexpr int barX = 40;
    constexpr int barY = 32;
    constexpr int barW = 86;
    constexpr int barH = 9;
    oled.drawFrame(barX, barY, barW, barH);

    int clampedPeak = std::max(0, std::min(MAX_PIEZO_MAX_DELTA, lastPeakDelta));
    int fillW = (clampedPeak * (barW - 2)) / MAX_PIEZO_MAX_DELTA;
    if (fillW > 0) {
      oled.drawBox(barX + 1, barY + 1, fillW, barH - 2);
    }

    int thrX = barX + 1 + (std::min(MAX_PIEZO_MAX_DELTA, editThresholdVal) * (barW - 3)) / MAX_PIEZO_MAX_DELTA;
    int maxX = barX + 1 + (std::min(MAX_PIEZO_MAX_DELTA, editMaxDeltaVal) * (barW - 3)) / MAX_PIEZO_MAX_DELTA;
    oled.drawVLine(thrX, barY - 2, barH + 4);
    oled.drawVLine(maxX, barY - 2, barH + 4);

    if (sensEditMode == SENS_PICK_PARAM) {
      oled.drawStr(0, 59, "Press:Edit 2s:Back");
    } else {
      oled.drawStr(0, 59, "Turn:Adj Press:Save");
    }
  } else if (currentScreen == SCREEN_VOLUME) {
    oled.setFont(u8g2_font_6x12_tr);
    oled.drawStr(0, 12, "VOLUME (2s: Back)");

    char valBuf[24];
    snprintf(valBuf, sizeof(valBuf), "Level: %d%%", editVolumePct);
    oled.setFont(u8g2_font_helvB14_tr);
    oled.drawStr(8, 38, valBuf);

    oled.setFont(u8g2_font_6x12_tr);
    oled.drawStr(0, 58, "Turn=Adj | Press=Save");
  } else if (currentScreen == SCREEN_INSTRUCTIONS) {
    drawInstructionsScreen();
  }

  oled.sendBuffer();
}

void audioTask(void* pvParameters) {
  static int16_t outFrame[FRAME_SAMPLES * 2];
  const TickType_t writeTimeout = pdMS_TO_TICKS(20);

  for (;;) {
    size_t count = activeSampleCount;
    size_t cursor = playCursor;
    bool playing = isPlaying;
    const int16_t* buf = kickSamples;
    float totalGain = outputGain * currentVelocityGain;

    for (size_t i = 0; i < FRAME_SAMPLES; ++i) {
      int32_t s = 0;
      if (playing && buf != nullptr && cursor < count) {
        s = static_cast<int32_t>(static_cast<float>(buf[cursor++]) * totalGain);
        if (s > 32767) s = 32767;
        else if (s < -32768) s = -32768;

        if (cursor >= count) {
          playing = false;
        }
      }
      int16_t outS = static_cast<int16_t>(s);
      outFrame[i * 2]     = outS; // UDA1334A LOUT (mono line-out)
      outFrame[i * 2 + 1] = outS; // UDA1334A ROUT (unconnected on schematic)
    }

    playCursor = cursor;
    isPlaying = playing;

    size_t offset = 0;
    const uint8_t* ptr = reinterpret_cast<const uint8_t*>(outFrame);
    const size_t totalBytes = sizeof(outFrame);

    while (offset < totalBytes) {
      size_t bytesWritten = 0;
      esp_err_t err = i2s_write(I2S_NUM_0, ptr + offset, totalBytes - offset, &bytesWritten, writeTimeout);
      if (err == ESP_OK) {
        offset += bytesWritten;
      } else if (err != ESP_ERR_TIMEOUT) {
        Serial.printf("I2S write error: %d\n", static_cast<int>(err));
        vTaskDelay(pdMS_TO_TICKS(5));
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  esp_sleep_wakeup_cause_t wakeupReason = esp_sleep_get_wakeup_cause();
  if (wakeupReason == ESP_SLEEP_WAKEUP_EXT0) {
    if (!waitForPowerOnHold()) {
      Serial.println("Not held for 5s, returning to deep sleep.");
      enterDeepSleepNow(false);
    }
  }

  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS mount failed");
  }

  loadSettings();
  setupEncoderAndDisplay();
  setupPiezoADC();
  setupI2S();

  scanWavFiles();

  bool loaded = false;
  if (USE_SYNTH_KICK) {
    loaded = loadSynthKickToBuffer();
  }

  if (!loaded && !wavFiles.empty()) {
    String pref = loadActiveWavPreference();
    int startIdx = 0;
    if (pref.length() > 0) {
      for (size_t i = 0; i < wavFiles.size(); ++i) {
        if (wavFiles[i] == pref) {
          startIdx = static_cast<int>(i);
          break;
        }
      }
    }
    loaded = selectWavByIndex(startIdx, false);
  }

  if (!loaded && LittleFS.exists("/kick.wav")) {
    String bootErr;
    loaded = validateAndLoadWav("/kick.wav", bootErr, "/kick.wav");
  }

  xTaskCreatePinnedToCore(audioTask, "AudioTask", 4096, nullptr, 5, nullptr, 1);

  bool hasAnyAudio = !wavFiles.empty() || USE_SYNTH_KICK || loaded;
  if (!hasAnyAudio) {
    startSetupApMode();
  } else {
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    apEnabledAtBoot = false;
    Serial.println("Audio available, AP started off.");
  }

  uint32_t splashStart = millis();
  while (static_cast<uint32_t>(millis() - splashStart) < SPLASH_DURATION_MS) {
    if (isApActive()) {
      server.handleClient();
    }
    delay(10);
  }

  currentScreen = SCREEN_HOME;
  updateDisplay();
}

void loop() {
  if (apShutdownPending && static_cast<int32_t>(millis() - apShutdownAtMs) >= 0) {
    apShutdownPending = false;
    stopSetupApMode();
  }

  if (isApActive()) {
    server.handleClient();
  }

  handleRotaryEncoder();

  uint32_t now = millis();
  if (!isApActive() && (now - lastTriggerMs >= RETRIGGER_LOCKOUT_MS)) {
    int rawVal = analogRead(PIN_PIEZO_ADC);
    int delta = abs(rawVal - piezoBaseline);
    if (delta >= piezoThreshold) {
      int peakDelta = capturePeakDelta(delta);
      float velGain = computeVelocityGain(peakDelta);
      lastTriggerMs = millis();
      lastPeakDelta = peakDelta;
      lastVelGain = velGain;
      triggerKickPlayback(velGain);
      hitCount++;
      Serial.printf("PIEZO HIT #%lu | peakDelta=%d | velGain=%.2f\n",
                    static_cast<unsigned long>(hitCount), peakDelta, velGain);
    }
  }

  if ((now - lastDisplayMs) >= 80) {
    lastDisplayMs = now;
    updateDisplay();
  }
}
```[cite: 6]
