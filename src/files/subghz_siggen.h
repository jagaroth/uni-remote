#pragma once

#include <Arduino.h>
#include <SD.h>
#include <SPI.h>
#include <math.h>

#ifndef RF_SIGGEN_DIR
#define RF_SIGGEN_DIR          "/remotes/siggen_rf"
#endif
#ifndef RF_SUBGHZ_ROOT_DIR
#define RF_SUBGHZ_ROOT_DIR     "/remotes/subghz"
#endif

#ifndef ENCODER_KEY
#define ENCODER_KEY 0
#endif
#ifndef TOP_BUTTON
#define TOP_BUTTON 6
#endif
#ifndef SDCARD_CS
#define SDCARD_CS 13
#endif
#ifndef SDCARD_MISO
#define SDCARD_MISO 10
#endif
#ifndef SDCARD_MOSI
#define SDCARD_MOSI 9
#endif
#ifndef SDCARD_SCK
#define SDCARD_SCK 11
#endif
#ifndef CC1101_SS_PIN
#define CC1101_SS_PIN 12
#endif
#ifndef CC1101_GDO0_PIN
#define CC1101_GDO0_PIN 3
#endif

class TFT_eSPI;
class RotaryEncoder;

extern String currentScreenTitle;
extern String options[100];
extern int menu_options;
extern TFT_eSPI tft;
extern RotaryEncoder encoder;
extern BruceConfig bruceConfig;

bool backButtonPressed();
void safeClearScreen();
void drawHeaderBar(const String &title, const String &badge);
void drawStatusCard(const String &title, const String &line1, const String &line2, uint16_t accentColor);
void drawCleanLine(int x, int y, int w, int h, uint8_t textSize, uint16_t fg, uint16_t bg, const String &text);
String fitTextToWidth(const String &text, int maxWidth, uint8_t textSize);
int show_menu();
static void setIrReceiveEnabled(bool enable);
static float clampCc1101Freq(float freqMhz);
void RCSwitch_RAW_send(int *ptrtransmittimings);

static bool g_rfSigSdMounted = false;

static inline bool rfSigKeyPressed() {
  return digitalRead(ENCODER_KEY) == LOW;
}

static void rfSigWaitRelease(unsigned long maxWaitMs = 1500) {
  unsigned long start = millis();
  while (rfSigKeyPressed() && (millis() - start < maxWaitMs)) {
    delay(10);
    yield();
  }
  delay(40);
}

static int rfSigReadDelta(int &lastPos) {
  encoder.tick();
  int cur = encoder.getPosition();
  if (cur == lastPos) return 0;
  int delta = (cur > lastPos) ? 1 : -1;
  lastPos = cur;
  return delta;
}

static bool rfSigEnsureSd() {
  setIrReceiveEnabled(false);
  pinMode(CC1101_SS_PIN, OUTPUT);
  digitalWrite(CC1101_SS_PIN, HIGH);
  pinMode(SDCARD_CS, OUTPUT);
  digitalWrite(SDCARD_CS, HIGH);
  delay(5);

  if (!g_rfSigSdMounted) {
    SPI.begin(SDCARD_SCK, SDCARD_MISO, SDCARD_MOSI, SDCARD_CS);
    delay(5);
    if (!SD.begin(SDCARD_CS)) return false;
    g_rfSigSdMounted = true;
    return true;
  }

  File probe = SD.open("/");
  if (probe) {
    probe.close();
    return true;
  }
  if (!SD.begin(SDCARD_CS)) return false;
  return true;
}

static String rfSigSanitize(const String &raw, const String &fallback = "RF_GEN", size_t maxLen = 16) {
  String out = "";
  for (size_t i = 0; i < raw.length() && out.length() < maxLen; i++) {
    char c = raw[i];
    if (isalnum((unsigned char)c) || c == '_') out += (char)toupper((unsigned char)c);
    else if (c == '-' || c == ' ') out += '_';
  }
  return out.length() ? out : fallback;
}

static String rfSigBaseName(const String &path) {
  int slash = path.lastIndexOf('/');
  return (slash >= 0) ? path.substring(slash + 1) : path;
}

static void rfSigEnsureDir(const String &pathIn) {
  if (!SD.exists("/remotes")) SD.mkdir("/remotes");
  String path = pathIn;
  while (path.length() > 1 && path.endsWith("/")) path.remove(path.length() - 1);
  int idx = 0;
  while (idx < (int)path.length()) {
    int slash = path.indexOf('/', idx + 1);
    if (slash < 0) slash = path.length();
    String cur = path.substring(0, slash);
    if (cur.length() > 0 && !SD.exists(cur.c_str())) SD.mkdir(cur.c_str());
    idx = slash;
  }
}

static void rfSigSortAsc(String *arr, int count) {
  for (int i = 0; i < count - 1; i++) {
    int minIdx = i;
    String minKey = rfSigBaseName(arr[minIdx]);
    minKey.toLowerCase();
    for (int j = i + 1; j < count; j++) {
      String k = rfSigBaseName(arr[j]);
      k.toLowerCase();
      if (k < minKey) {
        minIdx = j;
        minKey = k;
      }
    }
    if (minIdx != i) {
      String tmp = arr[i];
      arr[i] = arr[minIdx];
      arr[minIdx] = tmp;
    }
  }
}

static void rfSigCollectFolders(const String &rootDir, String *outDirs, int &outCount, int maxDirs) {
  outCount = 0;
  if (maxDirs <= 0 || rootDir.length() == 0) return;

  static String stack[12];
  static int depth[12];
  int sp = 0;
  stack[sp] = rootDir;
  depth[sp] = 0;
  sp++;

  while (sp > 0 && outCount < maxDirs) {
    sp--;
    String cur = stack[sp];
    int curDepth = depth[sp];
    delay(1);
    yield();

    File dir = SD.open(cur.c_str());
    if (!dir || !dir.isDirectory()) {
      if (dir) dir.close();
      continue;
    }

    int scanned = 0;
    while (outCount < maxDirs && scanned < 128) {
      File entry = dir.openNextFile();
      if (!entry) break;
      scanned++;
      bool isDir = entry.isDirectory();
      char nameBuf[96];
      size_t n = entry.name() ? strlcpy(nameBuf, entry.name(), sizeof(nameBuf)) : 0;
      entry.close();

      if ((scanned & 7) == 0) {
        delay(1);
        yield();
      }
      if (!isDir || n == 0) continue;
      const char *slash = strrchr(nameBuf, '/');
      const char *base = slash ? (slash + 1) : nameBuf;
      if (base[0] == '\0' || strcmp(base, ".") == 0 || strcmp(base, "..") == 0) continue;

      String full = cur + "/" + String(base);
      outDirs[outCount++] = full;
      if (curDepth < 1 && sp < 12) {
        stack[sp] = full;
        depth[sp] = curDepth + 1;
        sp++;
      }
    }
    dir.close();
  }
  rfSigSortAsc(outDirs, outCount);
}

static String rfSigPickFolder(const String &rootDir, const char *const *presets, int presetCount) {
  static String subdirs[32];
  drawStatusCard("RF FOLDER", "Scanning...", rootDir, TFT_YELLOW);
  if (!rfSigEnsureSd()) return "";
  rfSigEnsureDir(rootDir);

  int subCount = 0;
  rfSigCollectFolders(rootDir, subdirs, subCount, 32);

  currentScreenTitle = "RF FOLDER";
  menu_options = 0;
  options[menu_options++] = "Root (" + rfSigBaseName(rootDir) + ")";

  int presetStart = -1, presetEnd = -1;
  if (presets && presetCount > 0) {
    presetStart = menu_options + 1;
    for (int i = 0; i < presetCount && menu_options < 85; i++) {
      options[menu_options++] = String("+ New: ") + presets[i];
    }
    presetEnd = presetStart + presetCount - 1;
  }

  int subStart = menu_options + 1;
  for (int i = 0; i < subCount && menu_options < 96; i++) {
    String rel = subdirs[i].startsWith(rootDir + "/")
                     ? subdirs[i].substring(rootDir.length() + 1)
                     : rfSigBaseName(subdirs[i]);
    options[menu_options++] = "[D] " + rel;
  }
  int subEnd = subStart + subCount - 1;

  options[menu_options++] = "<- Cancel";
  int cancelIdx = menu_options;

  int sel = show_menu();
  if (sel <= 0 || sel == cancelIdx) return "";
  if (sel == 1) return rootDir;
  if (presetStart > 0 && sel >= presetStart && sel <= presetEnd) {
    String folder = rootDir + "/" + rfSigSanitize(presets[sel - presetStart], "GEN", 16);
    rfSigEnsureDir(folder);
    return folder;
  }
  if (subCount > 0 && sel >= subStart && sel <= subEnd) {
    return subdirs[sel - subStart];
  }
  return rootDir;
}

enum class RfPattern : uint8_t {
  BEACON = 0,
  OOK_BURST,
  ALT_TONE,
  SWEEP_PULSE,
  PRBS_NOISE,
  COUNT
};

enum class RfWave : uint8_t {
  SINE = 0,
  NOISE,
  SAW_DOWN,
  SAW_UP,
  TRI,
  RECT,
  SQR,
  COUNT
};

enum class RfSigParam : uint8_t {
  TX_BURST = 0,
  FREQ_MHZ,
  PATTERN,
  WAVE,
  PULSE_US,
  REPEATS,
  RENDER_SUB,
  SAVE_PRESET,
  LOAD_PRESET,
  COUNT
};

struct RfSigState {
  String name = "RF_GEN_1";
  float freqMhz = 433.92f;
  RfPattern pattern = RfPattern::BEACON;
  RfWave wave = RfWave::SQR;
  uint16_t pulseUs = 500;
  uint8_t repeats = 4;
  uint32_t rng = 0x5A17C39Du;
};

static const char *rfPatternLabel(RfPattern p) {
  switch (p) {
    case RfPattern::BEACON:      return "BEACON";
    case RfPattern::OOK_BURST:   return "OOK_BURST";
    case RfPattern::ALT_TONE:    return "ALT_TONE";
    case RfPattern::SWEEP_PULSE: return "SWEEP";
    case RfPattern::PRBS_NOISE:  return "PRBS";
    default:                     return "BEACON";
  }
}

static const char *rfWaveLabel(RfWave w) {
  switch (w) {
    case RfWave::SINE:     return "SINE";
    case RfWave::NOISE:    return "NOISE";
    case RfWave::SAW_DOWN: return "SAW-";
    case RfWave::SAW_UP:   return "SAW+";
    case RfWave::TRI:      return "TRI";
    case RfWave::RECT:     return "RECT";
    case RfWave::SQR:      return "SQR";
    default:               return "SQR";
  }
}

static uint32_t rfSigNextRng(RfSigState &s) {
  uint32_t x = s.rng;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  s.rng = x;
  return x;
}

// Evaluates normalized [0.0..1.0] duty/envelope shaping for step index i of total steps
static float rfSigEvalWaveShape(RfSigState &s, int stepIdx, int totalSteps) {
  float p = (totalSteps > 1) ? ((float)stepIdx / (float)(totalSteps - 1)) : 0.0f;
  switch (s.wave) {
    case RfWave::SINE:
      return 0.5f * (sinf(p * 2.0f * (float)M_PI) + 1.0f);
    case RfWave::NOISE:
      return (float)(rfSigNextRng(s) & 0xFF) / 255.0f;
    case RfWave::SAW_DOWN:
      return 1.0f - p;
    case RfWave::SAW_UP:
      return p;
    case RfWave::TRI:
      return 1.0f - fabsf(2.0f * p - 1.0f);
    case RfWave::RECT:
      return (p < 0.25f) ? 1.0f : 0.0f;
    case RfWave::SQR:
    default:
      return (p < 0.50f) ? 1.0f : 0.0f;
  }
}

static int rfSigBuildRawTimings(RfSigState &s, int *outTimings, int maxEntries) {
  if (!outTimings || maxEntries < 4) return 0;
  int n = 0;
  uint16_t baseUs = constrain(s.pulseUs, 120, 4000);
  int reps = constrain((int)s.repeats, 1, 16);

  for (int r = 0; r < reps && n + 4 < maxEntries; r++) {
    float shape = rfSigEvalWaveShape(s, r, reps);
    uint16_t shapedHighUs = (uint16_t)constrain((int)(baseUs * (0.4f + 1.2f * shape)), 80, 6000);
    uint16_t shapedLowUs  = (uint16_t)constrain((int)(baseUs * (1.6f - 1.2f * shape)), 80, 6000);

    switch (s.pattern) {
      case RfPattern::BEACON:
        outTimings[n++] = shapedHighUs * 2;
        outTimings[n++] = -shapedLowUs;
        outTimings[n++] = shapedHighUs;
        outTimings[n++] = -(baseUs * 4);
        break;
      case RfPattern::OOK_BURST:
        for (int b = 0; b < 4 && n + 2 < maxEntries; b++) {
          float bShape = rfSigEvalWaveShape(s, b, 4);
          uint16_t bHigh = (uint16_t)constrain((int)(baseUs * (0.4f + 1.2f * bShape)), 80, 6000);
          uint16_t bLow  = (uint16_t)constrain((int)(baseUs * (1.6f - 1.2f * bShape)), 80, 6000);
          outTimings[n++] = bHigh;
          outTimings[n++] = -bLow;
        }
        outTimings[n++] = -(baseUs * 6);
        break;
      case RfPattern::ALT_TONE:
        outTimings[n++] = (r % 2 == 0) ? shapedHighUs : (shapedHighUs * 2);
        outTimings[n++] = -shapedLowUs;
        outTimings[n++] = (r % 2 == 0) ? (shapedHighUs * 2) : shapedHighUs;
        outTimings[n++] = -(baseUs * 3);
        break;
      case RfPattern::SWEEP_PULSE: {
        uint16_t w = (uint16_t)(shapedHighUs + (r * 140));
        outTimings[n++] = w;
        outTimings[n++] = -(shapedLowUs * 2);
        break;
      }
      case RfPattern::PRBS_NOISE: {
        uint32_t rnd = rfSigNextRng(s);
        outTimings[n++] = (int)(shapedHighUs + (rnd % (baseUs * 2)));
        outTimings[n++] = -(int)(shapedLowUs + ((rnd >> 8) % (baseUs * 2)));
        break;
      }
      default:
        break;
    }
  }
  outTimings[n] = 0;
  return n;
}

static bool rfSigTransmit(RfSigState &s) {
  static int timings[220];
  int count = rfSigBuildRawTimings(s, timings, 219);
  if (count <= 0) return false;

  float freq = clampCc1101Freq(s.freqMhz);
  s.freqMhz = freq;

  setIrReceiveEnabled(false);
  digitalWrite(SDCARD_CS, HIGH);

  if (!initRfModule("", freq)) {
    drawStatusCard("RF SIG GEN", "RF Init Fail", String(freq, 2) + " MHz", TFT_YELLOW);
    delay(1100);
    return false;
  }

  if (bruceConfig.rfModule == CC1101_SPI_MODULE) {
    ELECHOUSE_cc1101.setModulation(2);
    ELECHOUSE_cc1101.setRxBW(270.83f);
    ELECHOUSE_cc1101.setDRate(10.0f);
    pinMode(CC1101_GDO0_PIN, OUTPUT);
    ELECHOUSE_cc1101.setPA(12);
    ELECHOUSE_cc1101.SetTx();
  }

  RCSwitch_RAW_send(timings);
  deinitRfModule();

  pinMode(CC1101_SS_PIN, OUTPUT);
  digitalWrite(CC1101_SS_PIN, HIGH);
  SPI.end();
  delay(5);
  SPI.begin(SDCARD_SCK, SDCARD_MISO, SDCARD_MOSI, SDCARD_CS);
  return true;
}

static bool rfSigRenderSubFile(RfSigState &s, const String &targetDir, String &outPath) {
  drawStatusCard("STEP 1/3", "SD Mount Check", targetDir, TFT_YELLOW);
  if (!rfSigEnsureSd()) return false;
  rfSigEnsureDir(targetDir);

  outPath = "";
  for (int i = 1; i <= 999; i++) {
    char buf[24];
    snprintf(buf, sizeof(buf), "RFGEN_%03d.sub", i);
    String cand = targetDir + "/" + String(buf);
    if (!SD.exists(cand.c_str())) {
      outPath = cand;
      break;
    }
  }
  if (outPath.length() == 0) outPath = targetDir + "/RFGEN_999.sub";

  static int timings[220];
  int count = rfSigBuildRawTimings(s, timings, 219);
  if (count <= 0) return false;

  drawStatusCard("STEP 2/3", "Writing .sub", outPath, TFT_YELLOW);
  File f = SD.open(outPath.c_str(), FILE_WRITE);
  if (!f) return false;

  uint32_t freqHz = (uint32_t)(clampCc1101Freq(s.freqMhz) * 1000000.0f + 0.5f);
  f.println("Filetype: SubGhz RAW File");
  f.println("Version: 1");
  f.println("Frequency: " + String(freqHz));
  f.println("Preset: FuriHalSubGhzPresetOok650Async");
  f.println("Protocol: RAW");
  f.print("RAW_Data:");
  for (int i = 0; i < count; i++) {
    f.print(" ");
    f.print(timings[i]);
    if ((i & 15) == 15) yield();
  }
  f.println();
  f.close();
  digitalWrite(SDCARD_CS, HIGH);

  drawStatusCard("STEP 3/3", "Saved .sub", outPath, COLOR_TEXT_ACCENT);
  delay(900);
  return true;
}

static bool rfSigSavePresetToDir(const RfSigState &s, const String &targetDir, String &outPath) {
  if (!rfSigEnsureSd()) return false;
  rfSigEnsureDir(targetDir);
  outPath = targetDir + "/" + rfSigSanitize(s.name, "RF_GEN_1", 16) + ".txt";
  if (SD.exists(outPath.c_str())) SD.remove(outPath.c_str());
  File f = SD.open(outPath.c_str(), FILE_WRITE);
  if (!f) return false;
  f.println("name: " + rfSigSanitize(s.name, "RF_GEN_1", 16));
  f.println("freq_mhz: " + String(s.freqMhz, 2));
  f.println("pattern: " + String((int)s.pattern));
  f.println("wave: " + String((int)s.wave));
  f.println("pulse_us: " + String(s.pulseUs));
  f.println("repeats: " + String(s.repeats));
  f.close();
  digitalWrite(SDCARD_CS, HIGH);
  return true;
}

static bool rfSigParsePresetFile(const String &path, RfSigState &s) {
  File f = SD.open(path.c_str(), FILE_READ);
  if (!f) return false;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    int colon = line.indexOf(':');
    if (colon < 0) continue;
    String k = line.substring(0, colon);
    String v = line.substring(colon + 1);
    k.trim();
    v.trim();
    if (k == "name") s.name = v;
    else if (k == "freq_mhz") s.freqMhz = clampCc1101Freq(v.toFloat());
    else if (k == "pattern") s.pattern = (RfPattern)constrain(v.toInt(), 0, (int)RfPattern::COUNT - 1);
    else if (k == "wave") s.wave = (RfWave)constrain(v.toInt(), 0, (int)RfWave::COUNT - 1);
    else if (k == "pulse_us") s.pulseUs = (uint16_t)constrain(v.toInt(), 120, 4000);
    else if (k == "repeats") s.repeats = (uint8_t)constrain(v.toInt(), 1, 16);
  }
  f.close();
  digitalWrite(SDCARD_CS, HIGH);
  return true;
}

static bool rfSigLoadPresetBrowsed(RfSigState &s, String &startDir) {
  static String subdirs[32];
  static String presetFiles[48];
  const String rootDir = String(RF_SIGGEN_DIR);
  String curDir = startDir.startsWith(rootDir) ? startDir : rootDir;

  while (true) {
    if (!rfSigEnsureSd()) return false;
    rfSigEnsureDir(curDir);

    int subCount = 0;
    int fileCount = 0;
    File dir = SD.open(curDir.c_str());
    if (dir && dir.isDirectory()) {
      File entry = dir.openNextFile();
      while (entry) {
        String base = rfSigBaseName(String(entry.name()));
        bool isDir = entry.isDirectory();
        entry.close();
        if (base.length() == 0 || base == "." || base == "..") {
          entry = dir.openNextFile();
          continue;
        }
        String full = curDir + "/" + base;
        if (isDir && subCount < 32) {
          subdirs[subCount++] = full;
        } else if (!isDir && fileCount < 48) {
          String lower = base;
          lower.toLowerCase();
          if (lower.endsWith(".txt")) presetFiles[fileCount++] = full;
        }
        entry = dir.openNextFile();
      }
      dir.close();
    }

    rfSigSortAsc(subdirs, subCount);
    rfSigSortAsc(presetFiles, fileCount);

    bool atRoot = (curDir == rootDir);
    currentScreenTitle = atRoot ? "LOAD RF PRESET" : rfSigBaseName(curDir);
    menu_options = 0;

    int upIdx = -1;
    if (!atRoot) {
      options[menu_options++] = ".. [Up Folder]";
      upIdx = menu_options;
    }

    int dirStart = menu_options + 1;
    for (int i = 0; i < subCount && menu_options < 94; i++) {
      options[menu_options++] = "[D] " + rfSigBaseName(subdirs[i]);
    }
    int dirEnd = dirStart + subCount - 1;

    int fileStart = menu_options + 1;
    for (int i = 0; i < fileCount && menu_options < 98; i++) {
      options[menu_options++] = rfSigBaseName(presetFiles[i]);
    }
    int fileEnd = fileStart + fileCount - 1;

    options[menu_options++] = "<- Cancel";
    int cancelIdx = menu_options;

    int sel = show_menu();
    if (sel <= 0 || sel == cancelIdx) return false;

    if (!atRoot && sel == upIdx) {
      int slash = curDir.lastIndexOf('/');
      curDir = (slash > (int)rootDir.length()) ? curDir.substring(0, slash) : rootDir;
      continue;
    }
    if (subCount > 0 && sel >= dirStart && sel <= dirEnd) {
      curDir = subdirs[sel - dirStart];
      continue;
    }
    if (fileCount > 0 && sel >= fileStart && sel <= fileEnd) {
      String picked = presetFiles[sel - fileStart];
      if (rfSigParsePresetFile(picked, s)) {
        startDir = curDir;
        return true;
      }
      return false;
    }
  }
}

static void rfSigDrawUi(const RfSigState &s, RfSigParam selected, bool editMode) {
  safeClearScreen();
  char badge[16];
  snprintf(badge, sizeof(badge), "%.2fM", s.freqMhz);
  drawHeaderBar("RF SIG GEN", badge);

  const char *labels[] = {
    "TX Burst", "Freq", "Pattern", "Wave", "Pulse", "Repeats",
    "Render .sub", "Save Preset", "Load Preset"
  };

  int startIdx = max(0, min((int)RfSigParam::COUNT - 5, (int)selected - 2));
  for (int i = 0; i < 5; i++) {
    int idx = startIdx + i;
    RfSigParam p = (RfSigParam)idx;
    String line = String(p == selected ? (editMode ? "* " : "> ") : "  ") + labels[idx];
    if (p == RfSigParam::FREQ_MHZ) line += ": " + String(s.freqMhz, 2);
    else if (p == RfSigParam::PATTERN) line += ": " + String(rfPatternLabel(s.pattern));
    else if (p == RfSigParam::WAVE) line += ": " + String(rfWaveLabel(s.wave));
    else if (p == RfSigParam::PULSE_US) line += ": " + String(s.pulseUs) + "us";
    else if (p == RfSigParam::REPEATS) line += ": " + String(s.repeats) + "x";

    drawCleanLine(8, 24 + (i * 18), tft.width() - 16, 16, 1,
                  (p == selected) ? (editMode ? TFT_YELLOW : COLOR_TEXT_ACCENT) : COLOR_TEXT_MAIN,
                  (p == selected) ? COLOR_CARD_BG : COLOR_BG, line);
  }
}

inline void subghz_siggen_menu() {
  static RfSigState state;
  static String presetDir = String(RF_SIGGEN_DIR);
  RfSigParam selected = RfSigParam::FREQ_MHZ;
  bool editMode = false;
  encoder.tick();
  int lastPos = encoder.getPosition();
  rfSigWaitRelease(400);

  while (true) {
    if (backButtonPressed()) break;
    int delta = rfSigReadDelta(lastPos);

    if (rfSigKeyPressed()) {
      rfSigWaitRelease(600);
      encoder.tick();
      lastPos = encoder.getPosition();

      if (selected == RfSigParam::TX_BURST) {
        drawStatusCard("RF SIG GEN", "Transmitting...", String(state.freqMhz, 2) + " MHz", COLOR_TEXT_ACCENT);
        rfSigTransmit(state);
        delay(250);
      } else if (selected == RfSigParam::RENDER_SUB) {
        static const char *const presets[] = {"BEACON", "TEST", "SWEEP", "LAB"};
        String pickedDir = rfSigPickFolder(RF_SUBGHZ_ROOT_DIR, presets, 4);
        if (pickedDir.length() > 0) {
          String outPath = "";
          if (!rfSigRenderSubFile(state, pickedDir, outPath)) {
            drawStatusCard("RF SAVE FAIL", "SD Write Error", pickedDir, TFT_YELLOW);
            delay(1000);
          }
        }
      } else if (selected == RfSigParam::SAVE_PRESET) {
        static const char *const presets[] = {"BEACON", "TEST", "SWEEP", "LAB"};
        String pickedDir = rfSigPickFolder(RF_SIGGEN_DIR, presets, 4);
        if (pickedDir.length() > 0) {
          presetDir = pickedDir;
          String outPath = "";
          if (rfSigSavePresetToDir(state, pickedDir, outPath)) {
            drawStatusCard("PRESET SAVED", state.name, outPath, COLOR_TEXT_ACCENT);
          } else {
            drawStatusCard("SAVE FAIL", "Check SD card", pickedDir, TFT_YELLOW);
          }
          delay(900);
        }
      } else if (selected == RfSigParam::LOAD_PRESET) {
        if (rfSigLoadPresetBrowsed(state, presetDir)) {
          drawStatusCard("LOADED", state.name, String(state.freqMhz, 2) + " MHz", COLOR_TEXT_ACCENT);
          delay(700);
        }
      } else {
        editMode = !editMode;
      }
    } else if (delta != 0) {
      if (editMode) {
        if (selected == RfSigParam::FREQ_MHZ) {
          state.freqMhz = clampCc1101Freq(state.freqMhz + (delta * 0.05f));
        } else if (selected == RfSigParam::PATTERN) {
          state.pattern = (RfPattern)(((int)state.pattern + delta + (int)RfPattern::COUNT) % (int)RfPattern::COUNT);
        } else if (selected == RfSigParam::WAVE) {
          state.wave = (RfWave)(((int)state.wave + delta + (int)RfWave::COUNT) % (int)RfWave::COUNT);
        } else if (selected == RfSigParam::PULSE_US) {
          state.pulseUs = (uint16_t)constrain((int)state.pulseUs + (delta * 100), 120, 4000);
        } else if (selected == RfSigParam::REPEATS) {
          state.repeats = (uint8_t)constrain((int)state.repeats + delta, 1, 16);
        }
      } else {
        selected = (RfSigParam)(((int)selected + delta + (int)RfSigParam::COUNT) % (int)RfSigParam::COUNT);
      }
    }

    rfSigDrawUi(state, selected, editMode);
    delay(25);
    yield();
  }

  safeClearScreen();
}
