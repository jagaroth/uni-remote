#pragma once

#include <Arduino.h>
#include <SD.h>
#include <SPI.h>
#include <driver/i2s.h>
#include <driver/gpio.h>
#include <esp_random.h>
#include <math.h>

#ifndef AUDIO_I2S_PORT
#define AUDIO_I2S_PORT       I2S_NUM_1
#endif
#ifndef AUDIO_I2S_BCLK
#define AUDIO_I2S_BCLK       46
#endif
#ifndef AUDIO_I2S_LRCK
#define AUDIO_I2S_LRCK       40
#endif
#ifndef AUDIO_I2S_DOUT
#define AUDIO_I2S_DOUT       7
#endif
#ifndef AUDIO_I2S_DIN
#define AUDIO_I2S_DIN        -1
#endif
#ifndef AUDIO_REC_MAX_SEC
#define AUDIO_REC_MAX_SEC    30
#endif

#ifndef AUDIO_WAV_DIR
#define AUDIO_WAV_DIR        "/remotes/wavs"
#endif
#ifndef SONIC_WAV_DIR
#define SONIC_WAV_DIR        "/remotes/sonic"
#endif
#ifndef AUDIO_DTMF_DIR
#define AUDIO_DTMF_DIR       "/remotes/dtmf"
#endif
#ifndef AUDIO_ULTRA_DIR
#define AUDIO_ULTRA_DIR      "/remotes/ultra"
#endif
#ifndef AUDIO_SIGGEN_DIR
#define AUDIO_SIGGEN_DIR     "/remotes/siggen"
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

class TFT_eSPI;
class RotaryEncoder;

extern String currentScreenTitle;
extern String options[100];
extern int menu_options;
extern TFT_eSPI tft;
extern RotaryEncoder encoder;
extern bool g_sonicProbeEnabled;

bool backButtonPressed();
void safeClearScreen();
void drawHeaderBar(const String &title, const String &badge);
void drawStatusCard(const String &title, const String &line1, const String &line2, uint16_t accentColor);
void drawCleanLine(int x, int y, int w, int h, uint8_t textSize, uint16_t fg, uint16_t bg, const String &text);
String fitTextToWidth(const String &text, int maxWidth, uint8_t textSize);
int show_menu();

static bool g_audioI2sReady = false;
static uint32_t g_audioSampleRate = 48000;
static float g_phase1 = 0.0f;
static float g_phase2 = 0.0f;
static bool g_sdMountedOnce = false;

static inline bool isAudioI2sActive() { return g_audioI2sReady; }
static inline bool isEncoderKeyPressed() { return digitalRead(ENCODER_KEY) == LOW; }

static inline size_t i2sWriteSamples(const int16_t *samples, size_t count,
                                      TickType_t timeoutTicks = pdMS_TO_TICKS(100)) {
  if (!g_audioI2sReady || samples == nullptr || count == 0) return 0;
  size_t written = 0;
  esp_err_t err = i2s_write(AUDIO_I2S_PORT, samples, count * sizeof(int16_t), &written, timeoutTicks);
  if (err != ESP_OK) return 0;
  return written / sizeof(int16_t);
}

static int sigReadEncoderDelta(int &lastPos) {
  encoder.tick();
  int curPos = encoder.getPosition();
  if (curPos == lastPos) return 0;
  int delta = (curPos > lastPos) ? 1 : -1;
  lastPos = curPos;
  return delta;
}

static void resetAudioPhases() { g_phase1 = 0.0f; g_phase2 = 0.0f; }

static void waitForEncoderRelease(unsigned long maxWaitMs = 1500) {
  unsigned long start = millis();
  while (isEncoderKeyPressed() && (millis() - start < maxWaitMs)) {
    delay(10); yield();
  }
  delay(50);
}

static void resyncAudioControls() {
  pinMode(TOP_BUTTON, INPUT_PULLUP);
  pinMode(ENCODER_KEY, INPUT_PULLUP);
  encoder.tick();
  unsigned long waitStart = millis();
  while (digitalRead(TOP_BUTTON) == LOW && (millis() - waitStart < 300)) {
    delay(10); encoder.tick();
  }
}

static bool ensureSdReadyForAudio(bool fastCheck = false) {
  pinMode(CC1101_SS_PIN, OUTPUT);
  digitalWrite(CC1101_SS_PIN, HIGH);
  pinMode(SDCARD_CS, OUTPUT);
  digitalWrite(SDCARD_CS, HIGH);
  if (!fastCheck) delay(5);

  if (!g_sdMountedOnce) {
    SPI.begin(SDCARD_SCK, SDCARD_MISO, SDCARD_MOSI, SDCARD_CS);
    delay(5);
    if (!SD.begin(SDCARD_CS)) return false;
    g_sdMountedOnce = true;
    return true;
  }

  if (fastCheck) return true;

  File probe = SD.open("/");
  if (probe) { probe.close(); return true; }
  if (!SD.begin(SDCARD_CS)) return false;
  return true;
}

static void stopAudioI2s() {
  if (g_audioI2sReady) {
    i2s_stop(AUDIO_I2S_PORT);
    i2s_zero_dma_buffer(AUDIO_I2S_PORT);
    i2s_driver_uninstall(AUDIO_I2S_PORT);
    g_audioI2sReady = false;
  }
  resetAudioPhases();
}

static bool initAudioI2s(uint32_t sampleRate = 48000) {
  digitalWrite(SDCARD_CS, HIGH);
  digitalWrite(CC1101_SS_PIN, HIGH);
  if (g_audioI2sReady && g_audioSampleRate == sampleRate) return true;
  stopAudioI2s();

  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate = sampleRate;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 3;
  cfg.dma_buf_len = 256;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = true;

  i2s_pin_config_t pins = {};
  pins.bck_io_num = AUDIO_I2S_BCLK;
  pins.ws_io_num = AUDIO_I2S_LRCK;
  pins.data_out_num = AUDIO_I2S_DOUT;
  pins.data_in_num = I2S_PIN_NO_CHANGE;

  if (i2s_driver_install(AUDIO_I2S_PORT, &cfg, 0, nullptr) != ESP_OK) {
    i2s_driver_uninstall(AUDIO_I2S_PORT);
    return false;
  }
  if (i2s_set_pin(AUDIO_I2S_PORT, &pins) != ESP_OK) {
    i2s_driver_uninstall(AUDIO_I2S_PORT);
    return false;
  }
  i2s_set_clk(AUDIO_I2S_PORT, sampleRate, I2S_BITS_PER_SAMPLE_16BIT, I2S_CHANNEL_MONO);
  g_audioSampleRate = sampleRate;
  g_audioI2sReady = true;
  return true;
}

static bool initAudioI2sRx(uint32_t sampleRate = 16000) {
  if (AUDIO_I2S_DIN < 0) return false;
  stopAudioI2s();
  digitalWrite(SDCARD_CS, HIGH);
  digitalWrite(CC1101_SS_PIN, HIGH);

  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = sampleRate;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 4;
  cfg.dma_buf_len = 256;
  cfg.use_apll = false;

  i2s_pin_config_t pins = {};
  pins.bck_io_num = AUDIO_I2S_BCLK;
  pins.ws_io_num = AUDIO_I2S_LRCK;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = AUDIO_I2S_DIN;

  if (i2s_driver_install(AUDIO_I2S_PORT, &cfg, 0, nullptr) != ESP_OK) {
    i2s_driver_uninstall(AUDIO_I2S_PORT);
    return false;
  }
  if (i2s_set_pin(AUDIO_I2S_PORT, &pins) != ESP_OK) {
    i2s_driver_uninstall(AUDIO_I2S_PORT);
    return false;
  }
  g_audioSampleRate = sampleRate;
  g_audioI2sReady = true;
  return true;
}

static void writeWavHeader(File &f, uint32_t sampleRate, uint16_t bitsPerSample,
                           uint16_t numChannels, uint32_t dataBytes) {
  uint32_t byteRate = sampleRate * numChannels * (bitsPerSample / 8);
  uint16_t blockAlign = numChannels * (bitsPerSample / 8);
  uint32_t riffSize = 36 + dataBytes;

  uint8_t hdr[44];
  memcpy(hdr + 0, "RIFF", 4);
  hdr[4] = riffSize & 0xFF; hdr[5] = (riffSize >> 8) & 0xFF;
  hdr[6] = (riffSize >> 16) & 0xFF; hdr[7] = (riffSize >> 24) & 0xFF;
  memcpy(hdr + 8, "WAVEfmt ", 8);
  hdr[16] = 16; hdr[17] = 0; hdr[18] = 0; hdr[19] = 0;
  hdr[20] = 1; hdr[21] = 0;
  hdr[22] = numChannels & 0xFF; hdr[23] = (numChannels >> 8) & 0xFF;
  hdr[24] = sampleRate & 0xFF; hdr[25] = (sampleRate >> 8) & 0xFF;
  hdr[26] = (sampleRate >> 16) & 0xFF; hdr[27] = (sampleRate >> 24) & 0xFF;
  hdr[28] = byteRate & 0xFF; hdr[29] = (byteRate >> 8) & 0xFF;
  hdr[30] = (byteRate >> 16) & 0xFF; hdr[31] = (byteRate >> 24) & 0xFF;
  hdr[32] = blockAlign & 0xFF; hdr[33] = (blockAlign >> 8) & 0xFF;
  hdr[34] = bitsPerSample & 0xFF; hdr[35] = (bitsPerSample >> 8) & 0xFF;
  memcpy(hdr + 36, "data", 4);
  hdr[40] = dataBytes & 0xFF; hdr[41] = (dataBytes >> 8) & 0xFF;
  hdr[42] = (dataBytes >> 16) & 0xFF; hdr[43] = (dataBytes >> 24) & 0xFF;

  f.seek(0);
  f.write(hdr, sizeof(hdr));
}

static void playDualToneMs(float f1, float f2, uint32_t durationMs, float gain = 0.25f) {
  if (!initAudioI2s(48000)) return;
  const int chunkSamples = 256;
  int16_t buf[chunkSamples];
  const float twoPi = 6.2831853f;
  const float step1 = (twoPi * f1) / 48000.0f;
  const float step2 = (f2 > 0.0f) ? ((twoPi * f2) / 48000.0f) : 0.0f;

  uint32_t totalSamples = (48000ULL * durationMs) / 1000ULL;
  uint32_t sent = 0;
  while (sent < totalSamples) {
    if (backButtonPressed()) break;
    int n = chunkSamples;
    if ((uint32_t)n > totalSamples - sent) n = (int)(totalSamples - sent);
    for (int i = 0; i < n; i++) {
      float s = sinf(g_phase1) * gain;
      if (step2 > 0.0f) s += sinf(g_phase2) * gain;
      if (s > 0.85f) s = 0.85f;
      if (s < -0.85f) s = -0.85f;
      buf[i] = (int16_t)(s * 32767.0f);
      g_phase1 += step1; if (g_phase1 >= twoPi) g_phase1 -= twoPi;
      if (step2 > 0.0f) { g_phase2 += step2; if (g_phase2 >= twoPi) g_phase2 -= twoPi; }
    }
    i2sWriteSamples(buf, (size_t)n, pdMS_TO_TICKS(100));
    sent += n; yield();
  }
}

enum UltraMode : uint8_t {
  ULTRA_MODE_CHIRP = 0,
  ULTRA_MODE_RECALL,
  ULTRA_MODE_BEACON,
  ULTRA_MODE_WARBLE
};

struct UltraPreset {
  String name = "WHISTLE_1";
  float freqKhz = 18.5f, warbleKhz = 0.6f;
  uint8_t pulses = 6, mode = ULTRA_MODE_BEACON;
  uint16_t onMs = 120, offMs = 120;
};

static const char *ultraModeLabel(uint8_t mode) {
  switch (mode) {
    case ULTRA_MODE_CHIRP:  return "CHIRP";
    case ULTRA_MODE_RECALL: return "RECALL";
    case ULTRA_MODE_BEACON: return "BEACON";
    case ULTRA_MODE_WARBLE: return "WARBLE";
    default:                return "BEACON";
  }
}

static void applyUltraPresetSlot(UltraPreset &p, int slot) {
  switch (slot % 4) {
    case 0:
      p.name = "WHISTLE_1"; p.mode = ULTRA_MODE_BEACON; p.freqKhz = 18.5f;
      p.warbleKhz = 0.6f; p.pulses = 6; p.onMs = 120; p.offMs = 120;
      break;
    case 1:
      p.name = "CHIRP_20K"; p.mode = ULTRA_MODE_CHIRP; p.freqKhz = 20.0f;
      p.warbleKhz = 1.0f; p.pulses = 4; p.onMs = 90; p.offMs = 80;
      break;
    case 2:
      p.name = "RECALL_17K"; p.mode = ULTRA_MODE_RECALL; p.freqKhz = 17.5f;
      p.warbleKhz = 0.4f; p.pulses = 3; p.onMs = 220; p.offMs = 160;
      break;
    default:
      p.name = "WARBLE_19K"; p.mode = ULTRA_MODE_WARBLE; p.freqKhz = 19.0f;
      p.warbleKhz = 1.2f; p.pulses = 8; p.onMs = 100; p.offMs = 90;
      break;
  }
}

static void drawUltraBurstTimeline(int pulseIdx, const UltraPreset &p, bool onState) {
  const int x = 10, y = 76, w = 150, h = 28;
  tft.drawRoundRect(x, y, w, h, 3, COLOR_BORDER);
  int count = (p.pulses > 0) ? p.pulses : 1;
  int cellW = max(2, (w - 4) / count);
  for (int i = 0; i < count; i++) {
    int cx = x + 2 + (i * cellW);
    if (cx + cellW > x + w - 2) break;
    uint16_t col = COLOR_BG;
    if (i < pulseIdx) col = COLOR_CARD_BG;
    else if (i == pulseIdx && onState) col = (p.mode == ULTRA_MODE_WARBLE && (i % 2 == 0)) ? TFT_YELLOW : 0xAFE5;
    tft.fillRect(cx, y + 3, cellW - 1, h - 6, col);
  }
}

static String sanitizeAudioName(const String &raw, const String &fallback = "SEQ_1", size_t maxLen = 16) {
  String out = "";
  for (size_t i = 0; i < raw.length() && out.length() < maxLen; i++) {
    char c = raw[i];
    if (isalnum((unsigned char)c) || c == '_') out += (char)toupper((unsigned char)c);
    else if (c == '-' || c == ' ') out += '_';
  }
  return out.length() ? out : fallback;
}

static String normalizeSubdir(const String &rootIn, const String &dirIn) {
  String root = rootIn;
  while (root.length() > 1 && root.endsWith("/")) root.remove(root.length() - 1);
  String dir = dirIn; dir.trim();
  if (dir.length() == 0) return root;
  while (dir.length() > 1 && dir.endsWith("/")) dir.remove(dir.length() - 1);
  return dir.startsWith(root) ? dir : root;
}

static void ensureSubdirTree(const String &rootIn, const String &targetDir) {
  String root = normalizeSubdir(rootIn, rootIn);
  if (!SD.exists("/remotes")) SD.mkdir("/remotes");
  if (!SD.exists(root.c_str())) SD.mkdir(root.c_str());
  String cleanDir = normalizeSubdir(root, targetDir);
  int idx = root.length();
  while (idx < (int)cleanDir.length()) {
    int slash = cleanDir.indexOf('/', idx + 1);
    if (slash < 0) slash = cleanDir.length();
    String cur = cleanDir.substring(0, slash);
    if (cur.length() > 0 && !SD.exists(cur.c_str())) SD.mkdir(cur.c_str());
    idx = slash;
  }
}

static bool endsWithWavCaseInsensitive(const String &name) {
  String lower = name;
  lower.toLowerCase();
  return lower.endsWith(".wav");
}

static String baseNameOfPath(const String &path) {
  int slash = path.lastIndexOf('/');
  return (slash >= 0) ? path.substring(slash + 1) : path;
}

static void sortPathsByBaseNameAsc(String *paths, int count) {
  for (int i = 0; i < count - 1; i++) {
    int minIdx = i;
    String minKey = baseNameOfPath(paths[minIdx]);
    minKey.toLowerCase();
    for (int j = i + 1; j < count; j++) {
      String curKey = baseNameOfPath(paths[j]);
      curKey.toLowerCase();
      if (curKey < minKey) {
        minIdx = j;
        minKey = curKey;
      }
    }
    if (minIdx != i) {
      String tmp = paths[i];
      paths[i] = paths[minIdx];
      paths[minIdx] = tmp;
    }
  }
}

static void collectWavFolders(const String &rootDir, String *outDirs, int &outCount, int maxDirs) {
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

  sortPathsByBaseNameAsc(outDirs, outCount);
}

static void playSonicSweep(float startKhz, float endKhz, uint32_t durationMs) {
  if (!initAudioI2s(48000)) return;
  resetAudioPhases();
  const int chunkSamples = 256;
  int16_t buf[chunkSamples];
  const float twoPi = 6.2831853f;
  uint32_t totalSamples = (48000ULL * durationMs) / 1000ULL, sent = 0;
  while (sent < totalSamples) {
    if (backButtonPressed()) break;
    int n = min(chunkSamples, (int)(totalSamples - sent));
    for (int i = 0; i < n; i++) {
      float t = (totalSamples > 1) ? ((float)(sent + i) / (float)(totalSamples - 1)) : 0.0f;
      float freq = (startKhz + (endKhz - startKhz) * t) * 1000.0f;
      buf[i] = (int16_t)(sinf(g_phase1) * 0.25f * 32767.0f);
      g_phase1 += (twoPi * freq) / 48000.0f;
      if (g_phase1 >= twoPi) g_phase1 -= twoPi;
    }
    i2sWriteSamples(buf, (size_t)n, pdMS_TO_TICKS(100));
    sent += n; yield();
  }
  stopAudioI2s();
  resyncAudioControls();
}

struct WavInfo {
  uint16_t audioFormat = 0, numChannels = 0, bitsPerSample = 0;
  uint32_t sampleRate = 0, dataOffset = 0, dataSize = 0;
};

static uint16_t readLe16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static uint32_t readLe32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static bool parseWavHeader(File &f, WavInfo &out) {
  uint8_t hdr[12];
  if (f.read(hdr, 12) != 12 || memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0) return false;
  bool foundFmt = false, foundData = false;
  while (f.available() >= 8 && !(foundFmt && foundData)) {
    uint8_t chunkHdr[8];
    if (f.read(chunkHdr, 8) != 8) break;
    uint32_t chunkSize = readLe32(chunkHdr + 4);
    if (memcmp(chunkHdr, "fmt ", 4) == 0 && chunkSize >= 16) {
      uint8_t fmtBuf[16];
      if (f.read(fmtBuf, 16) != 16) return false;
      out.audioFormat = readLe16(fmtBuf); out.numChannels = readLe16(fmtBuf + 2);
      out.sampleRate = readLe32(fmtBuf + 4); out.bitsPerSample = readLe16(fmtBuf + 14);
      foundFmt = true;
      if (chunkSize > 16) f.seek(f.position() + (chunkSize - 16));
    } else if (memcmp(chunkHdr, "data", 4) == 0) {
      out.dataOffset = (uint32_t)f.position(); out.dataSize = chunkSize; foundData = true; break;
    } else {
      f.seek(f.position() + chunkSize);
    }
    if ((chunkSize & 1) && f.available() > 0) f.seek(f.position() + 1);
  }
  return foundFmt && foundData && out.audioFormat == 1 && (out.bitsPerSample == 8 || out.bitsPerSample == 16);
}

static void drawWavProgressBar(const String &filename, uint32_t playedBytes, uint32_t totalBytes, int &marqueeStep) {
  const int barX = 16;
  const int barY = 96;
  const int barW = tft.width() - 32;
  const int barH = 18;

  // Frame + label drawn once or refreshed cleanly
  tft.drawRoundRect(barX, barY, barW, barH, 4, COLOR_BORDER);
  tft.fillRect(barX + 2, barY + 2, barW - 4, barH - 4, COLOR_BG);

  if (totalBytes > 0) {
    uint32_t clamped = (playedBytes > totalBytes) ? totalBytes : playedBytes;
    int fillW = (int)(((uint64_t)(barW - 4) * clamped) / totalBytes);
    if (fillW > 0) {
      tft.fillRoundRect(barX + 2, barY + 2, fillW, barH - 4, 2, COLOR_ROW_SEL_BG);
    }
    int pct = (int)((clamped * 100ULL) / totalBytes);
    drawCleanLine(16, 120, tft.width() - 32, 14, 1, COLOR_TEXT_MUTED, COLOR_BG,
                  filename + "  " + String(pct) + "%");
  } else {
    int blockW = (barW - 4) / 3;
    int travel = (barW - 4) - blockW;
    int xPos = barX + 2 + ((travel > 0) ? (marqueeStep % travel) : 0);
    tft.fillRoundRect(xPos, barY + 2, blockW, barH - 4, 2, COLOR_ROW_SEL_BG);
    marqueeStep += 6;
  }
}

static bool playWavFileSegmentMs(const String &filepath, uint32_t maxDurationMs, bool fastProbe = false) {
  if (!ensureSdReadyForAudio(fastProbe)) return false;
  File wavFile = SD.open(filepath.c_str(), FILE_READ);
  if (!wavFile) return false;

  WavInfo info;
  if (!parseWavHeader(wavFile, info) || !initAudioI2s(info.sampleRate)) {
    wavFile.close();
    resyncAudioControls();
    return false;
  }

  uint32_t maxBytes = (maxDurationMs > 0 && info.sampleRate > 0)
                        ? (uint32_t)(((uint64_t)info.sampleRate * info.bitsPerSample * maxDurationMs) / 8000ULL)
                        : info.dataSize;
  uint32_t remaining = min(info.dataSize, maxBytes);
  if (info.bitsPerSample == 16 && (remaining & 1)) remaining--;

  wavFile.seek(info.dataOffset);
  uint8_t rawBuf[512];
  int16_t outBuf[256];

  const uint32_t totalBytes = remaining;
  int marqueeStep = 0;
  unsigned long lastUiMs = 0;
  String shortName = fitTextToWidth(baseNameOfPath(filepath), tft.width() - 72, 1);

  if (!fastProbe) {
    safeClearScreen();
    drawHeaderBar("WAV PLAYER", "PLAY");
    drawCleanLine(16, 36, tft.width() - 32, 18, 2, COLOR_TEXT_ACCENT, COLOR_BG, shortName);
    drawCleanLine(16, 64, tft.width() - 32, 14, 1, COLOR_TEXT_MUTED, COLOR_BG,
                  String(info.sampleRate) + "Hz " + String(info.bitsPerSample) + "b | TOP=Stop");
    drawWavProgressBar(shortName, 0, totalBytes, marqueeStep);
    lastUiMs = millis();
  }

  while (remaining > 0 && wavFile.available()) {
    if (!fastProbe && backButtonPressed()) break;
    size_t toRead = min((uint32_t)sizeof(rawBuf), remaining);
    int got = wavFile.read(rawBuf, toRead);
    if (got <= 0) break;
    remaining -= (uint32_t)got;

    if (info.bitsPerSample == 16) {
      int sampleCount = got / 2;
      for (int i = 0; i < sampleCount; i++) {
        outBuf[i] = (int16_t)readLe16(rawBuf + (i * 2));
      }
      i2sWriteSamples(outBuf, (size_t)sampleCount, pdMS_TO_TICKS(100));
      if (!fastProbe && (millis() - lastUiMs >= 120UL)) {
        drawWavProgressBar(shortName, totalBytes - remaining, totalBytes, marqueeStep);
        lastUiMs = millis();
      }
    } else {
      for (int i = 0; i < got; i++) {
        outBuf[i] = (int16_t)(((int)rawBuf[i] - 128) << 8);
      }
      i2sWriteSamples(outBuf, (size_t)got, pdMS_TO_TICKS(100));
    }
    yield();
  }

  wavFile.close();
  stopAudioI2s();
  resyncAudioControls();
  return true;
}

static void refreshSonicCache(bool force = false) {
  static unsigned long lastScanMs = 0;
  static String cachedFiles[64];
  static int cachedCount = -1;

  unsigned long now = millis();
  if (!force && cachedCount > 0 && (now - lastScanMs) < 15000UL) return;
  if (!ensureSdReadyForAudio(false)) return;

  const String dirPath = String(SONIC_WAV_DIR);
  File dir = SD.open(dirPath.c_str());
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    cachedCount = 0;
    lastScanMs = now;
    return;
  }

  int count = 0;
  while (count < 64) {
    File entry = dir.openNextFile();
    if (!entry) break;
    bool isDir = entry.isDirectory();
    String base = baseNameOfPath(String(entry.name()));
    entry.close();
    if (!isDir && base.length() > 0 && endsWithWavCaseInsensitive(base)) {
      cachedFiles[count++] = dirPath + "/" + base;
    }
    yield();
  }
  dir.close();
  cachedCount = count;
  lastScanMs = now;
}

static void playSonicWhileHeld() {
  if (!g_sonicProbeEnabled) return;

  static String cachedFiles[64];
  static int cachedCount = -1;
  static unsigned long lastScanMs = 0;
  const String dirPath = String(SONIC_WAV_DIR);

  unsigned long now = millis();
  if (cachedCount <= 0 || (now - lastScanMs) >= 15000UL) {
    if (!ensureSdReadyForAudio(cachedCount > 0)) return;
    File dir = SD.open(dirPath.c_str());
    if (dir && dir.isDirectory()) {
      int count = 0;
      while (count < 64) {
        File entry = dir.openNextFile();
        if (!entry) break;
        bool isDir = entry.isDirectory();
        String base = baseNameOfPath(String(entry.name()));
        entry.close();
        if (!isDir && base.length() > 0 && endsWithWavCaseInsensitive(base)) {
          cachedFiles[count++] = dirPath + "/" + base;
        }
        yield();
      }
      dir.close();
      cachedCount = count;
      lastScanMs = now;
    } else {
      if (dir) dir.close();
      if (cachedCount <= 0) return;
    }
  }

  if (cachedCount <= 0) return;
  String picked = cachedFiles[esp_random() % (uint32_t)cachedCount];
  if (!playWavFileSegmentMs(picked, 500, true)) {
    cachedCount = -1;
    refreshSonicCache(true);
  }
  waitForEncoderRelease(400);
}

static void playUltraPreset(const UltraPreset &p) {
  resetAudioPhases();
  drawUltraBurstTimeline(0, p, false);
  for (uint8_t i = 0; i < p.pulses; i++) {
    if (backButtonPressed()) break;
    float f = p.freqKhz;
    if (p.mode == ULTRA_MODE_WARBLE && p.warbleKhz > 0.01f) {
      f = constrain(f + ((i % 2 == 0) ? (p.warbleKhz * 0.5f) : -(p.warbleKhz * 0.5f)), 16.0f, 22.0f);
    }
    drawUltraBurstTimeline(i, p, true);
    playDualToneMs(f * 1000.0f, 0.0f, p.onMs, 0.30f);
    if ((i + 1) < p.pulses && p.offMs > 0) {
      drawUltraBurstTimeline(i, p, false);
      unsigned long pauseStart = millis();
      while ((millis() - pauseStart) < p.offMs) {
        if (backButtonPressed()) { i = p.pulses; break; }
        delay(10); yield();
      }
    }
  }
  stopAudioI2s();
  resyncAudioControls();
}

struct DtmfPreset {
  String name = "DIAL_1";
  String digits = "1234";
  uint16_t toneMs = 140;
  uint16_t gapMs = 90;
  float gain = 0.25f;
};

static bool dtmfFreqsForChar(char c, float &rowHz, float &colHz) {
  switch (toupper((unsigned char)c)) {
    case '1': rowHz = 697.0f; colHz = 1209.0f; return true;
    case '2': rowHz = 697.0f; colHz = 1336.0f; return true;
    case '3': rowHz = 697.0f; colHz = 1477.0f; return true;
    case 'A': rowHz = 697.0f; colHz = 1633.0f; return true;
    case '4': rowHz = 770.0f; colHz = 1209.0f; return true;
    case '5': rowHz = 770.0f; colHz = 1336.0f; return true;
    case '6': rowHz = 770.0f; colHz = 1477.0f; return true;
    case 'B': rowHz = 770.0f; colHz = 1633.0f; return true;
    case '7': rowHz = 852.0f; colHz = 1209.0f; return true;
    case '8': rowHz = 852.0f; colHz = 1336.0f; return true;
    case '9': rowHz = 852.0f; colHz = 1477.0f; return true;
    case 'C': rowHz = 852.0f; colHz = 1633.0f; return true;
    case '*': rowHz = 941.0f; colHz = 1209.0f; return true;
    case '0': rowHz = 941.0f; colHz = 1336.0f; return true;
    case '#': rowHz = 941.0f; colHz = 1477.0f; return true;
    case 'D': rowHz = 941.0f; colHz = 1633.0f; return true;
    default:  rowHz = 0.0f;  colHz = 0.0f;  return false;
  }
}

static void applyDtmfPresetSlot(DtmfPreset &p, int slot) {
  switch (slot % 4) {
    case 0:  p.name = "DIAL_1";  p.digits = "1234";     p.toneMs = 140; p.gapMs = 90;  break;
    case 1:  p.name = "STAR_0";  p.digits = "*0#";      p.toneMs = 180; p.gapMs = 110; break;
    case 2:  p.name = "ABCD";    p.digits = "ABCD";     p.toneMs = 150; p.gapMs = 100; break;
    default: p.name = "TOUCH_9"; p.digits = "0123456789"; p.toneMs = 110; p.gapMs = 70; break;
  }
}

static void playDtmfSequence(const DtmfPreset &p) {
  resetAudioPhases();
  for (size_t i = 0; i < p.digits.length(); i++) {
    if (backButtonPressed()) break;
    char c = p.digits[i];
    if (c == '-' || c == ' ') {
      unsigned long pauseStart = millis();
      while ((millis() - pauseStart) < p.gapMs) {
        if (backButtonPressed()) { i = p.digits.length(); break; }
        delay(10); yield();
      }
      continue;
    }
    float rowHz = 0.0f, colHz = 0.0f;
    if (!dtmfFreqsForChar(c, rowHz, colHz)) continue;
    drawStatusCard("DTMF TX", String("Key: ") + c, p.digits, COLOR_TEXT_ACCENT);
    playDualToneMs(rowHz, colHz, p.toneMs, p.gain);
    if ((i + 1) < p.digits.length() && p.gapMs > 0) {
      unsigned long pauseStart = millis();
      while ((millis() - pauseStart) < p.gapMs) {
        if (backButtonPressed()) { i = p.digits.length(); break; }
        delay(10); yield();
      }
    }
  }
  stopAudioI2s();
  resyncAudioControls();
}

static void dtmfKeypadPicker(DtmfPreset &p) {
  static const char *const keys = "0123456789*#ABCD";
  const int keyCount = 16;
  int idx = 0;
  encoder.tick();
  int lastPos = encoder.getPosition();
  waitForEncoderRelease(400);
  bool redraw = true;

  while (true) {
    if (backButtonPressed()) break;
    int delta = sigReadEncoderDelta(lastPos);
    if (isEncoderKeyPressed()) {
      waitForEncoderRelease(500);
      encoder.tick();
      lastPos = encoder.getPosition();
      char k = keys[idx];
      if (p.digits.length() < 20) p.digits += k;
      float r = 0.0f, c = 0.0f;
      if (dtmfFreqsForChar(k, r, c)) {
        playDualToneMs(r, c, 120, p.gain);
        stopAudioI2s();
        resyncAudioControls();
      }
      redraw = true;
    } else if (delta != 0) {
      idx = (idx + delta + keyCount) % keyCount;
      redraw = true;
    }
    if (redraw) {
      safeClearScreen();
      drawHeaderBar("DTMF KEY", String("Key ") + keys[idx]);
      drawCleanLine(8, 34, tft.width() - 16, 18, 1, COLOR_TEXT_ACCENT, COLOR_BG, "Seq: " + p.digits);
      drawCleanLine(8, 60, tft.width() - 16, 18, 1, TFT_YELLOW, COLOR_BG, "Click=Add  TOP=Done");
      redraw = false;
    }
    delay(25);
    yield();
  }
  resyncAudioControls();
}

static bool dtmfSavePresetToDir(const DtmfPreset &p, const String &dirIn, String &savedPathOut) {
  if (!ensureSdReadyForAudio()) return false;
  String root = String(AUDIO_DTMF_DIR);
  String dir = normalizeSubdir(root, dirIn);
  ensureSubdirTree(root, dir);

  savedPathOut = dir + "/" + sanitizeAudioName(p.name, "DIAL_1", 16) + ".txt";
  if (SD.exists(savedPathOut.c_str())) SD.remove(savedPathOut.c_str());

  File f = SD.open(savedPathOut.c_str(), FILE_WRITE);
  if (!f) return false;
  f.println("name: " + sanitizeAudioName(p.name, "DIAL_1", 16));
  f.println("digits: " + p.digits);
  f.println("tone_ms: " + String(p.toneMs));
  f.println("gap_ms: " + String(p.gapMs));
  f.println("gain: " + String(p.gain, 2));
  f.close();
  digitalWrite(SDCARD_CS, HIGH);
  return true;
}

static bool dtmfParsePresetFile(const String &path, DtmfPreset &p) {
  File f = SD.open(path.c_str(), FILE_READ);
  if (!f) return false;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    int colon = line.indexOf(':');
    if (colon < 0) continue;
    String k = line.substring(0, colon);
    String v = line.substring(colon + 1);
    k.trim(); v.trim();
    if (k == "name") p.name = sanitizeAudioName(v, "DIAL_1", 16);
    else if (k == "digits") p.digits = v.substring(0, 20);
    else if (k == "tone_ms") p.toneMs = (uint16_t)constrain(v.toInt(), 40, 1000);
    else if (k == "gap_ms") p.gapMs = (uint16_t)constrain(v.toInt(), 0, 1000);
    else if (k == "gain") p.gain = constrain(v.toFloat(), 0.05f, 0.80f);
  }
  f.close();
  digitalWrite(SDCARD_CS, HIGH);
  return true;
}

static bool dtmfLoadPresetBrowsed(DtmfPreset &p, String &startDir) {
  static String subdirs[32];
  static String files[48];
  const String rootDir = normalizeSubdir(String(AUDIO_DTMF_DIR), String(AUDIO_DTMF_DIR));
  String curDir = normalizeSubdir(rootDir, startDir);

  while (true) {
    if (!ensureSdReadyForAudio()) return false;
    ensureSubdirTree(rootDir, curDir);

    int subCount = 0, fileCount = 0;
    File dir = SD.open(curDir.c_str());
    if (dir && dir.isDirectory()) {
      File entry = dir.openNextFile();
      while (entry) {
        String base = baseNameOfPath(String(entry.name()));
        bool isDir = entry.isDirectory();
        entry.close();
        if (base.length() == 0 || base == "." || base == "..") { entry = dir.openNextFile(); continue; }
        String full = curDir + "/" + base;
        if (isDir && subCount < 32) subdirs[subCount++] = full;
        else if (!isDir && fileCount < 48) {
          String lower = base; lower.toLowerCase();
          if (lower.endsWith(".txt")) files[fileCount++] = full;
        }
        entry = dir.openNextFile();
      }
      dir.close();
    }

    sortPathsByBaseNameAsc(subdirs, subCount);
    sortPathsByBaseNameAsc(files, fileCount);

    bool atRoot = (curDir == rootDir);
    currentScreenTitle = atRoot ? "LOAD DTMF" : baseNameOfPath(curDir);
    menu_options = 0;
    int upIdx = -1;
    if (!atRoot) { options[menu_options++] = ".. [Up Folder]"; upIdx = menu_options; }
    int dirStart = menu_options + 1;
    for (int i = 0; i < subCount && menu_options < 94; i++) options[menu_options++] = "[D] " + baseNameOfPath(subdirs[i]);
    int dirEnd = dirStart + subCount - 1;
    int fileStart = menu_options + 1;
    for (int i = 0; i < fileCount && menu_options < 98; i++) options[menu_options++] = baseNameOfPath(files[i]);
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
    if (subCount > 0 && sel >= dirStart && sel <= dirEnd) { curDir = subdirs[sel - dirStart]; continue; }
    if (fileCount > 0 && sel >= fileStart && sel <= fileEnd) {
      if (dtmfParsePresetFile(files[sel - fileStart], p)) { startDir = curDir; return true; }
      return false;
    }
  }
}

static void recordWavToSd() {
  if (AUDIO_I2S_DIN < 0 || !ensureSdReadyForAudio()) {
    drawStatusCard("WAV REC", "No Mic/SD", "Check pins & SPI", TFT_YELLOW);
    delay(1300);
    return;
  }
  String dir = String(AUDIO_WAV_DIR);
  ensureSubdirTree(dir, dir);
  String path = dir + "/REC_001.wav";
  File out = SD.open(path.c_str(), FILE_WRITE);
  if (!out) return;
  uint8_t zeroHdr[44] = {0};
  out.write(zeroHdr, sizeof(zeroHdr));
  if (!initAudioI2sRx(16000)) { out.close(); return; }
  int16_t rxBuf[256];
  uint32_t dataBytes = 0;
  unsigned long startMs = millis();
  while ((millis() - startMs) < (AUDIO_REC_MAX_SEC * 1000UL)) {
    if (backButtonPressed()) break;
    size_t bytesRead = 0;
    if (i2s_read(AUDIO_I2S_PORT, rxBuf, sizeof(rxBuf), &bytesRead, pdMS_TO_TICKS(100)) == ESP_OK && bytesRead > 0) {
      dataBytes += (uint32_t)out.write((const uint8_t *)rxBuf, bytesRead);
    }
    yield();
  }
  stopAudioI2s();
  resyncAudioControls();
  writeWavHeader(out, 16000, 16, 1, dataBytes);
  out.close();
  digitalWrite(SDCARD_CS, HIGH);
}

static void playWavFile(const String &filepath) {
  playWavFileSegmentMs(filepath, 0, false);
}

static void wav_browser_menu() {
  static String subdirs[48];
  static String wavPaths[48];
  const int pageSize = 48;
  String rootDir = normalizeSubdir(String(AUDIO_WAV_DIR), String(AUDIO_WAV_DIR));
  String curDir = rootDir;
  int wavPage = 0;

  while (true) {
    /* drawStatusCard("WAV DBG", "STEP A: SD", curDir, TFT_YELLOW);
    delay(200); */
    if (!ensureSdReadyForAudio()) {
      drawStatusCard("WAV FILES", "No SD Reader", "Check SD card", TFT_YELLOW);
      delay(1200);
      return;
    }
    ensureSubdirTree(rootDir, curDir);

    /* drawStatusCard("WAV DBG", "STEP B: OPEN", curDir, TFT_YELLOW);
    delay(200); */
    int subCount = 0;
    int totalWavs = 0;
    int wavCount = 0;
    int wavOffset = wavPage * pageSize;

    File dir = SD.open(curDir.c_str());
    if (dir && dir.isDirectory()) {
      File entry = dir.openNextFile();
      int scanned = 0;
      while (entry) {
        String raw = String(entry.name());
        bool isDir = entry.isDirectory();
        entry.close();

        if ((++scanned & 7) == 0) {
          delay(1);
          yield();
        }

        String base = baseNameOfPath(raw);
        if (base.length() == 0 || base == "." || base == "..") {
          entry = dir.openNextFile();
          continue;
        }
        String full = curDir + "/" + base;
        if (isDir) {
          if (subCount < 48) subdirs[subCount++] = full;
        } else if (endsWithWavCaseInsensitive(base)) {
          if (totalWavs >= wavOffset && wavCount < pageSize) {
            wavPaths[wavCount++] = full;
          }
          totalWavs++;
        }
        entry = dir.openNextFile();
      }
      dir.close();
    }

    if (wavOffset >= totalWavs && totalWavs > 0) {
      wavPage = 0;
      continue;
    }

    /* drawStatusCard("WAV DBG", "STEP C: SORT",
                   "D:" + String(subCount) + " W:" + String(wavCount) + "/" + String(totalWavs),
                   TFT_YELLOW);
    delay(200); */
    sortPathsByBaseNameAsc(subdirs, subCount);
    sortPathsByBaseNameAsc(wavPaths, wavCount);

    bool atRoot = (curDir == rootDir);
    int totalPages = (totalWavs > 0) ? ((totalWavs + pageSize - 1) / pageSize) : 1;
    String title = atRoot ? "WAV FILES" : baseNameOfPath(curDir);
    if (totalPages > 1) title += " P" + String(wavPage + 1) + "/" + String(totalPages);
    currentScreenTitle = fitTextToWidth(title, tft.width() - 96, 1);

    menu_options = 0;
    int upIdx = -1;
    if (!atRoot) { options[menu_options++] = ".. [Up Folder]"; upIdx = menu_options; }

    int prevPageIdx = -1;
    if (wavPage > 0) { options[menu_options++] = "<- Prev Page"; prevPageIdx = menu_options; }

    int dirStart = menu_options + 1;
    for (int i = 0; i < subCount && menu_options < 94; i++) {
      options[menu_options++] = "[D] " + baseNameOfPath(subdirs[i]);
    }
    int dirEnd = dirStart + subCount - 1;

    int wavStart = menu_options + 1;
    for (int i = 0; i < wavCount && menu_options < 96; i++) {
      options[menu_options++] = baseNameOfPath(wavPaths[i]);
    }
    int wavEnd = wavStart + wavCount - 1;

    int nextPageIdx = -1;
    if (wavOffset + wavCount < totalWavs && menu_options < 98) {
      options[menu_options++] = "Next Page ->";
      nextPageIdx = menu_options;
    }

    options[menu_options++] = "<- Back";
    int backIdx = menu_options;

    /* drawStatusCard("WAV DBG", "STEP D: MENU", "Opts:" + String(menu_options), TFT_YELLOW);
    delay(200); */
    int sel = show_menu();
    if (sel <= 0 || sel == backIdx) return;
    if (!atRoot && sel == upIdx) {
      int slash = curDir.lastIndexOf('/');
      curDir = (slash > 0) ? curDir.substring(0, slash) : rootDir;
      if (curDir.length() < rootDir.length()) curDir = rootDir;
      wavPage = 0;
      continue;
    }
    if (prevPageIdx > 0 && sel == prevPageIdx) { wavPage--; continue; }
    if (nextPageIdx > 0 && sel == nextPageIdx) { wavPage++; continue; }
    if (subCount > 0 && sel >= dirStart && sel <= dirEnd) {
      curDir = subdirs[sel - dirStart];
      wavPage = 0;
      continue;
    }
    if (wavCount > 0 && sel >= wavStart && sel <= wavEnd) {
      playWavFile(wavPaths[sel - wavStart]);
    }
  }
}

static String audioPickFolderWithEncoder(const String &rootIn, const String &startDirIn,
                                         bool allowCreate, const char *const *newPresets,
                                         int newPresetCount) {
  static String subdirs[32];
  String rootDir = normalizeSubdir(rootIn, rootIn);

  drawStatusCard("SAVE FOLDER", "Scanning...", rootDir, TFT_YELLOW);
  if (!ensureSdReadyForAudio()) return "";
  ensureSubdirTree(rootDir, startDirIn);

  int subCount = 0;
  collectWavFolders(rootDir, subdirs, subCount, 32);

  currentScreenTitle = "SAVE FOLDER";
  menu_options = 0;
  options[menu_options++] = "Root (" + baseNameOfPath(rootDir) + ")";

  int presetStart = -1, presetEnd = -1;
  if (allowCreate && newPresets && newPresetCount > 0) {
    presetStart = menu_options + 1;
    for (int i = 0; i < newPresetCount && menu_options < 85; i++) {
      options[menu_options++] = String("+ New: ") + newPresets[i];
    }
    presetEnd = presetStart + newPresetCount - 1;
  }

  int subStart = menu_options + 1;
  for (int i = 0; i < subCount && menu_options < 96; i++) {
    String rel = subdirs[i].startsWith(rootDir + "/")
                     ? subdirs[i].substring(rootDir.length() + 1)
                     : baseNameOfPath(subdirs[i]);
    if (rel.indexOf('/') >= 0) rel = baseNameOfPath(rel);
    options[menu_options++] = "[D] " + rel;
  }
  int subEnd = subStart + subCount - 1;

  options[menu_options++] = "<- Cancel";
  int cancelIdx = menu_options;

  int sel = show_menu();
  if (sel <= 0 || sel == cancelIdx) return "";
  if (sel == 1) return rootDir;
  if (presetStart > 0 && sel >= presetStart && sel <= presetEnd) {
    String folder = rootDir + "/" + sanitizeAudioName(newPresets[sel - presetStart], "TONE", 16);
    ensureSubdirTree(rootDir, folder);
    return folder;
  }
  if (subCount > 0 && sel >= subStart && sel <= subEnd) {
    return subdirs[sel - subStart];
  }
  return rootDir;
}

enum class SigWave : uint8_t { SINE = 0, SQUARE, RECT, TRIANGLE, SAW_UP, SAW_DOWN, NOISE, COUNT };
enum class SigMod : uint8_t { NONE = 0, AM, FM, COUNT };
enum class SigParam : uint8_t {
  RUN_TOGGLE = 0, DURATION, WAVE, FREQ, MOD_MODE, MOD_RATE, MOD_DEPTH,
  DUTY, GAIN, SAVE_WAV, SAVE_PRESET, LOAD_PRESET, COUNT
};

struct SigGenState {
  String name = "GEN_1";
  SigWave wave = SigWave::SINE;
  SigMod mod = SigMod::NONE;
  float freqHz = 1000.0f, duty = 0.50f, gain = 0.35f, modRateHz = 4.0f, modDepth = 0.25f;
  uint8_t durationSec = 3;
  bool running = false;
  double phase = 0.0, modPhase = 0.0;
  uint32_t rng = 0xA5A51234u;
};

static const char *sigWaveLabel(SigWave w) {
  switch (w) {
    case SigWave::SINE: return "SINE"; case SigWave::SQUARE: return "SQR";
    case SigWave::RECT: return "RECT"; case SigWave::TRIANGLE: return "TRI";
    case SigWave::SAW_UP: return "SAW+"; case SigWave::SAW_DOWN: return "SAW-";
    case SigWave::NOISE: return "NOISE"; default: return "SINE";
  }
}

static inline float sigNextNoise(SigGenState &s) {
  uint32_t x = s.rng; x ^= x << 13; x ^= x >> 17; x ^= x << 5; s.rng = x;
  return (float)((int32_t)x) / 2147483648.0f;
}

static inline float sigEvalWave(SigWave w, double p, SigGenState &s) {
  p = p - floor(p);
  switch (w) {
    case SigWave::SINE: return sinf((float)(p * 2.0 * M_PI));
    case SigWave::SQUARE: return (p < 0.5) ? 1.0f : -1.0f;
    case SigWave::RECT: return (p < s.duty) ? 1.0f : -1.0f;
    case SigWave::TRIANGLE: return (float)(1.0 - 4.0 * fabs(p - 0.5));
    case SigWave::SAW_UP: return (float)(2.0 * p - 1.0);
    case SigWave::SAW_DOWN: return (float)(1.0 - 2.0 * p);
    case SigWave::NOISE: return sigNextNoise(s);
    default: return 0.0f;
  }
}

static void sigRenderChunk(SigGenState &s, int16_t *dst, size_t samples, uint32_t sampleRate) {
  const double invFs = 1.0 / (double)sampleRate, modInc = (double)s.modRateHz * invFs;
  for (size_t i = 0; i < samples; ++i) {
    float lfo = sinf((float)(s.modPhase * 2.0 * M_PI));
    s.modPhase += modInc;
    if (s.modPhase >= 1.0) s.modPhase -= floor(s.modPhase);
    double instFreq = (double)s.freqHz;
    float amScale = 1.0f;
    if (s.mod == SigMod::FM) instFreq = fmax(1.0, instFreq + (instFreq * (double)s.modDepth * 0.5) * (double)lfo);
    else if (s.mod == SigMod::AM) { float d = constrain(s.modDepth, 0.0f, 1.0f); amScale = (1.0f - d) + d * (0.5f * (lfo + 1.0f)); }
    float sample = sigEvalWave(s.wave, s.phase, s) * amScale * s.gain;
    s.phase += instFreq * invFs;
    if (s.phase >= 1.0) s.phase -= floor(s.phase);
    dst[i] = (int16_t)(constrain(sample, -0.90f, 0.90f) * 32767.0f);
  }
}

static bool sigSavePresetToDir(const SigGenState &s, const String &dirIn, String &savedPathOut) {
  if (!ensureSdReadyForAudio()) return false;
  String root = String(AUDIO_SIGGEN_DIR), dir = normalizeSubdir(root, dirIn);
  ensureSubdirTree(root, dir);
  savedPathOut = dir + "/" + sanitizeAudioName(s.name, "GEN_1", 16) + ".txt";
  if (SD.exists(savedPathOut.c_str())) SD.remove(savedPathOut.c_str());
  File f = SD.open(savedPathOut.c_str(), FILE_WRITE);
  if (!f) return false;
  f.println("name: " + sanitizeAudioName(s.name, "GEN_1", 16));
  f.println("freq_hz: " + String(s.freqHz, 2));
  f.println("duration_sec: " + String(s.durationSec));
  f.close();
  digitalWrite(SDCARD_CS, HIGH);
  return true;
}

static bool sigRenderWavToSdInDir(const SigGenState &base, const String &targetDir,
                                  uint32_t seconds, uint32_t sampleRate, String &outPath) {
  bool wasRunning = base.running;
  if (wasRunning) { stopAudioI2s(); resyncAudioControls(); }

  drawStatusCard("STEP 1/4", "SD Mount Check", targetDir, TFT_YELLOW);
  if (!ensureSdReadyForAudio()) { if (wasRunning) initAudioI2s(sampleRate); return false; }

  String root = String(AUDIO_WAV_DIR), dir = normalizeSubdir(root, targetDir);
  ensureSubdirTree(root, dir);

  outPath = "";
  for (int i = 1; i <= 999; i++) {
    char buf[24];
    snprintf(buf, sizeof(buf), "SIG_%03d.wav", i);
    String cand = dir + "/" + String(buf);
    if (!SD.exists(cand.c_str())) { outPath = cand; break; }
  }
  if (outPath.length() == 0) outPath = dir + "/SIG_999.wav";

  drawStatusCard("STEP 2/4", "SD.open FILE_WRITE", outPath, TFT_YELLOW);
  File f = SD.open(outPath.c_str(), FILE_WRITE);
  if (!f) { if (wasRunning) initAudioI2s(sampleRate); return false; }

  const uint32_t totalSamples = seconds * sampleRate;
  const uint32_t expectedDataBytes = totalSamples * sizeof(int16_t);
  drawStatusCard("STEP 3/4", "WAV Header", String(expectedDataBytes) + "B", TFT_YELLOW);
  writeWavHeader(f, sampleRate, 16, 1, expectedDataBytes);

  SigGenState renderState = base;
  renderState.phase = 0.0; renderState.modPhase = 0.0;
  renderState.rng = base.rng ? base.rng : 0xA5A51234u;

  static int16_t buf[256];
  uint32_t remaining = totalSamples;
  bool writeOk = true, drewStep4 = false;

  while (remaining > 0) {
    if (!drewStep4) { drawStatusCard("STEP 4/4", "Writing PCM", outPath, TFT_YELLOW); drewStep4 = true; }
    size_t chunk = min((uint32_t)256, remaining);
    sigRenderChunk(renderState, buf, chunk, sampleRate);
    size_t wantBytes = chunk * sizeof(int16_t);
    if (f.write((const uint8_t *)buf, wantBytes) != wantBytes) { writeOk = false; break; }
    remaining -= chunk;
    if ((remaining & 8191) == 0) { delay(1); yield(); }
  }

  f.close();
  digitalWrite(SDCARD_CS, HIGH);
  if (!writeOk) { SD.remove(outPath.c_str()); if (wasRunning) initAudioI2s(sampleRate); return false; }
  if (wasRunning) initAudioI2s(sampleRate);
  return true;
}

static void siggenHandleSaveWav(const SigGenState &state, String &wavSaveDir, uint32_t sampleRate) {
  static const char *const wavFolderPresets[] = {"SIG", "SWEEP", "LAB", "TONE"};
  String pickedDir = audioPickFolderWithEncoder(String(AUDIO_WAV_DIR), wavSaveDir, true, wavFolderPresets, 4);
  if (pickedDir.length() == 0) return;
  wavSaveDir = pickedDir;
  String wavPath = "";
  if (sigRenderWavToSdInDir(state, wavSaveDir, state.durationSec, sampleRate, wavPath)) {
    drawStatusCard("WAV SAVED", String(state.durationSec) + "s PCM", wavPath, COLOR_TEXT_ACCENT);
  } else {
    drawStatusCard("WAV FAIL", "SD Write Error", wavSaveDir, TFT_YELLOW);
  }
  delay(1000);
}

static void sigDrawGenUi(const SigGenState &s, SigParam selected, bool editMode, float freqStep) {
  safeClearScreen();
  String badge = String((int)selected + 1) + "/" + String((int)SigParam::COUNT);
  drawHeaderBar("SIG GEN", badge);
  const char *labels[] = {
    "Run Audition", "Duration", "Wave", "Freq", "Mod", "LFO Rate",
    "Mod Depth", "Duty", "Gain", "Render WAV", "Save Preset", "Load Preset"
  };
  int startIdx = max(0, min((int)SigParam::COUNT - 5, (int)selected - 2));
  for (int i = 0; i < 5; i++) {
    int idx = startIdx + i;
    SigParam p = (SigParam)idx;
    String label = labels[idx];
    if (p == SigParam::SAVE_WAV) label = "Render " + String(s.durationSec) + "s WAV";
    String line = String(p == selected ? (editMode ? "* " : "> ") : "  ") + label;
    if (p == SigParam::DURATION) line += ": " + String(s.durationSec) + "s";
    if (p == SigParam::FREQ) line += ": " + String(s.freqHz, 0) + "Hz";
    if (p == SigParam::WAVE) line += ": " + String(sigWaveLabel(s.wave));
    if (p == SigParam::MOD_MODE) {
      const char *m = (s.mod == SigMod::AM) ? "AM" : (s.mod == SigMod::FM) ? "FM" : "NONE";
      line += String(": ") + m;
    } else if (p == SigParam::MOD_RATE) {
      line += ": " + String(s.modRateHz, 1) + "Hz";
    } else if (p == SigParam::MOD_DEPTH) {
      line += ": " + String(s.modDepth, 2);
    } else if (p == SigParam::DUTY) {
      line += ": " + String((int)(s.duty * 100.0f)) + "%";
    } else if (p == SigParam::GAIN) {
      line += ": " + String(s.gain, 2);
    }
    drawCleanLine(8, 24 + (i * 18), tft.width() - 16, 16, 1,
                  (p == selected) ? (editMode ? TFT_YELLOW : COLOR_TEXT_ACCENT) : COLOR_TEXT_MAIN,
                  (p == selected) ? COLOR_CARD_BG : COLOR_BG, line);
  }
  (void)freqStep;
}

inline void siggen_tools_menu() {
  static SigGenState state;
  static String saveDir = String(AUDIO_SIGGEN_DIR);
  static String wavSaveDir = String(AUDIO_WAV_DIR);
  static const uint32_t SAMPLE_RATE = 48000;
  static const uint8_t durationPresets[] = {1, 2, 3, 5, 10, 15, 30};
  uint8_t durIdx = 2;
  SigParam selected = SigParam::FREQ;
  bool editMode = false;
  encoder.tick();
  int lastEncPos = encoder.getPosition();
  waitForEncoderRelease(400);

  while (true) {
    if (backButtonPressed()) break;
    int delta = sigReadEncoderDelta(lastEncPos);
    if (isEncoderKeyPressed()) {
      waitForEncoderRelease(800);
      encoder.tick();
      lastEncPos = encoder.getPosition();
      if (selected == SigParam::SAVE_WAV) {
        siggenHandleSaveWav(state, wavSaveDir, SAMPLE_RATE);
      } else if (selected == SigParam::SAVE_PRESET) {
        String p = "";
        sigSavePresetToDir(state, saveDir, p);
        drawStatusCard("SIG SAVED", state.name, p, COLOR_TEXT_ACCENT);
        delay(800);
      } else if (selected == SigParam::RUN_TOGGLE) {
        initAudioI2s(SAMPLE_RATE);
        playDualToneMs(state.freqHz, 0.0f, state.durationSec * 1000UL, state.gain);
        stopAudioI2s();
        resyncAudioControls();
      } else {
        editMode = !editMode;
      }
    } else if (delta != 0) {
      if (editMode) {
        if (selected == SigParam::FREQ) state.freqHz = constrain(state.freqHz + delta * 100.0f, 50.0f, 18000.0f);
        else if (selected == SigParam::DURATION) {
          durIdx = (uint8_t)((durIdx + delta + 7) % 7);
          state.durationSec = durationPresets[durIdx];
        } else if (selected == SigParam::WAVE) {
          state.wave = (SigWave)(((int)state.wave + delta + (int)SigWave::COUNT) % (int)SigWave::COUNT);
        } else if (selected == SigParam::MOD_MODE) {
          state.mod = (SigMod)(((int)state.mod + delta + (int)SigMod::COUNT) % (int)SigMod::COUNT);
        } else if (selected == SigParam::MOD_RATE) {
          state.modRateHz = constrain(state.modRateHz + (delta * 0.5f), 0.1f, 50.0f);
        } else if (selected == SigParam::MOD_DEPTH) {
          state.modDepth = constrain(state.modDepth + (delta * 0.05f), 0.0f, 1.0f);
        } else if (selected == SigParam::DUTY) {
          state.duty = constrain(state.duty + (delta * 0.05f), 0.05f, 0.95f);
        } else if (selected == SigParam::GAIN) {
          state.gain = constrain(state.gain + (delta * 0.05f), 0.05f, 0.90f);
        }
      } else {
        selected = (SigParam)(((int)selected + delta + (int)SigParam::COUNT) % (int)SigParam::COUNT);
      }
    }
    sigDrawGenUi(state, selected, editMode, 100.0f);
    delay(25);
    yield();
  }
  stopAudioI2s();
  resyncAudioControls();
  safeClearScreen();
}

inline void dtmf_tools_menu() {
  static DtmfPreset preset;
  static String presetDir = String(AUDIO_DTMF_DIR);
  static int presetSlot = 0;

  const int itemCount = 9;
  int selected = 0;
  bool editMode = false;

  unsigned long relStart = millis();
  while ((digitalRead(ENCODER_KEY) == LOW || digitalRead(TOP_BUTTON) == LOW) &&
         (millis() - relStart < 600)) {
    delay(10); yield();
  }
  encoder.tick();
  int lastPos = encoder.getPosition();
  bool needsRedraw = true;

  while (true) {
    if (backButtonPressed()) { editMode = false; break; }
    int delta = sigReadEncoderDelta(lastPos);
    if (isEncoderKeyPressed()) {
      waitForEncoderRelease(600);
      encoder.tick();
      lastPos = encoder.getPosition();

      if (selected == 0) {
        playDtmfSequence(preset);
        waitForEncoderRelease(600);
        encoder.tick();
        lastPos = encoder.getPosition();
      } else if (selected == 1) {
        dtmfKeypadPicker(preset);
        encoder.tick();
        lastPos = encoder.getPosition();
      } else if (selected == 2) {
        if (preset.digits.length() > 0) preset.digits.remove(preset.digits.length() - 1);
      } else if (selected == 7) {
        static const char *const dtmfPresets[] = {"DIAL", "CODES", "LAB", "TONE"};
        String pickedDir = audioPickFolderWithEncoder(String(AUDIO_DTMF_DIR), presetDir, true, dtmfPresets, 4);
        if (pickedDir.length() > 0) {
          presetDir = pickedDir;
          String savedPath = "";
          if (dtmfSavePresetToDir(preset, pickedDir, savedPath)) {
            drawStatusCard("DTMF SAVED", preset.name, savedPath, COLOR_TEXT_ACCENT);
          } else {
            drawStatusCard("SAVE FAIL", "Check SD card", pickedDir, TFT_YELLOW);
          }
          delay(900);
        }
      } else if (selected == 8) {
        if (dtmfLoadPresetBrowsed(preset, presetDir)) {
          drawStatusCard("DTMF LOADED", preset.name, preset.digits, COLOR_TEXT_ACCENT);
          delay(800);
        }
      } else {
        editMode = !editMode;
      }
      needsRedraw = true;
    } else if (delta != 0) {
      if (editMode) {
        switch (selected) {
          case 3: preset.toneMs = (uint16_t)constrain((int)preset.toneMs + (delta * 20), 40, 1000); break;
          case 4: preset.gapMs  = (uint16_t)constrain((int)preset.gapMs  + (delta * 20), 0, 1000); break;
          case 5: preset.gain   = constrain(preset.gain + (delta * 0.05f), 0.05f, 0.80f); break;
          case 6:
            presetSlot = (presetSlot + delta + 4) % 4;
            applyDtmfPresetSlot(preset, presetSlot);
            break;
          default: break;
        }
      } else {
        selected = (selected + delta + itemCount) % itemCount;
      }
      needsRedraw = true;
    }

    if (needsRedraw) {
      safeClearScreen();
      drawHeaderBar("DTMF TOOLS", preset.name);
      int startIdx = max(0, min(itemCount - 5, selected - 2));
      for (int i = 0; i < 5; i++) {
        int idx = startIdx + i;
        String line = String(idx == selected ? (editMode ? "* " : "> ") : "  ");
        switch (idx) {
          case 0: line += "Dial: " + preset.digits; break;
          case 1: line += "Add Key"; break;
          case 2: line += "Backspace"; break;
          case 3: line += "Tone: " + String(preset.toneMs) + "ms"; break;
          case 4: line += "Gap: " + String(preset.gapMs) + "ms"; break;
          case 5: line += "Gain: " + String(preset.gain, 2); break;
          case 6: line += "Preset: " + preset.name; break;
          case 7: line += "Save Preset"; break;
          case 8: line += "Load Preset"; break;
          default: break;
        }
        drawCleanLine(8, 24 + (i * 18), tft.width() - 16, 16, 1,
                      (idx == selected) ? (editMode ? TFT_YELLOW : COLOR_TEXT_ACCENT) : COLOR_TEXT_MAIN,
                      (idx == selected) ? COLOR_CARD_BG : COLOR_BG, line);
      }
      needsRedraw = false;
    }
    delay(25);
    yield();
  }
  stopAudioI2s();
  resyncAudioControls();
  safeClearScreen();
}

static bool ultraSavePresetToDir(const UltraPreset &p, const String &dirIn, String &savedPathOut) {
  if (!ensureSdReadyForAudio()) return false;
  String root = String(AUDIO_ULTRA_DIR);
  String dir = normalizeSubdir(root, dirIn);
  ensureSubdirTree(root, dir);

  savedPathOut = dir + "/" + sanitizeAudioName(p.name, "ULTRA_1", 16) + ".txt";
  if (SD.exists(savedPathOut.c_str())) SD.remove(savedPathOut.c_str());

  File f = SD.open(savedPathOut.c_str(), FILE_WRITE);
  if (!f) return false;
  f.println("name: " + sanitizeAudioName(p.name, "ULTRA_1", 16));
  f.println("freq_khz: " + String(p.freqKhz, 2));
  f.println("warble_khz: " + String(p.warbleKhz, 2));
  f.println("pulses: " + String(p.pulses));
  f.println("mode: " + String(p.mode));
  f.println("on_ms: " + String(p.onMs));
  f.println("off_ms: " + String(p.offMs));
  f.close();
  digitalWrite(SDCARD_CS, HIGH);
  return true;
}

static bool ultraParsePresetFile(const String &path, UltraPreset &p) {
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
    if (k == "name") p.name = sanitizeAudioName(v, "ULTRA_1", 16);
    else if (k == "freq_khz") p.freqKhz = constrain(v.toFloat(), 16.0f, 22.0f);
    else if (k == "warble_khz") p.warbleKhz = constrain(v.toFloat(), 0.0f, 3.0f);
    else if (k == "pulses") p.pulses = (uint8_t)constrain(v.toInt(), 1, 20);
    else if (k == "mode") p.mode = (uint8_t)constrain(v.toInt(), 0, 3);
    else if (k == "on_ms") p.onMs = (uint16_t)constrain(v.toInt(), 20, 1000);
    else if (k == "off_ms") p.offMs = (uint16_t)constrain(v.toInt(), 0, 1000);
  }
  f.close();
  digitalWrite(SDCARD_CS, HIGH);
  return true;
}

static bool ultraLoadPresetBrowsed(UltraPreset &p, String &startDir) {
  static String subdirs[32];
  static String files[48];
  const String rootDir = normalizeSubdir(String(AUDIO_ULTRA_DIR), String(AUDIO_ULTRA_DIR));
  String curDir = normalizeSubdir(rootDir, startDir);

  while (true) {
    if (!ensureSdReadyForAudio()) return false;
    ensureSubdirTree(rootDir, curDir);

    int subCount = 0;
    int fileCount = 0;
    File dir = SD.open(curDir.c_str());
    if (dir && dir.isDirectory()) {
      File entry = dir.openNextFile();
      while (entry) {
        String base = baseNameOfPath(String(entry.name()));
        bool isDir = entry.isDirectory();
        entry.close();
        if (base.length() == 0 || base == "." || base == "..") {
          entry = dir.openNextFile();
          continue;
        }
        String full = curDir + "/" + base;
        if (isDir && subCount < 32) subdirs[subCount++] = full;
        else if (!isDir && fileCount < 48) {
          String lower = base;
          lower.toLowerCase();
          if (lower.endsWith(".txt")) files[fileCount++] = full;
        }
        entry = dir.openNextFile();
      }
      dir.close();
    }

    sortPathsByBaseNameAsc(subdirs, subCount);
    sortPathsByBaseNameAsc(files, fileCount);

    bool atRoot = (curDir == rootDir);
    currentScreenTitle = atRoot ? "LOAD ULTRA" : baseNameOfPath(curDir);
    menu_options = 0;

    int upIdx = -1;
    if (!atRoot) { options[menu_options++] = ".. [Up Folder]"; upIdx = menu_options; }

    int dirStart = menu_options + 1;
    for (int i = 0; i < subCount && menu_options < 94; i++) {
      options[menu_options++] = "[D] " + baseNameOfPath(subdirs[i]);
    }
    int dirEnd = dirStart + subCount - 1;

    int fileStart = menu_options + 1;
    for (int i = 0; i < fileCount && menu_options < 98; i++) {
      options[menu_options++] = baseNameOfPath(files[i]);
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
      if (ultraParsePresetFile(files[sel - fileStart], p)) {
        startDir = curDir;
        return true;
      }
      return false;
    }
  }
}

inline void ultra_tools_menu(float &ultraKhz) {
  static UltraPreset preset;
  static String presetDir = String(AUDIO_ULTRA_DIR);
  static int presetSlot = 0;
  preset.freqKhz = ultraKhz;

  const int itemCount = 10;
  int selected = 0;
  bool editMode = false;

  unsigned long relStart = millis();
  while ((digitalRead(ENCODER_KEY) == LOW || digitalRead(TOP_BUTTON) == LOW) &&
         (millis() - relStart < 600)) {
    delay(10);
    yield();
  }

  encoder.tick();
  int lastPos = encoder.getPosition();
  bool needsRedraw = true;

  while (true) {
    if (backButtonPressed()) {
      editMode = false;
      break;
    }

    int delta = sigReadEncoderDelta(lastPos);
    if (isEncoderKeyPressed()) {
      waitForEncoderRelease(600);
      encoder.tick();
      lastPos = encoder.getPosition();

      if (selected == 0) {
        playUltraPreset(preset);
        ultraKhz = preset.freqKhz;
        waitForEncoderRelease(600);
        encoder.tick();
        lastPos = encoder.getPosition();
      } else if (selected == 8) {
        static const char *const ultraPresets[] = {"WHISTLE", "RECALL", "CHIRP", "LAB"};
        String pickedDir = audioPickFolderWithEncoder(String(AUDIO_ULTRA_DIR), presetDir, true, ultraPresets, 4);
        if (pickedDir.length() > 0) {
          presetDir = pickedDir;
          String savedPath = "";
          if (ultraSavePresetToDir(preset, pickedDir, savedPath)) {
            drawStatusCard("ULTRA SAVED", preset.name, savedPath, COLOR_TEXT_ACCENT);
          } else {
            drawStatusCard("SAVE FAIL", "Check SD card", pickedDir, TFT_YELLOW);
          }
          delay(900);
        }
      } else if (selected == 9) {
        if (ultraLoadPresetBrowsed(preset, presetDir)) {
          ultraKhz = preset.freqKhz;
          drawStatusCard("ULTRA LOADED", preset.name, String(preset.freqKhz, 1) + "k", COLOR_TEXT_ACCENT);
          delay(800);
        }
      } else {
        editMode = !editMode;
      }
      needsRedraw = true;
    } else if (delta != 0) {
      if (editMode) {
        switch (selected) {
          case 1:
            preset.freqKhz = constrain(preset.freqKhz + (delta * 0.5f), 16.0f, 22.0f);
            ultraKhz = preset.freqKhz;
            break;
          case 2:
            preset.mode = (uint8_t)((preset.mode + delta + 4) % 4);
            break;
          case 3:
            preset.warbleKhz = constrain(preset.warbleKhz + (delta * 0.1f), 0.0f, 3.0f);
            break;
          case 4:
            preset.pulses = (uint8_t)constrain((int)preset.pulses + delta, 1, 20);
            break;
          case 5:
            preset.onMs = (uint16_t)constrain((int)preset.onMs + (delta * 20), 20, 1000);
            break;
          case 6:
            preset.offMs = (uint16_t)constrain((int)preset.offMs + (delta * 20), 0, 1000);
            break;
          case 7:
            presetSlot = (presetSlot + delta + 4) % 4;
            applyUltraPresetSlot(preset, presetSlot);
            ultraKhz = preset.freqKhz;
            break;
          default:
            break;
        }
      } else {
        selected = (selected + delta + itemCount) % itemCount;
      }
      needsRedraw = true;
    }

    if (needsRedraw) {
      safeClearScreen();
      drawHeaderBar("ULTRA TOOLS", String(preset.freqKhz, 1) + "K");

      int startIdx = max(0, min(itemCount - 5, selected - 2));
      for (int i = 0; i < 5; i++) {
        int idx = startIdx + i;
        String line = String(idx == selected ? (editMode ? "* " : "> ") : "  ");
        switch (idx) {
          case 0: line += "Fire Burst"; break;
          case 1: line += "Freq: " + String(preset.freqKhz, 1) + "k"; break;
          case 2: line += "Mode: " + String(ultraModeLabel(preset.mode)); break;
          case 3: line += "Warble: " + String(preset.warbleKhz, 1) + "k"; break;
          case 4: line += "Pulses: " + String(preset.pulses); break;
          case 5: line += "On Time: " + String(preset.onMs) + "ms"; break;
          case 6: line += "Off Time: " + String(preset.offMs) + "ms"; break;
          case 7: line += "Preset: " + preset.name; break;
          case 8: line += "Save Preset"; break;
          case 9: line += "Load Preset"; break;
          default: break;
        }

        drawCleanLine(8, 24 + (i * 18), tft.width() - 16, 16, 1,
                      (idx == selected) ? (editMode ? TFT_YELLOW : COLOR_TEXT_ACCENT) : COLOR_TEXT_MAIN,
                      (idx == selected) ? COLOR_CARD_BG : COLOR_BG, line);
      }
      needsRedraw = false;
    }

    delay(25);
    yield();
  }

  stopAudioI2s();
  resyncAudioControls();
  safeClearScreen();
}

inline void audio_tools_menu() {
  static float ultraKhz = 18.5f;
  while (true) {
    currentScreenTitle = "AUDIO TOOLS";
    options[0] = "WAV Player";
    options[1] = "WAV Recorder";
    options[2] = "Sonic Sweep 1-21k";
    options[3] = "DTMF Tools";
    options[4] = "Ultra Tools";
    options[5] = "Signal Gen";
    options[6] = "<- Back";
    menu_options = 7;
    delay(120);

    int sel = show_menu();
    if (sel <= 0 || sel == 7) {
      stopAudioI2s();
      resyncAudioControls();
      safeClearScreen();
      return;
    } else if (sel == 1) {
      wav_browser_menu();
    } else if (sel == 2) {
      recordWavToSd();
    } else if (sel == 3) {
      playSonicSweep(1.0f, 21.0f, 2500);
    } else if (sel == 4) {
      dtmf_tools_menu();
    } else if (sel == 5) {
      ultra_tools_menu(ultraKhz);
    } else if (sel == 6) {
      siggen_tools_menu();
    }
  }
}
