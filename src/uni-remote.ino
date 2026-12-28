#include <Arduino.h>
#include <Wire.h>
#include <TFT_eSPI.h>
#include <RotaryEncoder.h>
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_random.h"

#include <iostream>
#include <functional>
#include <vector>
#include <string>
#include "FS.h"
#include "SD.h"
#include "SPI.h"
#include "files/subghz/pins_arduino.h"

#include <IRremoteESP8266.h>
#include <IRrecv.h>
#include <IRsend.h>
#include <IRutils.h>
#include "files/custom_ir.h"
// #include "files/type_convertion.h"

// UI Palette & Layout Constants
#define COLOR_BG          TFT_BLACK
#define COLOR_HEADER_BG   0x0320  // Deep forest green header fill
#define COLOR_ROW_SEL_BG  0x07E0  // Bright green highlight
#define COLOR_ROW_DIM_BG  0x01C0  // Dark green pill fill for selected row
#define COLOR_TEXT_MAIN   TFT_GREEN
#define COLOR_TEXT_ACCENT 0xAFE5  // Soft mint/lime accent
#define COLOR_TEXT_MUTED  0x7BEF  // Muted light grey/green for secondary info
#define COLOR_BORDER      0x04A0  // Subtle green border/divider
#define COLOR_CARD_BG     0x0120  // Dark green status card fill

// App Identity & Version
#define APP_NAME          "UNI-Remote"
#define APP_VERSION       "2026.12.28.1"

// Sonic Probe Feature Toggle (OFF by default)
bool g_sonicProbeEnabled = false;

// BQ27220 Fuel Gauge / I2C Battery Constants
#define BAT_I2C_SDA       8
#define BAT_I2C_SCL       18
#define BQ27220_I2C_ADDR  0x55
#define BQ27220_REG_SOC   0x2C

const int HEADER_HEIGHT = 18;
const int MENU_START_Y  = 22;
const int MENU_ROW_H    = 22;

// Progress bar location (kept clearly below status text and above bottom edge)
int progress_x = 20;
int progress_y = 140;
int progress_width = 240;
int progress_height = 18;

// Main I2C Bus, Main SPI Bus Pins for T-Embed CC1101
#define SPI_SS_PIN 8
#define SPI_MOSI_PIN 9
#define SPI_MISO_PIN 10
#define SPI_SCK_PIN 11

// subghz related includes
#include "files/subghz/RCSwitch.h"

// Board Power & RF Switch Pins
#define BOARD_PWR_EN     15
#define BOARD_LORA_SW1   47
#define BOARD_LORA_SW0   48

// CC1101
#define USE_CC1101_VIA_SPI
#define CC1101_GDO0_PIN_TRANSMIT 3
#define CC1101_GDO0_PIN 3
#define CC1101_GDO2_PIN 38
#define CC1101_SW1_PIN 47
#define CC1101_SW0_PIN 48
#define CC1101_SS_PIN 12
#define CC1101_MISO_PIN SPI_MISO_PIN
#define CC1101_MOSI_PIN SPI_MOSI_PIN
#define CC1101_SCK_PIN SPI_SCK_PIN
#include "files/subghz/config.h"
#include "files/subghz/rf_send.h"
#include "files/subghz/type_convertion.h"
#include "files/subghz/rf_utils.h"

BruceConfig bruceConfig;

static const int kBrowserPageSize = 48;

struct RfCodes2 {
    uint32_t frequency = 0;
    uint64_t key = 0;
    String protocol = "";
    String preset = "";
    String data = "";
    int te = 0;
    std::vector<int> indexed_durations;
    String filepath = "";
    int Bit = 0;
    int BitRAW = 0;
};

struct CapturedSubSignal {
    String name = "RF_001";
    float frequencyMhz = 433.92f;
    String preset = "FuriHalSubGhzPresetOok650Async";
    String protocol = "RAW";
    String rawData = "";
    uint16_t pulseCount = 0;
};

String rf_remote_commands_options[100];
String rf_remote_commands_type[100];
String rf_remote_commands[100][10];
int rf_remote_commands_amounts[100];
int rf_remote_commands_total = 0;

int LED_OFFb = -1;
int irTx = 2; // selecting GPIO pin for IR TX (matches LED / IR_SEND_PIN on T-Embed CC1101)
int irTxRepeats = 0;
static std::vector<IRCode *> codes;

#ifdef IR_RX_PIN
#undef IR_RX_PIN
#endif
#ifdef RXLED
#define IR_RX_PIN RXLED
#else
#define IR_RX_PIN 1
#endif

int irRx = IR_RX_PIN;
const uint16_t kIrCaptureBufferSize = 1024;
const uint8_t kIrCaptureTimeoutMs = 50;
const uint16_t kMaxRawTimings = 350;
IRrecv irrecv(irRx, kIrCaptureBufferSize, kIrCaptureTimeoutMs, true);
decode_results irCaptureResults;
bool irRecvActive = false;

static IRsend &getIrSender() {
  static IRsend sender(irTx);
  static bool initialized = false;
  if (!initialized) {
    sender.begin();
    initialized = true;
  }
  return sender;
}

String currentScreenTitle = APP_NAME;

void test_rotary();
void safeClearScreen();
void drawHeaderBar(const String &title, const String &badge = "");
void drawStatusCard(const String &title, const String &line1, const String &line2 = "", uint16_t accentColor = COLOR_TEXT_MAIN);
void drawIndeterminateBar(int x, int y, int width, int height, int frameStep);
void showStoppedNotice();
void about_menu();
void power_menu();
void enterPowerSaver();
void restartToLauncher();
void ir_capture_menu();
void ir_remotes_browser_menu();
void ir_hub_menu();
void subghz_hub_menu();
void subghz_browser_menu();
void subghz_capture_menu();
static void collectSubdirsIterative(const char *rootPath, String *outDirs, int &outCount, int maxItems, int maxDepth);
String fitTextToWidth(const String &text, int maxWidth, uint8_t textSize);
void drawCleanLine(int x, int y, int w, int h, uint8_t textSize, uint16_t fg, uint16_t bg, const String &text);
static void clearScanArea();
const char* get_filename(const char *path);
void sendIRCommand(IRCode *code);
void sendNECCommand(String address, String command);
void sendNECextCommand(String address, String command);
void sendRC5Command(String address, String command);
void sendRC6Command(String address, String command);
void sendSamsungCommand(String address, String command);
void sendSonyCommand(String address, String command, uint8_t nbits);
void sendKaseikyoCommand(String address, String command);
bool sendDecodedCommand(String protocol, String value, uint8_t bits);
void sendRawCommand(uint16_t frequency, String rawData);
int show_menu();
void uni_rf();
void select_uni_rf(int choice);
void do_rf(String filepath, String command, String type);
bool txSubFile(String filepath);
void sendRfCommand(struct RfCodes2 rfcode);
void RCSwitch_RAW_send(int *ptrtransmittimings);
void listDir(const char * dirname, uint8_t levels);
void listDir1(const char * dirname, uint8_t levels);
void listDir2(const char * dirname, uint8_t levels);
void listDir3(const char * dirname, uint8_t levels);
void get_options(String filepath);
void uni_ir();
void select_uni_ir(int choice);
void do_ir(String filepath, String command);

#define ENCODER_INA 4
#define ENCODER_INB 5
#define ENCODER_KEY 0
#define TOP_BUTTON 6

bool backButtonPressed() {
  static unsigned long lastBackTime = 0;
  if (digitalRead(TOP_BUTTON) == LOW) {
    unsigned long now = millis();
    if (now - lastBackTime > 200) {
      lastBackTime = now;
      unsigned long waitStart = millis();
      while (digitalRead(TOP_BUTTON) == LOW && (millis() - waitStart < 450)) {
        delay(10);
      }
      return true;
    }
  }
  return false;
}

TFT_eSPI tft = TFT_eSPI();
RotaryEncoder encoder(ENCODER_INA, ENCODER_INB, RotaryEncoder::LatchMode::TWO03);

static void setIrReceiveEnabled(bool enable) {
  if (enable) {
    if (!irRecvActive) {
      pinMode(irRx, INPUT);
      irrecv.enableIRIn();
      irrecv.resume();
      irRecvActive = true;
    }
  } else {
    if (irRecvActive) {
      irrecv.disableIRIn();
      irRecvActive = false;
      delay(40);
    }
  }
}

String options[100] = { "Option 1", "Option 2", "Option 3", "Option 4", "option 5", "option 6", "option 7", "Option 8", "Option 10" };
int menu_options = 9;
int menu_x = 8;
int menu_y = MENU_START_Y;
int menu_max_lines = 5;
int menu_textSize = 2;
int menu_textSize_x = 14;
int menu_textSize_y = MENU_ROW_H;

void lockEncoderAfterSelect(unsigned long lockoutMs);
bool encoderClickedDebounced(unsigned long debounceMs, unsigned long lockoutMs);
static unsigned long g_encoderLockoutUntilMs = 0;
/* #define ENCODER_KEY_ACTIVE_STATE HIGH */
#include "files/audio_tools.h"
#include "files/subghz_siggen.h"

// SD Card
#define SDCARD_CS 13
#define SDCARD_MISO 10
#define SDCARD_MOSI 9
#define SDCARD_SCK 11

static void clearScanArea() {
  tft.fillRect(0, HEADER_HEIGHT, tft.width(), tft.height() - HEADER_HEIGHT, COLOR_BG);
}

static bool ensureSdReadyForIr() {
  setIrReceiveEnabled(false);
  pinMode(CC1101_SS_PIN, OUTPUT);
  digitalWrite(CC1101_SS_PIN, HIGH);
  pinMode(SDCARD_CS, OUTPUT);
  digitalWrite(SDCARD_CS, HIGH);
  delay(15);
  SPI.begin(SDCARD_SCK, SDCARD_MISO, SDCARD_MOSI, SDCARD_CS);
  delay(15);
  return SD.begin(SDCARD_CS);
}

static bool ensureSdReadyForRf() {
  setIrReceiveEnabled(false);
  pinMode(CC1101_SS_PIN, OUTPUT);
  digitalWrite(CC1101_SS_PIN, HIGH);
  pinMode(SDCARD_CS, OUTPUT);
  digitalWrite(SDCARD_CS, HIGH);
  delay(15);
  SPI.begin(SDCARD_SCK, SDCARD_MISO, SDCARD_MOSI, SDCARD_CS);
  delay(15);
  return SD.begin(SDCARD_CS);
}

static String sanitizeToken(const String &raw, bool allowUnderscore = true, size_t maxLen = 20) {
  String cleaned = "";
  for (size_t i = 0; i < raw.length() && cleaned.length() < maxLen; i++) {
    char c = raw[i];
    bool isAlphaNum = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9');
    bool isAllowedPunct = (c == '-') || (allowUnderscore && c == '_');
    if (isAlphaNum || isAllowedPunct) {
      cleaned += c;
    } else if (c == ' ') {
      cleaned += '_';
    }
  }
  while (cleaned.length() > 0 && (cleaned.endsWith("_") || cleaned.endsWith("-"))) {
    cleaned.remove(cleaned.length() - 1);
  }
  return cleaned;
}

static String pickNameWithEncoder(const String &headerTitle,
                                  const String &initialValue,
                                  const char *const *presets,
                                  size_t presetCount,
                                  size_t maxLen = 18) {
  static const char charset[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-";
  const int charsetLen = sizeof(charset) - 1;

  String currentName = sanitizeToken(initialValue, true, maxLen);
  if (currentName.length() == 0 && presetCount > 0) {
    currentName = String(presets[0]);
  }
  if (currentName.length() == 0) {
    currentName = "BTN_1";
  }

  int cursorPos = 0;
  bool editCharMode = false;
  static int encPos = 0;
  encoder.tick();
  encPos = encoder.getPosition();

  while (true) {
    safeClearScreen();
    drawHeaderBar(headerTitle, editCharMode ? "CHAR" : "SLOT");

    drawCleanLine(10, 24, tft.width() - 20, 12, 1, COLOR_TEXT_MUTED, COLOR_BG,
                  editCharMode ? "Turn=Char | Press=Lock | TOP=Back" : "Turn=Slot | Press=Edit | TOP=Done");

    int boxX = 10;
    int boxY = 40;
    int boxW = tft.width() - 20;
    int boxH = 34;
    tft.drawRoundRect(boxX, boxY, boxW, boxH, 5, editCharMode ? COLOR_ROW_SEL_BG : COLOR_BORDER);
    tft.fillRoundRect(boxX + 1, boxY + 1, boxW - 2, boxH - 2, 4, COLOR_CARD_BG);
    drawCleanLine(boxX + 8, boxY + 7, boxW - 16, 20, 2, COLOR_TEXT_ACCENT, COLOR_CARD_BG, currentName);

    int slotX = 10 + (cursorPos * 12);
    if (slotX < tft.width() - 18) {
      tft.drawFastHLine(slotX + 8, boxY + boxH - 5, 10, TFT_YELLOW);
    }

    String presetHint = "";
    if (presetCount > 0) {
      presetHint = "Preset: " + String(presets[0]);
      if (presetCount > 1) presetHint += ", " + String(presets[1]);
    }
    drawCleanLine(10, 82, tft.width() - 20, 14, 1, COLOR_TEXT_MAIN, COLOR_BG, presetHint);
    drawCleanLine(10, 100, tft.width() - 20, 14, 1, COLOR_TEXT_MUTED, COLOR_BG, "TOP btn = Confirm & Save");

    bool updated = false;
    while (!updated) {
      encoder.tick();
      int newPos = encoder.getPosition();
      delay(20);

      if (backButtonPressed()) {
        if (editCharMode) {
          editCharMode = false;
          updated = true;
        } else {
          return sanitizeToken(currentName, true, maxLen);
        }
      } else if (encPos != newPos) {
        int delta = (newPos > encPos) ? 1 : -1;
        encPos = newPos;

        if (!editCharMode) {
          int totalSlots = (int)currentName.length() + 1;
          if (totalSlots > (int)maxLen) totalSlots = (int)maxLen;
          cursorPos += delta;
          if (cursorPos < 0) cursorPos = totalSlots - 1;
          if (cursorPos >= totalSlots) cursorPos = 0;
        } else {
          if (cursorPos >= (int)currentName.length() && (int)currentName.length() < (int)maxLen) {
            currentName += "A";
            cursorPos = (int)currentName.length() - 1;
          }
          char curChar = currentName[cursorPos];
          int idx = 0;
          for (int i = 0; i < charsetLen; i++) {
            if (charset[i] == toupper(curChar)) {
              idx = i;
              break;
            }
          }
          idx += delta;
          if (idx < 0) idx = charsetLen - 1;
          if (idx >= charsetLen) idx = 0;
          currentName.setCharAt(cursorPos, charset[idx]);
        }
        updated = true;
      } else if (digitalRead(ENCODER_KEY) == LOW) {
        playSonicWhileHeld();
        if (!editCharMode) {
          editCharMode = true;
        } else {
          editCharMode = false;
          if (cursorPos + 1 < (int)maxLen) {
            cursorPos++;
          }
        }
        updated = true;
      }
    }
  }
}

static float clampCc1101Freq(float freqMhz) {
  if (freqMhz < 300.0f) return 300.0f;
  if (freqMhz > 928.0f) return 928.0f;
  if (freqMhz > 348.0f && freqMhz < 387.0f) {
    return (freqMhz < 367.5f) ? 348.0f : 387.0f;
  }
  if (freqMhz > 464.0f && freqMhz < 779.0f) {
    return (freqMhz < 621.5f) ? 464.0f : 779.0f;
  }
  return freqMhz;
}

static float tuneFrequencyWithEncoder(float currentFreqMhz) {
  static const float commonFreqs[] = {433.92f, 315.00f, 868.35f, 915.00f, 300.00f, 390.00f};
  const int commonCount = sizeof(commonFreqs) / sizeof(commonFreqs[0]);

  float freq = clampCc1101Freq(currentFreqMhz);
  static int encPos = 0;
  encoder.tick();
  encPos = encoder.getPosition();

  while (true) {
    safeClearScreen();
    drawHeaderBar("RF FREQ", "MHZ");

    char freqBuf[24];
    snprintf(freqBuf, sizeof(freqBuf), "%.2f MHz", freq);

    drawCleanLine(10, 24, tft.width() - 20, 12, 1, COLOR_TEXT_MUTED, COLOR_BG,
                  "Turn=+-0.05 | Press=NextPreset | TOP=OK");

    int boxX = 10;
    int boxY = 40;
    int boxW = tft.width() - 20;
    int boxH = 36;
    tft.drawRoundRect(boxX, boxY, boxW, boxH, 5, COLOR_BORDER);
    tft.fillRoundRect(boxX + 1, boxY + 1, boxW - 2, boxH - 2, 4, COLOR_CARD_BG);
    drawCleanLine(boxX + 8, boxY + 8, boxW - 16, 20, 2, COLOR_TEXT_ACCENT, COLOR_CARD_BG, String(freqBuf));

    drawCleanLine(10, 84, tft.width() - 20, 14, 1, COLOR_TEXT_MAIN, COLOR_BG,
                  "Presets: 433.92, 315, 868.35, 915");
    drawCleanLine(10, 102, tft.width() - 20, 14, 1, COLOR_TEXT_MUTED, COLOR_BG,
                  "Bands: 300-348 / 387-464 / 779-928");

    bool changed = false;
    while (!changed) {
      encoder.tick();
      int newPos = encoder.getPosition();
      delay(20);

      if (backButtonPressed()) {
        return freq;
      } else if (encPos != newPos) {
        int delta = (newPos > encPos) ? 1 : -1;
        encPos = newPos;
        float candidate = freq + (delta * 0.05f);
        if (delta > 0 && candidate > 348.0f && candidate < 387.0f) candidate = 387.0f;
        if (delta < 0 && candidate < 387.0f && candidate > 348.0f) candidate = 348.0f;
        if (delta > 0 && candidate > 464.0f && candidate < 779.0f) candidate = 779.0f;
        if (delta < 0 && candidate < 779.0f && candidate > 464.0f) candidate = 464.0f;
        freq = clampCc1101Freq(candidate);
        changed = true;
      } else if (digitalRead(ENCODER_KEY) == LOW) {
        playSonicWhileHeld();
        int nextPresetIdx = 0;
        for (int i = 0; i < commonCount; i++) {
          if (fabsf(freq - commonFreqs[i]) < 0.02f) {
            nextPresetIdx = (i + 1) % commonCount;
            break;
          }
        }
        freq = commonFreqs[nextPresetIdx];
        changed = true;
      }
    }
  }
}

const int MAX_ROOT_ITEMS = 256;
const int MAX_MACRO_FILES = 512;
const int MAX_MACRO_DIRS = 256;

String sd_files[MAX_ROOT_ITEMS];
int sd_files_count = 0;
String sd_files_paths[MAX_ROOT_ITEMS];
int sd_files_paths_count = 0;
String sd_dirs[MAX_ROOT_ITEMS];
int sd_dirs_count = 0;
String sd_dirs_paths[MAX_ROOT_ITEMS];
int sd_dirs_paths_count = 0;

String sd_files1[MAX_MACRO_FILES];
int sd_files_count1 = 0;
String sd_files_paths1[MAX_MACRO_FILES];
int sd_files_paths_count1 = 0;
String sd_dirs1[MAX_MACRO_DIRS];
int sd_dirs_count1 = 0;
String sd_dirs_paths1[MAX_MACRO_DIRS];
int sd_dirs_paths_count1 = 0;

String sd_dirs2[MAX_MACRO_DIRS];
int sd_dirs_count2 = 0;
String sd_dirs_paths2[MAX_MACRO_DIRS];
int sd_dirs_paths_count2 = 0;

String sd_dirs3[MAX_MACRO_DIRS];
int sd_dirs_count3 = 0;
String sd_dirs_paths3[MAX_MACRO_DIRS];
int sd_dirs_paths_count3 = 0;

String remote_commands_options[100];
String remote_commands[100][10];
String remote_commands_type[100];
int remote_commands_amounts[100];
int remote_commands_total = 0;

uint32_t swap32(uint32_t value) {
    return ((value & 0x000000FF) << 24) | ((value & 0x0000FF00) << 8) | ((value & 0x00FF0000) >> 8) |
           ((value & 0xFF000000) >> 24);
}

void showPartitionSummaryCard() {
  const esp_partition_t *running = esp_ota_get_running_partition();
  const esp_partition_t *factory =
      esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, nullptr);
  const esp_partition_t *ota0 =
      esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
  const esp_partition_t *ota1 =
      esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, nullptr);

  char line1[48];
  char line2[48];
  snprintf(line1, sizeof(line1), "RUN:%s(0x%x)",
           running ? running->label : "-", running ? (unsigned)running->address : 0);
  snprintf(line2, sizeof(line2), "F:%s O0:%s O1:%s",
           factory ? factory->label : "none",
           ota0 ? ota0->label : "none",
           ota1 ? ota1->label : "none");

  drawStatusCard("PARTITIONS", line1, line2, COLOR_TEXT_ACCENT);
  delay(3500);
}

void setup() {
  pinMode(BOARD_PWR_EN, OUTPUT);
  digitalWrite(BOARD_PWR_EN, HIGH);
  delay(50);

  pinMode(BOARD_LORA_SW1, OUTPUT);
  pinMode(BOARD_LORA_SW0, OUTPUT);
  digitalWrite(BOARD_LORA_SW1, HIGH);
  digitalWrite(BOARD_LORA_SW0, HIGH);

  tft.init();
  Wire.begin(BAT_I2C_SDA, BAT_I2C_SCL);
  tft.setRotation(3);
  safeClearScreen();
  drawHeaderBar(APP_NAME, "BOOT");

  pinMode(ENCODER_KEY, INPUT_PULLUP);
  pinMode(TOP_BUTTON, INPUT_PULLUP);
  tft.setTextWrap(false, false);

  SPI.begin(SDCARD_SCK, SDCARD_MISO, SDCARD_MOSI, SDCARD_CS);

  pinMode(irTx, OUTPUT);
  digitalWrite(irTx, LOW);
  pinMode(irRx, INPUT);

  bruceConfig.CC1101_bus = {
      (gpio_num_t)CC1101_SCK_PIN,
      (gpio_num_t)CC1101_MISO_PIN,
      (gpio_num_t)CC1101_MOSI_PIN,
      (gpio_num_t)CC1101_SS_PIN,
      (gpio_num_t)CC1101_GDO0_PIN,
      (gpio_num_t)CC1101_GDO2_PIN
  };

  bruceConfig.rfModule = CC1101_SPI_MODULE;
}

void loop() {
  int choice = 0;

  currentScreenTitle = APP_NAME;
  options[0] = "IR Remotes & Capture";
  options[1] = "Sub-GHz Remotes";
  options[2] = "Audio Tools";
  options[3] = g_sonicProbeEnabled ? "Sonic Probe: ON" : "Sonic Probe: OFF";
  options[4] = "Power";
  options[5] = "About";
  options[6] = "Partition table";
  menu_options = 7;

  safeClearScreen();
  choice = show_menu();
  if (choice <= 0) {
    return;
  }

  safeClearScreen();

  if (choice == 1) {
    ir_hub_menu();
  } else if (choice == 2) {
    subghz_hub_menu();
  } else if (choice == 3) {
    audio_tools_menu();
  } else if (choice == 4) {
    g_sonicProbeEnabled = !g_sonicProbeEnabled;
    if (!g_sonicProbeEnabled) {
      stopAudioI2s();
      resyncAudioControls();
    }
    drawStatusCard("SONIC PROBE", g_sonicProbeEnabled ? "Enabled" : "Disabled",
                   "/remotes/sonic/1..64.wav", COLOR_TEXT_ACCENT);
    delay(700);
  } else if (choice == 5) {
    currentScreenTitle = "POWER";
    power_menu();
  } else if (choice == 6) {
    about_menu();
  } else if (choice == 7) {
    showPartitionSummaryCard();
  }

}

void subghz_hub_menu() {
  while (true) {
    currentScreenTitle = "SUB-GHZ MENU";
    options[0] = "Universal remote";
    options[1] = "Sub-GHz Capture";
    options[2] = "Sub-GHz Files";
    options[3] = "Signal Gen";
    options[4] = "<- Back";
    menu_options = 5;

    delay(120);
    int rfChoice = show_menu();
    if (rfChoice <= 0 || rfChoice == 5) {
      safeClearScreen();
      return;
    }

    if (rfChoice == 4) {
      subghz_siggen_menu();
    } else if (rfChoice == 3) {
      subghz_browser_menu();
    } else if (rfChoice == 2) {
      subghz_capture_menu();
    } else if (rfChoice == 1) {
      currentScreenTitle = "SUB-GHZ";
      if (!ensureSdReadyForRf()) {
        drawStatusCard("SUB-GHZ", "No SD Reader", "Check SD card & SPI bus", TFT_YELLOW);
        delay(1500);
      }

      sd_files_count = 0;
      sd_files_paths_count = 0;
      sd_dirs_count = 0;
      sd_dirs_paths_count = 0;
      sd_dirs_count2 = 0;
      sd_dirs_paths_count2 = 0;
      sd_dirs_count3 = 0;
      sd_dirs_paths_count3 = 0;

      uni_rf();
    }
  }
}

void ir_hub_menu() {
  while (true) {
    currentScreenTitle = "IR MENU";
    options[0] = "Universal remote";
    options[1] = "IR Capture";
    options[2] = "Remotes & Buttons";
    options[3] = "<- Back";
    menu_options = 4;

    delay(120);
    int irChoice = show_menu();
    if (irChoice <= 0 || irChoice == 4) {
      safeClearScreen();
      return;
    }

    if (irChoice == 3) {
      ir_remotes_browser_menu();
    } else if (irChoice == 2) {
      ir_capture_menu();
    } else if (irChoice == 1) {
      currentScreenTitle = "IR REMOTE";
      if (!ensureSdReadyForIr()) {
        drawStatusCard("IR REMOTE", "No SD Reader", "Check SD card & SPI bus", TFT_YELLOW);
        delay(1500);
      }
      sd_files_count = 0;
      sd_files_paths_count = 0;
      sd_dirs_count = 0;
      sd_dirs_paths_count = 0;
      sd_dirs_count2 = 0;
      sd_dirs_paths_count2 = 0;
      sd_dirs_count3 = 0;
      sd_dirs_paths_count3 = 0;
      uni_ir();
    }
  }
}

void enterPowerSaver() {
  setIrReceiveEnabled(false);
  drawStatusCard("POWER SAVER", "Sleeping...", "Press top or enc btn to wake", COLOR_TEXT_MAIN);
  delay(400);

  digitalWrite(irTx, LOW);
  digitalWrite(SDCARD_CS, HIGH);
  digitalWrite(CC1101_SS_PIN, HIGH);
  pinMode(TOP_BUTTON, INPUT_PULLUP);
  pinMode(ENCODER_KEY, INPUT_PULLUP);

  unsigned long releaseStart = millis();
  while ((digitalRead(TOP_BUTTON) == LOW || digitalRead(ENCODER_KEY) == LOW) &&
         (millis() - releaseStart < 1200)) {
    delay(15);
  }
  delay(100);

  tft.writecommand(0x10);

  while (true) {
    if (digitalRead(TOP_BUTTON) == LOW || digitalRead(ENCODER_KEY) == LOW) {
      delay(70);
      break;
    }
    delay(70);
  }

  tft.writecommand(0x11);
  delay(120);
  SPI.begin(SDCARD_SCK, SDCARD_MISO, SDCARD_MOSI, SDCARD_CS);
  pinMode(irTx, OUTPUT);
  digitalWrite(irTx, LOW);
  safeClearScreen();

  unsigned long postRelease = millis();
  while ((digitalRead(TOP_BUTTON) == LOW || digitalRead(ENCODER_KEY) == LOW) &&
         (millis() - postRelease < 600)) {
    delay(15);
  }
}

struct BootCandidate {
  const esp_partition_t *part;
  bool validHeader;
  bool isRunning;
};

static int collectBootCandidates(void *outVoid, int maxCount, const esp_partition_t *running) {
  BootCandidate *out = static_cast<BootCandidate *>(outVoid);
  int count = 0;
  esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, nullptr);
  while (it != nullptr && count < maxCount) {
    const esp_partition_t *p = esp_partition_get(it);
    if (p) {
      uint8_t magic = 0;
      bool ok = (esp_partition_read(p, 0, &magic, 1) == ESP_OK) && (magic == 0xE9);
      bool isRun = (running != nullptr && p->address == running->address);
      out[count++] = {p, ok, isRun};
    }
    it = esp_partition_next(it);
  }
  if (it != nullptr) {
    esp_partition_iterator_release(it);
  }
  return count;
}

void boot_app_picker_menu() {
  static BootCandidate candidates[24];
  const esp_partition_t *running = esp_ota_get_running_partition();
  int count = collectBootCandidates(candidates, 24, running);

  if (count == 0) {
    drawStatusCard("BOOT APP", "No Other Apps", "Only running slot found", TFT_YELLOW);
    delay(1400);
    return;
  }

  while (true) {
    currentScreenTitle = "BOOT APP";
    menu_options = 0;
    int shown = (count > 90) ? 90 : count;
    for (int i = 0; i < shown; i++) {
      const esp_partition_t *p = candidates[i].part;
      const char *tag = candidates[i].isRunning ? " [RUN]" : (candidates[i].validHeader ? "" : " [BAD]");
      char buf[48];
      snprintf(buf, sizeof(buf), "%s @0x%X%s",
               p->label, (unsigned)p->address, tag);
      options[menu_options++] = String(buf);
    }
    options[menu_options++] = "<- Back";
    int backIdx = menu_options;

    delay(120);
    int sel = show_menu();
    if (sel <= 0 || sel == backIdx) {
      safeClearScreen();
      return;
    }

    BootCandidate chosen = candidates[sel - 1];
    if (!chosen.validHeader) {
      drawStatusCard("BOOT APP", "Invalid Image", chosen.part->label, TFT_YELLOW);
      delay(1300);
      continue;
    }

    if (!chosen.isRunning) {
      esp_err_t err = esp_ota_set_boot_partition(chosen.part);
      if (err != ESP_OK) {
        drawStatusCard("BOOT APP", "OTA Set Failed", esp_err_to_name(err), TFT_YELLOW);
        delay(1400);
        continue;
      }
    }

/*    esp_err_t err = esp_ota_set_boot_partition(chosen.part);
    if (err != ESP_OK) {
      drawStatusCard("BOOT APP", "OTA Set Failed", esp_err_to_name(err), TFT_YELLOW);
      delay(1400);
      continue;
    } */

    drawStatusCard("BOOT APP", "Switching...", chosen.part->label, COLOR_TEXT_ACCENT);
    delay(800);

    setIrReceiveEnabled(false);
    stopAudioI2s();
    digitalWrite(irTx, LOW);
    digitalWrite(SDCARD_CS, HIGH);
    digitalWrite(CC1101_SS_PIN, HIGH);
    SD.end();
    SPI.end();
    delay(40);
    ESP.restart();
  }
}

static bool switchToLauncherPartition() {
  const esp_partition_t *launcher =
      esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, nullptr);
  if (!launcher) {
    launcher = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
  }
  if (!launcher) {
    return false;
  }
  return esp_ota_set_boot_partition(launcher) == ESP_OK;
}

void restartToLauncher() {
  setIrReceiveEnabled(false);
  stopAudioI2s();

  const esp_partition_t *running = esp_ota_get_running_partition();
  String fromLabel = running ? String(running->label) : String("unknown");

  const esp_partition_t *launcher =
      esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, "app0");
  if (!launcher) {
    launcher = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "app0");
  }

  bool switched = (launcher && esp_ota_set_boot_partition(launcher) == ESP_OK);

  // Draw before tearing down SPI/SD so the final card actually renders
  if (switched) {
    drawStatusCard("LAUNCHER", "Slot set", fromLabel + " -> app0", COLOR_TEXT_ACCENT);
    delay(1200);
  } else {
    drawStatusCard("LAUNCHER", "app0 not found", "From " + fromLabel + " | reboot", TFT_YELLOW);
    delay(1500);
  }

  digitalWrite(irTx, LOW);
  digitalWrite(SDCARD_CS, HIGH);
  digitalWrite(CC1101_SS_PIN, HIGH);
  SD.end();
  SPI.end();
  delay(40);

  ESP.restart();
}

void power_menu() {
  while (true) {
    currentScreenTitle = "POWER";
    options[0] = "Power Saver (Sleep)";
    options[1] = "Restart (Launcher)";
    options[2] = "Switch to another app";
    options[3] = "<- Back";
    menu_options = 4;

    delay(150);
    safeClearScreen();
    int pChoice = show_menu();

    if (pChoice <= 0 || pChoice == 4) {
      safeClearScreen();
      return;
    }
    if (pChoice == 1) {
      enterPowerSaver();
    }
    if (pChoice == 2) {
      restartToLauncher();
    }
    if (pChoice == 3) {
      boot_app_picker_menu();
    }
  }
}

static void drawMenuRow(int rowIndex, bool isSelected, const String &label) {
  int y = MENU_START_Y + (rowIndex * MENU_ROW_H);
  int x = menu_x;
  int w = tft.width() - (menu_x * 2);
  int h = MENU_ROW_H - 2;

  tft.fillRect(x, y, w, MENU_ROW_H, COLOR_BG);

  if (label.length() == 0) {
    return;
  }

  uint16_t bg = isSelected ? COLOR_ROW_DIM_BG : COLOR_BG;
  uint16_t fg = isSelected ? COLOR_TEXT_ACCENT : COLOR_TEXT_MAIN;

  if (isSelected) {
    tft.fillRoundRect(x, y, w, h, 4, COLOR_ROW_DIM_BG);
    tft.drawRoundRect(x, y, w, h, 4, COLOR_ROW_SEL_BG);
  }

  String prefix = isSelected ? "> " : "  ";
  String fittedLabel = fitTextToWidth(label, w - 28, menu_textSize);
  tft.setTextSize(menu_textSize);
  tft.setTextColor(fg, bg);
  tft.setCursor(x + 6, y + 3);
  tft.print(prefix + fittedLabel);
}

static void syncMenuWindow(int selectedIdx, int totalOptions, int maxLines, int &menuTop, int &menuPointer) {
  if (totalOptions <= 0) {
    menuTop = 0;
    menuPointer = 1;
    return;
  }

  if (selectedIdx < 1) selectedIdx = 1;
  if (selectedIdx > totalOptions) selectedIdx = totalOptions;

  if (totalOptions <= maxLines) {
    menuTop = 0;
    menuPointer = selectedIdx;
    return;
  }

  int maxTop = totalOptions - maxLines;
  if (selectedIdx <= menuTop + 1) {
    menuTop = selectedIdx - 1;
  } else if (selectedIdx >= menuTop + maxLines) {
    menuTop = selectedIdx - maxLines;
  }

  if (menuTop < 0) menuTop = 0;
  if (menuTop > maxTop) menuTop = maxTop;
  menuPointer = selectedIdx - menuTop;
}

void lockEncoderAfterSelect(unsigned long lockoutMs = 220) {
  g_encoderLockoutUntilMs = millis() + lockoutMs;
}

bool encoderClickedDebounced(unsigned long debounceMs = 35,
                             unsigned long lockoutMs = 220) {
  unsigned long now = millis();
  if (now < g_encoderLockoutUntilMs) return false;
  if (digitalRead(ENCODER_KEY) != LOW) return false;

  delay(debounceMs);
  if (digitalRead(ENCODER_KEY) != LOW) return false;

  unsigned long start = millis();
  while (digitalRead(ENCODER_KEY) == LOW && (millis() - start < 1500)) {
    delay(10);
    yield();
  }
  delay(25);
  g_encoderLockoutUntilMs = millis() + lockoutMs;
  return true;
}

int show_menu() {
  static int pos = 0;
  int val2 = -1;

  if (menu_options <= 0) {
    return -1;
  }

  int selectedIdx = 1;
  int menu_top = 0;
  int menu_pointer = 1;
  syncMenuWindow(selectedIdx, menu_options, menu_max_lines, menu_top, menu_pointer);

  int prev_top = -1;
  int prev_pointer = -1;
  int i;
  int selected = 0;
  int user_input = 0;
  bool fullRedraw = true;
  encoder.tick();
  pos = encoder.getPosition();
  int newPos = pos;

  safeClearScreen();
  drawHeaderBar(currentScreenTitle);

  while (selected == 0) {
    yield();
    if (fullRedraw || menu_top != prev_top) {
      for (i = 0; i <= (menu_max_lines - 1); i++) {
        int optIdx = menu_top + i;
        bool active = ((i + 1) == menu_pointer) && (optIdx < menu_options);
        if (optIdx < menu_options) {
          drawMenuRow(i, active, options[optIdx]);
        } else {
          drawMenuRow(i, false, "");
        }
      }
      prev_top = menu_top;
      prev_pointer = menu_pointer;
      fullRedraw = false;
    } else if (menu_pointer != prev_pointer) {
      int oldRow = prev_pointer - 1;
      int newRow = menu_pointer - 1;
      if (oldRow >= 0 && oldRow < menu_max_lines && (menu_top + oldRow) < menu_options) {
        drawMenuRow(oldRow, false, options[menu_top + oldRow]);
      }
      if (newRow >= 0 && newRow < menu_max_lines && (menu_top + newRow) < menu_options) {
        drawMenuRow(newRow, true, options[menu_top + newRow]);
      }
      prev_pointer = menu_pointer;
    }

    user_input = 0;
    while (user_input == 0) {
      encoder.tick();
      newPos = encoder.getPosition();
      delay(20);

      if (backButtonPressed()) {
        return -1;
      }

      if (pos != newPos) {
        int delta = (newPos > pos) ? 1 : -1;
        if (delta < 0) {
          selectedIdx = (selectedIdx <= 1) ? menu_options : (selectedIdx - 1);
        } else {
          selectedIdx = (selectedIdx >= menu_options) ? 1 : (selectedIdx + 1);
        }
        syncMenuWindow(selectedIdx, menu_options, menu_max_lines, menu_top, menu_pointer);
        pos = newPos;
        user_input = 1;
      }

      /* val2 = digitalRead(ENCODER_KEY);
      if (val2 == 0) {
        playSonicWhileHeld();
        selected = selectedIdx;
        val2 = -1;
        user_input = 1;
      } */
      
      /* val2 = digitalRead(ENCODER_KEY);
      if (val2 == 0) {
        if (g_sonicProbeEnabled) {
          playSonicWhileHeld();
        }
        if (encoderClickedDebounced(35, 220)) {
          selected = selectedIdx;
          val2 = -1;
          user_input = 1;
        }
      } */

      val2 = digitalRead(ENCODER_KEY);
      if (val2 == 0 && millis() >= g_encoderLockoutUntilMs) {
        delay(35);
        if (digitalRead(ENCODER_KEY) == LOW) {
          if (g_sonicProbeEnabled) {
            playSonicWhileHeld();
          }
          waitForEncoderRelease(1500);
          delay(25);
          lockEncoderAfterSelect(220);
          selected = selectedIdx;
          val2 = -1;
          user_input = 1;
        }
      }
    }
  }
  lockEncoderAfterSelect(220);
  return (selected);
}

int uni_remote() {
  return 0;
}

void uni_ir() {
  int i;
  int choice = 0;

  currentScreenTitle = "IR REMOTE";
  safeClearScreen();
  drawHeaderBar("IR REMOTE", "SCAN");
  tft.fillRect(0, HEADER_HEIGHT, tft.width(), tft.height() - HEADER_HEIGHT, COLOR_BG);
  listDir("/remotes/ir", 0);

  if (sd_dirs_count > 0) {
    while (true) {
      currentScreenTitle = "IR SETS";
      menu_options = 0;
      for (i = 0; i < sd_dirs_count && menu_options < 95; i++) {
        options[menu_options] = sd_dirs[i];
        menu_options++;
      }
      options[menu_options] = "<- Back";
      int backOptionIndex = menu_options + 1;
      menu_options++;

      delay(150);
      choice = show_menu();

      if (choice <= 0 || choice == backOptionIndex) {
        safeClearScreen();
        return;
      }
      select_uni_ir(choice);
    }
  }
}

void select_uni_ir(int choice) {
  int i;
  int x;
  int choice2;
  int frameCounter = 0;
  unsigned long lastMoveTime = 0;

  if (choice < 1 || choice > sd_dirs_count) {
    return;
  }

  String selectedDirName = sd_dirs[choice - 1];
  String baseDir = "/remotes/ir/" + selectedDirName;
  String settingsPath = "/remotes/settings/ir/" + selectedDirName;

  safeClearScreen();
  currentScreenTitle = selectedDirName;
  drawHeaderBar(currentScreenTitle, "LOAD");

  if (!ensureSdReadyForIr()) {
    drawStatusCard(currentScreenTitle, "No SD Reader", "Check SD card", TFT_YELLOW);
    delay(1200);
    return;
  }

  if (SD.exists(settingsPath.c_str())) {
    sd_files_count1 = 0;
    sd_files_paths_count1 = 0;
    sd_dirs_count1 = 0;
    sd_dirs_paths_count1 = 0;
    sd_dirs_count2 = 0;
    sd_dirs_paths_count2 = 0;
    sd_dirs_count3 = 0;
    sd_dirs_paths_count3 = 0;

    listDir1(baseDir.c_str(), 0);
    if (backButtonPressed()) { showStoppedNotice(); return; }
    delay(25);

    int initDirs1 = sd_dirs_count1;
    if (initDirs1 > 0) {
      for (i = 0; i < initDirs1; i++) {
        if (sd_dirs_paths1[i].length() > 0) {
          listDir2(sd_dirs_paths1[i].c_str(), 0);
          delay(20);
        }
        if (backButtonPressed()) { showStoppedNotice(); return; }
      }
    }
    int initDirs2 = sd_dirs_count2;
    if (initDirs2 > 0) {
      for (i = 0; i < initDirs2; i++) {
        if (sd_dirs_paths2[i].length() > 0) {
          listDir3(sd_dirs_paths2[i].c_str(), 0);
          delay(20);
        }
        if (backButtonPressed()) { showStoppedNotice(); return; }
      }
    }

    delay(40);
    yield();
    get_options(settingsPath);
    if (remote_commands_total <= 0) {
      drawStatusCard(currentScreenTitle, "Empty Macro Set", settingsPath, TFT_YELLOW);
      delay(1200);
      return;
    }

    while (true) {
      currentScreenTitle = "IR ACTIONS";
      menu_options = 0;
      for (i = 0; i < remote_commands_total && menu_options < 95; i++) {
        options[menu_options] = remote_commands_options[i + 1];
        menu_options++;
      }
      options[menu_options] = "<- Back";
      int backOptionIndex = menu_options + 1;
      menu_options++;

      delay(150);
      choice2 = show_menu();
      if (choice2 <= 0 || choice2 == backOptionIndex) {
        safeClearScreen();
        return;
      }

      safeClearScreen();
      drawHeaderBar("IR TX", "ACTIVE");
      bool abortRoutine = false;
      if (sd_files_paths_count1 > 0) {
        for (i = 0; i < sd_files_paths_count1 && !abortRoutine; i++) {
          if (sd_files_paths1[i].length() == 0) continue;
          drawCleanLine(10, 24, tft.width() - 20, 12, 1, COLOR_TEXT_MUTED, COLOR_BG, "File: " + sd_files_paths1[i]);

          for (x = 1; x <= remote_commands_amounts[choice2]; x++) {
            if (backButtonPressed()) { abortRoutine = true; break; }

            drawCleanLine(10, 38, tft.width() - 20, 12, 1, COLOR_TEXT_ACCENT, COLOR_BG, "Cmd : " + remote_commands[choice2][x]);

            do_ir(sd_files_paths1[i], remote_commands[choice2][x]);
            if (backButtonPressed()) { abortRoutine = true; break; }

            delay(40);
            if (millis() - lastMoveTime > 45) {
              drawIndeterminateBar(progress_x, progress_y, progress_width, progress_height, frameCounter);
              frameCounter += 4;
              lastMoveTime = millis();
            }
            delay(40);
          }
        }
      }

      digitalWrite(irTx, LOW);
      digitalWrite(CC1101_SS_PIN, HIGH);
      digitalWrite(SDCARD_CS, HIGH);

      if (abortRoutine) {
        showStoppedNotice();
      } else {
        safeClearScreen();
      }
    }
  } else {
    drawStatusCard(currentScreenTitle, "No Macro Set", settingsPath, TFT_YELLOW);
    delay(1200);
  }
}

void listDir(const char * dirname, uint8_t levels) {
  (void)levels;
  int frameCounter = 0;
  unsigned long lastMoveTime = 0;
  File root = SD.open(dirname);
  if (!root || !root.isDirectory()) {
    if (root) root.close();
    drawStatusCard(currentScreenTitle, "Open Failed", dirname, TFT_YELLOW);
    delay(1500);
    return;
  }

  File file = root.openNextFile();
  while (file) {
    yield();
    if (backButtonPressed()) { file.close(); root.close(); return; }
    String rawName = String(file.name());
    String fPath = String(file.path());
    bool isDir = file.isDirectory();
    file.close();

    int slashIdx = rawName.lastIndexOf('/');
    String fName = (slashIdx >= 0) ? rawName.substring(slashIdx + 1) : rawName;
    if (fName.length() == 0 || fName == "." || fName == "..") {
      file = root.openNextFile();
      continue;
    }
    if (fPath.length() == 0) {
      fPath = String(dirname);
      if (!fPath.endsWith("/")) fPath += "/";
      fPath += fName;
    }

    if (isDir) {
      if (sd_dirs_count < MAX_ROOT_ITEMS) {
        sd_dirs[sd_dirs_count] = fName;
        sd_dirs_count++;
      }
      if (sd_dirs_paths_count < MAX_ROOT_ITEMS) {
        sd_dirs_paths[sd_dirs_paths_count] = fPath;
        sd_dirs_paths_count++;
      }
      drawCleanLine(12, 34, tft.width() - 24, 22, 2, COLOR_TEXT_MAIN, COLOR_BG, fName);
      delay(30);
    } else {
      if (sd_files_count < MAX_ROOT_ITEMS) {
        sd_files[sd_files_count] = fName;
        sd_files_count++;
      }
      if (sd_files_paths_count < MAX_ROOT_ITEMS) {
        sd_files_paths[sd_files_paths_count] = fPath;
        sd_files_paths_count++;
      }
      drawCleanLine(12, 66, tft.width() - 24, 14, 1, COLOR_TEXT_MUTED, COLOR_BG, fPath);
      delay(30);
    }
    if (millis() - lastMoveTime > 45) {
      drawIndeterminateBar(progress_x, progress_y, progress_width, progress_height, frameCounter);
      frameCounter += 4;
      lastMoveTime = millis();
    }
    file = root.openNextFile();
  }
  root.close();
}

static void appendChildPath(char *outBuf, size_t outSize, const char *parent, const char *child) {
  if (!outBuf || outSize == 0) return;
  size_t pLen = parent ? strlen(parent) : 0;
  size_t cLen = child ? strlen(child) : 0;
  bool needSlash = (pLen > 0 && parent[pLen - 1] != '/');
  size_t pos = 0;

  for (size_t i = 0; i < pLen && pos + 1 < outSize; i++) outBuf[pos++] = parent[i];
  if (needSlash && pos + 1 < outSize) outBuf[pos++] = '/';
  for (size_t i = 0; i < cLen && pos + 1 < outSize; i++) outBuf[pos++] = child[i];
  outBuf[pos] = '\0';
}

static void scanMacroLevel(const char *dirname, int level, int &frameCounter, unsigned long &lastMoveTime) {
  if (!dirname || dirname[0] == '\0') return;
  File dir = SD.open(dirname);
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    return;
  }

  if (level == 1) {
    clearScanArea();
    drawCleanLine(10, 24, tft.width() - 20, 12, 1, COLOR_TEXT_ACCENT, COLOR_BG, String("Scanning: ") + dirname);
  }

  static char fullPathBuf[160];
  int seenCount = 0;

  File file = dir.openNextFile();
  while (file) {
    yield();
    if (backButtonPressed()) {
      file.close();
      dir.close();
      return;
    }

    const char *rawPtr = file.name();
    bool isDir = file.isDirectory();
    file.close();

    const char *slash = rawPtr ? strrchr(rawPtr, '/') : nullptr;
    const char *fName = slash ? (slash + 1) : (rawPtr ? rawPtr : "");

    if (fName[0] == '\0' || strcmp(fName, ".") == 0 || strcmp(fName, "..") == 0) {
      delay(10);
      file = dir.openNextFile();
      continue;
    }

    appendChildPath(fullPathBuf, sizeof(fullPathBuf), dirname, fName);
    seenCount++;

    if (isDir) {
      if (level == 1 && sd_dirs_count1 < MAX_MACRO_DIRS) {
        sd_dirs1[sd_dirs_count1] = fName;
        sd_dirs_paths1[sd_dirs_count1] = fullPathBuf;
        sd_dirs_count1++;
      } else if (level == 2 && sd_dirs_count2 < MAX_MACRO_DIRS) {
        sd_dirs2[sd_dirs_count2] = fName;
        sd_dirs_paths2[sd_dirs_count2] = fullPathBuf;
        sd_dirs_count2++;
      } else if (level == 3 && sd_dirs_count3 < MAX_MACRO_DIRS) {
        sd_dirs3[sd_dirs_count3] = fName;
        sd_dirs_paths3[sd_dirs_count3] = fullPathBuf;
        sd_dirs_count3++;
      }

      if (seenCount == 1 || (seenCount % 8) == 0) {
        drawCleanLine(12, 42, tft.width() - 24, 18, 2, COLOR_TEXT_MAIN, COLOR_BG, fName);
      }
      delay(15);
    } else {
      if (sd_files_count1 < MAX_MACRO_FILES) {
        sd_files1[sd_files_count1] = fName;
        sd_files_paths1[sd_files_count1] = fullPathBuf;
        sd_files_count1++;
      }
      if (sd_files_paths_count1 < MAX_MACRO_FILES) {
        sd_files_paths1[sd_files_paths_count1] = fullPathBuf;
        sd_files_paths_count1++;
      }

      if (seenCount == 1 || (seenCount % 8) == 0) {
        drawCleanLine(12, 66, tft.width() - 24, 14, 1, COLOR_TEXT_MUTED, COLOR_BG, fName);
      }
      delay(15);
    }

    if (millis() - lastMoveTime > 45) {
      drawIndeterminateBar(progress_x, progress_y, progress_width, progress_height, frameCounter);
      frameCounter += 4;
      lastMoveTime = millis();
    }

    file = dir.openNextFile();
  }

  dir.close();
  delay(15);
}

void listDir1(const char * dirname, uint8_t levels) {
  (void)levels;
  int fc = 0;
  unsigned long lm = 0;
  scanMacroLevel(dirname, 1, fc, lm);
}

void listDir2(const char * dirname, uint8_t levels) {
  (void)levels;
  int fc = 0;
  unsigned long lm = 0;
  scanMacroLevel(dirname, 2, fc, lm);
}

void listDir3(const char * dirname, uint8_t levels) {
  (void)levels;
  int fc = 0;
  unsigned long lm = 0;
  scanMacroLevel(dirname, 3, fc, lm);
}

void get_options(String filepath) {
  File databaseFile = SD.open((filepath).c_str(), FILE_READ);
  if (!databaseFile) {
    remote_commands_total = 0;
    drawStatusCard(currentScreenTitle, "Config Failed", filepath, TFT_YELLOW);
    delay(1500);
    return;
  }
  String line;
  String txt;
  remote_commands_total = 0;
  for (int k = 0; k < 100; k++) {
    remote_commands_amounts[k] = 0;
    remote_commands_options[k] = "";
    remote_commands_type[k] = "";
  }
  while (databaseFile.available() && remote_commands_total < 50) {
    yield();
    line = databaseFile.readStringUntil('\n');
    if (line.endsWith("\r")) line.remove(line.length() - 1);
    int colonIdx = line.indexOf(":");
    txt = (colonIdx >= 0) ? line.substring(colonIdx + 1) : "";
    txt.trim();
    if (line.startsWith("option:")) {
      remote_commands_total++;
      remote_commands_amounts[remote_commands_total] = 0;
      remote_commands_options[remote_commands_total] = txt;
    }
    if (line.startsWith("command:") && remote_commands_total > 0 && remote_commands_amounts[remote_commands_total] < 9) {
      remote_commands_amounts[remote_commands_total]++;
      remote_commands[remote_commands_total][remote_commands_amounts[remote_commands_total]] = txt;
    }
    if (line.startsWith("type:") && remote_commands_total > 0) {
      remote_commands_type[remote_commands_total] = txt;
    }
  }
  databaseFile.close();
}

void resetCodesArray() {
  for (auto code : codes) { delete code; }
  codes.clear();
}

static void countFolderEntries(const String &dirPath, const char *extFilter,
                               int &outSubdirs, int &outFiles) {
  outSubdirs = 0;
  outFiles = 0;
  if (dirPath.length() == 0) return;

  delay(1);
  File dir = SD.open(dirPath.c_str());
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    return;
  }

  String wantExt = extFilter ? String(extFilter) : String("");
  wantExt.toLowerCase();

  File entry = dir.openNextFile();
  while (entry) {
    String rawName = String(entry.name());
    bool isDir = entry.isDirectory();
    entry.close();

    int slashIdx = rawName.lastIndexOf('/');
    String baseName = (slashIdx >= 0) ? rawName.substring(slashIdx + 1) : rawName;
    if (baseName.length() == 0 || baseName == "." || baseName == "..") {
      entry = dir.openNextFile();
      continue;
    }

    if (isDir) {
      outSubdirs++;
    } else if (wantExt.length() > 0) {
      String lower = baseName;
      lower.toLowerCase();
      if (lower.endsWith(wantExt)) {
        outFiles++;
      }
    }
    entry = dir.openNextFile();
  }
  dir.close();
}

static void scanCurrentIrFolder(const String &dirPath,
                                String *outSubdirs, int &outSubdirCount, int maxSubdirs, int startSubdirOffset,
                                String *outFiles, int &outFileCount, int maxFiles, int startFileOffset) {
  outSubdirCount = 0;
  outFileCount = 0;
  if (dirPath.length() == 0) return;

  delay(1);
  File dir = SD.open(dirPath.c_str());
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    return;
  }

  int seenSubdirs = 0;
  int seenFiles = 0;

  File entry = dir.openNextFile();
  while (entry && (outSubdirCount < maxSubdirs || outFileCount < maxFiles)) {
    String rawName = String(entry.name());
    bool isDir = entry.isDirectory();
    entry.close();

    int slashIdx = rawName.lastIndexOf('/');
    String baseName = (slashIdx >= 0) ? rawName.substring(slashIdx + 1) : rawName;
    if (baseName.length() == 0 || baseName == "." || baseName == "..") {
      entry = dir.openNextFile();
      continue;
    }

    String fullPath = dirPath;
    if (!fullPath.endsWith("/")) fullPath += "/";
    fullPath += baseName;

    if (isDir) {
      if (seenSubdirs >= startSubdirOffset && outSubdirCount < maxSubdirs) {
        outSubdirs[outSubdirCount++] = fullPath;
      }
      seenSubdirs++;
    } else {
      String lower = baseName;
      lower.toLowerCase();
      if (lower.endsWith(".ir")) {
        if (seenFiles >= startFileOffset && outFileCount < maxFiles) {
          outFiles[outFileCount++] = fullPath;
        }
        seenFiles++;
      }
    }
    entry = dir.openNextFile();
  }
  dir.close();
}

static void scanCurrentSubghzFolder(const String &dirPath,
                                    String *outSubdirs, int &outSubdirCount, int maxSubdirs, int startSubdirOffset,
                                    String *outFiles, int &outFileCount, int maxFiles, int startFileOffset) {
  outSubdirCount = 0;
  outFileCount = 0;
  if (dirPath.length() == 0) return;

  delay(1);
  File dir = SD.open(dirPath.c_str());
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    return;
  }

  int seenSubdirs = 0;
  int seenFiles = 0;

  File entry = dir.openNextFile();
  while (entry && (outSubdirCount < maxSubdirs || outFileCount < maxFiles)) {
    String rawName = String(entry.name());
    bool isDir = entry.isDirectory();
    entry.close();

    int slashIdx = rawName.lastIndexOf('/');
    String baseName = (slashIdx >= 0) ? rawName.substring(slashIdx + 1) : rawName;
    if (baseName.length() == 0 || baseName == "." || baseName == "..") {
      entry = dir.openNextFile();
      continue;
    }

    String fullPath = dirPath;
    if (!fullPath.endsWith("/")) fullPath += "/";
    fullPath += baseName;

    if (isDir) {
      if (seenSubdirs >= startSubdirOffset && outSubdirCount < maxSubdirs) {
        outSubdirs[outSubdirCount++] = fullPath;
      }
      seenSubdirs++;
    } else {
      String lower = baseName;
      lower.toLowerCase();
      if (lower.endsWith(".sub")) {
        if (seenFiles >= startFileOffset && outFileCount < maxFiles) {
          outFiles[outFileCount++] = fullPath;
        }
        seenFiles++;
      }
    }
    entry = dir.openNextFile();
  }
  dir.close();
}

static void subghz_file_action_menu(const String &filepath) {
  String baseName = String(get_filename(filepath.c_str()));

  while (true) {
    currentScreenTitle = baseName;
    options[0] = "Transmit Signal";
    options[1] = "<- Back";
    menu_options = 2;

    delay(120);
    int sel = show_menu();
    if (sel <= 0 || sel == 2) {
      safeClearScreen();
      return;
    }

    if (sel == 1) {
      if (!ensureSdReadyForRf()) {
        drawStatusCard("SUB-GHZ TX", "No SD Reader", "Check SD card", TFT_YELLOW);
        delay(1200);
        continue;
      }

      safeClearScreen();
      drawHeaderBar("SUB-GHZ TX", "ACTIVE");
      drawCleanLine(10, 26, tft.width() - 20, 18, 2, COLOR_TEXT_ACCENT, COLOR_BG, baseName);
      drawCleanLine(10, 50, tft.width() - 20, 14, 1, COLOR_TEXT_MUTED, COLOR_BG, "Transmitting .sub...");
      txSubFile(filepath);
      digitalWrite(CC1101_SS_PIN, HIGH);
      digitalWrite(SDCARD_CS, HIGH);
      delay(220);
    }
  }
}

void subghz_browser_menu() {
  static String curSubdirs[kBrowserPageSize];
  static String curFiles[kBrowserPageSize];
  String currentDir = "/remotes/subghz";
  int page = 0;

  while (true) {
    drawStatusCard("SUB-GHZ", "Scanning...", get_filename(currentDir.c_str()), COLOR_TEXT_MAIN);

    if (!ensureSdReadyForRf()) {
      drawStatusCard("SUB-GHZ", "No SD Reader", "Check SD card", TFT_YELLOW);
      delay(1300);
      return;
    }

    if (!SD.exists("/remotes")) SD.mkdir("/remotes");
    if (!SD.exists("/remotes/subghz")) SD.mkdir("/remotes/subghz");
    if (!SD.exists(currentDir.c_str())) {
      currentDir = "/remotes/subghz";
      page = 0;
    }

    int totalSubdirs = 0;
    int totalFiles = 0;
    countFolderEntries(currentDir, ".sub", totalSubdirs, totalFiles);

    int subOffset = page * kBrowserPageSize;
    if (subOffset >= totalSubdirs && totalSubdirs > 0) {
      page = 0;
      subOffset = 0;
    }

    int subCount = 0;
    int fileCount = 0;
    scanCurrentSubghzFolder(currentDir,
                            curSubdirs, subCount, kBrowserPageSize, subOffset,
                            curFiles, fileCount, kBrowserPageSize, 0);

    bool atRoot = (currentDir == "/remotes/subghz");
    String folderLabel = atRoot ? "RF ROOT" : String(get_filename(currentDir.c_str()));
    int totalPages = (totalSubdirs > 0) ? ((totalSubdirs + kBrowserPageSize - 1) / kBrowserPageSize) : 1;
    currentScreenTitle = folderLabel + " P" + String(page + 1) + "/" + String(totalPages);

    menu_options = 0;
    int upIdx = -1;
    if (!atRoot) {
      options[menu_options++] = ".. [Up Folder]";
      upIdx = menu_options;
    }

    int prevPageIdx = -1;
    if (page > 0) {
      options[menu_options++] = "<- Prev Page";
      prevPageIdx = menu_options;
    }

    int dirStartOpt = menu_options + 1;
    for (int i = 0; i < subCount && menu_options < 95; i++) {
      options[menu_options++] = "[D] " + String(get_filename(curSubdirs[i].c_str()));
    }
    int dirEndOpt = dirStartOpt + subCount - 1;

    int fileStartOpt = menu_options + 1;
    for (int i = 0; i < fileCount && menu_options < 95; i++) {
      options[menu_options++] = String(get_filename(curFiles[i].c_str()));
    }
    int fileEndOpt = fileStartOpt + fileCount - 1;

    int nextPageIdx = -1;
    if (subOffset + subCount < totalSubdirs && menu_options < 98) {
      options[menu_options++] = "Next Page ->";
      nextPageIdx = menu_options;
    }

    options[menu_options++] = "<- Back";
    int backIdx = menu_options;

    delay(120);
    int sel = show_menu();
    if (sel <= 0 || sel == backIdx) {
      safeClearScreen();
      return;
    }

    if (!atRoot && sel == upIdx) {
      int lastSlash = currentDir.lastIndexOf('/');
      currentDir = (lastSlash > 0) ? currentDir.substring(0, lastSlash) : "/remotes/subghz";
      if (currentDir.length() < strlen("/remotes/subghz")) {
        currentDir = "/remotes/subghz";
      }
      page = 0;
      continue;
    }

    if (prevPageIdx > 0 && sel == prevPageIdx) {
      if (page > 0) page--;
      continue;
    }

    if (nextPageIdx > 0 && sel == nextPageIdx) {
      page++;
      continue;
    }

    if (subCount > 0 && sel >= dirStartOpt && sel <= dirEndOpt) {
      currentDir = curSubdirs[sel - dirStartOpt];
      page = 0;
      continue;
    }

    if (fileCount > 0 && sel >= fileStartOpt && sel <= fileEndOpt) {
      subghz_file_action_menu(curFiles[sel - fileStartOpt]);
    }
  }
}

static bool captureSubghzRawSignal(float freqMhz, CapturedSubSignal &outSig) {
  const int rxPin = (bruceConfig.CC1101_bus.io2 > 0) ? (int)bruceConfig.CC1101_bus.io2 : (int)CC1101_GDO2_PIN;
  const uint16_t kMaxPulses = 260;
  const uint32_t kMaxPulseUs = 60000;
  const uint32_t kMinPulseUs = 60;
  const uint32_t kIdleEndUs = 25000;

  setIrReceiveEnabled(false);
  digitalWrite(irTx, LOW);
  digitalWrite(SDCARD_CS, HIGH);

  if (!initRfModule("", freqMhz)) {
    drawStatusCard("RF CAPTURE", "RF Init Fail", String(freqMhz, 2) + " MHz", TFT_YELLOW);
    delay(1200);
    return false;
  }

  if (bruceConfig.rfModule == CC1101_SPI_MODULE) {
    ELECHOUSE_cc1101.setModulation(2);
    ELECHOUSE_cc1101.setRxBW(270.83f);
    ELECHOUSE_cc1101.setDRate(10.0f);
    ELECHOUSE_cc1101.SetRx();
  }

  pinMode(rxPin, INPUT);

  currentScreenTitle = "RF CAPTURE";
  safeClearScreen();
  char freqBadge[16];
  snprintf(freqBadge, sizeof(freqBadge), "%.2fM", freqMhz);
  drawHeaderBar("RF CAPTURE", freqBadge);

  int boxX = 10;
  int boxY = 28;
  int boxW = tft.width() - 20;
  int boxH = 84;
  tft.drawRoundRect(boxX, boxY, boxW, boxH, 6, COLOR_BORDER);
  tft.fillRoundRect(boxX + 1, boxY + 1, boxW - 2, boxH - 2, 5, COLOR_CARD_BG);
  drawCleanLine(boxX + 8, boxY + 10, boxW - 16, 20, 2, COLOR_TEXT_ACCENT, COLOR_CARD_BG, "Waiting RF...");
  drawCleanLine(boxX + 8, boxY + 42, boxW - 16, 14, 1, COLOR_TEXT_MUTED, COLOR_CARD_BG, "Send OOK signal | TOP=Cancel");

  int step = 0;
  unsigned long lastBar = 0;
  int lastLevel = digitalRead(rxPin);

  while (true) {
    if (backButtonPressed()) {
      deinitRfModule();
      pinMode(CC1101_SS_PIN, OUTPUT);
      digitalWrite(CC1101_SS_PIN, HIGH);
      SPI.begin(SDCARD_SCK, SDCARD_MISO, SDCARD_MOSI, SDCARD_CS);
      showStoppedNotice();
      return false;
    }

    int curLevel = digitalRead(rxPin);
    if (curLevel != lastLevel) {
      int32_t timings[kMaxPulses];
      uint16_t count = 0;
      int level = curLevel;
      unsigned long edgeStart = micros();

      while (count < kMaxPulses) {
        unsigned long nowUs = micros();
        uint32_t elapsed = nowUs - edgeStart;
        if (elapsed >= kIdleEndUs) {
          break;
        }
        int s = digitalRead(rxPin);
        if (s != level) {
          uint32_t dur = micros() - edgeStart;
          edgeStart = micros();
          if (dur >= kMinPulseUs && dur <= kMaxPulseUs) {
            timings[count++] = (level == HIGH) ? (int32_t)dur : -(int32_t)dur;
          }
          level = s;
        }
      }

      if (count >= 12) {
        deinitRfModule();
        pinMode(CC1101_SS_PIN, OUTPUT);
        digitalWrite(CC1101_SS_PIN, HIGH);
        SPI.begin(SDCARD_SCK, SDCARD_MISO, SDCARD_MOSI, SDCARD_CS);

        static uint16_t rfCapCounter = 1;
        char defName[20];
        snprintf(defName, sizeof(defName), "RF_%03u", rfCapCounter++);

        String rawJoined = "";
        rawJoined.reserve(count * 8);
        for (uint16_t i = 0; i < count; i++) {
          if (i > 0) rawJoined += " ";
          rawJoined += String(timings[i]);
        }

        outSig = CapturedSubSignal();
        outSig.name = String(defName);
        outSig.frequencyMhz = freqMhz;
        outSig.preset = "FuriHalSubGhzPresetOok650Async";
        outSig.protocol = "RAW";
        outSig.rawData = rawJoined;
        outSig.pulseCount = count;
        return true;
      }

      lastLevel = digitalRead(rxPin);
    }

    if (millis() - lastBar > 50) {
      drawIndeterminateBar(progress_x, progress_y, progress_width, progress_height, step);
      step += 4;
      lastBar = millis();
    }
    delay(2);
  }
}

static void replayCapturedSubghz(const CapturedSubSignal &sig) {
  if (sig.rawData.length() == 0) return;

  uint32_t freqHz = (uint32_t)(sig.frequencyMhz * 1000000.0f + 0.5f);
  int buff_size = 1;
  for (int i = 0; i < (int)sig.rawData.length(); i++) {
    if (sig.rawData[i] == ' ') buff_size++;
  }

  int *transmittimings = (int *)calloc(sizeof(int), buff_size + 1);
  if (!transmittimings) return;

  size_t idxOut = 0;
  int startIdx = 0;
  while (startIdx < (int)sig.rawData.length() && idxOut < (size_t)buff_size) {
    int spaceIdx = sig.rawData.indexOf(' ', startIdx);
    String token = (spaceIdx == -1) ? sig.rawData.substring(startIdx) : sig.rawData.substring(startIdx, spaceIdx);
    transmittimings[idxOut++] = token.toInt();
    if (spaceIdx == -1) break;
    startIdx = spaceIdx + 1;
  }
  transmittimings[idxOut] = 0;

  drawHeaderBar("RF REPLAY", "TX");
  drawCleanLine(10, 26, tft.width() - 20, 18, 2, COLOR_TEXT_ACCENT, COLOR_BG, sig.name);
  drawCleanLine(10, 50, tft.width() - 20, 14, 1, COLOR_TEXT_MUTED, COLOR_BG,
                String(sig.frequencyMhz, 2) + " MHz | " + String(sig.pulseCount) + " pulses");

  if (initRfModule("", sig.frequencyMhz)) {
    if (bruceConfig.rfModule == CC1101_SPI_MODULE) {
      ELECHOUSE_cc1101.setModulation(2);
      ELECHOUSE_cc1101.setRxBW(270.83f);
      ELECHOUSE_cc1101.setDRate(10.0f);
      pinMode(CC1101_GDO0_PIN, OUTPUT);
      ELECHOUSE_cc1101.setPA(12);
      ELECHOUSE_cc1101.SetTx();
    }
    RCSwitch_RAW_send(transmittimings);
    deinitRfModule();
    pinMode(CC1101_SS_PIN, OUTPUT);
    digitalWrite(CC1101_SS_PIN, HIGH);
    SPI.end();
    delay(5);
    SPI.begin(SDCARD_SCK, SDCARD_MISO, SDCARD_MOSI, SDCARD_CS);
  }

  free(transmittimings);
  delay(220);
  (void)freqHz;
}

static bool saveCapturedSubghzToSd(CapturedSubSignal &sig, String &savedPathOut) {
  static String subdirs[48];

  if (!ensureSdReadyForRf()) {
    drawStatusCard("RF SAVE", "No SD Reader", "Check SD card", TFT_YELLOW);
    delay(1200);
    return false;
  }

  if (!SD.exists("/remotes")) SD.mkdir("/remotes");
  if (!SD.exists("/remotes/subghz")) SD.mkdir("/remotes/subghz");

  int subCount = 0;
  collectSubdirsIterative("/remotes/subghz", subdirs, subCount, 48, 2);

  currentScreenTitle = "RF FOLDER";
  menu_options = 0;
  options[menu_options++] = "/remotes/subghz (Root)";
  options[menu_options++] = "+ New Folder";
  int shownSubs = subCount;
  if (shownSubs > 85) shownSubs = 85;
  for (int i = 0; i < shownSubs; i++) {
    options[menu_options++] = subdirs[i];
  }
  options[menu_options++] = "<- Back";
  int backIdx = menu_options;

  delay(120);
  int folderSel = show_menu();
  if (folderSel <= 0 || folderSel == backIdx) {
    return false;
  }

  String chosenDir = "/remotes/subghz";
  if (folderSel == 2) {
    static const char *const folderPresets[] = {"GATE", "GARAGE", "PLUGS", "WEATHER", "CUSTOM"};
    String newFolder = pickNameWithEncoder("NEW FOLDER", "CUSTOM", folderPresets, 5, 16);
    if (newFolder.length() == 0) newFolder = "CUSTOM";
    chosenDir = "/remotes/subghz/" + newFolder;
    if (!SD.exists(chosenDir.c_str())) {
      SD.mkdir(chosenDir.c_str());
    }
  } else if (folderSel >= 3 && (folderSel - 3) < shownSubs) {
    chosenDir = subdirs[folderSel - 3];
  }

  static const char *const filePresets[] = {"Gate_Open", "Garage_Toggle", "Smart_Plug", "RF_Signal"};
  String fileBase = pickNameWithEncoder("FILE NAME", sig.name, filePresets, 4, 18);
  if (fileBase.length() == 0) fileBase = sig.name;
  sig.name = fileBase;
  if (!fileBase.endsWith(".sub")) {
    fileBase += ".sub";
  }

  String targetPath = chosenDir + "/" + fileBase;

  if (!ensureSdReadyForRf()) {
    drawStatusCard("RF SAVE", "No SD Reader", "Check SD card", TFT_YELLOW);
    delay(1200);
    return false;
  }

  if (SD.exists(targetPath.c_str())) {
    SD.remove(targetPath.c_str());
  }

  File f = SD.open(targetPath.c_str(), FILE_WRITE);
  if (!f) {
    drawStatusCard("RF SAVE", "Write Failed", targetPath, TFT_YELLOW);
    delay(1200);
    return false;
  }

  uint32_t freqHz = (uint32_t)(sig.frequencyMhz * 1000000.0f + 0.5f);
  f.println("Filetype: SubGhz RAW File");
  f.println("Version: 1");
  f.println("Frequency: " + String(freqHz));
  f.println("Preset: " + sig.preset);
  f.println("Protocol: " + sig.protocol);
  f.println("RAW_Data: " + sig.rawData);
  f.close();

  digitalWrite(SDCARD_CS, HIGH);
  savedPathOut = targetPath;
  return true;
}

void subghz_capture_menu() {
  static float activeFreqMhz = 433.92f;
  CapturedSubSignal lastSig;
  bool hasSig = false;

  while (true) {
    char freqBadge[16];
    snprintf(freqBadge, sizeof(freqBadge), "%.2fM", activeFreqMhz);

    currentScreenTitle = "RF CAPTURE";
    menu_options = 0;

    int startCapIdx = menu_options + 1;
    options[menu_options++] = "Start Capture";

    int changeFreqIdx = menu_options + 1;
    options[menu_options++] = "Change Freq";

    int replayIdx = -1;
    int saveIdx = -1;
    if (hasSig) {
      options[menu_options++] = "Replay Last";
      replayIdx = menu_options;
      options[menu_options++] = "Save Last .sub";
      saveIdx = menu_options;
    }

    options[menu_options++] = "<- Back";
    int backIdx = menu_options;

    safeClearScreen();
    drawHeaderBar("RF CAPTURE", freqBadge);
    drawCleanLine(10, 22, tft.width() - 20, 12, 1, COLOR_TEXT_ACCENT, COLOR_BG,
                  "Freq: " + String(activeFreqMhz, 2) + " MHz (OOK RAW)");
    if (hasSig) {
      drawCleanLine(10, 34, tft.width() - 20, 12, 1, COLOR_TEXT_MUTED, COLOR_BG,
                    "Last: " + lastSig.name + " (" + String(lastSig.pulseCount) + " pulses)");
    } else {
      drawCleanLine(10, 34, tft.width() - 20, 12, 1, COLOR_TEXT_MUTED, COLOR_BG,
                    "Set frequency before listening");
    }

    int origMenuY = menu_y;
    int origMaxLines = menu_max_lines;
    menu_y = 48;
    menu_max_lines = 4;
    delay(120);
    int actChoice = show_menu();
    menu_y = origMenuY;
    menu_max_lines = origMaxLines;

    if (actChoice <= 0 || actChoice == backIdx) {
      safeClearScreen();
      return;
    } else if (actChoice == startCapIdx) {
      CapturedSubSignal candidate;
      if (captureSubghzRawSignal(activeFreqMhz, candidate)) {
        lastSig = candidate;
        hasSig = true;

        while (true) {
          currentScreenTitle = lastSig.name;
          options[0] = "Replay Now";
          options[1] = "Save to .sub";
          options[2] = "Capture Again";
          options[3] = "Change Freq";
          options[4] = "<- Back";
          menu_options = 5;

          safeClearScreen();
          char capBadge[16];
          snprintf(capBadge, sizeof(capBadge), "%.2fM", lastSig.frequencyMhz);
          drawHeaderBar("CAPTURED RF", capBadge);
          drawCleanLine(10, 22, tft.width() - 20, 12, 1, COLOR_TEXT_ACCENT, COLOR_BG,
                        "Sig: " + lastSig.name + " [" + lastSig.protocol + "]");
          drawCleanLine(10, 34, tft.width() - 20, 12, 1, COLOR_TEXT_MUTED, COLOR_BG,
                        "Pulses: " + String(lastSig.pulseCount) + " @ " + String(lastSig.frequencyMhz, 2) + " MHz");

          origMenuY = menu_y;
          origMaxLines = menu_max_lines;
          menu_y = 48;
          menu_max_lines = 4;
          int postChoice = show_menu();
          menu_y = origMenuY;
          menu_max_lines = origMaxLines;

          if (postChoice <= 0 || postChoice == 5) {
            break;
          } else if (postChoice == 1) {
            replayCapturedSubghz(lastSig);
          } else if (postChoice == 2) {
            String savedPath = "";
            if (saveCapturedSubghzToSd(lastSig, savedPath)) {
              drawStatusCard("SAVED .SUB", lastSig.name, savedPath, COLOR_TEXT_ACCENT);
              delay(1200);
            }
          } else if (postChoice == 3) {
            CapturedSubSignal nextSig;
            if (captureSubghzRawSignal(activeFreqMhz, nextSig)) {
              lastSig = nextSig;
              hasSig = true;
            }
          } else if (postChoice == 4) {
            activeFreqMhz = tuneFrequencyWithEncoder(activeFreqMhz);
          }
        }
      }
    } else if (actChoice == changeFreqIdx) {
      activeFreqMhz = tuneFrequencyWithEncoder(activeFreqMhz);
    } else if (replayIdx > 0 && actChoice == replayIdx) {
      replayCapturedSubghz(lastSig);
    } else if (saveIdx > 0 && actChoice == saveIdx) {
      String savedPath = "";
      if (saveCapturedSubghzToSd(lastSig, savedPath)) {
        drawStatusCard("SAVED .SUB", lastSig.name, savedPath, COLOR_TEXT_ACCENT);
        delay(1200);
      }
    }
  }
}

static void collectSubdirsIterative(const char *rootPath, String *outDirs, int &outCount, int maxItems = 48, int maxDepth = 2) {
  outCount = 0;
  if (!rootPath || !outDirs || maxItems <= 0) return;

  static String stackPaths[24];
  static int stackDepth[24];
  int sp = 0;

  stackPaths[sp] = String(rootPath);
  stackDepth[sp] = 0;
  sp++;

  while (sp > 0 && outCount < maxItems) {
    sp--;
    String curPath = stackPaths[sp];
    int curDepth = stackDepth[sp];
    if (curPath.length() == 0) continue;

    delay(1);
    File dir = SD.open(curPath.c_str());
    if (!dir || !dir.isDirectory()) {
      if (dir) dir.close();
      continue;
    }

    File entry = dir.openNextFile();
    while (entry && outCount < maxItems) {
      String rawName = String(entry.name());
      bool isDir = entry.isDirectory();
      entry.close();

      if (isDir) {
        int slashIdx = rawName.lastIndexOf('/');
        String baseName = (slashIdx >= 0) ? rawName.substring(slashIdx + 1) : rawName;
        if (baseName.length() > 0 && baseName != "." && baseName != "..") {
          String fullPath = curPath;
          if (!fullPath.endsWith("/")) fullPath += "/";
          fullPath += baseName;

          if (outCount < maxItems) {
            outDirs[outCount++] = fullPath;
          }
          if (curDepth < maxDepth && sp < 24) {
            stackPaths[sp] = fullPath;
            stackDepth[sp] = curDepth + 1;
            sp++;
          }
        }
      }
      entry = dir.openNextFile();
    }
    dir.close();
  }
}

static bool loadIrCodesFromFile(const String &filepath, IRCode *outButtons, int maxButtons, int &outCount) {
  outCount = 0;
  if (filepath.length() == 0 || !outButtons || maxButtons <= 0) return false;

  File databaseFile = SD.open(filepath.c_str(), FILE_READ);
  if (!databaseFile) {
    return false;
  }

  IRCode current;
  bool hasEntry = false;

  while (databaseFile.available() && outCount < maxButtons) {
    String line = databaseFile.readStringUntil('\n');
    if (line.endsWith("\r")) line.remove(line.length() - 1);
    String trimmed = line;
    trimmed.trim();

    if (trimmed.startsWith("#")) {
      if (hasEntry && current.name.length() > 0) {
        outButtons[outCount++] = current;
      }
      current = IRCode();
      hasEntry = false;
      continue;
    }

    int colonIdx = line.indexOf(':');
    if (colonIdx < 0) continue;
    String key = line.substring(0, colonIdx);
    key.trim();
    String val = line.substring(colonIdx + 1);
    val.trim();

    if (key.equalsIgnoreCase("name")) {
      if (hasEntry && current.name.length() > 0 && outCount < maxButtons) {
        outButtons[outCount++] = current;
        current = IRCode();
      }
      current.name = val;
      current.filepath = filepath;
      hasEntry = true;
    } else if (key.equalsIgnoreCase("type")) {
      current.type = val;
    } else if (key.equalsIgnoreCase("protocol")) {
      current.protocol = val;
    } else if (key.equalsIgnoreCase("address")) {
      current.address = val;
    } else if (key.equalsIgnoreCase("command")) {
      current.command = val;
    } else if (key.equalsIgnoreCase("frequency")) {
      current.frequency = val.toInt();
    } else if (key.equalsIgnoreCase("bits")) {
      current.bits = val.toInt();
    } else if (key.equalsIgnoreCase("data") || key.equalsIgnoreCase("value") || key.equalsIgnoreCase("state")) {
      current.data = val;
    }
  }

  if (hasEntry && current.name.length() > 0 && outCount < maxButtons) {
    outButtons[outCount++] = current;
  }

  databaseFile.close();
  return true;
}

static bool deleteButtonFromIrFile(const String &filepath, int buttonIndexToRemove) {
  static IRCode tempButtons[40];
  int totalBtns = 0;
  if (!loadIrCodesFromFile(filepath, tempButtons, 40, totalBtns)) {
    return false;
  }
  if (buttonIndexToRemove < 0 || buttonIndexToRemove >= totalBtns) {
    return false;
  }

  String tempPath = filepath + ".tmp";
  if (SD.exists(tempPath.c_str())) {
    SD.remove(tempPath.c_str());
  }

  File out = SD.open(tempPath.c_str(), FILE_WRITE);
  if (!out) {
    return false;
  }

  bool wroteAny = false;
  for (int i = 0; i < totalBtns; i++) {
    if (i == buttonIndexToRemove) continue;
    const IRCode &b = tempButtons[i];
    if (wroteAny) out.println("#");
    out.println("Filetype: IR signals file");
    out.println("Version: 1");
    out.println("name: " + b.name);
    out.println("type: " + (b.type.length() > 0 ? b.type : String("raw")));
    if (b.protocol.length() > 0) out.println("protocol: " + b.protocol);
    if (b.address.length() > 0) out.println("address: " + b.address);
    if (b.command.length() > 0) out.println("command: " + b.command);
    out.println("frequency: " + String(b.frequency > 0 ? b.frequency : 38000));
    out.println("bits: " + String(b.bits));
    out.println("data: " + b.data);
    wroteAny = true;
  }
  out.close();

  SD.remove(filepath.c_str());
  SD.rename(tempPath.c_str(), filepath.c_str());
  return true;
}

static void ir_remote_detail_menu(const String &filepath) {
  static IRCode detailButtons[40];
  while (true) {
    drawStatusCard("IR REMOTE", "Loading...", get_filename(filepath.c_str()), COLOR_TEXT_MAIN);

    if (!ensureSdReadyForIr()) {
      drawStatusCard("IR REMOTE", "No SD Reader", "Check SD card", TFT_YELLOW);
      delay(1200);
      return;
    }

    int btnCount = 0;
    loadIrCodesFromFile(filepath, detailButtons, 40, btnCount);

    String baseName = String(get_filename(filepath.c_str()));
    currentScreenTitle = baseName;

    menu_options = 0;
    for (int i = 0; i < btnCount; i++) {
      options[menu_options++] = detailButtons[i].name;
    }
    int deleteOptionIdx = -1;
    if (btnCount > 0) {
      options[menu_options++] = "[Delete Button]";
      deleteOptionIdx = menu_options;
    }
    options[menu_options++] = "<- Back";
    int backOptionIdx = menu_options;

    delay(120);
    int sel = show_menu();
    if (sel <= 0 || sel == backOptionIdx) {
      safeClearScreen();
      return;
    }

    if (sel == deleteOptionIdx && btnCount > 0) {
      currentScreenTitle = "DELETE BTN";
      menu_options = 0;
      for (int i = 0; i < btnCount; i++) {
        options[menu_options++] = detailButtons[i].name;
      }
      options[menu_options++] = "<- Back";
      int delBackIdx = menu_options;

      delay(120);
      int delSel = show_menu();
      if (delSel >= 1 && delSel <= btnCount && delSel != delBackIdx) {
        if (ensureSdReadyForIr() && deleteButtonFromIrFile(filepath, delSel - 1)) {
          drawStatusCard("IR REMOTE", "Button Deleted", detailButtons[delSel - 1].name, COLOR_TEXT_ACCENT);
          delay(900);
        }
      }
      continue;
    }

    if (sel >= 1 && sel <= btnCount) {
      IRCode chosen = detailButtons[sel - 1];
      drawHeaderBar("IR TX", chosen.protocol);
      drawCleanLine(10, 26, tft.width() - 20, 18, 2, COLOR_TEXT_ACCENT, COLOR_BG, chosen.name);
      drawCleanLine(10, 50, tft.width() - 20, 14, 1, COLOR_TEXT_MUTED, COLOR_BG, "Remote: " + baseName);
      sendIRCommand(&chosen);
      digitalWrite(irTx, LOW);
      delay(220);
    }
  }
}

void ir_remotes_browser_menu() {
  static String curSubdirs[kBrowserPageSize];
  static String curFiles[kBrowserPageSize];
  String currentDir = "/remotes/ir";
  int page = 0;

  while (true) {
    drawStatusCard("IR REMOTES", "Scanning...", get_filename(currentDir.c_str()), COLOR_TEXT_MAIN);

    if (!ensureSdReadyForIr()) {
      drawStatusCard("IR REMOTES", "No SD Reader", "Check SD card", TFT_YELLOW);
      delay(1300);
      return;
    }

    if (!SD.exists("/remotes")) SD.mkdir("/remotes");
    if (!SD.exists("/remotes/ir")) SD.mkdir("/remotes/ir");
    if (!SD.exists(currentDir.c_str())) {
      currentDir = "/remotes/ir";
      page = 0;
    }

    int totalSubdirs = 0;
    int totalFiles = 0;
    countFolderEntries(currentDir, ".ir", totalSubdirs, totalFiles);

    int subOffset = page * kBrowserPageSize;
    if (subOffset >= totalSubdirs && totalSubdirs > 0) {
      page = 0;
      subOffset = 0;
    }

    int subCount = 0;
    int fileCount = 0;
    scanCurrentIrFolder(currentDir,
                        curSubdirs, subCount, kBrowserPageSize, subOffset,
                        curFiles, fileCount, kBrowserPageSize, 0);

    bool atRoot = (currentDir == "/remotes/ir");
    String folderLabel = atRoot ? "IR ROOT" : String(get_filename(currentDir.c_str()));
    int totalPages = (totalSubdirs > 0) ? ((totalSubdirs + kBrowserPageSize - 1) / kBrowserPageSize) : 1;
    currentScreenTitle = folderLabel + " P" + String(page + 1) + "/" + String(totalPages);

    menu_options = 0;
    int upIdx = -1;
    if (!atRoot) {
      options[menu_options++] = ".. [Up Folder]";
      upIdx = menu_options;
    }

    int prevPageIdx = -1;
    if (page > 0) {
      options[menu_options++] = "<- Prev Page";
      prevPageIdx = menu_options;
    }

    int dirStartOpt = menu_options + 1;
    for (int i = 0; i < subCount && menu_options < 95; i++) {
      options[menu_options++] = "[D] " + String(get_filename(curSubdirs[i].c_str()));
    }
    int dirEndOpt = dirStartOpt + subCount - 1;

    int fileStartOpt = menu_options + 1;
    for (int i = 0; i < fileCount && menu_options < 95; i++) {
      options[menu_options++] = String(get_filename(curFiles[i].c_str()));
    }
    int fileEndOpt = fileStartOpt + fileCount - 1;

    int nextPageIdx = -1;
    if (subOffset + subCount < totalSubdirs && menu_options < 98) {
      options[menu_options++] = "Next Page ->";
      nextPageIdx = menu_options;
    }

    options[menu_options++] = "<- Back";
    int backIdx = menu_options;

    delay(120);
    int sel = show_menu();
    if (sel <= 0 || sel == backIdx) {
      safeClearScreen();
      return;
    }

    if (!atRoot && sel == upIdx) {
      int lastSlash = currentDir.lastIndexOf('/');
      currentDir = (lastSlash > 0) ? currentDir.substring(0, lastSlash) : "/remotes/ir";
      if (currentDir.length() < strlen("/remotes/ir")) {
        currentDir = "/remotes/ir";
      }
      page = 0;
      continue;
    }

    if (prevPageIdx > 0 && sel == prevPageIdx) {
      if (page > 0) page--;
      continue;
    }

    if (nextPageIdx > 0 && sel == nextPageIdx) {
      page++;
      continue;
    }

    if (subCount > 0 && sel >= dirStartOpt && sel <= dirEndOpt) {
      currentDir = curSubdirs[sel - dirStartOpt];
      page = 0;
      continue;
    }

    if (fileCount > 0 && sel >= fileStartOpt && sel <= fileEndOpt) {
      ir_remote_detail_menu(curFiles[sel - fileStartOpt]);
    }
  }
}

static String toLowerCopy(const String &s) {
  String out = s;
  out.toLowerCase();
  return out;
}

static bool equalsIgnoreCaseStr(const String &a, const String &b) {
  return toLowerCopy(a) == toLowerCopy(b);
}

static bool containsIgnoreCaseStr(const char *haystack, const char *needle) {
  if (!haystack || !needle || needle[0] == '\0') return false;
  String h = toLowerCopy(String(haystack));
  String n = toLowerCopy(String(needle));
  return h.indexOf(n) >= 0;
}

static bool startsWithIgnoreCaseStr(const char *filename, const char *prefix) {
  if (!filename || !prefix || prefix[0] == '\0') return false;
  String f = toLowerCopy(String(filename));
  String p = toLowerCopy(String(prefix));
  return f.startsWith(p);
}

static bool equalsBaseNameIgnoreCase(const char *filename, const char *searchStr) {
  if (!filename || !searchStr) return false;
  const char *dot = strrchr(filename, '.');
  size_t baseLen = dot ? (size_t)(dot - filename) : strlen(filename);
  String base = toLowerCopy(String(filename).substring(0, (unsigned int)baseLen));
  String target = toLowerCopy(String(searchStr));
  return base == target;
}

void do_ir(String filepath, String command) {
  resetCodesArray();
  int total_codes = 0;
  File databaseFile = SD.open(filepath.c_str(), FILE_READ);
  if (!databaseFile) {
    drawStatusCard("IR TX", "File Open Fail", filepath, TFT_YELLOW);
    return;
  }

  String line;
  String txt;
  codes.push_back(new IRCode());
  while (databaseFile.available() && total_codes < 100) {
    line = databaseFile.readStringUntil('\n');
    txt = line.substring(line.indexOf(":") + 1);
    txt.trim();
    if (line.startsWith("name:")) {
      if (codes[total_codes]->name != "") {
        total_codes++;
        codes.push_back(new IRCode());
      }
      codes[total_codes]->name = txt;
      codes[total_codes]->filepath = txt + " " + filepath.substring(1 + filepath.lastIndexOf("/"));
    }
    if (line.startsWith("type:")) codes[total_codes]->type = txt;
    if (line.startsWith("protocol:")) codes[total_codes]->protocol = txt;
    if (line.startsWith("address:")) codes[total_codes]->address = txt;
    if (line.startsWith("frequency:")) codes[total_codes]->frequency = txt.toInt();
    if (line.startsWith("bits:")) codes[total_codes]->bits = txt.toInt();
    if (line.startsWith("command:")) codes[total_codes]->command = txt;
    if (line.startsWith("data:") || line.startsWith("value:") || line.startsWith("state:")) {
      codes[total_codes]->data = txt;
    }
    if (line.startsWith("#") && total_codes < codes.size() && codes[total_codes]->name != "") {
      total_codes++;
      codes.push_back(new IRCode());
    }
  }
  databaseFile.close();

  for (auto code : codes) {
    if (equalsIgnoreCaseStr(code->name, command)) {
      int cardX = 10;
      int cardY = 56;
      int cardW = tft.width() - 20;
      int cardH = 38;
      tft.fillRect(cardX, cardY, cardW, cardH, COLOR_BG);
      tft.fillRoundRect(cardX, cardY, cardW, cardH, 4, COLOR_CARD_BG);
      tft.drawRoundRect(cardX, cardY, cardW, cardH, 4, COLOR_BORDER);

      drawCleanLine(cardX + 6, cardY + 3, cardW - 12, 18, 2, COLOR_TEXT_MAIN, COLOR_CARD_BG, "IR: " + command);
      drawCleanLine(cardX + 6, cardY + 23, cardW - 12, 12, 1, COLOR_TEXT_MUTED, COLOR_CARD_BG, "Proto: " + code->protocol);
      sendIRCommand(code);
    }
  }

  digitalWrite(irTx, LED_OFFb);
}

static String formatHexUpper(uint64_t val, uint8_t minBytes = 2) {
  uint8_t bytes = minBytes;
  uint64_t tmp = val >> (bytes * 8);
  while (tmp > 0 && bytes < 8) {
    bytes++;
    tmp >>= 8;
  }
  String out = "";
  for (int i = bytes - 1; i >= 0; i--) {
    uint8_t b = (val >> (i * 8)) & 0xFF;
    if (b < 0x10) out += "0";
    out += String(b, HEX);
    if (i > 0) out += " ";
  }
  out.toUpperCase();
  return out;
}

static String buildRawTimingString(const decode_results &res) {
  if (res.rawbuf == nullptr || res.rawlen <= 1 || res.rawlen > kIrCaptureBufferSize) {
    return "";
  }
  uint16_t *rawArr = resultToRawArray(&res);
  if (rawArr == nullptr) return "";
  uint16_t rawLen = getCorrectedRawLength(&res);
  if (rawLen == 0 || rawLen > kIrCaptureBufferSize) {
    delete[] rawArr;
    return "";
  }
  if (rawLen > kMaxRawTimings) {
    rawLen = kMaxRawTimings;
  }

  String out = "";
  out.reserve(rawLen * 6);
  for (uint16_t i = 0; i < rawLen; i++) {
    if (i > 0) out += " ";
    out += String(rawArr[i]);
  }
  delete[] rawArr;
  return out;
}

static bool captureIrSignal(IRCode &outCode) {
  pinMode(irTx, OUTPUT);
  digitalWrite(irTx, LOW);
  digitalWrite(SDCARD_CS, HIGH);
  digitalWrite(CC1101_SS_PIN, HIGH);

  setIrReceiveEnabled(true);

  currentScreenTitle = "IR CAPTURE";
  safeClearScreen();
  drawHeaderBar("IR CAPTURE", "RX");

  int boxX = 10;
  int boxY = 28;
  int boxW = tft.width() - 20;
  int boxH = 84;
  tft.drawRoundRect(boxX, boxY, boxW, boxH, 6, COLOR_BORDER);
  tft.fillRoundRect(boxX + 1, boxY + 1, boxW - 2, boxH - 2, 5, COLOR_CARD_BG);
  drawCleanLine(boxX + 8, boxY + 10, boxW - 16, 20, 2, COLOR_TEXT_ACCENT, COLOR_CARD_BG, "Waiting IR...");
  drawCleanLine(boxX + 8, boxY + 42, boxW - 16, 14, 1, COLOR_TEXT_MUTED, COLOR_CARD_BG, "Point remote | TOP=Cancel");

  int step = 0;
  unsigned long lastBar = 0;
  bool captured = false;

  while (!captured) {
    if (backButtonPressed()) {
      setIrReceiveEnabled(false);
      showStoppedNotice();
      return false;
    }

    if (irRecvActive && irrecv.decode(&irCaptureResults)) {
      if (!irCaptureResults.overflow && irCaptureResults.rawlen > 2 &&
          irCaptureResults.rawlen <= kIrCaptureBufferSize) {
        static uint16_t captureCounter = 1;
        char defaultName[24];
        snprintf(defaultName, sizeof(defaultName), "BTN_%03u", captureCounter++);

        outCode = IRCode();
        outCode.name = String(defaultName);
        outCode.bits = irCaptureResults.bits;

        String rawStr = buildRawTimingString(irCaptureResults);
        bool isAcOrLongFrame = hasACState(irCaptureResults.decode_type) || (irCaptureResults.bits > 64);

        if (irCaptureResults.decode_type != decode_type_t::UNKNOWN && !isAcOrLongFrame && rawStr.length() > 0) {
          outCode.type = "parsed";
          outCode.protocol = typeToString(irCaptureResults.decode_type);
          outCode.frequency = 38000;
          outCode.data = rawStr;

          if (irCaptureResults.address != 0) {
            outCode.address = formatHexUpper(irCaptureResults.address, 2);
          }
          if (irCaptureResults.command != 0) {
            outCode.command = formatHexUpper(irCaptureResults.command, 2);
          }
          if (outCode.address == "" && outCode.command == "" && irCaptureResults.value != 0) {
            outCode.command = formatHexUpper(irCaptureResults.value, (irCaptureResults.bits + 7) / 8);
          }
          captured = true;
        } else if (rawStr.length() > 0) {
          outCode.type = "raw";
          outCode.protocol = "RAW";
          outCode.frequency = 38000;
          outCode.data = rawStr;
          captured = true;
        }
      }
      irrecv.resume();
    }

    if (millis() - lastBar > 50) {
      drawIndeterminateBar(progress_x, progress_y, progress_width, progress_height, step);
      step += 4;
      lastBar = millis();
    }
    delay(15);
  }

  setIrReceiveEnabled(false);
  return true;
}

static void replayCapturedIr(IRCode &code) {
  setIrReceiveEnabled(false);
  drawHeaderBar("IR REPLAY", "TX");
  drawCleanLine(10, 24, tft.width() - 20, 14, 1, COLOR_TEXT_ACCENT, COLOR_BG, "Sending: " + code.name);
  sendIRCommand(&code);
  digitalWrite(irTx, LOW);
  delay(250);
}

static bool saveCapturedIrToSd(IRCode &code, String &savedPathOut) {
  static String existingFiles[60];
  static String subdirs[48];

  if (!ensureSdReadyForIr()) {
    drawStatusCard("IR SAVE", "No SD Reader", "Check SD card", TFT_YELLOW);
    delay(1200);
    return false;
  }

  if (!SD.exists("/remotes")) SD.mkdir("/remotes");
  if (!SD.exists("/remotes/ir")) SD.mkdir("/remotes/ir");

  static const char *const buttonPresets[] = {"POWER", "VOL_UP", "VOL_DOWN", "MUTE", "CH_UP", "CH_DOWN", "OK", "BACK"};
  String btnName = pickNameWithEncoder("BUTTON NAME", code.name, buttonPresets, 8, 18);
  if (btnName.length() == 0) {
    btnName = code.name;
  }
  code.name = btnName;

  int fileCount = 0;
  collectSubdirsIterative("/remotes/ir", subdirs, fileCount, 0, 0);
  int dummySubCount = 0;
  scanCurrentIrFolder("/remotes/ir", subdirs, dummySubCount, 0, 0, existingFiles, fileCount, 60, 0);

  currentScreenTitle = "SAVE TO .IR";
  menu_options = 0;
  options[menu_options++] = "+ New Remote (.ir)";
  int shownFiles = fileCount;
  if (shownFiles > 90) shownFiles = 90;
  for (int i = 0; i < shownFiles; i++) {
    options[menu_options++] = String(get_filename(existingFiles[i].c_str()));
  }
  options[menu_options++] = "<- Back";
  int backIdx = menu_options;

  delay(120);
  int targetSel = show_menu();
  if (targetSel <= 0 || targetSel == backIdx) {
    return false;
  }

  String targetFilePath = "";
  if (targetSel == 1) {
    int subCount = 0;
    collectSubdirsIterative("/remotes/ir", subdirs, subCount, 48, 2);

    currentScreenTitle = "IR FOLDER";
    menu_options = 0;
    options[menu_options++] = "/remotes/ir (Root)";
    options[menu_options++] = "+ New Folder";
    int shownSubs = subCount;
    if (shownSubs > 85) shownSubs = 85;
    for (int i = 0; i < shownSubs; i++) {
      options[menu_options++] = subdirs[i];
    }
    options[menu_options++] = "<- Back";
    int folderBackIdx = menu_options;

    delay(120);
    int folderSel = show_menu();
    if (folderSel <= 0 || folderSel == folderBackIdx) {
      return false;
    }

    String chosenDir = "/remotes/ir";
    if (folderSel == 2) {
      static const char *const folderPresets[] = {"TV", "AC", "AUDIO", "PROJECTOR", "CUSTOM"};
      String newFolder = pickNameWithEncoder("NEW FOLDER", "CUSTOM", folderPresets, 5, 16);
      if (newFolder.length() == 0) newFolder = "CUSTOM";
      chosenDir = "/remotes/ir/" + newFolder;
      if (!SD.exists(chosenDir.c_str())) {
        SD.mkdir(chosenDir.c_str());
      }
    } else if (folderSel >= 3 && (folderSel - 3) < shownSubs) {
      chosenDir = subdirs[folderSel - 3];
    }

    static const char *const remotePresets[] = {"LivingRoom_TV", "Bedroom_AC", "Soundbar", "My_Remote"};
    String remoteBase = pickNameWithEncoder("REMOTE NAME", "My_Remote", remotePresets, 4, 18);
    if (remoteBase.length() == 0) remoteBase = "My_Remote";
    if (!remoteBase.endsWith(".ir")) {
      remoteBase += ".ir";
    }
    targetFilePath = chosenDir + "/" + remoteBase;
  } else if (targetSel >= 2 && (targetSel - 2) < shownFiles) {
    targetFilePath = existingFiles[targetSel - 2];
  } else {
    return false;
  }

  if (!ensureSdReadyForIr()) {
    drawStatusCard("IR SAVE", "No SD Reader", "Check SD card", TFT_YELLOW);
    delay(1200);
    return false;
  }

  bool alreadyHasContent = SD.exists(targetFilePath.c_str());
  uint32_t existingSize = 0;
  if (alreadyHasContent) {
    File checkF = SD.open(targetFilePath.c_str(), FILE_READ);
    if (checkF) {
      existingSize = checkF.size();
      checkF.close();
    }
  }

  File f = SD.open(targetFilePath.c_str(), FILE_APPEND);
  if (!f) {
    drawStatusCard("IR SAVE", "Write Failed", targetFilePath, TFT_YELLOW);
    delay(1200);
    return false;
  }

  if (existingSize > 0) {
    f.println("#");
  }
  f.println("Filetype: IR signals file");
  f.println("Version: 1");
  f.println("name: " + code.name);
  f.println("type: " + (code.type.length() > 0 ? code.type : String("raw")));
  if (code.protocol.length() > 0) {
    f.println("protocol: " + code.protocol);
  }
  if (code.address.length() > 0) {
    f.println("address: " + code.address);
  }
  if (code.command.length() > 0) {
    f.println("command: " + code.command);
  }
  f.println("frequency: " + String(code.frequency > 0 ? code.frequency : 38000));
  f.println("bits: " + String(code.bits));
  f.println("data: " + code.data);
  f.close();

  digitalWrite(SDCARD_CS, HIGH);
  savedPathOut = targetFilePath;
  return true;
}

void ir_capture_menu() {
  IRCode lastCapture;
  bool hasCapture = false;

  while (true) {
    if (!hasCapture) {
      if (!captureIrSignal(lastCapture)) {
        setIrReceiveEnabled(false);
        safeClearScreen();
        return;
      }
      hasCapture = true;
    }

    currentScreenTitle = lastCapture.name;
    options[0] = "Replay Now";
    options[1] = "Save Button to .ir";
    options[2] = "Capture Again";
    options[3] = "<- Back";
    menu_options = 4;

    safeClearScreen();
    drawHeaderBar("CAPTURED", lastCapture.protocol);
    drawCleanLine(10, 22, tft.width() - 20, 12, 1, COLOR_TEXT_ACCENT, COLOR_BG,
                  "Btn: " + lastCapture.name + " [" + lastCapture.type + "]");
    drawCleanLine(10, 34, tft.width() - 20, 12, 1, COLOR_TEXT_MUTED, COLOR_BG,
                  "Addr:" + (lastCapture.address.length() ? lastCapture.address : String("-")) +
                  " Cmd:" + (lastCapture.command.length() ? lastCapture.command : String("-")));

    int origMenuY = menu_y;
    int origMaxLines = menu_max_lines;
    menu_y = 48;
    menu_max_lines = 4;
    int actChoice = show_menu();
    menu_y = origMenuY;
    menu_max_lines = origMaxLines;

    if (actChoice <= 0 || actChoice == 4) {
      setIrReceiveEnabled(false);
      safeClearScreen();
      return;
    } else if (actChoice == 1) {
      replayCapturedIr(lastCapture);
    } else if (actChoice == 2) {
      String savedPath = "";
      if (saveCapturedIrToSd(lastCapture, savedPath)) {
        drawStatusCard("SAVED BUTTON", lastCapture.name, savedPath, COLOR_TEXT_ACCENT);
        delay(1200);
      }
    } else if (actChoice == 3) {
      hasCapture = false;
    }
  }
}

void sendIRCommand(IRCode *code) {
  if (code == nullptr) return;
  setIrReceiveEnabled(false);
  pinMode(irTx, OUTPUT);
  digitalWrite(irTx, HIGH);
  delay(5);
  delay(50);

  if (code->type.equalsIgnoreCase("raw")) sendRawCommand(code->frequency, code->data);
  else if (code->protocol.equalsIgnoreCase("NEC")) sendNECCommand(code->address, code->command);
  else if (code->protocol.equalsIgnoreCase("NECext")) sendNECextCommand(code->address, code->command);
  else if (code->protocol.equalsIgnoreCase("RC5") || code->protocol.equalsIgnoreCase("RC5X"))
    sendRC5Command(code->address, code->command);
  else if (code->protocol.equalsIgnoreCase("RC6")) sendRC6Command(code->address, code->command);
  else if (code->protocol.equalsIgnoreCase("Samsung32")) sendSamsungCommand(code->address, code->command);
  else if (code->protocol.equalsIgnoreCase("SIRC")) sendSonyCommand(code->address, code->command, 12);
  else if (code->protocol.equalsIgnoreCase("SIRC15")) sendSonyCommand(code->address, code->command, 15);
  else if (code->protocol.equalsIgnoreCase("SIRC20")) sendSonyCommand(code->address, code->command, 20);
  else if (code->protocol.equalsIgnoreCase("Kaseikyo")) sendKaseikyoCommand(code->address, code->command);
  else if (code->protocol != "" && code->data != "" &&
           strToDecodeType(code->protocol.c_str()) != decode_type_t::UNKNOWN)
    sendDecodedCommand(code->protocol, code->data, code->bits);

  digitalWrite(irTx, LOW);
}

void sendNECCommand(String address, String command) {
  IRsend &irsend = getIrSender();
  uint16_t addressValue = strtoul(address.substring(0, 2).c_str(), nullptr, 16);
  uint16_t commandValue = strtoul(command.substring(0, 2).c_str(), nullptr, 16);
  uint64_t data = irsend.encodeNEC(addressValue, commandValue);
  irsend.sendNEC(data, 32);
  if (irTxRepeats > 0) {
    for (uint8_t i = 1; i <= irTxRepeats; i++) { irsend.sendNEC(data, 32); }
  }
  Serial.println("Sent NEC Command");
  digitalWrite(irTx, LED_OFFb);
}

void sendNECextCommand(String address, String command) {
  IRsend &irsend = getIrSender();
  int first_zero_byte_pos = address.indexOf("00", 2);
  if (first_zero_byte_pos != -1) address = address.substring(0, first_zero_byte_pos);
  first_zero_byte_pos = command.indexOf("00", 2);
  if (first_zero_byte_pos != -1) command = command.substring(0, first_zero_byte_pos);
  address.replace(" ", "");
  command.replace(" ", "");
  uint16_t addressValue = strtoul(address.c_str(), nullptr, 16);
  uint16_t commandValue = strtoul(command.c_str(), nullptr, 16);
  uint16_t newAddress = (addressValue >> 8) | (addressValue << 8);
  uint16_t newCommand = (commandValue >> 8) | (commandValue << 8);
  uint16_t lsbAddress = reverseBits(newAddress, 16);
  uint16_t lsbCommand = reverseBits(newCommand, 16);
  uint32_t data = ((uint32_t)lsbAddress << 16) | lsbCommand;
  irsend.sendNEC(data, 32);
  if (irTxRepeats > 0) {
    for (uint8_t i = 1; i <= irTxRepeats; i++) { irsend.sendNEC(data, 32); }
  }
  Serial.println("Sent NECext Command");
  digitalWrite(irTx, LED_OFFb);
}

void sendRC5Command(String address, String command) {
  IRsend &irsend = getIrSender();
  uint8_t addressValue = strtoul(address.substring(0, 2).c_str(), nullptr, 16);
  uint8_t commandValue = strtoul(command.substring(0, 2).c_str(), nullptr, 16);
  uint16_t data = irsend.encodeRC5(addressValue, commandValue);
  irsend.sendRC5(data, 13);
  if (irTxRepeats > 0) {
    for (uint8_t i = 1; i <= irTxRepeats; i++) { irsend.sendRC5(data, 13); }
  }
  Serial.println("Sent RC5 Command");
  digitalWrite(irTx, LED_OFFb);
}

void sendRC6Command(String address, String command) {
  IRsend &irsend = getIrSender();
  address.replace(" ", "");
  command.replace(" ", "");
  uint32_t addressValue = strtoul(address.substring(0, 2).c_str(), nullptr, 16);
  uint32_t commandValue = strtoul(command.substring(0, 2).c_str(), nullptr, 16);
  uint64_t data = irsend.encodeRC6(addressValue, commandValue);
  irsend.sendRC6(data, 20);
  if (irTxRepeats > 0) {
    for (uint8_t i = 1; i <= irTxRepeats; i++) { irsend.sendRC6(data, 20); }
  }
  Serial.println("Sent RC6 Command");
  digitalWrite(irTx, LED_OFFb);
}

void sendSamsungCommand(String address, String command) {
  IRsend &irsend = getIrSender();
  uint8_t addressValue = strtoul(address.substring(0, 2).c_str(), nullptr, 16);
  uint8_t commandValue = strtoul(command.substring(0, 2).c_str(), nullptr, 16);
  uint64_t data = irsend.encodeSAMSUNG(addressValue, commandValue);
  irsend.sendSAMSUNG(data, 32);
  if (irTxRepeats > 0) {
    for (uint8_t i = 1; i <= irTxRepeats; i++) { irsend.sendSAMSUNG(data, 32); }
  }
  Serial.println("Sent Samsung Command");
  digitalWrite(irTx, LED_OFFb);
}

void sendSonyCommand(String address, String command, uint8_t nbits) {
  IRsend &irsend = getIrSender();
  address.replace(" ", "");
  command.replace(" ", "");
  uint32_t addressValue = strtoul(address.c_str(), nullptr, 16);
  uint32_t commandValue = strtoul(command.c_str(), nullptr, 16);
  uint16_t swappedAddr = static_cast<uint16_t>(swap32(addressValue));
  uint8_t swappedCmd = static_cast<uint8_t>(swap32(commandValue));
  uint32_t data;
  if (nbits == 12) data = ((swappedAddr & 0x1F) << 7) | (swappedCmd & 0x7F);
  else if (nbits == 15) data = ((swappedAddr & 0xFF) << 7) | (swappedCmd & 0x7F);
  else if (nbits == 20) data = ((swappedAddr & 0x1FFF) << 7) | (swappedCmd & 0x7F);
  else return;
  data = reverseBits(data, nbits);
  irsend.sendSony(data, nbits, 2);
  if (irTxRepeats > 0) {
    for (uint8_t i = 1; i <= irTxRepeats; i++) { irsend.sendSony(data, nbits, 2); }
  }
  Serial.println("Sent Sony Command");
  digitalWrite(irTx, LED_OFFb);
}

void sendKaseikyoCommand(String address, String command) {
  IRsend &irsend = getIrSender();
  address.replace(" ", "");
  command.replace(" ", "");
  uint32_t addressValue = strtoul(address.c_str(), nullptr, 16);
  uint32_t commandValue = strtoul(command.c_str(), nullptr, 16);
  uint32_t newAddress = swap32(addressValue);
  uint16_t newCommand = static_cast<uint16_t>(swap32(commandValue));
  uint8_t id = (newAddress >> 24) & 0xFF;
  uint16_t vendor_id = (newAddress >> 8) & 0xFFFF;
  uint8_t genre1 = (newAddress >> 4) & 0x0F;
  uint8_t genre2 = newAddress & 0x0F;
  uint16_t data = newCommand & 0x3FF;
  byte bytes[6];
  bytes[0] = vendor_id & 0xFF;
  bytes[1] = (vendor_id >> 8) & 0xFF;
  uint8_t vendor_parity = bytes[0] ^ bytes[1];
  vendor_parity = (vendor_parity & 0xF) ^ (vendor_parity >> 4);
  bytes[2] = (genre1 << 4) | (vendor_parity & 0x0F);
  bytes[3] = ((data & 0x0F) << 4) | genre2;
  bytes[4] = ((id & 0x03) << 6) | ((data >> 4) & 0x3F);
  bytes[5] = bytes[2] ^ bytes[3] ^ bytes[4];
  uint64_t lsb_data = 0;
  for (int i = 0; i < 6; i++) { lsb_data |= (uint64_t)bytes[i] << (8 * i); }
  uint64_t msb_data = reverseBits(lsb_data, 48);
  irsend.sendPanasonic64(msb_data, 48);
  if (irTxRepeats > 0) {
    for (uint8_t i = 1; i <= irTxRepeats; i++) { irsend.sendPanasonic64(msb_data, 48); }
  }
  Serial.println("Sent Kaseikyo Command");
  digitalWrite(irTx, LED_OFFb);
}

bool sendDecodedCommand(String protocol, String value, uint8_t bits) {
  decode_type_t type = strToDecodeType(protocol.c_str());
  if (type == decode_type_t::UNKNOWN) return false;
  IRsend &irsend = getIrSender();
  bool success = false;
  if (hasACState(type)) {
    uint8_t state[bits / 8] = {0};
    uint16_t state_pos = 0;
    for (uint16_t i = 0; i < value.length(); i += 3) {
      state[state_pos] = 0;
      state_pos++;
    }
    success = irsend.send(type, state, state_pos);
  } else {
    value.replace(" ", "");
    uint64_t value_int = strtoull(value.c_str(), nullptr, 16);
    success = irsend.send(type, value_int, bits);
  }
  delay(20);
  Serial.println("Sent Decoded Command");
  digitalWrite(irTx, LED_OFFb);
  return success;
}

void sendRawCommand(uint16_t frequency, String rawData) {
  if (rawData.length() == 0) return;
  IRsend &irsend = getIrSender();
  uint16_t dataBufferSize = 1;
  for (int i = 0; i < rawData.length(); i++) {
    if (rawData[i] == ' ') dataBufferSize += 1;
  }
  uint16_t *dataBuffer = (uint16_t *)malloc((dataBufferSize) * sizeof(uint16_t));
  if (dataBuffer == nullptr) return;
  uint16_t count = 0;
  while (rawData.length() > 0 && count < dataBufferSize) {
    int delimiterIndex = rawData.indexOf(' ');
    if (delimiterIndex == -1) { delimiterIndex = rawData.length(); }
    String dataChunk = rawData.substring(0, delimiterIndex);
    rawData.remove(0, delimiterIndex + 1);
    dataBuffer[count++] = (dataChunk.toInt());
  }
  if (count >= 2) {
    irsend.sendRaw(dataBuffer, count, frequency > 0 ? frequency : 38000);
  }
  free(dataBuffer);
  digitalWrite(irTx, LOW);
}

void uni_rf() {
  int i;
  int choice = 0;
  currentScreenTitle = "SUB-GHZ";
  safeClearScreen();
  drawHeaderBar("SUB-GHZ", "SCAN");
  tft.fillRect(0, HEADER_HEIGHT, tft.width(), tft.height() - HEADER_HEIGHT, COLOR_BG);
  listDir("/remotes/subghz", 0);
  if (sd_dirs_count > 0) {
    while (true) {
      currentScreenTitle = "RF SETS";
      menu_options = 0;
      for (i = 0; i < sd_dirs_count && menu_options < 95; i++) {
        options[menu_options] = sd_dirs[i];
        menu_options++;
      }
      options[menu_options] = "<- Back";
      int backOptionIndex = menu_options + 1;
      menu_options++;
      delay(150);
      choice = show_menu();
      if (choice <= 0 || choice == backOptionIndex) {
        safeClearScreen();
        return;
      }
      select_uni_rf(choice);
    }
  }
}

void select_uni_rf(int choice) {
  int i;
  int x;
  int choice2;
  int frameCounter = 0;
  unsigned long lastMoveTime = 0;

  if (choice < 1 || choice > sd_dirs_count) {
    return;
  }

  String selectedDirName = sd_dirs[choice - 1];
  String baseDir = "/remotes/subghz/" + selectedDirName;
  String settingsPath = "/remotes/settings/subghz/" + selectedDirName;

  safeClearScreen();
  currentScreenTitle = selectedDirName;
  drawHeaderBar(currentScreenTitle, "LOAD");

  if (!ensureSdReadyForRf()) {
    drawStatusCard(currentScreenTitle, "No SD Reader", "Check SD card", TFT_YELLOW);
    delay(1200);
    return;
  }

  if (SD.exists(settingsPath.c_str())) {
    sd_files_count1 = 0;
    sd_files_paths_count1 = 0;
    sd_dirs_count1 = 0;
    sd_dirs_paths_count1 = 0;
    sd_dirs_count2 = 0;
    sd_dirs_paths_count2 = 0;
    sd_dirs_count3 = 0;
    sd_dirs_paths_count3 = 0;

    listDir1(baseDir.c_str(), 0);
    if (backButtonPressed()) { showStoppedNotice(); return; }
    delay(25);

    int initDirs1 = sd_dirs_count1;
    if (initDirs1 > 0) {
      for (i = 0; i < initDirs1; i++) {
        if (sd_dirs_paths1[i].length() > 0) {
          listDir2(sd_dirs_paths1[i].c_str(), 0);
          delay(20);
        }
        if (backButtonPressed()) { showStoppedNotice(); return; }
      }
    }
    int initDirs2 = sd_dirs_count2;
    if (initDirs2 > 0) {
      for (i = 0; i < initDirs2; i++) {
        if (sd_dirs_paths2[i].length() > 0) {
          listDir3(sd_dirs_paths2[i].c_str(), 0);
          delay(20);
        }
        if (backButtonPressed()) { showStoppedNotice(); return; }
      }
    }

    delay(40);
    yield();
    get_options(settingsPath);
    if (remote_commands_total <= 0) {
      drawStatusCard(currentScreenTitle, "Empty Macro Set", settingsPath, TFT_YELLOW);
      delay(1200);
      return;
    }

    while (true) {
      currentScreenTitle = "RF ACTIONS";
      menu_options = 0;
      for (i = 0; i < remote_commands_total && menu_options < 95; i++) {
        options[menu_options] = remote_commands_options[i + 1];
        menu_options++;
      }
      options[menu_options] = "<- Back";
      int backOptionIndex = menu_options + 1;
      menu_options++;
      delay(150);
      choice2 = show_menu();
      if (choice2 <= 0 || choice2 == backOptionIndex) {
        safeClearScreen();
        return;
      }
      safeClearScreen();
      drawHeaderBar("SUB-GHZ TX", "ACTIVE");
      bool abortRoutine = false;
      if (sd_files_paths_count1 > 0) {
        for (i = 0; i < sd_files_paths_count1 && !abortRoutine; i++) {
          if (sd_files_paths1[i].length() == 0) continue;
          drawCleanLine(10, 24, tft.width() - 20, 12, 1, COLOR_TEXT_MUTED, COLOR_BG, "File: " + sd_files_paths1[i]);
          for (x = 1; x <= remote_commands_amounts[choice2]; x++) {
            if (backButtonPressed()) { abortRoutine = true; break; }
            drawCleanLine(10, 38, tft.width() - 20, 12, 1, COLOR_TEXT_ACCENT, COLOR_BG, "Cmd : " + remote_commands[choice2][x]);
            do_rf(sd_files_paths1[i], remote_commands[choice2][x], remote_commands_type[choice2]);
            if (backButtonPressed()) { abortRoutine = true; break; }
            delay(40);
            if (millis() - lastMoveTime > 45) {
              drawIndeterminateBar(progress_x, progress_y, progress_width, progress_height, frameCounter);
              frameCounter += 4;
              lastMoveTime = millis();
            }
            delay(40);
          }
        }
      }
      digitalWrite(irTx, LOW);
      digitalWrite(CC1101_SS_PIN, HIGH);
      digitalWrite(SDCARD_CS, HIGH);
      if (abortRoutine) showStoppedNotice();
      else safeClearScreen();
    }
  } else {
    drawStatusCard(currentScreenTitle, "No Macro Set", settingsPath, TFT_YELLOW);
    delay(1200);
  }
}

const char* get_filename(const char *path) {
  if (!path) return "";
  const char* filename = strrchr(path, '/');
  return filename ? filename + 1 : path;
}

bool compare_filename_without_ext(const char *filename, const char *search_str) {
  const char *dot = strrchr(filename, '.');
  size_t base_len = dot ? (size_t)(dot - filename) : strlen(filename);
  if (strlen(search_str) != base_len) return false;
  return strncmp(filename, search_str, base_len) == 0;
}

bool is_at_start(const char *filename, const char *prefix) {
  size_t prefix_len = strlen(prefix);
  if (prefix_len > strlen(filename)) return false;
  return strncmp(filename, prefix, prefix_len) == 0;
}

void do_rf(String filepath, String command, String type) {
  resetCodesArray();
  String filename;
  int cardX = 10;
  int cardY = 56;
  int cardW = tft.width() - 20;
  int cardH = 38;
  tft.fillRect(cardX, cardY, cardW, cardH, COLOR_BG);
  tft.fillRoundRect(cardX, cardY, cardW, cardH, 4, COLOR_CARD_BG);
  tft.drawRoundRect(cardX, cardY, cardW, cardH, 4, COLOR_BORDER);
  drawCleanLine(cardX + 6, cardY + 3, cardW - 12, 18, 2, COLOR_TEXT_MAIN, COLOR_CARD_BG, "RF: " + command);
  drawCleanLine(cardX + 6, cardY + 23, cardW - 12, 12, 1, COLOR_TEXT_MUTED, COLOR_CARD_BG, "Match: " + type);

  bool shouldTx = false;
  if (type.equalsIgnoreCase("ALL")) {
    shouldTx = true;
  } else if (type.equalsIgnoreCase("PART")) {
    filename = get_filename(filepath.c_str());
    shouldTx = containsIgnoreCaseStr(filename.c_str(), command.c_str());
  } else if (type.equalsIgnoreCase("END") || type.equalsIgnoreCase("FIXED")) {
    filename = get_filename(filepath.c_str());
    shouldTx = equalsBaseNameIgnoreCase(filename.c_str(), command.c_str());
  } else if (type.equalsIgnoreCase("START")) {
    filename = get_filename(filepath.c_str());
    shouldTx = startsWithIgnoreCaseStr(filename.c_str(), command.c_str());
  }

  if (shouldTx) {
    txSubFile(filepath);
  }
}

bool txSubFile(String filepath) {
  File databaseFile = SD.open(filepath);
  if (!databaseFile) {
    drawStatusCard("SUB-GHZ TX", "File Open Fail", filepath, TFT_YELLOW);
    delay(1000);
    return false;
  }
  struct RfCodes2 selected_code;
  selected_code.filepath = filepath.substring(1 + filepath.lastIndexOf("/"));
  std::vector<int> bitList;
  std::vector<int> bitRawList;
  std::vector<uint64_t> keyList;
  std::vector<String> rawDataList;
  while (databaseFile.available()) {
    String line = databaseFile.readStringUntil('\n');
    String txt = line.substring(line.indexOf(":") + 1);
    if (txt.endsWith("\r")) txt.remove(txt.length() - 1);
    txt.trim();
    if (line.startsWith("Protocol:")) selected_code.protocol = txt;
    if (line.startsWith("Preset:")) selected_code.preset = txt;
    if (line.startsWith("Frequency:")) selected_code.frequency = txt.toInt();
    if (line.startsWith("TE:")) selected_code.te = txt.toInt();
    if (line.startsWith("Bit:")) bitList.push_back(txt.toInt());
    if (line.startsWith("Bit_RAW:")) bitRawList.push_back(txt.toInt());
    if (line.startsWith("Key:")) keyList.push_back(hexStringToDecimal(txt.c_str()));
    if (line.startsWith("RAW_Data:") || line.startsWith("Data_RAW:")) rawDataList.push_back(txt);
  }
  databaseFile.close();
  if (selected_code.protocol != "" && selected_code.preset != "" && selected_code.frequency > 0) {
    for (int bit : bitList) { selected_code.Bit = bit; sendRfCommand(selected_code); }
    for (uint64_t key : keyList) { selected_code.key = key; sendRfCommand(selected_code); }
    for (String rawData : rawDataList) { selected_code.data = rawData; sendRfCommand(selected_code); }
  }
  return true;
}

void sendRfCommand(struct RfCodes2 rfcode) {
  uint32_t frequency = rfcode.frequency;
  String protocol = rfcode.protocol;
  String preset = rfcode.preset;
  String data = rfcode.data;
  byte modulation = 2;
  float deviation = 1.58;
  float rxBW = 270.83;
  float dataRate = 10;
  int rcswitch_protocol_no = 1;
  if (preset == "FuriHalSubGhzPresetOok270Async") {
    rcswitch_protocol_no = 1; modulation = 2; rxBW = 270;
  } else if (preset == "FuriHalSubGhzPresetOok650Async") {
    rcswitch_protocol_no = 2; modulation = 2; rxBW = 650;
  }
  if (!initRfModule("", frequency / 1000000.0)) return;
  if (bruceConfig.rfModule == CC1101_SPI_MODULE) {
    ELECHOUSE_cc1101.setModulation(modulation);
    if (deviation) ELECHOUSE_cc1101.setDeviation(deviation);
    if (rxBW) ELECHOUSE_cc1101.setRxBW(rxBW);
    if (dataRate) ELECHOUSE_cc1101.setDRate(dataRate);
    pinMode(CC1101_GDO0_PIN, OUTPUT);
    ELECHOUSE_cc1101.setPA(12);
    ELECHOUSE_cc1101.SetTx();
  }
  if (protocol == "RAW") {
    int buff_size = 0, index = 0;
    while (index >= 0) { index = data.indexOf(' ', index + 1); buff_size++; }
    int *transmittimings = (int *)calloc(sizeof(int), buff_size + 1);
    size_t transmittimings_idx = 0;
    int startIndex = 0; index = 0;
    for (transmittimings_idx = 0; transmittimings_idx < buff_size; transmittimings_idx++) {
      index = data.indexOf(' ', startIndex);
      transmittimings[transmittimings_idx] = (index == -1) ? data.substring(startIndex).toInt() : data.substring(startIndex, index).toInt();
      startIndex = index + 1;
    }
    transmittimings[transmittimings_idx] = 0;
    RCSwitch_RAW_send(transmittimings);
    free(transmittimings);
  } else if (protocol == "BinRAW") {
    rfcode.data = hexStrToBinStr(rfcode.data);
    rfcode.data.trim();
    int nTransmitterPin = (bruceConfig.rfModule == CC1101_SPI_MODULE) ? bruceConfig.CC1101_bus.io0 : bruceConfig.rfTx;
    if (rfcode.data != "") {
      for (int currentBit = rfcode.data.length() - 1; currentBit >= 0; currentBit--) {
        digitalWrite(nTransmitterPin, (rfcode.data[currentBit] == '1') ? HIGH : LOW);
        delayMicroseconds(rfcode.te);
      }
      digitalWrite(nTransmitterPin, LOW);
    }
  } else {
    RCSwitch mySwitch = RCSwitch();
    if (bruceConfig.rfModule == CC1101_SPI_MODULE) mySwitch.enableTransmit(bruceConfig.CC1101_bus.io0);
    else mySwitch.enableTransmit(bruceConfig.rfTx);
    mySwitch.setProtocol(rcswitch_protocol_no);
    if (rfcode.te) mySwitch.setPulseLength(rfcode.te);
    mySwitch.setRepeatTransmit(10);
    mySwitch.send(rfcode.key, rfcode.Bit);
    mySwitch.disableTransmit();
  }
  deinitRfModule();
  pinMode(CC1101_SS_PIN, OUTPUT);
  digitalWrite(CC1101_SS_PIN, HIGH);
  SPI.end();
  delay(5);
  SPI.begin(SDCARD_SCK, SDCARD_MISO, SDCARD_MOSI, SDCARD_CS);
}

void RCSwitch_RAW_send(int *ptrtransmittimings) {
  int nTransmitterPin = (bruceConfig.rfModule == CC1101_SPI_MODULE) ? bruceConfig.CC1101_bus.io0 : bruceConfig.rfTx;
  if (!ptrtransmittimings) return;
  int currenttiming = 0;
  while (ptrtransmittimings[currenttiming]) {
    bool level = (ptrtransmittimings[currenttiming] >= 0);
    if (!level) ptrtransmittimings[currenttiming] = -ptrtransmittimings[currenttiming];
    digitalWrite(nTransmitterPin, level ? HIGH : LOW);
    delayMicroseconds(ptrtransmittimings[currenttiming]);
    currenttiming++;
  }
  digitalWrite(nTransmitterPin, LOW);
}

void drawIndeterminateBar(int x, int y, int width, int height, int frameStep) {
  int padX = (x > 1) ? (x - 1) : 0;
  int padY = (y > 1) ? (y - 1) : 0;
  int padW = width + 2;
  int padH = height + 2;
  if (padX + padW > tft.width()) padW = tft.width() - padX;
  if (padY + padH > tft.height()) padH = tft.height() - padY;
  tft.fillRect(padX, padY, padW, padH, COLOR_BG);

  int innerX = x + 2;
  int innerY = y + 2;
  int innerWidth = width - 4;
  int innerHeight = height - 4;
  if (innerWidth < 8 || innerHeight < 4) return;

  int blockWidth = innerWidth / 3;
  int maxTravel = innerWidth - blockWidth;
  int currentX = innerX + ((maxTravel > 0) ? (frameStep % maxTravel) : 0);

  tft.fillRoundRect(currentX, innerY, blockWidth, innerHeight, 2, COLOR_ROW_SEL_BG);
  tft.drawRoundRect(x, y, width, height, 4, COLOR_BORDER);
}

String fitTextToWidth(const String &text, int maxWidth, uint8_t textSize) {
  if (maxWidth <= 0) return "";
  tft.setTextSize(textSize);
  if (tft.textWidth(text) <= maxWidth) return text;

  String out = text;
  while (out.length() > 1 && tft.textWidth(out + "...") > maxWidth) {
    out.remove(out.length() - 1);
  }
  return out + "...";
}

void drawCleanLine(int x, int y, int w, int h, uint8_t textSize,
                   uint16_t fg, uint16_t bg, const String &text) {
  tft.fillRect(x, y, w, h, bg);
  String fitted = fitTextToWidth(text, w, textSize);
  tft.setTextSize(textSize);
  tft.setTextColor(fg, bg);
  tft.setCursor(x, y + 1);
  tft.print(fitted);
}

static int readBatterySocPercent() {
  static int cachedSoc = -1;
  static unsigned long lastReadMs = 0;

  if (isAudioI2sActive()) {
    return cachedSoc;
  }

  unsigned long now = millis();
  if (cachedSoc >= 0 && (now - lastReadMs) < 10000UL) {
    return cachedSoc;
  }
  lastReadMs = now;

  Wire.beginTransmission(BQ27220_I2C_ADDR);
  Wire.write(BQ27220_REG_SOC);
  if (Wire.endTransmission(false) != 0) {
    return cachedSoc;
  }

  if (Wire.requestFrom((uint8_t)BQ27220_I2C_ADDR, (uint8_t)1) != 1) {
    return cachedSoc;
  }

  uint8_t soc = Wire.read();
  if (soc <= 100) {
    cachedSoc = (int)soc;
  }
  return cachedSoc;
}

void drawHeaderBar(const String &title, const String &badge) {
  int w = tft.width();
  tft.fillRect(0, 0, w, HEADER_HEIGHT, COLOR_HEADER_BG);
  tft.drawFastHLine(0, HEADER_HEIGHT - 1, w, COLOR_BORDER);

  int rightEdge = w - 4;
  int reservedRight = 4;

  if (badge.length() > 0) {
    String fittedBadge = fitTextToWidth(badge, 64, 1);
    tft.setTextSize(1);
    int badgeW = tft.textWidth(fittedBadge) + 10;
    int bx = rightEdge - badgeW;
    tft.fillRoundRect(bx, 3, badgeW, HEADER_HEIGHT - 6, 3, COLOR_CARD_BG);
    tft.drawRoundRect(bx, 3, badgeW, HEADER_HEIGHT - 6, 3, COLOR_TEXT_ACCENT);
    tft.setTextColor(COLOR_TEXT_ACCENT, COLOR_CARD_BG);
    tft.setCursor(bx + 5, 5);
    tft.print(fittedBadge);
    rightEdge = bx - 4;
    reservedRight += badgeW + 4;
  }

  int soc = readBatterySocPercent();
  if (soc >= 0) {
    String batText = String(soc) + "%";
    tft.setTextSize(1);
    int batW = tft.textWidth(batText) + 8;
    int bx = rightEdge - batW;
    uint16_t batColor = (soc <= 20) ? TFT_YELLOW : COLOR_TEXT_ACCENT;
    tft.fillRoundRect(bx, 3, batW, HEADER_HEIGHT - 6, 3, COLOR_CARD_BG);
    tft.drawRoundRect(bx, 3, batW, HEADER_HEIGHT - 6, 3, batColor);
    tft.setTextColor(batColor, COLOR_CARD_BG);
    tft.setCursor(bx + 4, 5);
    tft.print(batText);
    reservedRight += batW + 4;
  }

  int titleMaxW = w - reservedRight - 10;
  if (titleMaxW < 24) titleMaxW = 24;
  String fittedTitle = fitTextToWidth(title, titleMaxW, 1);
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MAIN, COLOR_HEADER_BG);
  tft.setCursor(6, 5);
  tft.print(fittedTitle);
}

void drawStatusCard(const String &title, const String &line1,
                    const String &line2, uint16_t accentColor) {
  safeClearScreen();
  drawHeaderBar(title, "");

  int x = 10;
  int y = 28;
  int w = tft.width() - 20;
  int h = tft.height() - 40;
  tft.fillRoundRect(x, y, w, h, 6, COLOR_CARD_BG);
  tft.drawRoundRect(x, y, w, h, 6, accentColor);

  drawCleanLine(x + 10, y + 12, w - 20, 20, 2, accentColor, COLOR_CARD_BG, line1);
  if (line2.length() > 0) {
    drawCleanLine(x + 10, y + 40, w - 20, 16, 1, COLOR_TEXT_MUTED, COLOR_CARD_BG, line2);
  }
}

void showStoppedNotice() {
  drawStatusCard(currentScreenTitle, "Cancelled", "TOP button pressed", TFT_YELLOW);
  delay(700);
  safeClearScreen();
}

void about_menu() {
  const int totalPages = 3;
  int page = 0;

  encoder.tick();
  int lastEncPos = encoder.getPosition();

  while (true) {
    safeClearScreen();
    String badge = String(page + 1) + "/" + String(totalPages);
    drawHeaderBar("ABOUT", badge);

    int x = 10;
    int y = 28;
    int w = tft.width() - 20;
    int h = tft.height() - 40;
    tft.fillRoundRect(x, y, w, h, 6, COLOR_CARD_BG);
    tft.drawRoundRect(x, y, w, h, 6, COLOR_TEXT_ACCENT);

    tft.setTextDatum(TL_DATUM);
    tft.setTextFont(1);

    if (page == 0) {
      tft.setTextSize(2);
      tft.setTextColor(COLOR_TEXT_ACCENT, COLOR_CARD_BG);
      tft.drawString(APP_NAME, x + 10, y + 12);

      tft.setTextSize(1);
      tft.setTextColor(COLOR_TEXT_MAIN, COLOR_CARD_BG);
      tft.drawString("Ver " + String(APP_VERSION), x + 10, y + 40);
      tft.drawString("HW: T-Embed CC1101 / PN532", x + 10, y + 56);
      tft.setTextColor(COLOR_TEXT_MUTED, COLOR_CARD_BG);
      tft.drawString("Wheel/Enc=Next | TOP=Back", x + 10, y + 78);
    } else if (page == 1) {
      tft.setTextSize(2);
      tft.setTextColor(COLOR_TEXT_ACCENT, COLOR_CARD_BG);
      tft.drawString("IO & PATHS", x + 10, y + 12);

      tft.setTextSize(1);
      tft.setTextColor(COLOR_TEXT_MAIN, COLOR_CARD_BG);
      tft.drawString("IR TX/RX: GPIO " + String(irTx) + " / " + String(irRx), x + 10, y + 40);
      tft.drawString("SD CS: " + String(SDCARD_CS) + " | RF CS: " + String(CC1101_SS_PIN), x + 10, y + 56);
      tft.setTextColor(COLOR_TEXT_MUTED, COLOR_CARD_BG);
      tft.drawString("Remotes: /remotes/ir & /subghz", x + 10, y + 72);
    } else {
      tft.setTextSize(2);
      tft.setTextColor(COLOR_TEXT_ACCENT, COLOR_CARD_BG);
      tft.drawString("CREDITS", x + 10, y + 12);

      tft.setTextSize(1);
      tft.setTextColor(COLOR_TEXT_MAIN, COLOR_CARD_BG);
      tft.drawString("Jus Godden 2026", x + 10, y + 40);
      tft.drawString("the_jagaroth@yahoo.com.au", x + 10, y + 54);
      tft.setTextColor(COLOR_TEXT_MUTED, COLOR_CARD_BG);
      tft.drawString("IR/RF: Flipper & Bruce", x + 10, y + 70);
      tft.drawString("UI: TFT_eSPI + RotaryEncoder", x + 10, y + 84);
    }

    while (true) {
      if (backButtonPressed()) {
        safeClearScreen();
        return;
      }

      encoder.tick();
      int newEncPos = encoder.getPosition();
      if (newEncPos != lastEncPos) {
        int delta = (newEncPos > lastEncPos) ? 1 : -1;
        lastEncPos = newEncPos;
        page = (page + delta + totalPages) % totalPages;
        break;
      }

      if (digitalRead(ENCODER_KEY) == LOW) {
        playSonicWhileHeld();
        page = (page + 1) % totalPages;
        break;
      }

      delay(25);
    }
  }
}

void safeClearScreen() {
  digitalWrite(SDCARD_CS, HIGH);
  digitalWrite(CC1101_SS_PIN, HIGH);
  delay(2);
  tft.resetViewport();
  tft.fillScreen(COLOR_BG);
}
