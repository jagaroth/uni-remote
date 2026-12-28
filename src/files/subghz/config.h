#ifndef __BRUCE_CONFIG_H__
#define __BRUCE_CONFIG_H__

#include "driver/gpio.h"
#include "pins_arduino.h"
#include "theme.h"
// #include <Arduino.h>
// #include <ArduinoJson.h>
#include <iostream>
#include <functional>
#include <vector>
#include <string>
#include <map>
#include <set>
#include <vector>

// Set Main I2C Bus
#define GROVE_SDA 44
#define GROVE_SCL 43
// SDA = GROVE_SDA;
// SCL = GROVE_SCL;

enum RFIDModules {
    M5_RFID2_MODULE = 0,
    PN532_I2C_MODULE = 1,
    PN532_SPI_MODULE = 2,
};

enum RFModules {
    M5_RF_MODULE = 0,
    CC1101_SPI_MODULE = 1,
};

class BruceConfig : public BruceTheme {
public:
    struct WiFiCredential {
        std::string ssid;
        std::string pwd;
    };
    struct Credential {
        std::string user;
        std::string pwd;
    };
    struct QrCodeEntry {
        std::string menuName;
        std::string content;
    };
    struct SPIPins {
        gpio_num_t sck = GPIO_NUM_NC;
        gpio_num_t miso = GPIO_NUM_NC;
        gpio_num_t mosi = GPIO_NUM_NC;
        gpio_num_t cs = GPIO_NUM_NC;
        gpio_num_t io0 = GPIO_NUM_NC;
        gpio_num_t io2 = GPIO_NUM_NC;

        SPIPins(
            gpio_num_t sck_val, gpio_num_t miso_val, gpio_num_t mosi_val, gpio_num_t cs_val,
            gpio_num_t io0_val = GPIO_NUM_NC, gpio_num_t io2_val = GPIO_NUM_NC
        )
            : sck(sck_val), miso(miso_val), mosi(mosi_val), cs(cs_val), io0(io0_val), io2(io2_val) {}
    };

    // SPI Buses
    SPIPins CC1101_bus = SPIPins(GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC);
    SPIPins NRF24_bus = SPIPins(GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC);
    SPIPins SDCARD_bus = SPIPins(GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC);

    const char *filepath = "/bruce.conf";

    // Settings
    // int rotation = ROTATION > 1 ? 3 : 1;
    int dimmerSet = 10;
    int bright = 100;
    int tmz = 0;
    int soundEnabled = 1;
    int wifiAtStartup = 0;
    int instantBoot = 0;

    // Led
    int ledBright = 75;
    uint32_t ledColor = 0;

    // Wifi
    Credential webUI = {"admin", "bruce"};
    WiFiCredential wifiAp = {"BruceNet", "brucenet"};
    std::map<std::string, std::string> wifi = {};
    std::set<std::string> evilWifiNames = {};

    // BLE
    // std::string bleName = std::string("Keyboard_" + std::string((uint8_t)(ESP.getEfuseMac() >> 32), HEX));

    /*
    // IR
    int irTx = LED;
    uint8_t irTxRepeats = 0;
    int irRx = GROVE_SCL;
    */

    // RF
    int rfTx = GROVE_SDA;
    int rfRx = GROVE_SCL;
    int rfModule = M5_RF_MODULE;
    float rfFreq = 433.92;
    int rfFxdFreq = 1;
    int rfScanRange = 3;

    // iButton Pin
    int iButton = 0;

    // RFID
    int rfidModule = M5_RFID2_MODULE;
    std::set<std::string> mifareKeys = {};

    // GPS
    int gpsBaudrate = 9600;

    // Misc
    std::string startupApp = "";
    std::string wigleBasicToken = "";
    int devMode = 0;
    int colorInverted = 1;

    std::vector<std::string> disabledMenus = {};

    std::vector<QrCodeEntry> qrCodes = {
        {"Bruce AP",   "WIFI:T:WPA;S:BruceNet;P:brucenet;;"},
        {"Bruce Wiki", "https://github.com/pr3y/Bruce/wiki"},
        {"Bruce Site", "https://bruce.computer"            },
        {"Rickroll",   "https://youtu.be/dQw4w9WgXcQ"      }
    };

    /////////////////////////////////////////////////////////////////////////////////////
    // Constructor
    /////////////////////////////////////////////////////////////////////////////////////
    BruceConfig() {};
    // ~BruceConfig();

    /////////////////////////////////////////////////////////////////////////////////////
    // Operations
    /////////////////////////////////////////////////////////////////////////////////////
    void saveFile();
    void fromFile();
    void factoryReset();
    void validateConfig();
    // JsonDocument toJson() const;

    // UI Color
    void setUiColor(uint16_t primary, uint16_t *secondary = nullptr, uint16_t *background = nullptr);

    // Settings
    void setRotation(int value);
    void validateRotationValue();
    void setDimmer(int value);
    void validateDimmerValue();
    void setBright(uint8_t value);
    void validateBrightValue();
    void setTmz(int value);
    void validateTmzValue();
    void setSoundEnabled(int value);
    void validateSoundEnabledValue();
    void setWifiAtStartup(int value);
    void validateWifiAtStartupValue();

    // Led
    void setLedBright(int value);
    void validateLedBrightValue();
    void setLedColor(uint32_t value);
    void validateLedColorValue();

    // Wifi
    void setWebUICreds(const std::string &usr, const std::string &pwd);
    void setWifiApCreds(const std::string &ssid, const std::string &pwd);
    void addWifiCredential(const std::string &ssid, const std::string &pwd);
    void addQrCodeEntry(const std::string &menuName, const std::string &content);
    void removeQrCodeEntry(const std::string &menuName);
    std::string getWifiPassword(const std::string &ssid) const;
    void addEvilWifiName(std::string value);
    void removeEvilWifiName(std::string value);

    // BLE
    void setBleName(const std::string name);

    // IR
    void setIrTxPin(int value);
    void setIrTxRepeats(uint8_t value);
    void setIrRxPin(int value);

    // RF
    void setRfTxPin(int value);
    void setRfRxPin(int value);
    void setRfModule(RFModules value);
    void validateRfModuleValue();
    void setRfFreq(float value, int fxdFreq = 2);
    void setRfFxdFreq(float value);
    void setRfScanRange(int value, int fxdFreq = 0);
    void validateRfScanRangeValue();

    // iButton
    void setiButtonPin(int value);

    // RFID
    void setRfidModule(RFIDModules value);
    void validateRfidModuleValue();
    void addMifareKey(std::string value);
    void validateMifareKeysItems();

    // GPS
    void setGpsBaudrate(int value);
    void validateGpsBaudrateValue();

    // Misc
    void setStartupApp(std::string value);
    void setWigleBasicToken(std::string value);
    void setDevMode(int value);
    void validateDevModeValue();
    void setColorInverted(int value);
    void validateColorInverted();
    void addDisabledMenu(std::string value);
    void setSpiPins(SPIPins value);
    void validateSpiPins(SPIPins value);
    // TODO: removeDisabledMenu(String value);
};

extern BruceConfig bruceConfig;

#endif
