#ifndef __THEME_H
#define __THEME_H
#include <string>
/* #include "sd_functions.h"
#include <ArduinoJson.h> */

#define DEFAULT_PRICOLOR 0xA80F

struct themeFiles {
    std::string wifi = "";
    std::string ble = "";
    std::string rf = "";
    std::string rfid = "";
    std::string fm = "";
    std::string ir = "";
    std::string files = "";
    std::string gps = "";
    std::string nrf = "";
    std::string interpreter = "";
    std::string others = "";
    std::string clock = "";
    std::string connect = "";
    std::string config = "";
};

struct themeInfo {
    // Default storage (speed up loading)
    uint8_t fs = 0;
    // control booleans to not try to read unnecessary files, defined on validateTheme
    bool border = true;
    bool label = true;
    bool wifi = false;
    bool ble = false;
    bool rf = false;
    bool rfid = false;
    bool fm = false;
    bool ir = false;
    bool files = false;
    bool gps = false;
    bool nrf = false;
    bool interpreter = false;
    bool others = false;
    bool clock = false;
    bool connect = false;
    bool config = false;

    // Theme file paths, colors and border
    // themeFiles paths;
};

class BruceTheme {
public:
    themeInfo theme;
    std::string themePath = "";

    // Theme colors in RGB565 format
    int32_t priColor = DEFAULT_PRICOLOR;
    int32_t secColor = DEFAULT_PRICOLOR - 0x2000;
    int32_t bgColor = 0x0000;

    // UI Color
    void _setUiColor(uint16_t primary, uint16_t *secondary = nullptr, uint16_t *background = nullptr);
    void validateUiColor();

    /*
    bool openThemeFile(FS *fs, String filepath);
    bool validateImgFile(FS *fs, String filepath);
    String getThemeItemImg(String item) {
        return themePath.substring(0, themePath.lastIndexOf('/')) + "/" + item;
    };
    void removeTheme(void);
    FS *themeFS(void);
    */
};

#endif
