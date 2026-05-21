// PinTracker TFT_eSPI configuration for ESP32 SPI display.
// Wiring: DIN=GPIO23, CLK=GPIO18, CS=GPIO5, DC=GPIO16, RST=GPIO17, BL=3.3V.

#define USER_SETUP_INFO "PinTracker ESP32 TFT"

#define ILI9341_DRIVER

#define TFT_MISO -1
#define TFT_MOSI 23
#define TFT_SCLK 18
#define TFT_CS    5
#define TFT_DC   16
#define TFT_RST  17

#define SPI_FREQUENCY       27000000
#define SPI_READ_FREQUENCY  20000000

#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4
#define LOAD_FONT6
#define LOAD_FONT7
#define LOAD_FONT8
#define LOAD_GFXFF
#define SMOOTH_FONT
