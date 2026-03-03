#include <EEPROM.h>

// NVM Handling
const int EEPROM_SIZE = sizeof(struct ChannelData) * NUM_CHANNELS + 64;
const int START_WIFI_SSID_ADDRESS = EEPROM_SIZE - 64;
const int START_WIFI_PASSWORD_ADDRESS = EEPROM_SIZE - 32;

const int NO_ERROR = 0;
const int ERROR_EEPROM_EMPTY = 1;
const int ERROR_EEPROM_SSID = 2;
const int ERROR_EEPROM_PASSWORD = 3;
const int ERROR_EEPROM_INVALID_CREDETIONALS = 4;