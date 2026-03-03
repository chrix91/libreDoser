#include <EEPROM.h>
#include "configuration.h"

struct DoseDate
{
	uint32_t volume_ul;
	uint8_t hour;
	uint8_t minute;
	bool monday;
	bool tuesday;
	bool wednesday;
	bool thursday;
	bool friday;
	bool saturday;
	bool sunday;
} __attribute((__packed__));

struct ChannelData
{
	struct tm lastDoseTime; // 8 byte
	float factor;        // 10 microliters  4 bytes
	DoseDate dose[NUM_DOSE_SETTINGS];
	uint32_t checksum;
} __attribute((__packed__));                               // 60 bytes

// NVM Handling
const int EEPROM_SIZE = sizeof(struct ChannelData) * NUM_CHANNELS + 64;
const int START_WIFI_SSID_ADDRESS = EEPROM_SIZE - 64;
const int START_WIFI_PASSWORD_ADDRESS = EEPROM_SIZE - 32;

const int NO_ERROR = 0;
const int ERROR_EEPROM_EMPTY = 1;
const int ERROR_EEPROM_SSID = 2;
const int ERROR_EEPROM_PASSWORD = 3;
const int ERROR_EEPROM_INVALID_CREDETIONALS = 4;