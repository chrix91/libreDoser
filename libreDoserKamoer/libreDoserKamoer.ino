#include <esp_task_wdt.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>


#include "time.h"
#include <NTPClient.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include "RTClib.h"

#include <EEPROM.h>
#include <Arduino_JSON.h>
#include <Update.h>

#include <ArduinoOTA.h>

// CONFIG_ESP32_RTCDATA_IN_FAST_MEM

// Task handling
TaskHandle_t WebTaskHandle;
TaskHandle_t MotorDriverTaskHandle;

static esp_task_wdt_user_handle_t WebTaskWatchdog;
static esp_task_wdt_user_handle_t MotorDriverTaskWatchdog;

esp_task_wdt_config_t WDT_TIMEOUT;

// NVM Handling
const int EEPROM_SIZE = 512;
const int START_WIFI_SSID_ADDRESS = 416;
const int START_WIFI_PASSWORD_ADDRESS = START_WIFI_SSID_ADDRESS + 32;

const int NO_ERROR = 0;
const int ERROR_EEPROM_EMPTY = 1;
const int ERROR_EEPROM_SSID = 2;
const int ERROR_EEPROM_PASSWORD = 3;
const int ERROR_EEPROM_INVALID_CREDETIONALS = 4;

const int NUM_CHANNELS = 3;
const int NUM_DOSE_SETTINGS = 12;


struct ChannelData {
  struct tm lastDoseTime;            // 8 byte
  uint32_t factor;                   // 10 microliters  4 bytes
  uint32_t dose[NUM_DOSE_SETTINGS];  //48 byttes
  uint32_t checksum;
} __attribute((__packed__));                                // 60 bytes
__NOINIT_ATTR struct ChannelData dosingData[NUM_CHANNELS];  // set memory to fast memory or copy data

const char* AP_SSID = "libredoser";
const char* AP_PASSWORD = "libredoser";

// Connection timeout
const int wifiTimeout = 15000;  // 15 seconds

unsigned long lastCheck = 0;
const unsigned long checkInterval = 10000;  // Check every 10 seconds

bool inAPMode = false;

RTC_DS3231 rtc;
bool ntpSuccess = false;
const char* ntpServer = "pool.ntp.org";
const long  gmtOffset_sec = 0;        // adjust for your timezone
const int   daylightOffset_sec = 3600; // DST offset

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// 0 = Sunday, 1 = Monday, ..., 6 = Saturday
const int SUNDAY = 0;
const int MONDAY = 1;
const int TUESDAY = 2;
const int WEDNESDAY = 3;
const int THURSDAY = 4;
const int FRIDAY = 5;
const int SATURDAY = 6;

struct pinConfig {
  uint8_t pinEnable;
  uint8_t pinDir;
  uint8_t pinStep;
};

struct pinConfig hwConfig[NUM_CHANNELS];
const uint32_t STEPS_PER_REVOLUTION = 6400;

const int MODE_SCHEDULER = 1;
const int MODE_CALIBRATION = 2;
const int MODE_FLUSH = 3;

const int FLUSH_TIME = 60000;
const long interval = 60000;

bool restartRequest;
bool restartProhibited;  // Veto from

volatile uint8_t mode = MODE_SCHEDULER;
volatile uint8_t channel = 255;  // off

const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>ESP32 Control Panel</title>
    <style>
            body { font-family: Arial, sans-serif; }
        .tab { overflow: hidden; border: 1px solid #ccc; background-color: #f1f1f1; }
        .tab button { background-color: inherit; float: left; border: none; outline: none; cursor: pointer; padding: 14px 16px; transition: 0.3s; font-size: 17px; }
        .tab button:hover { background-color: #ddd; }
        .tab button.active { background-color: #ccc; }
        .tabcontent { display: none; padding: 6px 12px; border: 1px solid #ccc; border-top: none; }
        .flush-btn {
    padding: 10px 20px;
    margin: 5px;
    font-size: 16px;
    background-color: #f44336; /* Red for off state */
    color: white;
    border: none;
    border-radius: 5px;
    cursor: pointer;
}

.flush-btn.active {
    background-color: #4CAF50; /* Green for on state */
}
        .calibration-btn {
            padding: 10px 20px;
            margin: 5px;
            font-size: 16px;
            background-color: #f44336; /* Red for off state */
            color: white;
            border: none;
            border-radius: 5px;
            cursor: pointer;
        }
    </style>
</head>
<body>
<div class="tab">
  <button class="tablinks" onclick="openTab(event, 'Status')">Status</button>
  <button class="tablinks" onclick="openTab(event, 'Scheduling')">Scheduling</button>
  <button class="tablinks" onclick="openTab(event, 'Calibration')">Calibration</button>
  <button class="tablinks" onclick="openTab(event, 'Flush')">Flush</button>
  <button class="tablinks" onclick="openTab(event, 'WiFi')">WiFi Settings</button>
  <button class="tablinks" onclick="openTab(event, 'Update')">Update</button>
</div>
<div id="Status" class="tabcontent">
  <h3>Status</h3>
    <a id="lastDoseTimeChannel1"></a><br>
    <a id="lastDoseTimeChannel2"></a><br>
    <a id="lastDoseTimeChannel3"></a><br>
</div>
<div id="Scheduling" class="tabcontent">
  <h3>Scheduling</h3>
    <h3>Channel</h3>
    <form id="formChannel" action="setchannelschedulingdata">  
    <ul>
        <li>
            <input type="radio" value="1" name="channel" id="1" onclick="getDoseSchedulingTime(1);" checked="checked"/>
            <label for="1">Channel 1</label>
        </li>        
        <li>
            <input type="radio" value="2" name="channel" id="2" onclick="getDoseSchedulingTime(2);"/>
            <label for="2">Channel 2</label>
        </li>    
        <li>
            <input type="radio" value="3" name="channel" id="3" onclick="getDoseSchedulingTime(3);"/>
            <label for="3">Channel 3</label>
        </li>      
      </ul>
        <table>
              <tr>
                <th class="day">Mon</th>
                <th class="day">Tue</th>
                <th class="day">Wed</th>
                <th class="day">Thu</th>
                <th class="day">Fri</th>
                <th class="day">Sat</th>
                <th class="day">Sun</th>
                <th class="time">Time</th>
                <th class="time">Volume</th>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday0" name="monday0"></td>
                <td class="day"><input type="checkbox" id="tuesday0" name="tuesday0"></td>
                <td class="day"><input type="checkbox" id="wednesday0" name="wednesday0"></td>
                <td class="day"><input type="checkbox" id="thursday0" name="thursday0"></td>
                <td class="day"><input type="checkbox" id="friday0" name="friday0"></td>
                <td class="day"><input type="checkbox" id="saturday0" name="saturday0"></td>
                <td class="day"><input type="checkbox" id="sunday0" name="sunday0"></td>
                <td class="time"><input type="time" name="time0" id="time0" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume0" id="volume0" min="0"></td>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday1" name="monday1"></td>
                <td class="day"><input type="checkbox" id="tuesday1" name="tuesday1"></td>
                <td class="day"><input type="checkbox" id="wednesday1" name="wednesday1"></td>
                <td class="day"><input type="checkbox" id="thursday1" name="thursday1"></td>
                <td class="day"><input type="checkbox" id="friday1" name="friday1"></td>
                <td class="day"><input type="checkbox" id="saturday1" name="saturday1"></td>
                <td class="day"><input type="checkbox" id="sunday1" name="sunday1"></td>
                <td class="time"><input type="time" name="time1" id="time1" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume1" id="volume1" min="0"></td>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday2" name="monday2"></td>
                <td class="day"><input type="checkbox" id="tuesday2" name="tuesday2"></td>
                <td class="day"><input type="checkbox" id="wednesday2" name="wednesday2"></td>
                <td class="day"><input type="checkbox" id="thursday2" name="thursday2"></td>
                <td class="day"><input type="checkbox" id="friday2" name="friday2"></td>
                <td class="day"><input type="checkbox" id="saturday2" name="saturday2"></td>
                <td class="day"><input type="checkbox" id="sunday2" name="sunday2"></td>
                <td class="time"><input type="time" name="time2" id="time2" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume2" id="volume2" min="0"></td>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday3" name="monday3"></td>
                <td class="day"><input type="checkbox" id="tuesday3" name="tuesday3"></td>
                <td class="day"><input type="checkbox" id="wednesday3" name="wednesday3"></td>
                <td class="day"><input type="checkbox" id="thursday3" name="thursday3"></td>
                <td class="day"><input type="checkbox" id="friday3" name="friday3"></td>
                <td class="day"><input type="checkbox" id="saturday3" name="saturday3"></td>
                <td class="day"><input type="checkbox" id="sunday3" name="sunday3"></td>
                <td class="time"><input type="time" name="time3" id="time3" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume3" id="volume3" min="0"></td>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday4" name="monday4"></td>
                <td class="day"><input type="checkbox" id="tuesday4" name="tuesday4"></td>
                <td class="day"><input type="checkbox" id="wednesday4" name="wednesday4"></td>
                <td class="day"><input type="checkbox" id="thursday4" name="thursday4"></td>
                <td class="day"><input type="checkbox" id="friday4" name="friday4"></td>
                <td class="day"><input type="checkbox" id="saturday4" name="saturday4"></td>
                <td class="day"><input type="checkbox" id="sunday4" name="sunday4"></td>
                <td class="time"><input type="time" name="time4" id="time4" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume4" id="volume4" min="0"></td>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday5" name="monday5"></td>
                <td class="day"><input type="checkbox" id="tuesday5" name="tuesday5"></td>
                <td class="day"><input type="checkbox" id="wednesday5" name="wednesday5"></td>
                <td class="day"><input type="checkbox" id="thursday5" name="thursday5"></td>
                <td class="day"><input type="checkbox" id="friday5" name="friday5"></td>
                <td class="day"><input type="checkbox" id="saturday5" name="saturday5"></td>
                <td class="day"><input type="checkbox" id="sunday5" name="sunday5"></td>
                <td class="time"><input type="time" name="time5" id="time5" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume5" id="volume5" min="0"></td>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday6" name="monday6"></td>
                <td class="day"><input type="checkbox" id="tuesday6" name="tuesday6"></td>
                <td class="day"><input type="checkbox" id="wednesday6" name="wednesday6"></td>
                <td class="day"><input type="checkbox" id="thursday6" name="thursday6"></td>
                <td class="day"><input type="checkbox" id="friday6" name="friday6"></td>
                <td class="day"><input type="checkbox" id="saturday6" name="saturday6"></td>
                <td class="day"><input type="checkbox" id="sunday6" name="sunday6"></td>
                <td class="time"><input type="time" name="time6" id="time6" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume6" id="volume6" min="0"></td>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday7" name="monday7"></td>
                <td class="day"><input type="checkbox" id="tuesday7" name="tuesday7"></td>
                <td class="day"><input type="checkbox" id="wednesday7" name="wednesday7"></td>
                <td class="day"><input type="checkbox" id="thursday7" name="thursday7"></td>
                <td class="day"><input type="checkbox" id="friday7" name="friday7"></td>
                <td class="day"><input type="checkbox" id="saturday7" name="saturday7"></td>
                <td class="day"><input type="checkbox" id="sunday7" name="sunday7"></td>
                <td class="time"><input type="time" name="time7" id="time7" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume7" id="volume7" min="0"></td>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday8" name="monday8"></td>
                <td class="day"><input type="checkbox" id="tuesday8" name="tuesday8"></td>
                <td class="day"><input type="checkbox" id="wednesday8" name="wednesday8"></td>
                <td class="day"><input type="checkbox" id="thursday8" name="thursday8"></td>
                <td class="day"><input type="checkbox" id="friday8" name="friday8"></td>
                <td class="day"><input type="checkbox" id="saturday8" name="saturday8"></td>
                <td class="day"><input type="checkbox" id="sunday8" name="sunday8"></td>
                <td class="time"><input type="time" name="time8" id="time8" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume8" id="volume8" min="0"></td>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday9" name="monday9"></td>
                <td class="day"><input type="checkbox" id="tuesday9" name="tuesday9"></td>
                <td class="day"><input type="checkbox" id="wednesday9" name="wednesday9"></td>
                <td class="day"><input type="checkbox" id="thursday9" name="thursday9"></td>
                <td class="day"><input type="checkbox" id="friday9" name="friday9"></td>
                <td class="day"><input type="checkbox" id="saturday9" name="saturday9"></td>
                <td class="day"><input type="checkbox" id="sunday9" name="sunday9"></td>
                <td class="time"><input type="time" name="time9" id="time9" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume9" id="volume9" min="0"></td>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday10" name="monday10"></td>
                <td class="day"><input type="checkbox" id="tuesday10" name="tuesday10"></td>
                <td class="day"><input type="checkbox" id="wednesday10" name="wednesday10"></td>
                <td class="day"><input type="checkbox" id="thursday10" name="thursday10"></td>
                <td class="day"><input type="checkbox" id="friday10" name="friday10"></td>
                <td class="day"><input type="checkbox" id="saturday10" name="saturday10"></td>
                <td class="day"><input type="checkbox" id="sunday10" name="sunday10"></td>
                <td class="time"><input type="time" name="time10" id="time10" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume10" id="volume10" min="0"></td>
            </tr>
            <tr>
                <td class="day"><input type="checkbox" id="monday11" name="monday11"></td>
                <td class="day"><input type="checkbox" id="tuesday11" name="tuesday11"></td>
                <td class="day"><input type="checkbox" id="wednesday11" name="wednesday11"></td>
                <td class="day"><input type="checkbox" id="thursday11" name="thursday11"></td>
                <td class="day"><input type="checkbox" id="friday11" name="friday11"></td>
                <td class="day"><input type="checkbox" id="saturday11" name="saturday11"></td>
                <td class="day"><input type="checkbox" id="sunday11" name="sunday11"></td>
                <td class="time"><input type="time" name="time11" id="time11" min="00:00" max="23:59"></td>
                <td class="time"><input type="number" name="volume11" id="volume11" min="0"></td>
            </tr>
        </table>
        <button type="submit">Submit Schedule</button>
    </form>
</div>
<div id="Calibration" class="tabcontent">
  <h3>Calibration</h3>
  <form action="calibration">
      <input type="number" id="CalibrationDataChannel1" name="CalibrationDataChannel1" min="0"><br>
      <input type="number" id="CalibrationDataChannel2"  name="CalibrationDataChannel2" min="0"><br>
      <input type="number" id="CalibrationDataChannel3"  name="CalibrationDataChannel3" min="0"><br>
      <button type="submit">Submit Calibration</button>
    </form>
</div>
<div id="Flush" class="tabcontent">
    <h3>Flush</h3>
    <button class="flush-btn" onclick="toggleButton(1)">Flush 1: Off</button>
    <button class="flush-btn" onclick="toggleButton(2)">Flush 2: Off</button>
    <button class="flush-btn" onclick="toggleButton(3)">Flush 3: Off</button>
</div>
<div id="WiFi" class="tabcontent">
    <h3>WiFi Settings</h3>
    <form action="/setWiFi" method="POST">
        <label for="ssid">SSID:</label>
        <input type="text" id="ssid" name="ssid" required>
        <label for="password">Password:</label>
        <input type="password" id="password" name="password" required>
        <button type="submit">Connect</button>
    </form>
</div>
<div id="Update" class="tabcontent">
<script src='https://ajax.googleapis.com/ajax/libs/jquery/3.2.1/jquery.min.js'></script>
<form method='POST' action='#' enctype='multipart/form-data' id='upload_form'>
   <input type='file' name='update'>
        <input type='submit' value='Update'>
    </form>
 <div id='prg'>progress: 0%</div>
</div>
<script>
window.onload=function(){
  initSocket();
}

function initSocket(){
    var protocol = (location.protocol === 'https:') ? 'wss' : 'ws';
    var socket = new WebSocket(protocol + '://' + location.host + '/ws');
    window.socket = socket;

    socket.onopen = function() {
        console.log('WebSocket open');
        socket.send(JSON.stringify({ type: 'getLastDoseTime' }));
        socket.send(JSON.stringify({ type: 'getCalibration' }));
    };

    socket.onmessage = function(evt) {
        var msg = JSON.parse(evt.data);
        console.log('WS message', msg);
        if (msg.type === 'lastDoseTime') {
            var d = msg.data;
            document.getElementById('lastDoseTimeChannel1').innerHTML = 'Channel 1: ' + d.lastDoseTimeChannel1;
            document.getElementById('lastDoseTimeChannel2').innerHTML = 'Channel 2: ' + d.lastDoseTimeChannel2;
            document.getElementById('lastDoseTimeChannel3').innerHTML = 'Channel 3: ' + d.lastDoseTimeChannel3;
        } else if (msg.type === 'calibrationData') {
            var d = msg.data;
            document.getElementById('CalibrationDataChannel1').value = d.calibration1;
            document.getElementById('CalibrationDataChannel2').value = d.calibration2;
            document.getElementById('CalibrationDataChannel3').value = d.calibration3;
        } else if (msg.type === 'doseScheduling') {
            var arr = msg.data;
            for (let idxScheduling = 0; idxScheduling < 12; idxScheduling++) {
                document.getElementById('monday' + idxScheduling).checked = arr[idxScheduling].monday;
                document.getElementById('tuesday' + idxScheduling).checked = arr[idxScheduling].tuesday;
                document.getElementById('wednesday' + idxScheduling).checked = arr[idxScheduling].wednesday;
                document.getElementById('thursday' + idxScheduling).checked = arr[idxScheduling].thursday;
                document.getElementById('friday' + idxScheduling).checked = arr[idxScheduling].friday;
                document.getElementById('saturday' + idxScheduling).checked = arr[idxScheduling].saturday;
                document.getElementById('sunday' + idxScheduling).checked = arr[idxScheduling].sunday;
                document.getElementById('time' + idxScheduling).value = arr[idxScheduling].time;
                document.getElementById('volume' + idxScheduling).value = arr[idxScheduling].volume;
            }
        } else if (msg.type === 'ack') {
            console.log('ACK', msg.command);
        }
    };

    socket.onclose = function() {
        console.log('WebSocket closed, reconnecting...');
        setTimeout(initSocket, 2000);
    };
}

function getDoseSchedulingTime(channelID){
    if (window.socket && window.socket.readyState === WebSocket.OPEN) {
        socket.send(JSON.stringify({ type: 'getDoseScheduling', channel: channelID }));
    }
}

function openTab(evt, tabName) {
  let i, tabcontent, tablinks;
  tabcontent = document.getElementsByClassName("tabcontent");
  for (i = 0; i < tabcontent.length; i++) {
    tabcontent[i].style.display = "none";
  }
  tablinks = document.getElementsByClassName("tablinks");
  for (i = 0; i < tablinks.length; i++) {
    tablinks[i].className = tablinks[i].className.replace(" active", "");
  }
  document.getElementById(tabName).style.display = "block";
  evt.currentTarget.className += " active";
}
document.addEventListener("DOMContentLoaded", function() {
  document.getElementsByClassName("tablinks")[0].click();
});

function toggleButton(buttonId) {
    const buttons = document.querySelectorAll('.flush-btn');
    buttons.forEach((btn, index) => {
        if (index === buttonId - 1) { // Button IDs are 1-based index
            if (btn.classList.contains('active')) {
                btn.classList.remove('active');
                btn.textContent = `Flush ${buttonId}: Off`;
                if (window.socket && socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify({ type: 'flush', button: buttonId, state: 'off' }));
            } else {
                btn.classList.add('active');
                btn.textContent = `Flush ${buttonId}: On`;
                if (window.socket && socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify({ type: 'flush', button: buttonId, state: 'on' }));
            }
        } else {
            btn.classList.remove('active');
            btn.textContent = `Flush ${index + 1}: Off`;
        }
    });
}

function calibrationButton(buttonId) {
    const buttons = document.querySelectorAll('.calibration-btn');
    buttons.forEach((btn, index) => {
        if (index === buttonId - 1) { // Button IDs are 1-based index
            if (btn.classList.contains('active')) {
                btn.classList.remove('active');
                btn.textContent = `Calibration ${buttonId}: Off`;
                if (window.socket && socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify({ type: 'startCalibration', channel: buttonId }));
            } else {
                btn.classList.add('active');
                btn.textContent = `Calibration ${buttonId}: On`;
                if (window.socket && socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify({ type: 'startCalibration', channel: buttonId }));
            }
        } else {
            btn.classList.remove('active');
            btn.textContent = `Calibration ${index + 1}: Off`;
        }
    });
}

// Intercept schedule form submit and send via WebSocket
document.getElementById('formChannel').addEventListener('submit', function(e){
    e.preventDefault();
    var selected = document.querySelector('input[name="channel"]:checked').value;
    var dataArray = [];
    for (var idx = 0; idx < 12; idx++) {
        dataArray.push({
            time: document.getElementById('time' + idx).value || "",
            volume: parseInt(document.getElementById('volume' + idx).value) || 0,
            monday: document.getElementById('monday' + idx).checked ? 1 : 0,
            tuesday: document.getElementById('tuesday' + idx).checked ? 1 : 0,
            wednesday: document.getElementById('wednesday' + idx).checked ? 1 : 0,
            thursday: document.getElementById('thursday' + idx).checked ? 1 : 0,
            friday: document.getElementById('friday' + idx).checked ? 1 : 0,
            saturday: document.getElementById('saturday' + idx).checked ? 1 : 0,
            sunday: document.getElementById('sunday' + idx).checked ? 1 : 0
        });
    }
    if (window.socket && socket.readyState === WebSocket.OPEN) {
        socket.send(JSON.stringify({ type: 'setChannelScheduling', channel: parseInt(selected), data: dataArray }));
    } else {
        alert('WebSocket not connected');
    }
});

</script>
</body>
</html>
)rawliteral";


void load_eeprom_data() {

  Serial.println("Read EEPROM ");
  uint8_t* ptrDosingData = (uint8_t*)&dosingData;
  uint16_t dataSize = NUM_CHANNELS * sizeof(struct ChannelData);
  for (uint16_t address = 0; address < dataSize; address++) {
    ptrDosingData[address] = EEPROM.read(address);
  }
  // Basic validation: detect empty EEPROM (all 0xFF) and initialize if so
  bool all_ff = true;
  for (uint16_t i = 0; i < dataSize; i++) {
    if (ptrDosingData[i] != 0xFF) { all_ff = false; break; }
  }
  if (all_ff) {
    Serial.println("EEPROM appears empty, initializing dosingData to zeros");
    memset(&dosingData, 0, sizeof(dosingData));
    write_eeprom_data();
  }
}

void write_eeprom_data() {
  Serial.println("Write EEPROM");
  uint8_t* ptrDosingData = (uint8_t*)&dosingData;
  for (uint16_t address = 0; address < NUM_CHANNELS * sizeof(struct ChannelData); address++) {
    EEPROM.write(address, ptrDosingData[address]);
  }
  EEPROM.commit();
  Serial.println("Write EEPROM completed");
}

void writeWifiCredentials(String ssid, String password) {
  for (uint8_t idxSSID = 0; idxSSID < 32; idxSSID++) {
    if (idxSSID < ssid.length()) {
      EEPROM.write(START_WIFI_SSID_ADDRESS + idxSSID, ssid[idxSSID]);
    } else {
      EEPROM.write(START_WIFI_SSID_ADDRESS + idxSSID, '\0');
    }
  }

  for (uint8_t idx_password = 0; idx_password < 64; idx_password++) {
    if (idx_password < password.length()) {
      EEPROM.write(START_WIFI_PASSWORD_ADDRESS + idx_password, password[idx_password]);
    } else {
      EEPROM.write(START_WIFI_PASSWORD_ADDRESS + idx_password, '\0');
    }
  }

  if (EEPROM.commit()) {
    Serial.println("Write Wifi data completed");
  } else {
    Serial.println("Write Wifi data failed!");
  }
  delay(100);  // Give time for commit to finish safely
}

int loadWifiCredentials(char* ssid, char* password) {
  int connect_ok = NO_ERROR;
  for (uint8_t idxSSID = 0; idxSSID < 32; idxSSID++) {
    ssid[idxSSID] = EEPROM.read(START_WIFI_SSID_ADDRESS + idxSSID);
  }
  ssid[32] = '\0';

  if (connect_ok == NO_ERROR) {
    for (uint8_t idx_password = 0; idx_password < 64; idx_password++) {
      password[idx_password] = EEPROM.read(START_WIFI_PASSWORD_ADDRESS + idx_password);
    }
    password[64] = '\0';
  }
  // Avoid printing plaintext WiFi password to logs
  Serial.printf("Read WIFI credentials from EEPROM: SSID: \"%s\"\n", ssid);
  return connect_ok;
}

String getLastDoseTime() {

  char buf1[20];
  JSONVar status;
  for (uint8_t idxChannel = 0; idxChannel < NUM_CHANNELS; idxChannel++) {

    //Updated now.day to now.date
    snprintf(buf1, sizeof(buf1), "%02d:%02d:%02d %02d/%02d/%04d", dosingData[idxChannel].lastDoseTime.tm_hour, dosingData[idxChannel].lastDoseTime.tm_min, dosingData[idxChannel].lastDoseTime.tm_sec, dosingData[idxChannel].lastDoseTime.tm_mday, dosingData[idxChannel].lastDoseTime.tm_mon + 1, dosingData[idxChannel].lastDoseTime.tm_year + 1900);
    status["lastDoseTimeChannel" + String(idxChannel + 1)] = buf1;
  }
  return JSON.stringify(status);
}

String getSchedulerData(uint8_t requestedChannel) {
  Serial.print("Start getSchedulerData channel ");
  Serial.println(requestedChannel + 1);
  JSONVar schedulerData;
  char timebuf[6];

  for (uint8_t idxScheduling = 0; idxScheduling < NUM_DOSE_SETTINGS; idxScheduling++) {
    schedulerData[idxScheduling]["monday"] = dosingData[requestedChannel].dose[idxScheduling] >> 11 & 0x1;
    schedulerData[idxScheduling]["tuesday"] = dosingData[requestedChannel].dose[idxScheduling] >> 12 & 0x1;
    schedulerData[idxScheduling]["wednesday"] = dosingData[requestedChannel].dose[idxScheduling] >> 13 & 0x1;
    schedulerData[idxScheduling]["thursday"] = dosingData[requestedChannel].dose[idxScheduling] >> 14 & 0x1;
    schedulerData[idxScheduling]["friday"] = dosingData[requestedChannel].dose[idxScheduling] >> 15 & 0x1;
    schedulerData[idxScheduling]["saturday"] = dosingData[requestedChannel].dose[idxScheduling] >> 16 & 0x1;
    schedulerData[idxScheduling]["sunday"] = dosingData[requestedChannel].dose[idxScheduling] >> 17 & 0x1;

    snprintf(timebuf, sizeof(timebuf), "%02d:%02d", dosingData[requestedChannel].dose[idxScheduling] >> 6 & 0x1F, dosingData[requestedChannel].dose[idxScheduling] & 0x3F);
    schedulerData[idxScheduling]["time"] = timebuf;
    schedulerData[idxScheduling]["volume"] = dosingData[requestedChannel].dose[idxScheduling] >> 18;
  }

  String jsonString = JSON.stringify(schedulerData);

  Serial.println(jsonString);
  return jsonString;
}

String getCalibrationData() {

  char buf1[20];
  JSONVar status;
  for (uint8_t idxChannel = 0; idxChannel < NUM_CHANNELS; idxChannel++) {
    status["calibration" + String(idxChannel + 1)] = dosingData[idxChannel].factor * 25;  // Value of calibration
  }
  String jsonString = JSON.stringify(status);
  return jsonString;
}

void setupHardware() {
  // set pins as output

  hwConfig[0].pinEnable = 16;
  hwConfig[0].pinDir = 17;
  hwConfig[0].pinStep = 18;
  hwConfig[1].pinEnable = 27;
  hwConfig[1].pinDir = 26;
  hwConfig[1].pinStep = 25;
  hwConfig[2].pinEnable = 13;
  hwConfig[2].pinDir = 12;
  hwConfig[2].pinStep = 14;
  for (int idxChannel = 0; idxChannel < NUM_CHANNELS; idxChannel++) {

    pinMode(hwConfig[idxChannel].pinEnable, OUTPUT);
    pinMode(hwConfig[idxChannel].pinDir, OUTPUT);
    pinMode(hwConfig[idxChannel].pinStep, OUTPUT);

    // Turn off motor driver default
    digitalWrite(hwConfig[idxChannel].pinEnable, HIGH);
  }
}


void setupWifi() {

  char ssid[33];
  char password[65];

  uint8_t connect_ok = NO_ERROR;

  unsigned long startAttemptTime = millis();

  connect_ok = loadWifiCredentials(ssid, password);

  if (connect_ok == NO_ERROR) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, password);

    while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < wifiTimeout) {
      Serial.print('.');
      delay(1000);
    }
    Serial.print('\n');
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("WIFI connected successful to %s\n", ssid);
      inAPMode = false;
      return;
    }
  }
  inAPMode = true;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.printf("Could not connect to WIFI, create AP %s\n", AP_SSID);
}

void setupTime() {
  Wire.begin(21, 22);

  if (!rtc.begin()) {
    Serial.println("Couldn't find RTC");
    while (1);
  }

 if (WiFi.status() == WL_CONNECTED) {
    configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
    struct tm timeinfo;
    if (getLocalTime(&timeinfo)) {
      Serial.println("NTP time acquired");
      ntpSuccess = true;

      // Update DS3231 with NTP time
      rtc.adjust(DateTime(
        timeinfo.tm_year + 1900,
        timeinfo.tm_mon + 1,
        timeinfo.tm_mday,
        timeinfo.tm_hour,
        timeinfo.tm_min,
        timeinfo.tm_sec
      ));
    }
  }

  // If NTP failed, get time from DS3231
  if (!ntpSuccess) {
    Serial.println("Using DS3231 time");
    DateTime now = rtc.now();
    struct tm tm;
    tm.tm_year = now.year() - 1900;
    tm.tm_mon  = now.month() - 1;
    tm.tm_mday = now.day();
    tm.tm_hour = now.hour();
    tm.tm_min  = now.minute();
    tm.tm_sec  = now.second();
    time_t t = mktime(&tm);
    struct timeval now_tv = { .tv_sec = t };
    settimeofday(&now_tv, NULL);
  }
}

void MotorDriverTask(void* param) {
  Serial.println("Start MotorDriverTask");

  struct tm timeinfo;

  // Handle watchdog
  esp_task_wdt_add(NULL);

  unsigned long startTime;
  unsigned long previousMillis = 0;
  unsigned long currentMillis = 0;

  uint8_t flushchannel = 255;

  char buff[20];

  for (;;) {
    currentMillis = millis();
    switch (mode) {
      case MODE_SCHEDULER:
        if (getLocalTime(&timeinfo, 10000)) {
          if (currentMillis - previousMillis >= interval) {
            previousMillis = currentMillis;

            snprintf(buff, sizeof(buff), "%02d:%02d:%02d %02d/%02d/%04d", timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec, timeinfo.tm_mday, timeinfo.tm_mon + 1, timeinfo.tm_year + 1900);
            Serial.println(buff);
            int dayOfWeek = timeinfo.tm_wday;

            for (uint8_t idxChannel = 0; idxChannel < NUM_CHANNELS; idxChannel++) {

              // skip channel if checksum is wrong or channel is not calibrated yet
              if (dosingData[idxChannel].factor == 0) continue;  // TODO checksum
              for (uint8_t idxScheduling = 0; idxScheduling < NUM_DOSE_SETTINGS; idxScheduling++) {
                // TODO continue if dosingData are invalid

                // use data as efficient as possible
                // 15 bit volume
                //  7 bit weekday
                //  5 bit hour
                //  5 bit minute
                // decompression
                uint8_t doseOnMonday = dosingData[idxChannel].dose[idxScheduling] >> 11 & 0x1;
                uint8_t doseOnTuesday = dosingData[idxChannel].dose[idxScheduling] >> 12 & 0x1;
                uint8_t doseOnWednesday = dosingData[idxChannel].dose[idxScheduling] >> 13 & 0x1;
                uint8_t doseOnThursday = dosingData[idxChannel].dose[idxScheduling] >> 14 & 0x1;
                uint8_t doseOnFriday = dosingData[idxChannel].dose[idxScheduling] >> 15 & 0x1;
                uint8_t doseOnSaturday = dosingData[idxChannel].dose[idxScheduling] >> 16 & 0x1;
                uint8_t doseOnSunday = dosingData[idxChannel].dose[idxScheduling] >> 17 & 0x1;

                if ((dayOfWeek == SUNDAY && doseOnSunday) || (dayOfWeek == MONDAY && doseOnMonday) || (dayOfWeek == TUESDAY && doseOnTuesday) || (dayOfWeek == WEDNESDAY && doseOnWednesday) || (dayOfWeek == THURSDAY && doseOnThursday) || (dayOfWeek == FRIDAY && doseOnFriday) || (dayOfWeek == SATURDAY && doseOnSaturday)) {
                  uint32_t hour = (uint32_t)dosingData[idxChannel].dose[idxScheduling] >> 6 & 0x1F;
                  uint32_t minute = (uint32_t)dosingData[idxChannel].dose[idxScheduling] & 0x3F;

                  if (timeinfo.tm_hour == hour && timeinfo.tm_min == minute) {
                    Serial.println("Now I dose");
                    uint16_t volume = dosingData[idxChannel].dose[idxScheduling] >> 18;
                    if (volume == 0x3FFF) continue;  // default value from EEPROM

                    uint32_t stepsPerDose = (uint32_t)volume * STEPS_PER_REVOLUTION / dosingData[idxChannel].factor;

                    // Enable stepper driver
                    digitalWrite(hwConfig[idxChannel].pinEnable, LOW);
                    digitalWrite(hwConfig[idxChannel].pinDir, HIGH);

                    // Flush stepsPerDose
                    for (int i = 0; i < stepsPerDose; i++) {
                      digitalWrite(hwConfig[idxChannel].pinStep, HIGH);
                      delayMicroseconds(2);
                      digitalWrite(hwConfig[idxChannel].pinStep, LOW);
                      delayMicroseconds(200);
                      esp_task_wdt_reset();
                    }
                    // disable stepper driver
                    digitalWrite(hwConfig[idxChannel].pinEnable, HIGH);

                    dosingData[idxChannel].lastDoseTime = timeinfo;
                    write_eeprom_data();
                  }
                }
              }
            }
          }
        } else {
          Serial.println("Error getting localtime");
        }
        break;
      case MODE_CALIBRATION:

        // Enable stepper driver
        digitalWrite(hwConfig[channel].pinEnable, LOW);
        digitalWrite(hwConfig[channel].pinDir, HIGH);

        // Flush 25 revolutions
        for (int i = 0; i < STEPS_PER_REVOLUTION * 25; i++) {
          digitalWrite(hwConfig[channel].pinStep, HIGH);
          delayMicroseconds(2);  // Short Pulse
          digitalWrite(hwConfig[channel].pinStep, LOW);
          delayMicroseconds(200);
          esp_task_wdt_reset();
        }

        // Disable stepper driver
        digitalWrite(hwConfig[channel].pinEnable, HIGH);

        mode = MODE_SCHEDULER;
        break;

      case MODE_FLUSH:
        // remember current flush channel to decide weatcher we change the channel or
        flushchannel = channel;

        // Enable stepper driver
        digitalWrite(hwConfig[flushchannel].pinEnable, LOW);
        digitalWrite(hwConfig[flushchannel].pinDir, HIGH);

        // Flush 25 revolutions
        for (int i = 0; i < STEPS_PER_REVOLUTION * 25; i++) {
          digitalWrite(hwConfig[flushchannel].pinStep, HIGH);
          delayMicroseconds(2);  // Short Pulse
          digitalWrite(hwConfig[flushchannel].pinStep, LOW);
          delayMicroseconds(200);
          esp_task_wdt_reset();
          if (channel == 255 || channel != flushchannel) {
            break;
          }
        }
        // Disable stepper driver
        digitalWrite(hwConfig[flushchannel].pinEnable, HIGH);

        // switch to scheduler if channel was not switched or button was disabled
        if (channel == 255 || channel == flushchannel) {
          mode = MODE_SCHEDULER;  
        }
        break;
      default:
        Serial.println("ERROR: Unknown mode");
        break;
    }

    // safety, turn pump off
    for (int idxChannel = 0; idxChannel < NUM_CHANNELS; idxChannel++) {
      digitalWrite(hwConfig[idxChannel].pinEnable, HIGH);
    }

    delay(10);
    esp_task_wdt_reset();
    esp_task_wdt_reset_user(MotorDriverTaskWatchdog);
  }
}

void WebServerTask(void* param) {
  Serial.println("Start WebServerTask");

  ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

  // WebSocket event handler
  ws.onEvent([](AsyncWebSocket * serverWS, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
    if (type == WS_EVT_CONNECT) {
      Serial.printf("WebSocket client connected: %u\n", client->id());
    } else if (type == WS_EVT_DISCONNECT) {
      Serial.printf("WebSocket client disconnected: %u\n", client->id());
    } else if (type == WS_EVT_DATA) {
      String msg;
      for (size_t i = 0; i < len; i++) msg += (char)data[i];
      Serial.println("WS recv: " + msg);
      JSONVar jmsg = JSON.parse(msg);
      if (JSON.typeof(jmsg) == "undefined") {
        client->text("{\"type\":\"error\",\"message\":\"invalid json\"}");
        return;
      }
      String t = (const char*)jmsg["type"];
      if (t == "getLastDoseTime") {
        String payload = getLastDoseTime();
        String out = String("{\"type\":\"lastDoseTime\",\"data\":") + payload + String("}");
        client->text(out);
      } else if (t == "getCalibration") {
        String payload = getCalibrationData();
        String out = String("{\"type\":\"calibrationData\",\"data\":") + payload + String("}");
        client->text(out);
      } else if (t == "getDoseScheduling") {
        if (JSON.typeof(jmsg["channel"]) == "undefined") {
          client->text("{\"type\":\"error\",\"message\":\"missing channel\"}");
        } else {
          int ch = (int)jmsg["channel"];
          if (ch < 1 || ch > NUM_CHANNELS) {
            client->text("{\"type\":\"error\",\"message\":\"invalid channel\"}");
          } else {
            String payload = getSchedulerData((uint8_t)(ch - 1));
            String out = String("{\"type\":\"doseScheduling\",\"channel\":") + String(ch) + String(",\"data\":") + payload + String("}");
            client->text(out);
          }
        }
      } else if (t == "flush") {
        uint8_t button = (uint8_t)jmsg["button"];
        String state = (const char*)jmsg["state"];
        mode = MODE_FLUSH;
        if (state == "on") {
          channel = button - 1;
          Serial.printf("Activating Flush: %d\n", channel + 1);
        } else {
          channel = 255;
          Serial.println("Turning Flush off");
        }
        client->text("{\"type\":\"ack\",\"command\":\"flush\"}");
              } else if (t == "startCalibration") {
                channel = (uint8_t)jmsg["channel"] - 1;
                mode = MODE_CALIBRATION;
                client->text("{\"type\":\"ack\",\"command\":\"startCalibration\"}");
              } else if (t == "setChannelScheduling") {
        if (JSON.typeof(jmsg["channel"]) != "undefined" && JSON.typeof(jmsg["data"]) != "undefined") {
          uint8_t writeChannel = (uint8_t)jmsg["channel"] - 1;
          JSONVar data = jmsg["data"];
          for (int idxScheduling = 0; idxScheduling < NUM_DOSE_SETTINGS; idxScheduling++) {
            String strTime = (const char*)data[idxScheduling]["time"];
            uint8_t hour = 255, minute = 255;
            uint16_t volume = 0;
            if (strTime.length() > 0) {
              int colonIndex = strTime.indexOf(':');
              hour = strTime.substring(0, colonIndex).toInt();
              minute = strTime.substring(colonIndex + 1).toInt();
            }
            volume = (uint16_t)data[idxScheduling]["volume"];
            dosingData[writeChannel].dose[idxScheduling] = 0;
            dosingData[writeChannel].dose[idxScheduling] += minute;
            dosingData[writeChannel].dose[idxScheduling] += hour << 6;
            dosingData[writeChannel].dose[idxScheduling] += ((uint8_t)data[idxScheduling]["monday"]) << 11;
            dosingData[writeChannel].dose[idxScheduling] += ((uint8_t)data[idxScheduling]["tuesday"]) << 12;
            dosingData[writeChannel].dose[idxScheduling] += ((uint8_t)data[idxScheduling]["wednesday"]) << 13;
            dosingData[writeChannel].dose[idxScheduling] += ((uint8_t)data[idxScheduling]["thursday"]) << 14;
            dosingData[writeChannel].dose[idxScheduling] += ((uint8_t)data[idxScheduling]["friday"]) << 15;
            dosingData[writeChannel].dose[idxScheduling] += ((uint8_t)data[idxScheduling]["saturday"]) << 16;
            dosingData[writeChannel].dose[idxScheduling] += ((uint8_t)data[idxScheduling]["sunday"]) << 17;
            dosingData[writeChannel].dose[idxScheduling] += ((uint32_t)volume) << 18;
          }
          write_eeprom_data();
          client->text("{\"type\":\"ack\",\"command\":\"setChannelScheduling\"}");
        }
      } else if (t == "setCalibration") {
        if (JSON.typeof(jmsg["data"]) != "undefined") {
          JSONVar data = jmsg["data"];
          for (int idxChannel = 0; idxChannel < NUM_CHANNELS; idxChannel++) {
            dosingData[idxChannel].factor = (uint32_t)data["calibration" + String(idxChannel + 1)] / 25;
          }
          write_eeprom_data();
          client->text("{\"type\":\"ack\",\"command\":\"setCalibration\"}");
        }
      } else {
        client->text("{\"type\":\"error\",\"message\":\"unknown command\"}");
      }
    }
  });

  server.addHandler(&ws);

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send_P(200, "text/html", index_html);
  });

  server.begin();

  for (;;) {
    ArduinoOTA.handle();
    esp_task_wdt_reset();
    esp_task_wdt_reset_user(WebTaskWatchdog);
    delay(10);
  }
}

void updateOTA() {

  // Hostname defaults to esp8266-[ChipID]
  ArduinoOTA.setHostname("libredoser");

  // No authentication by default
  // Password can be set with it's md5 value as well
  // MD5(admin) = 21232f297a57a5a743894a0e4a801fc3
  ArduinoOTA.setPasswordHash("21232f297a57a5a743894a0e4a801fc3");

  ArduinoOTA.onStart([]() {
    String type;
    if (ArduinoOTA.getCommand() == U_FLASH) {
      type = "sketch";
    } else {  // U_FS
      type = "filesystem";
    }

    // NOTE: if updating FS this would be the place to unmount FS using FS.end()
    Serial.println("Start updating " + type);
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("\nEnd");
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("Progress: %u%%\r", (progress / (total / 100)));
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("Error[%u]: ", error);
    if (error == OTA_AUTH_ERROR) {
      Serial.println("Auth Failed");
    } else if (error == OTA_BEGIN_ERROR) {
      Serial.println("Begin Failed");
    } else if (error == OTA_CONNECT_ERROR) {
      Serial.println("Connect Failed");
    } else if (error == OTA_RECEIVE_ERROR) {
      Serial.println("Receive Failed");
    } else if (error == OTA_END_ERROR) {
      Serial.println("End Failed");
    }
  });
  ArduinoOTA.begin();
  Serial.println("OTA update handler ready");
}

void setup() {
  Serial.begin(115200);

  setupHardware();

  if (!EEPROM.begin(EEPROM_SIZE)) {
    Serial.println("EEPROM failed to initialise");
  } else {
    Serial.println("EEPROM initialised");
  }
  setupWifi();
  setupTime();
  load_eeprom_data();
  updateOTA();

  esp_task_wdt_config_t twdt_config = {
    .timeout_ms = 120000,
    .idle_core_mask = (1 << 2) - 1,  // Bitmask of all cores
    .trigger_panic = true,
  };
  esp_task_wdt_reconfigure(&twdt_config);

  ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
  ESP_ERROR_CHECK(esp_task_wdt_status(NULL));

  // Subscribe func_a and func_b as users of the the TWDT
  ESP_ERROR_CHECK(esp_task_wdt_add_user("MotorDriverTask", &MotorDriverTaskWatchdog));
  ESP_ERROR_CHECK(esp_task_wdt_add_user("WebServerTask", &WebTaskWatchdog));

  xTaskCreatePinnedToCore(
    MotorDriverTask,         // Function to implement the task
    "MotorDriver",           // Name of the task
    4096,                    // Stack size in words
    NULL,                    // Task input parameter
    1,                       // Priority of the task
    &MotorDriverTaskHandle,  // Task handle.
    0);                      // Core where the task should run

  xTaskCreatePinnedToCore(
    WebServerTask,   // Function to implement the task
    "Webserver",     // Name of the task
    16000,           // Stack size in words
    NULL,            // Task input parameter
    2,               // Priority of the task
    &WebTaskHandle,  // Task handle.
    1);              // Core where the task should run
}

void loop() {
  esp_task_wdt_reset();
  delay(10);
}