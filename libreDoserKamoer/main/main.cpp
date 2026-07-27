#include <Arduino.h>
#include <esp_task_wdt.h>
#include <WiFi.h>
#include <WebServer.h>

#include "time.h"
#include <Wire.h>
#include "nvdata.h"
#include "servo42d.h"

#include <Update.h>

#include <ArduinoOTA.h>

// Task handling
TaskHandle_t WebTaskHandle;
TaskHandle_t MotorDriverTaskHandle;
TaskHandle_t serialReaderTaskHandle;

static esp_task_wdt_user_handle_t WebTaskWatchdog;
static esp_task_wdt_user_handle_t MotorDriverTaskWatchdog;

esp_task_wdt_config_t WDT_TIMEOUT;

struct ChannelData dosingData[NUM_CHANNELS];  // set memory to fast memory or copy data

// Serial frame buffering
struct SerialFrame {
  uint32_t timestamp_ms;  // Milliseconds since startup
  uint8_t frame[64];
  size_t length;
  bool is_response;  // true for response, false for command
};

const int FRAME_BUFFER_SIZE = 200;
SerialFrame frame_buffer[FRAME_BUFFER_SIZE];
int frame_buffer_head = 0;
int frame_buffer_count = 0;

void add_frame_to_buffer(const uint8_t *data, size_t len, bool is_response) {
  frame_buffer[frame_buffer_head].timestamp_ms = millis();
  memcpy(frame_buffer[frame_buffer_head].frame, data, len);
  frame_buffer[frame_buffer_head].length = len;
  frame_buffer[frame_buffer_head].is_response = is_response;
  frame_buffer_head = (frame_buffer_head + 1) % FRAME_BUFFER_SIZE;
  if (frame_buffer_count < FRAME_BUFFER_SIZE) {
    frame_buffer_count++;
  }
}

// Connection timeout
const int wifiTimeout = 15000;  // 15 seconds
bool inAPMode = false;

const char *AP_SSID = "libredoser";
const char *AP_PASSWORD = "libredoser";

const char *ntpServer = "pool.ntp.org";
const long gmtOffset_sec = 0;
const int daylightOffset_sec = 0;

WebServer server(80);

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

static const uint8_t DS3231_ADDRESS = 0x68;

static uint8_t bcdToDec(uint8_t val) {
  return (val >> 4) * 10 + (val & 0x0F);
}

static uint8_t decToBcd(uint8_t val) {
  return ((val / 10) << 4) | (val % 10);
}

bool ds3231_begin() {
  Wire.beginTransmission(DS3231_ADDRESS);
  return Wire.endTransmission() == 0;
}

bool ds3231_read_time(struct tm &tm) {
  Wire.beginTransmission(DS3231_ADDRESS);
  Wire.write(0x00);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom(DS3231_ADDRESS, (uint8_t)7) != 7) {
    return false;
  }
  uint8_t seconds = bcdToDec(Wire.read() & 0x7F);
  uint8_t minutes = bcdToDec(Wire.read());
  uint8_t hours = bcdToDec(Wire.read() & 0x3F);
  Wire.read();
  tm.tm_mday = bcdToDec(Wire.read());
  uint8_t monthReg = Wire.read();
  tm.tm_mon = bcdToDec(monthReg & 0x1F) - 1;
  tm.tm_year = bcdToDec(Wire.read()) + 100;
  tm.tm_hour = hours;
  tm.tm_min = minutes;
  tm.tm_sec = seconds;
  tm.tm_isdst = -1;
  return true;
}

bool ds3231_set_time(const struct tm &tm) {
  Wire.beginTransmission(DS3231_ADDRESS);
  Wire.write(0x00);
  Wire.write(decToBcd(tm.tm_sec));
  Wire.write(decToBcd(tm.tm_min));
  Wire.write(decToBcd(tm.tm_hour));
  Wire.write(decToBcd(tm.tm_wday == 0 ? 7 : tm.tm_wday));
  Wire.write(decToBcd(tm.tm_mday));
  Wire.write(decToBcd(tm.tm_mon + 1));
  Wire.write(decToBcd(tm.tm_year % 100));
  return Wire.endTransmission() == 0;
}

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
	<script src='https://ajax.googleapis.com/ajax/libs/jquery/3.2.1/jquery.min.js'></script>

	<title>Libre-Doser Control Panel</title>

	<style>
		/* Coral reef theme */
		body {
			font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
			margin: 0;
			background: linear-gradient(135deg, #88d8f7 0%, #187bcd 100%);
			color: #023047;
		}

		/* Navigation tabs */
		.tab {
			display: flex;
			flex-wrap: wrap;
			gap: 4px;
			background: #016064; /* deep teal */
			box-shadow: 0 2px 4px rgba(0,0,0,.2);
			overflow-x: auto;
		}

		.tab button {
			flex: 1 0 auto;
			padding: 12px 18px;
			border: none;
			background: none;
			color: #ffe5d9;
			cursor: pointer;
			font-size: 16px;
			transition: background .3s, color .3s;
			white-space: nowrap;
		}

		.tab button:hover {
			background: rgba(255,229,217,0.2);
		}

		@media (max-width: 650px) {
			.tab button {
				padding: 10px 12px;
				font-size: 14px;
			}

			.tabcontent {
				padding: 12px;
			}

			input[type="number"], input[type="time"], input[type="text"], input[type="password"] {
				width: 100%;
				box-sizing: border-box;
			}

			table {
				width: 100%;
				display: block;
				overflow-x: auto;
			}
		}

		.tab button.active {
			background: #ff7f50; /* coral */
			color: #023047;
		}

		.tabcontent {
			display: none;
			padding: 20px;
			border: 1px solid #ff7f50;
			border-top: none;
			background: #fffaf0;
			border-radius: 0 0 8px 8px;
		}

		.flush-btn {
			padding: 10px 20px;
			margin: 5px;
			font-size: 16px;
			border: none;
			border-radius: 5px;
			color: #fff;
			background: #ff7f50;
			cursor: pointer;
			transition: background .3s;
		}

		.flush-btn.active {
			background: #023047;
		}

		/* form inputs */
		input[type="number"], input[type="time"], input[type="text"], input[type="password"] {
			padding: 6px;
			border: 1px solid #ccc;
			border-radius: 4px;
		}
	</style>
</head>

<body>

	<nav class="tab">
		<button data-tab="Status" class="tablinks">Status</button>
		<button data-tab="Scheduling" class="tablinks">Scheduling</button>
		<button data-tab="SingleShot" class="tablinks">SingleShot</button>
		<button data-tab="Calibration" class="tablinks">Calibration</button>
		<button data-tab="Flush" class="tablinks">Flush</button>
		<button data-tab="BackToBottle" class="tablinks">Back to Bottle</button>
		<button data-tab="SERVO42D" class="tablinks">SERVO42D</button>
		<button data-tab="SerialLog" class="tablinks">Serial Log</button>
		<button data-tab="WiFi" class="tablinks">WiFi</button>
		<button data-tab="Update" class="tablinks">Update</button>
	</nav>

	<section id="Status" class="tabcontent">
		<h3>Status</h3>
		<p id="last_dose_time_channel1"></p>
		<p id="last_dose_time_channel2"></p>
		<p id="last_dose_time_channel3"></p>
		<p id="last_dose_time_channel4"></p>
		<p id="last_dose_time_channel5"></p>
		<p id="last_dose_time_channel6"></p>
		<p id="last_dose_time_channel7"></p>
	</section>

	<section id="Scheduling" class="tabcontent">
		<h3>Scheduling</h3>
		<h3>Channel</h3>
		<form id="formChannel">
			<ul>
				<li>
					<input type="radio" value="1" name="channel" id="1" onclick="getDoseSchedulingTime(1);"
						checked="checked" />
					<label for="1">KH</label>
				</li>
				<li>
					<input type="radio" value="2" name="channel" id="2" onclick="getDoseSchedulingTime(2);" />
					<label for="2">Ca1</label>
				</li>
				<li>
					<input type="radio" value="3" name="channel" id="3" onclick="getDoseSchedulingTime(3);" />
					<label for="3">Ca2</label>
				</li>
				<li>
					<input type="radio" value="4" name="channel" id="4" onclick="getDoseSchedulingTime(4);" />
					<label for="4">nutri-basic #1</label>
				</li>
				<li>
					<input type="radio" value="5" name="channel" id="5" onclick="getDoseSchedulingTime(5);" />
					<label for="5">nutri-basic #2</label>
				</li>
				<li>
					<input type="radio" value="6" name="channel" id="6" onclick="getDoseSchedulingTime(6);" />
					<label for="6">chem-individual IF</label>
				</li>
				<li>
					<input type="radio" value="7" name="channel" id="7" onclick="getDoseSchedulingTime(7);" />
					<label for="7">Free</label>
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
		</form>
		<button class="submit_scheduling_btn">Submit Schedule</button>
	</section>

	<section id="SingleShot" class="tabcontent">
		<h3>Channel</h3>
		<p>Select Channel:</p>
		<label><input type="radio" value="1" name="single_shot_channel" checked> KH </label><br>
		<label><input type="radio" value="2" name="single_shot_channel"> Ca1 </label><br>
		<label><input type="radio" value="3" name="single_shot_channel"> Ca2 </label><br>
		<label><input type="radio" value="4" name="single_shot_channel"> nutri-basic #1 </label><br>
		<label><input type="radio" value="5" name="single_shot_channel"> nutri-basic #2 </label><br>
		<label><input type="radio" value="6" name="single_shot_channel"> chem-individual IF</label><br>
		<label><input type="radio" value="7" name="single_shot_channel"> Free </label><br>

		<input type="number" name="volume" id="single_shot_volume" min="0">
		<button onclick="sendSingleShot()">Dose</button>

	</section>

  <section id="Calibration" class="tabcontent">
    <h3>Calibration</h3>
    <form id="calibrationForm" style="display:flex;flex-direction:column;gap:10px;align-items:flex-start;max-width:360px;">
      <label style="width:100%;display:flex;justify-content:space-between;align-items:center;">KH:<input type="number" id="calibration1" min="0" style="width:140px;"></label>
      <label style="width:100%;display:flex;justify-content:space-between;align-items:center;">Ca1:<input type="number" id="calibration2" min="0" style="width:140px;"></label>
      <label style="width:100%;display:flex;justify-content:space-between;align-items:center;">Ca2:<input type="number" id="calibration3" min="0" style="width:140px;"></label>
      <label style="width:100%;display:flex;justify-content:space-between;align-items:center;">nutri-basic #1:<input type="number" id="calibration4" min="0" style="width:140px;"></label>
      <label style="width:100%;display:flex;justify-content:space-between;align-items:center;">nutri-basic #2:<input type="number" id="calibration5" min="0" style="width:140px;"></label>
      <label style="width:100%;display:flex;justify-content:space-between;align-items:center;">chem-individual IF:<input type="number" id="calibration6" min="0" style="width:140px;"></label>
      <label style="width:100%;display:flex;justify-content:space-between;align-items:center;">Free:<input type="number" id="calibration7" min="0" style="width:140px;"></label>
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
  getLastDoseTime();
  getCalibrationData();
}

function getLastDoseTime(){
    let xhr = new XMLHttpRequest();
    xhr.open("GET", "/lastdosetime");
    xhr.onreadystatechange = function() {
        if (this.readyState === XMLHttpRequest.DONE && this.status === 200) {
            let myObj = JSON.parse(this.responseText);
            console.log(myObj);
            document.getElementById("lastDoseTimeChannel1").innerHTML = "Channel 1: " + myObj.lastDoseTimeChannel1;
            document.getElementById("lastDoseTimeChannel2").innerHTML = "Channel 2: " + myObj.lastDoseTimeChannel2;
            document.getElementById("lastDoseTimeChannel3").innerHTML = "Channel 3: " + myObj.lastDoseTimeChannel3;
        }
    };
    xhr.open("GET", "/lastdosetime", true);
    xhr.send();
}

function getCalibrationData(){
    let xhr = new XMLHttpRequest();
    xhr.open("GET", "/getcalibration");
    xhr.onreadystatechange = function() {
        if (this.readyState === XMLHttpRequest.DONE && this.status === 200) {
            let myObj = JSON.parse(this.responseText);
            console.log(myObj);
            document.getElementById("CalibrationDataChannel1").value = myObj.calibration1;
            document.getElementById("CalibrationDataChannel2").value = myObj.calibration2;
            document.getElementById("CalibrationDataChannel3").value = myObj.calibration3;
        }
    };
    xhr.open("GET", "/getcalibration", true);
    xhr.send();
}

function getDoseSchedulingTime(channelID){
    let xhr = new XMLHttpRequest();
    xhr.open("GET", "/getdosescheduling?channel=" + channelID);
    xhr.onreadystatechange = function() {
        if (this.readyState === XMLHttpRequest.DONE && this.status === 200) {
            let myObj = JSON.parse(this.responseText);
            console.log(myObj);

            for (let idxScheduling = 0; idxScheduling < 12; idxScheduling++) {
              document.getElementById("monday" + idxScheduling).checked = myObj[idxScheduling].monday;
              document.getElementById("tuesday" + idxScheduling).checked = myObj[idxScheduling].tuesday;
              document.getElementById("wednesday" + idxScheduling).checked = myObj[idxScheduling].wednesday;
              document.getElementById("thursday" + idxScheduling).checked = myObj[idxScheduling].thursday;
              document.getElementById("friday" + idxScheduling).checked = myObj[idxScheduling].friday;
              document.getElementById("saturday" + idxScheduling).checked = myObj[idxScheduling].saturday;
              document.getElementById("sunday" + idxScheduling).checked = myObj[idxScheduling].sunday;
              document.getElementById("time" + idxScheduling).value = myObj[idxScheduling].time;
              document.getElementById("volume" + idxScheduling).value = myObj[idxScheduling].volume;
            }

        }
    };
    xhr.send();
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
                sendFlushState(buttonId, 'on'); // Send state 'off' to ESP32
            } else {
                btn.classList.add('active');
                btn.textContent = `Flush ${buttonId}: On`;
                sendFlushState(buttonId, 'off'); // Send state 'on' to ESP32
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
                btn.textContent = `Flush ${buttonId}: Off`;
                sendFlushState(buttonId, 'on'); // Send state 'off' to ESP32
            } else {
                btn.classList.add('active');
                btn.textContent = `Flush ${buttonId}: On`;
                sendFlushState(buttonId, 'off'); // Send state 'on' to ESP32
            }
        } else {
            btn.classList.remove('active');
            btn.textContent = `Flush ${index + 1}: Off`;
        }
    });
}

function sendFlushState(buttonId, state) {
    var xhr = new XMLHttpRequest();
    xhr.open("GET", `/flush?button=${buttonId}&state=${state}`, true);
    xhr.send();
}
</script>
</body>

</html>
)rawliteral";


void load_eeprom_data() {

  Serial.println("Read EEPROM ");
  // TODO check if valid data are there
  uint8_t* ptrDosingData = (uint8_t*)&dosingData;
  for (uint16_t address = 0; address < NUM_CHANNELS * sizeof(struct ChannelData); address++) {
    ptrDosingData[address] = EEPROM.read(address);
  }
}

void write_eeprom_data() {
  Serial.println("Write EEPROM");

  uint8_t *ptrDosingData = (uint8_t *)&dosingData;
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

int loadWifiCredentials(char *ssid, char *password) {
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
  char buf1[32];
  String json = "{";
  for (uint8_t channel = 0; channel < NUM_CHANNELS; channel++) {
    sprintf(buf1, "%02d:%02d:%02d %02d/%02d/%04d",
            dosingData[channel].lastDoseTime.tm_hour,
            dosingData[channel].lastDoseTime.tm_min,
            dosingData[channel].lastDoseTime.tm_sec,
            dosingData[channel].lastDoseTime.tm_mday,
            dosingData[channel].lastDoseTime.tm_mon + 1,
            dosingData[channel].lastDoseTime.tm_year + 1900);
    json += "\"lastDoseTimeChannel" + String(channel + 1) + "\":\"" + String(buf1) + "\"";
    if (channel < NUM_CHANNELS - 1) {
      json += ",";
    }
  }
  json += "}";
  return json;
}

String getSchedulerData(uint8_t requestedChannel) {
  Serial.print("Start getSchedulerData channel ");
  Serial.println(requestedChannel + 1);
  String json = "[";
  char timebuf[6];

  for (uint8_t idxScheduling = 0; idxScheduling < NUM_DOSE_SETTINGS; idxScheduling++) {
    const DoseDate &dose = dosingData[requestedChannel].dose[idxScheduling];
    sprintf(timebuf, "%02d:%02d", dose.hour, dose.minute);
    json += "{";
    json += "\"monday\":" + String((uint8_t)dose.monday) + ",";
    json += "\"tuesday\":" + String((uint8_t)dose.tuesday) + ",";
    json += "\"wednesday\":" + String((uint8_t)dose.wednesday) + ",";
    json += "\"thursday\":" + String((uint8_t)dose.thursday) + ",";
    json += "\"friday\":" + String((uint8_t)dose.friday) + ",";
    json += "\"saturday\":" + String((uint8_t)dose.saturday) + ",";
    json += "\"sunday\":" + String((uint8_t)dose.sunday) + ",";
    json += "\"time\":\"" + String(timebuf) + "\",";
    json += "\"volume\":" + String(dose.volume_ul);
    json += "}";
    if (idxScheduling < NUM_DOSE_SETTINGS - 1) {
      json += ",";
    }
  }
  json += "]";
  Serial.println(json);
  return json;
}

String getCalibrationData() {
  String json = "{";
  for (uint8_t channel = 0; channel < NUM_CHANNELS; channel++) {
    json += "\"calibration" + String(channel + 1) + "\":" + String(dosingData[channel].factor * 25);
    if (channel < NUM_CHANNELS - 1) {
      json += ",";
    }
  }
  json += "}";
  return json;
}

// ===== Checksum (8-bit sum) =====
uint8_t checksum_8bit(const uint8_t *data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc += data[i];
  }
  return crc;
}

// ===== CRC32 Calculation =====
uint32_t crc32_mpeg2(const uint8_t *data, size_t len) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= ((uint32_t)data[i]) << 24;
    for (int j = 0; j < 8; j++) {
      crc = (crc << 1) ^ ((crc & 0x80000000) ? 0x04C11DB7 : 0);
    }
  }
  return crc & 0xFFFFFFFF;
}

// ===== Channel Data Checksum =====
// The checksum covers everything *except* the checksum field itself and
// the lastDoseTime field, since the time is updated frequently and should
// not invalidate the stored schedule/calibration data.
uint32_t calculate_channel_checksum(struct ChannelData *channel) {
  // start at the first field after lastDoseTime
  uint8_t *base = (uint8_t *)&channel->lastDoseTime + sizeof(channel->lastDoseTime);
  size_t checksum_offset = offsetof(struct ChannelData, checksum);
  size_t len = checksum_offset - (base - (uint8_t *)channel);
  return crc32_mpeg2(base, len);
}

// Validate channel data integrity
bool is_channel_valid(uint8_t channel_idx) {
  if (channel_idx >= NUM_CHANNELS)
    return false;
  uint32_t calculated = calculate_channel_checksum(&dosingData[channel_idx]);
  bool valid = (dosingData[channel_idx].checksum == calculated);
  if (!valid) {
    Serial.printf("Channel %d checksum mismatch: stored=0x%08lX, calculated=0x%08lX\n",
                  channel_idx, dosingData[channel_idx].checksum, calculated);
  }
  return valid;
}

// ===== Build frame =====
size_t build_frame(uint8_t addr,
                   uint8_t cmd,
                   const uint8_t *payload,
                   size_t payload_len,
                   uint8_t *out_frame) {

  size_t index = 0;
  out_frame[index++] = 0xFA;
  out_frame[index++] = addr;
  out_frame[index++] = cmd;

  for (size_t i = 0; i < payload_len; i++) {
    out_frame[index++] = payload[i];
  }

  uint8_t crc = checksum_8bit(out_frame, index);
  out_frame[index++] = crc;

  // Buffer the frame with timestamp
  add_frame_to_buffer(out_frame, index, false);

  Serial.print("Send: ");
  Serial.print(index);
  Serial.print(", data: ");
  for (size_t i = 0; i < index; i++) {
    if (out_frame[i] < 0x10)
      Serial.print("0");
    Serial.print(out_frame[i], HEX);
    Serial.print(" ");
  }
  Serial.println();

  return index;
}

void read_version(uint8_t channel) {
  uint8_t frame[8];
  size_t len = build_frame(channel,
                           CODE_READ_VERSION,
                           nullptr,
                           0,
                           frame);

  Serial1.write(frame, len);
  Serial1.flush();
}

void read_all_param(uint8_t channel) {
  uint8_t frame[8];
  size_t len = build_frame(channel,
                           CODE_READ_ALL_PARAMS,
                           nullptr,
                           0,
                           frame);

  Serial1.write(frame, len);
  Serial1.flush();
}

void screen_off(uint8_t channel) {
  uint8_t payload[1] = { 1 };
  uint8_t frame[5];
  size_t len = build_frame(channel,
                           CODE_AUTOMATIC_SCREEN_OFF,
                           payload,
                           1,
                           frame);
  Serial1.write(frame, len);
  Serial1.flush();
}

void set_work_mode(uint8_t channel, uint8_t work_mode) {
  uint8_t payload[1] = { work_mode };
  uint8_t frame[5];
  size_t len = build_frame(channel,
                           CODE_SET_WORK_MODE,
                           payload,
                           1,
                           frame);
  Serial1.write(frame, len);
  Serial1.flush();
}

void set_work_current(uint8_t channel, uint16_t work_current) {
  uint8_t payload[2] = { (uint8_t)(work_current >> 8) & 0xFF, (uint8_t)work_current & 0xFF };
  uint8_t frame[6];
  size_t len = build_frame(channel,
                           CODE_SET_WORK_CURRENT,
                           payload,
                           2,
                           frame);
  Serial1.write(frame, len);
  Serial1.flush();
}

void set_holding_current(uint8_t channel) {
  uint8_t payload[2] = { 0 };
  uint8_t frame[6];
  size_t len = build_frame(channel,
                           CODE_SET_HOLD_CURRENT,
                           payload,
                           1,
                           frame);
  Serial1.write(frame, len);
  Serial1.flush();
}

void set_subdivision(uint8_t channel, uint8_t mstep) {
  uint8_t payload[1] = { mstep };
  uint8_t frame[6];
  size_t len = build_frame(channel,
                           CODE_SET_SUBDIVISIONS,
                           payload,
                           1,
                           frame);
  Serial1.write(frame, len);
  Serial1.flush();
}

void calibrate_encoder(uint8_t channel) {
  uint8_t payload[1] = { 0 };
  uint8_t frame[5];
  size_t len = build_frame(channel,
                           CODE_CALIBRATE_ENCODER,
                           payload,
                           1,
                           frame);
  Serial1.write(frame, len);
  Serial1.flush();
}

void relative_function_pulses(uint8_t channel,
                              bool direction,
                              uint16_t speed,
                              uint8_t acceleration,
                              uint32_t pulses) {

  Serial.print("relative_function_pulses(");
  Serial.print(channel);
  Serial.print(", ");
  Serial.print(direction);
  Serial.print(", ");
  Serial.print(speed);
  Serial.print(", ");
  Serial.print(acceleration);
  Serial.print(", ");
  Serial.print(pulses);
  Serial.println(")");

  uint8_t payload[7] = {
    (uint8_t)((speed >> 8) & 0x0F) + (direction ? 0xF0 : 0x00),
    (uint8_t)(speed & 0xFF),
    acceleration,
    (uint8_t)((pulses >> 24) & 0xFF),
    (uint8_t)((pulses >> 16) & 0xFF),
    (uint8_t)((pulses >> 8) & 0xFF),
    (uint8_t)(pulses & 0xFF)
  };

  uint8_t frame[16];
  size_t len = build_frame(channel,
                           CODE_POSITION_MODE,
                           payload,
                           7,
                           frame);
  Serial1.write(frame, len);
  Serial1.flush();
}

void emergency_stop(uint8_t channel) {
  Serial.print("emergency_stop ");
  Serial.println(channel);

  uint8_t payload[7] = { 0, 0, 0, 0, 0, 0, 0 };

  uint8_t frame[16];
  size_t len = build_frame(channel,
                           CODE_POSITION_MODE,
                           payload,
                           7,
                           frame);

  Serial1.write(frame, len);
  Serial1.flush();
}

void enable_motor(uint8_t channel, bool state) {
  Serial.print("enable_motor ");
  Serial.println(channel);

  uint8_t payload[1] = { (uint8_t)state };

  uint8_t frame[16];
  size_t len = build_frame(channel,
                           CODE_MOTOR_ENABLE_STATE,
                           payload,
                           1,
                           frame);

  Serial1.write(frame, len);
  Serial1.flush();
}

// read a complete response frame from Serial1 and return its length
// the protocol uses 0xFB as the header byte, followed by address, command, any
// payload bytes and finally a 1‑byte CRC (8‑bit sum).  there is no explicit
// length field, so we keep reading until the CRC of all received bytes (except
// the last) matches the last byte.  this allows variable‑length replies from
// the SERVO42D.
bool waitingForACK(uint8_t *outBuf, size_t &outLen, size_t maxLen = 64,
                   unsigned long timeout_ms = 3000) {
  bool retVal = false;
  unsigned long start = millis();
  uint8_t rxByte;
  uint8_t rxBuffer[64];  // fixed maximum to avoid overflow
  size_t rxCnt = 0;

  while (true) {
    if (Serial1.available() > 0) {
      rxByte = Serial1.read();
      if (rxCnt == 0) {
        // wait for header
        if (rxByte == 0xFB) {
          rxBuffer[rxCnt++] = rxByte;
        }
      } else {
        // already started reception
        if (rxCnt < maxLen) {
          rxBuffer[rxCnt++] = rxByte;
        }
      }
    }

    // check if we have at least header+addr+cmd+crc = 4 bytes
    if (rxCnt >= 4) {
      // compute checksum of all bytes except last
      uint8_t crc = checksum_8bit(rxBuffer, rxCnt - 1);
      if (crc == rxBuffer[rxCnt - 1]) {
        // valid frame received
        retVal = true;
        break;
      }
      // if checksum failed and we're at maxLen we give up and reset
      if (rxCnt >= maxLen) {
        rxCnt = 0;  // discard and look for new header
      }
    }

    if (millis() - start > timeout_ms) {
      // timeout
      retVal = false;
      outLen = 0;
      return retVal;
    }
  }

  // copy result to caller buffer
  outLen = rxCnt;
  if (outLen > 0 && outBuf != nullptr) {
    memcpy(outBuf, rxBuffer, outLen);
  }

  // Disable after finished
  if (rxBuffer[0] == 0xFB && rxBuffer[2] == CODE_POSITION_MODE && rxBuffer[3] == 0x02){
    uint8_t channel = rxBuffer[1];
    enable_motor(channel, false);
  }

  // Buffer the frame with timestamp
  add_frame_to_buffer(rxBuffer, rxCnt, true);

  Serial.print("Recv: ");
  Serial.print(outLen);
  Serial.print(", data: ");
  for (size_t i = 0; i < outLen; i++) {
    if (rxBuffer[i] < 0x10)
      Serial.print("0");
    Serial.print(rxBuffer[i], HEX);
    Serial.print(" ");
  }
  Serial.println();

  return retVal;
}

void setupHardware() {
  // set pins as output

  Serial1.begin(SERVO_BAUD, SERIAL_8N1, 1, 2);  // UART to MKS SERVO42D (pins 44=TX, 43=RX)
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
  bool ntpSuccess = false;
  bool timeout_rtc = false;

  Wire.begin(21, 22);

  if (!ds3231_begin()) {
    Serial.println("Couldn't find RTC");
    timeout_rtc = true;
  }

  if (WiFi.status() == WL_CONNECTED) {
    configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
    struct tm timeinfo;
    if (getLocalTime(&timeinfo)) {
      Serial.println("NTP time acquired");
      ntpSuccess = true;

      if (!timeout_rtc) {
        ds3231_set_time(timeinfo);
      }
    }
  }

  if (!ntpSuccess) {
    Serial.println("Using DS3231 time");
    struct tm rtc_time;
    if (ds3231_read_time(rtc_time)) {
      time_t t = mktime(&rtc_time);
      struct timeval now_tv;
      now_tv.tv_sec = t;
      now_tv.tv_usec = 0;
      settimeofday(&now_tv, NULL);
    } else {
      Serial.println("Failed to read DS3231 time");
    }
  }
}

void MotorDriverTask(void *param) {
  Serial.println("Start MotorDriverTask");

  struct tm timeinfo;
  struct tm last_checked_time;

  // Initialize last_checked_time to a known value
  memset(&last_checked_time, 0, sizeof(last_checked_time));
  // Try to populate last_checked_time from system time
  getLocalTime(&last_checked_time, 10000);

  // Handle watchdog
  esp_task_wdt_add(NULL);

  unsigned long startTime;
  unsigned long previousMillis = 0;
  unsigned long currentMillis = 0;

  uint8_t flushchannel = 255;

  char buff[20];
  uint32_t hour = -1;
  uint32_t minute = -1;
  uint32_t volume = 0;

  uint8_t channel = 0;

  for (channel = 1; channel <= NUM_CHANNELS; channel++) {
    read_version(channel);

    delay(100);


    read_all_param(channel);

    delay(100);


    screen_off(channel);

    delay(100);


    set_work_mode(channel, WORK_MODE_SR_CLOSE);

    delay(100);


    set_work_current(channel, WORK_CURRENT[channel - 1]);

    delay(100);

    set_holding_current(channel);

    delay(100);

    set_subdivision(channel, PULSES_PER_REVOLUTION / 200);

    delay(100);

    enable_motor(channel, true);

    delay(100);

    enable_motor(channel, false);

    esp_task_wdt_reset();
    esp_task_wdt_reset_user(MotorDriverTaskWatchdog);
  }

  for (;;) {
    currentMillis = millis();

    if (currentMillis - previousMillis >= interval) {
      if (getLocalTime(&timeinfo, 10000)) {
        previousMillis = currentMillis;

            sprintf(buff, "%02d:%02d:%02d %02d/%02d/%04d", timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec, timeinfo.tm_mday, timeinfo.tm_mon + 1, timeinfo.tm_year + 1900);
            Serial.println(buff);
            int dayOfWeek = timeinfo.tm_wday;

        time_t now_epoch = mktime(&timeinfo);
        time_t last_epoch = mktime(&last_checked_time);

        for (channel = 0; channel < NUM_CHANNELS; channel++) {

          // skip channel if checksum is wrong or channel is not calibrated yet
          if (!is_channel_valid(channel))
            continue;
          if (dosingData[channel].factor <= 0)
            continue;
          for (uint8_t i = 0; i < NUM_DOSE_SETTINGS; i++) {
            // skip if dosingData are invalid (hour/minute == 0xFF)
            bool doseOnMonday = dosingData[channel].dose[i].monday;
            bool doseOnTuesday = dosingData[channel].dose[i].tuesday;
            bool doseOnWednesday = dosingData[channel].dose[i].wednesday;
            bool doseOnThursday = dosingData[channel].dose[i].thursday;
            bool doseOnFriday = dosingData[channel].dose[i].friday;
            bool doseOnSaturday = dosingData[channel].dose[i].saturday;
            bool doseOnSunday = dosingData[channel].dose[i].sunday;

            if ((dayOfWeek == SUNDAY && doseOnSunday) || (dayOfWeek == MONDAY && doseOnMonday) || (dayOfWeek == TUESDAY && doseOnTuesday) || (dayOfWeek == WEDNESDAY && doseOnWednesday) || (dayOfWeek == THURSDAY && doseOnThursday) || (dayOfWeek == FRIDAY && doseOnFriday) || (dayOfWeek == SATURDAY && doseOnSaturday)) {
              hour = (uint32_t)dosingData[channel].dose[i].hour;
              minute = (uint32_t)dosingData[channel].dose[i].minute;

              // Skip if time is invalid (0xFF sentinel)
              if (hour == 0xFF || minute == 0xFF)
                continue;

              struct tm scheduled_tm = timeinfo;
              scheduled_tm.tm_hour = hour;
              scheduled_tm.tm_min = minute;
              scheduled_tm.tm_sec = 0;
              scheduled_tm.tm_isdst = -1;

              time_t scheduled_epoch = mktime(&scheduled_tm);

              if (last_epoch < scheduled_epoch && scheduled_epoch <= now_epoch) {
                volume = dosingData[channel].dose[i].volume_ul;
                if (volume == 0xFFFFFFFF)
                  continue;  // default value from EEPROM

                // Check if calibration factor is valid
                if (dosingData[channel].factor <= 0) {
                  Serial.printf("ERROR: Channel %d has invalid calibration factor (%.5f), skipping dose\n",
                                channel + 1, dosingData[channel].factor);
                  continue;
                }

                Serial.println("Now I dose");


                enable_motor(channel, true);
                delay(100);

                double steps_d = (double)volume * (double)PULSES_PER_REVOLUTION / (double)dosingData[channel].factor;
                uint32_t stepsPerDose = (uint32_t)(steps_d + 0.5);

                relative_function_pulses(channel + 1, false, MAX_SPEED[channel], ACCELERATION, stepsPerDose);

                dosingData[channel].lastDoseTime = timeinfo;
                write_eeprom_data();
              }
            }
          }
        }
        last_checked_time = timeinfo;
      } else {
        Serial.println("Error getting localtime");
      }
    }

    delay(10);
    esp_task_wdt_reset();
    esp_task_wdt_reset_user(MotorDriverTaskWatchdog);
  }
}

void serialReaderTask(void *param) {
  uint8_t buf[64];
  size_t len = 0;

  for (;;) {
    if (waitingForACK(buf, len)) {
      // frame stored in buf with length len; additional processing can go here
    }
    delay(500);
  }
}

void WebServerTask(void *param) {
  Serial.println("Start WebServerTask");

  ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

  server.on("/", HTTP_GET, []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/html", index_html);
  });
  // Request for the latest sensor readings
  server.on("/lastdosetime", HTTP_GET, []() {
    String json = getLastDoseTime();
    Serial.println(json);
    server.send(200, "application/json", json);
  });

  server.on("/getdosescheduling", HTTP_GET, []() {
    if (server.hasArg("channel")) {
      uint8_t requestedChannel = (uint8_t)server.arg("channel").toInt();
      String json = getSchedulerData(requestedChannel - 1);
      server.send(200, "application/json", json);
    } else {
      server.send(200, "text/plain", "No channel received");
    }
  });

  server.on("/getcalibration", HTTP_GET, []() {
    String json = getCalibrationData();
    Serial.println(json);
    server.send(200, "application/json", json);
  });


  server.on("/calibration", HTTP_GET, []() {
    bool bValidData = 0;
    for (int idxChannel = 0; idxChannel < NUM_CHANNELS; idxChannel++) {
      String strIdxChannel = String(idxChannel + 1, DEC);
      if (server.hasArg("CalibrationDataChannel" + strIdxChannel)) {
        uint32_t calibrationVolumeMlPerMinute = (uint32_t)server.arg("CalibrationDataChannel" + strIdxChannel).toInt();
        dosingData[idxChannel].factor = calibrationVolumeMlPerMinute / 25;  // Rotations per calibration
        bValidData = 1;
      }
    }
    // write EEPROM
    if (bValidData) {
      write_eeprom_data();
    }
    server.send(200, "text/plain", "/");
  });

  // Route for root / web page
  server.on("/setWiFi", HTTP_POST, []() {
    if (server.hasArg("ssid") && server.hasArg("password")) {
      // overwrite EEPROM
      writeWifiCredentials(server.arg("ssid"), server.arg("password"));
      // TODO sync retsart with other core
      server.send(200, "text/plain", "WiFi settings updated");
      esp_restart();
    } else {
      server.send(200, "text/plain", "WiFi settings update failed TODO");
    }
  });


  server.on("/flush", HTTP_GET, []() {
    if (server.hasArg("button") && server.hasArg("state")) {
      mode = MODE_FLUSH;
      if (server.arg("state").compareTo("on") == 0) {
        channel = (uint8_t)server.arg("button").toInt() - 1;
        Serial.print("Activating Flush: ");
        Serial.println(channel + 1);
      } else {
        channel = 255;
        Serial.println("Turning Flush off: ");
      }
      // Code to activate the specific flush and deactivate others
    }
    server.send(200, "text/plain", "Command received");
  });

  server.on("/setchannelschedulingdata", HTTP_GET, []() {
    Serial.println("setchannelschedulingdata");
    if (server.hasArg("channel")) {
      uint8_t writeChannel = (uint8_t)server.arg("channel").toInt() - 1;

      for (int idxScheduling = 0; idxScheduling < NUM_DOSE_SETTINGS; idxScheduling++) {

        String strIdxScheduling = String(idxScheduling, DEC);

        uint8_t hour = 255;
        uint8_t minute = 255;
        uint32_t volume = 0;

        if (server.hasArg("time" + strIdxScheduling)) {
          String strTime = server.arg("time" + strIdxScheduling);
          Serial.println(strTime);
          uint8_t colonIndex = strTime.indexOf(':');

          hour = strTime.substring(0, colonIndex).toInt();
          minute = strTime.substring(colonIndex + 1).toInt();
        }
        if (server.hasArg("volume" + strIdxScheduling)) {
          volume = (uint32_t)server.arg("volume" + strIdxScheduling).toInt();
        }

        dosingData[writeChannel].dose[idxScheduling].hour = hour;
        dosingData[writeChannel].dose[idxScheduling].minute = minute;
        dosingData[writeChannel].dose[idxScheduling].volume_ul = volume;
        dosingData[writeChannel].dose[idxScheduling].monday = server.hasArg("monday" + strIdxScheduling);
        dosingData[writeChannel].dose[idxScheduling].tuesday = server.hasArg("tuesday" + strIdxScheduling);
        dosingData[writeChannel].dose[idxScheduling].wednesday = server.hasArg("wednesday" + strIdxScheduling);
        dosingData[writeChannel].dose[idxScheduling].thursday = server.hasArg("thursday" + strIdxScheduling);
        dosingData[writeChannel].dose[idxScheduling].friday = server.hasArg("friday" + strIdxScheduling);
        dosingData[writeChannel].dose[idxScheduling].saturday = server.hasArg("saturday" + strIdxScheduling);
        dosingData[writeChannel].dose[idxScheduling].sunday = server.hasArg("sunday" + strIdxScheduling);
      }
      // write EEPROM
      write_eeprom_data();
      server.send(200, "text/plain", "Schedule updated");
    } else {
      server.send(200, "text/plain", "Channel not found");
    }
  });

  server.begin();

  for (;;) {
    server.handleClient();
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
    serialReaderTask,         // Function to implement the task
    "SerialReader",           // Name of the task
    4096,                     // Stack size in words
    NULL,                     // Task input parameter
    2,                        // Priority of the task
    &serialReaderTaskHandle,  // Task handle.
    0);                       // Core where the task should run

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