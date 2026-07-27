#include <esp_task_wdt.h>
#include <WiFi.h>
#include <AsyncTCP.h>

#include <WebServer.h>
#include "time.h"
#include <NTPClient.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include "RTClib.h"
#include "nvdata.h"
#include "servo42d.h"

#include <Arduino_JSON.h>
#include <Update.h>

#include <ArduinoOTA.h>

// Task handling
TaskHandle_t WebTaskHandle;
TaskHandle_t MotorDriverTaskHandle;
TaskHandle_t serialReaderTaskHandle;

static esp_task_wdt_user_handle_t WebTaskWatchdog;
static esp_task_wdt_user_handle_t MotorDriverTaskWatchdog;

esp_task_wdt_config_t WDT_TIMEOUT;

__NOINIT_ATTR struct ChannelData dosingData[NUM_CHANNELS];  // set memory to fast memory or copy data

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

WebServer server(80);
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
      <div style="margin-top:4px;">
        <button class="submit_calibration_btn" style="background:#ff7f50;color:#fff;border:none;padding:8px 14px;border-radius:6px;">Save</button>
      </div>
  </section>

	<section id="Flush" class="tabcontent">
		<h3>Flush</h3>
		<button class="flush-btn" data-id="1"> Flush KH: Off</button><br>
		<button class="flush-btn" data-id="2"> Flush Ca1: Off</button><br>
		<button class="flush-btn" data-id="3"> Flush Ca2: Off</button><br>
		<button class="flush-btn" data-id="4"> Flush nutri-basic #1: Off</button><br>
		<button class="flush-btn" data-id="5"> Flush nutri-basic #2: Off</button><br>
		<button class="flush-btn" data-id="6"> Flush chem-individual IF: Off</button><br>
		<button class="flush-btn" data-id="7"> Flush Free: Off</button><br>
	</section>

	<section id="BackToBottle" class="tabcontent">
		<h3>Back To Bottle</h3>
		<button onclick="sendBackToBottle()">Start</button>
	</section>

	<section id="SERVO42D" class="tabcontent">
		<button onclick="calibrate_servo_driver(1)">Treiber 1 kalibrieren</button><br>
		<button onclick="calibrate_servo_driver(2)">Treiber 2 kalibrieren</button><br>
		<button onclick="calibrate_servo_driver(3)">Treiber 3 kalibrieren</button><br>
		<button onclick="calibrate_servo_driver(4)">Treiber 4 kalibrieren</button><br>
		<button onclick="calibrate_servo_driver(5)">Treiber 5 kalibrieren</button><br>
		<button onclick="calibrate_servo_driver(6)">Treiber 6 kalibrieren</button><br>
		<button onclick="calibrate_servo_driver(7)">Treiber 7 kalibrieren</button><br>
	</section>

	<section id="SerialLog" class="tabcontent">
		<h3>Serial Communication Log</h3>
		<button onclick="clearSerialLog()">Clear Log</button>
		<div id="serial_log_content" style="border: 1px solid #ccc; padding: 10px; margin-top: 10px; max-height: 500px; overflow-y: auto; background-color: #f5f5f5; font-family: monospace; font-size: 12px;"></div>
	</section>

	<section id="WiFi" class="tabcontent">
		<h3>WiFi Settings</h3>
		<form action="/set_wifi" method="POST">
			<label for="ssid">SSID:</label>
			<input type="text" id="ssid" name="ssid" required>
			<label for="password">Password:</label>
			<input type="password" id="password" name="password" required>
			<button type="submit">Connect</button>
		</form>
	</section>

	<section id="Update" class="tabcontent">
		<form method='POST' action='#' enctype='multipart/form-data' id='upload_form'>
			<input type='file' name='update'>
			<input type='submit' value='Update'>
		</form>
		<section id='prg'>progress: 0%</section>
	</section>

	<script>
		document.addEventListener("DOMContentLoaded", () => {
			initTabs();
			getDoseSchedulingTime(1);
			updateSchedulingData();
			updateCalibrationData();
			initFlushButtons();
			loadStatus();
			loadCalibration();
		});

		function initTabs() {
			const tabs = document.querySelectorAll(".tablinks");
			tabs.forEach(btn => {
				btn.addEventListener("click", () => {
					document.querySelectorAll(".tabcontent").forEach(c => c.style.display = "none");
					tabs.forEach(b => b.classList.remove("active"));
					document.getElementById(btn.dataset.tab).style.display = "block";
					btn.classList.add("active");
				
				// Load serial log when SerialLog tab is clicked
				if (btn.dataset.tab === "SerialLog") {
					loadSerialLog();
				}
			});
		});
		tabs[0].click();
	}

		function loadStatus() {
			fetch("/lastdosetime")
				.then(r => r.json())
				.then(d => {
					last_dose_time_channel1.textContent = `Channel 1: ${d.last_dose_time_channel1}`;
					last_dose_time_channel2.textContent = `Channel 2: ${d.last_dose_time_channel2}`;					
					last_dose_time_channel3.textContent = `Channel 3: ${d.last_dose_time_channel3}`;		
					last_dose_time_channel4.textContent = `Channel 4: ${d.last_dose_time_channel4}`;		
					last_dose_time_channel5.textContent = `Channel 5: ${d.last_dose_time_channel5}`;		
					last_dose_time_channel6.textContent = `Channel 6: ${d.last_dose_time_channel6}`;		
					last_dose_time_channel7.textContent = `Channel 7: ${d.last_dose_time_channel7}`;
				});
		}
	function loadSerialLog() {
		fetch("/get_serial_log")
			.then(r => r.json())
			.then(data => {
				const logDiv = document.getElementById("serial_log_content");
				logDiv.innerHTML = "";
				
				if (!data || data.length === 0) {
					logDiv.innerHTML = "<p style='color: #999;'>No frames logged yet</p>";
					return;
				}
				
				data.forEach((frame, index) => {
					const typeColor = frame.type === "RX" ? "#00AA00" : "#0000AA";
					const logEntry = document.createElement("div");
					logEntry.style.marginBottom = "8px";
					logEntry.style.borderLeft = `3px solid ${typeColor}`;
					logEntry.style.paddingLeft = "8px";
					
					const commandNames = {
    '30': 'READ_ENCODER_MULTI_TURN',
    '34': 'READ_IO_STATUS',
    '40': 'READ_VERSION',
    '42': 'READ_USER_ID',
    '47': 'READ_ALL_PARAMS',
    '48': 'READ_STATUS',
    '80': 'CALIBRATE_ENCODER',
    '82': 'SET_WORK_MODE',
    '83': 'SET_WORK_CURRENT',
    '84': 'SET_SUBDIVISIONS',
    '87': 'AUTOMATIC_SCREEN_OFF',
    '9B': 'SET_HOLD_CURRENT',
    '89': 'SET_MICROSTEP_INTERP',
    '8A': 'SET_BAUDRATE',
    '8B': 'SET_SLAVE_ADDRESS',
    '8C': 'SET_RESPONSE_METHOD',
    '8D': 'SET_GROUP_ADDRESS',
    '8E': 'SET_MODBUS_MODE',
    '8F': 'SET_BUTTON_LOCK',
    '90': 'SET_LIMIT_TRIGGER_LEVEL',
    '91': 'GO_HOME',
    '92': 'RESTORE_DEFAULTS',
    '94': 'SET_HOME_PARAMS',
    '95': 'SET_POSITION_THRESHOLD',
    '98': 'SET_HEARTBEAT_TIME',
    '9F': 'SET_PORT_MODE',
    '9E': 'SET_LIMIT_REMAP',
    '9A': 'SINGLE_ZERO_MODE',
    '46': 'WRITE_ALL_PARAMS',
    '50': 'IAP_CONTROL',
    'F6': 'SPEED_MODE_RUN',
    'F7': 'EMERGENCY_STOP',
    'FD': 'POSITION_MODE',
    'FC': 'LONG_FRAME'
};

const decodePayload = (cmd, payloadBytes, isResponse) => {
  // return human readable interpretation for known commands or raw data
  // if isResponse==true, interpret result/status semantics where appropriate
  switch (cmd) {
    case '30': // READ_ENCODER_MULTI_TURN (no payload)
      return payloadBytes.length ? `data=${payloadBytes.join(' ')}` : '';
    case '34': // READ_IO_STATUS
      return payloadBytes.length ? `status=0x${payloadBytes[0].toString(16)}` : '';
    case '40': // READ_VERSION
      return payloadBytes.length ? payloadBytes.map(b=>String.fromCharCode(b)).join('') : '';
    case '42': // READ_USER_ID
      return payloadBytes.length ? payloadBytes.map(b=>String.fromCharCode(b)).join('') : '';
    case '47': // READ_ALL_PARAMS
      return `raw=${payloadBytes.join(' ')}`;
    case '48': // READ_STATUS
      return `raw=${payloadBytes.join(' ')}`;
    case '80': // CALIBRATE_ENCODER
      return payloadBytes.length ? `mode=${payloadBytes[0]}` : '';
    case '82': // SET_WORK_MODE (TX: mode value, RX: status)
      if (isResponse) {
        if (payloadBytes.length >= 1) return payloadBytes[0] === 1 ? 'Set success' : 'Set fail';
        return '';
      }
      return `mode=${payloadBytes[0]}`;
    case '83': // SET_WORK_CURRENT
      if (isResponse) return payloadBytes.length ? `status=0x${payloadBytes[0].toString(16)}` : '';
      return `current=${(payloadBytes[0]<<8)|payloadBytes[1]}`;
    case '84': // SET_SUBDIVISIONS
      return `subdivisions=${payloadBytes[0]}`;
    case '87': // AUTOMATIC_SCREEN_OFF
      return `off=${payloadBytes[0]}`;
    case '9B': // SET_HOLD_CURRENT
      return `hold_current=${payloadBytes[0]}`;
    case '89': // SET_MICROSTEP_INTERP
      return `interp=${payloadBytes[0]}`;
    case '8A': // SET_BAUDRATE
      return `baud=${payloadBytes[0]}`;
    case '8B': // SET_SLAVE_ADDRESS
      return `addr=${payloadBytes[0]}`;
    case '8C': // SET_RESPONSE_METHOD
      return `method=${payloadBytes[0]}`;
    case '8D': // SET_GROUP_ADDRESS
      return `group=${payloadBytes[0]}`;
    case '8E': // SET_MODBUS_MODE
      return `modbus=${payloadBytes[0]}`;
    case '8F': // SET_BUTTON_LOCK
      return `lock=${payloadBytes[0]}`;
    case '90': // SET_LIMIT_TRIGGER_LEVEL
      return `level=${payloadBytes[0]}`;
    case '91': // GO_HOME
      return '';
    case '92': // RESTORE_DEFAULTS
      return '';
    case '94': // SET_HOME_PARAMS
      return `params=${payloadBytes.join(' ')}`;
    case '95': // SET_POSITION_THRESHOLD
      return `threshold=${payloadBytes[0]}`;
    case '98': // SET_HEARTBEAT_TIME
      return `heartbeat=${payloadBytes[0]}`;
    case '9F': // SET_PORT_MODE
      return `portmode=${payloadBytes[0]}`;
    case '9E': // SET_LIMIT_REMAP
      return `remap=${payloadBytes[0]}`;
    case '9A': // SINGLE_ZERO_MODE
      return `zero_mode=${payloadBytes[0]}`;
    case '46': // WRITE_ALL_PARAMS
      return `raw=${payloadBytes.join(' ')}`;
    case '50': // IAP_CONTROL
      return `control=${payloadBytes[0]}`;
    case 'F6': // SPEED_MODE_RUN
      if (payloadBytes.length >= 7) {
        const speed = ((payloadBytes[0]&0x0F)<<8)|payloadBytes[1];
        const dir = (payloadBytes[0]&0xF0)?'rev':'fwd';
        const accel = payloadBytes[2];
        const pulses = (payloadBytes[3]<<24)|(payloadBytes[4]<<16)|(payloadBytes[5]<<8)|payloadBytes[6];
        return `dir=${dir},speed=${speed},accel=${accel},pulses=${pulses}`;
      }
      break;
    case 'F7': // EMERGENCY_STOP
      return '';
    case 'FD': // POSITION_MODE
      return `raw=${payloadBytes.join(' ')}`;
    case 'FC': // LONG_FRAME
      return `raw=${payloadBytes.join(' ')}`;
    default:
      // generic fallback
      return payloadBytes.length ? `raw=${payloadBytes.join(' ')}` : '';
  }
  return '';
};

const parseFrame = (frameData, frameType) => {
    const bytes = frameData.trim().split(" ").filter(b => b.length > 0);
    let parsed = "";
    if (bytes.length >= 3) {
        const hdr = bytes[0];
        const addr = bytes[1];
        const cmd = bytes[2];
        const cmdName = commandNames[cmd] || 'UNKNOWN';
        parsed = `[Header:${hdr}] [Addr:${addr}] [Cmd:${cmd} (${cmdName})]`;
        const payload = bytes.slice(3, -1);
        if (payload.length > 0) {
            parsed += ` [Payload: ${payload.join(" ")}]`;
      const isResponse = (typeof frameType !== 'undefined') ? (frameType === 'RX') : false;
      const decoded = decodePayload(cmd, payload.map(b => parseInt(b,16)), isResponse);
            if (decoded) {
                parsed += ` (=> ${decoded})`;
            }
        }
        parsed += ` [CRC:${bytes[bytes.length - 1]}]`;
    }
    return parsed || frameData;
};
					
					logEntry.innerHTML = `
						<strong style="color: ${typeColor};">${frame.type}</strong> 
						<span style="color: #666;">[${frame.timestamp}ms]</span> 
						<span style="color: #999;">(${frame.length} bytes)</span><br>
						<span style="color: #333;">Raw: ${frame.data}</span><br>
                    <span style="color: #666; font-style: italic;">Parsed: ${parseFrame(frame.data, frame.type)}</span>
					`;
					logDiv.appendChild(logEntry);
				});
			})
			.catch(err => {
				console.error("Error loading serial log:", err);
				document.getElementById("serial_log_content").innerHTML = "<p style='color: red;'>Error loading log</p>";
			});
	}

	function clearSerialLog() {
		document.getElementById("serial_log_content").innerHTML = "";
	}

		function loadCalibration() {
			fetch("/getcalibration")
				.then(r => r.json())
				.then(d => {
					calibration1.value = d.calibration1;
					calibration2.value = d.calibration2;
					calibration3.value = d.calibration3;
					calibration4.value = d.calibration4;
					calibration5.value = d.calibration5;
					calibration6.value = d.calibration6;
					calibration7.value = d.calibration7;
				});
		}

		function updateCalibrationData() {
			document.querySelector(".submit_calibration_btn")
				.addEventListener("click", () => {
					fetch('/setcalibrationdata', {
						method: 'POST',
						headers: { 'Content-Type': 'application/json' },
						body: JSON.stringify(
							{
								ch1: Number(calibration1.value),
								ch2: Number(calibration2.value),
								ch3: Number(calibration3.value),
								ch4: Number(calibration4.value),
								ch5: Number(calibration5.value),
								ch6: Number(calibration6.value),
								ch7: Number(calibration7.value)
							}
						)
					});
				});
		}

		function createDoseJson(btn) {

			const doseCount = 12;  // match NUM_DOSE_SETTINGS
			const days = ["monday", "tuesday", "wednesday", "thursday", "friday", "saturday", "sunday"];

			let json_scheduling = {
				channel: Number(btn),
				dose: []
			}

			for (let i = 0; i < doseCount; i++) {
				json_scheduling.dose.push({})

				const time = document.getElementById(`time${i}`).value;
				if (time) {
					const [hour, minute] = time.split(':').map(Number);
					json_scheduling.dose[i].minute = minute;
					json_scheduling.dose[i].hour = hour;
				} else {
					json_scheduling.dose[i].minute = 0xFF;
					json_scheduling.dose[i].hour = 0xFF;
				}
				json_scheduling.dose[i].volume_u_l = Number(document.getElementById(`volume${i}`).value);

				for (const day of days) {
					json_scheduling.dose[i][day] = document.getElementById(`${day}${i}`).checked;
				}
			}
			return json_scheduling
		}

		function updateSchedulingData() {
			document.querySelector(".submit_scheduling_btn")
				.addEventListener("click", () => {
					fetch('/setchannelschedulingdata', {
						method: 'POST',
						headers: { 'Content-Type': 'application/json' },
						body: JSON.stringify(
							createDoseJson(
								document.querySelector('input[name="channel"]:checked').value
							)
						)
					});
				});
		}

		async function getDoseSchedulingTime(channelID) {
			const res = await fetch("/getdosescheduling", {
				method: "POST",
				headers: { "Content-Type": "application/json" },
				body: JSON.stringify({ channel: channelID })
			});

			if (!res.ok) return;

			const data = await res.json();
			const days = ["monday", "tuesday", "wednesday", "thursday", "friday", "saturday", "sunday"];

			for (let i = 0; i < data.length; i++) {
				const row = data[i];

				for (const day of days) {
					document.getElementById(`${day}${i}`).checked = row[day];
				}

				if (row.minute < 60 && row.hour < 24) {
					document.getElementById(`time${i}`).value = `${String(row.hour).padStart(2, '0')}:${String(row.minute).padStart(2, '0')}`;
				} else {
					document.getElementById(`time${i}`).value = "";
				}
				document.getElementById(`volume${i}`).value = row.volume_u_l;
			}
		}

		function initFlushButtons() {
			document.querySelectorAll(".flush-btn").forEach(btn => {
				btn.addEventListener("click", () => {
					const active = btn.classList.toggle("active");
					btn.textContent = `Flush ${btn.dataset.id}: ${active ? "On" : "Off"}`;
					fetch('/flush', {
						method: 'POST',
						headers: {
							'Content-Type': 'application/json'
						},
						body: JSON.stringify({
							channel: Number(btn.dataset.id),
							state: active
						})
					});
				});
			});
		}

		function sendBackToBottle() {
			var xhr = new XMLHttpRequest();
			xhr.open("POST", `/back2bottle`, true);
			xhr.send();
		}

		function sendSingleShot() {
			const channel = document.querySelector('input[name="single_shot_channel"]:checked').value;
			const volume = document.getElementById("single_shot_volume").value;
			
			if (!volume || volume <= 0) {
				alert('Bitte geben Sie ein gültiges Volumen ein');
				return;
			}

			fetch("/singleshot", {
				method: "POST",
				headers: { "Content-Type": "application/x-www-form-urlencoded" },
				body: `channel=${channel}&volume=${volume}`
			})
				.then(res => res.text())
				.then(txt => console.log(txt))
				.catch(err => console.error(err));
		}

		function calibrate_servo_driver(channel) {
			fetch("/calibrate_servo_driver", {
				method: "POST",
				headers: { "Content-Type": "application/x-www-form-urlencoded" },
				body: `channel=${channel}`
			})
				.then(res => res.text())
				.then(txt => console.log(`Treiber ${channel} kalibriert:`, txt))
				.catch(err => console.error(`Fehler bei Treiber ${channel}:`, err));
		}
	</script>

</body>

</html>
)rawliteral";



RTC_DS3231 rtc;
const char *ntpServer = "pool.ntp.org";
const long gmtOffset_sec = 3600;      // adjust for your timezone
const int daylightOffset_sec = 3600;  // DST offset

// 0 = Sunday, 1 = Monday, ..., 6 = Saturday
const int SUNDAY = 0;
const int MONDAY = 1;
const int TUESDAY = 2;
const int WEDNESDAY = 3;
const int THURSDAY = 4;
const int FRIDAY = 5;
const int SATURDAY = 6;

const long interval = 60000;

void load_eeprom_data() {
  Serial.println("Read EEPROM");
  uint8_t *ptrDosingData = (uint8_t *)&dosingData;
  for (uint16_t address = 0; address < NUM_CHANNELS * sizeof(struct ChannelData); address++) {
    ptrDosingData[address] = EEPROM.read(address);
  }

  // Validate all channels and report status
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    if (is_channel_valid(ch)) {
      Serial.printf("Channel %d: VALID\n", ch);
    } else {
      Serial.printf("Channel %d: INVALID - data may be corrupted\n", ch);
    }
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
  Serial.printf("Read WIFI credentials from EEPROM: SSID: \"%s\", password \"%s\"\n", ssid, password);
  return connect_ok;
}

String getLastDoseTime() {

  char buf1[20];
  JSONVar status;
  for (uint8_t channel = 0; channel < NUM_CHANNELS; channel++) {

    // Updated now.day to now.date
    snprintf(buf1, 20, "%02d:%02d:%02d %02d/%02d/%04d", dosingData[channel].lastDoseTime.tm_hour, dosingData[channel].lastDoseTime.tm_min, dosingData[channel].lastDoseTime.tm_sec, dosingData[channel].lastDoseTime.tm_mday, dosingData[channel].lastDoseTime.tm_mon + 1, dosingData[channel].lastDoseTime.tm_year + 1900);
    status["last_dose_time_channel" + String(channel + 1)] = buf1;
  }
  return JSON.stringify(status);
}

String getSchedulerData(uint8_t requestedChannel) {
  Serial.print("Start getSchedulerData channel ");
  Serial.println(requestedChannel + 1);
  JSONVar schedulerData;
  char timebuf[5];

  for (uint8_t i = 0; i < NUM_DOSE_SETTINGS; i++) {
    schedulerData[i]["monday"] = dosingData[requestedChannel].dose[i].monday;
    schedulerData[i]["tuesday"] = dosingData[requestedChannel].dose[i].tuesday;
    schedulerData[i]["wednesday"] = dosingData[requestedChannel].dose[i].wednesday;
    schedulerData[i]["thursday"] = dosingData[requestedChannel].dose[i].thursday;
    schedulerData[i]["friday"] = dosingData[requestedChannel].dose[i].friday;
    schedulerData[i]["saturday"] = dosingData[requestedChannel].dose[i].saturday;
    schedulerData[i]["sunday"] = dosingData[requestedChannel].dose[i].sunday;
    schedulerData[i]["hour"] = dosingData[requestedChannel].dose[i].hour;
    schedulerData[i]["minute"] = dosingData[requestedChannel].dose[i].minute;
    schedulerData[i]["volume_u_l"] = dosingData[requestedChannel].dose[i].volume_ul;
  }

  String jsonString = JSON.stringify(schedulerData);

  Serial.println(jsonString);
  return jsonString;
}

String getCalibrationData() {

  char buf1[20];
  JSONVar status;
  for (uint8_t channel = 0; channel < NUM_CHANNELS; channel++) {
    status["calibration" + String(channel + 1)] = dosingData[channel].factor * 25;  // Value of calibration
  }
  String jsonString = JSON.stringify(status);
  return jsonString;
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

  if (!rtc.begin()) {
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
        // Update DS3231 with NTP time
        rtc.adjust(DateTime(
          timeinfo.tm_year + 1900,
          timeinfo.tm_mon + 1,
          timeinfo.tm_mday,
          timeinfo.tm_hour,
          timeinfo.tm_min,
          timeinfo.tm_sec));
      }
    }
  }

  // If NTP failed, get time from DS3231
  if (!ntpSuccess) {
    Serial.println("Using DS3231 time");
    DateTime now = rtc.now();
    struct tm tm;
    tm.tm_year = now.year() - 1900;
    tm.tm_mon = now.month() - 1;
    tm.tm_mday = now.day();
    tm.tm_hour = now.hour();
    tm.tm_min = now.minute();
    tm.tm_sec = now.second();
    tm.tm_isdst = -1;
    time_t t = mktime(&tm);
    struct timeval now_tv = { .tv_sec = t };
    settimeofday(&now_tv, NULL);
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

  server.on("/getdosescheduling", HTTP_POST, []() {
    if (server.hasArg("plain")) {

      String body = server.arg("plain");

      JSONVar doc = JSON.parse(body);

      if (JSON.typeof(doc) == "undefined") {
        server.send(400, "text/plain", "Invalid JSON");
        return;
      }

      if (!doc.hasOwnProperty("channel")) {
        server.send(400, "text/plain", "Missing channel");
        return;
      }

      uint8_t requestedChannel = (int)doc["channel"];

      String json = getSchedulerData(requestedChannel - 1);
      server.send(200, "application/json", json);

    } else {
      server.send(400, "text/plain", "No JSON body");
    }
  });

  server.on("/getcalibration", HTTP_GET, []() {
    String json = getCalibrationData();
    Serial.println(json);
    server.send(200, "application/json", json);
  });

  server.on("/setcalibrationdata", HTTP_POST, []() {
    if (server.hasArg("plain")) {

      String body = server.arg("plain");

      JSONVar doc = JSON.parse(body);

      if (JSON.typeof(doc) == "undefined") {
        server.send(400, "text/plain", "Invalid JSON");
        return;
      }

      for (int channel = 0; channel < NUM_CHANNELS; channel++) {
        String strchannel = "ch" + String(channel + 1, DEC);
        if (doc.hasOwnProperty(strchannel)) {
          // JSONVar does not convert directly to float; use double first
          double calibrationVolumeUlPerRotation = (double)doc[strchannel];
          dosingData[channel].factor = (float)(calibrationVolumeUlPerRotation / 25.0);  // rotations per calibration
          Serial.printf("calibration ch%d = %.3f ul/rotation -> factor %.5f\n", channel + 1,
                        calibrationVolumeUlPerRotation,
                        (double)dosingData[channel].factor);
        } else {
          server.send(400, "text/plain", "Missing channel" + strchannel);
          return;
        }
        dosingData[channel].checksum = calculate_channel_checksum(&dosingData[channel]);
      }
      write_eeprom_data();
      server.send(200, "text/plain", "set calibration data successful");
    } else {
      server.send(400, "text/plain", "failed parse json");
    }
  });

  server.on("/set_wifi", HTTP_POST, []() {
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

  server.on("/singleshot", HTTP_POST, []() {
    if (server.hasArg("channel") && server.hasArg("volume")) {
      uint8_t channel = (uint8_t)server.arg("channel").toInt();
      uint32_t single_shot_volume = (uint32_t)server.arg("volume").toInt();

      // Check if calibration factor is valid
      if (dosingData[channel - 1].factor <= 0) {
        Serial.printf("ERROR: Channel %u has invalid calibration factor (%.5f)\n",
                      channel, dosingData[channel - 1].factor);
        server.send(400, "text/plain", "Channel calibration invalid");
        return;
      }

      enable_motor(channel, true);
      delay(100);

      double steps_d = (double)single_shot_volume * (double)PULSES_PER_REVOLUTION / (double)dosingData[channel - 1].factor;
      uint32_t stepsPerDose = (uint32_t)(steps_d + 0.5);

      relative_function_pulses(channel, false, MAX_SPEED[channel - 1], ACCELERATION, stepsPerDose);

      Serial.printf("Dose %u ml on channel: %u\n", single_shot_volume, channel);
    }
    server.send(200, "text/plain", "Command received");
  });

  server.on("/calibrate_servo_driver", HTTP_POST, []() {
    if (server.hasArg("channel")) {
      uint8_t channel = (uint8_t)server.arg("channel").toInt();

      calibrate_encoder(channel);
      Serial.printf("Calibration started for channel %d\n", channel);
    }
    server.send(200, "text/plain", "Command received");
  });

  server.on("/back2bottle", HTTP_POST, []() {
    
    for (int channel = 0; channel < NUM_CHANNELS; channel++) {
      
      enable_motor(channel, true);
      delay(100);
      relative_function_pulses(channel + 1, true, MAX_SPEED[channel], ACCELERATION, PULSES_PER_REVOLUTION * 50);
      delay(100);
    }
    server.send(200, "text/plain", "Command received");
  });

  server.on("/flush", HTTP_POST, []() {
    if (server.hasArg("plain")) {

      String body = server.arg("plain");

      JSONVar doc = JSON.parse(body);

      if (JSON.typeof(doc) == "undefined") {
        server.send(400, "text/plain", "Invalid JSON");
        return;
      }
      if (!doc.hasOwnProperty("channel")) {
        server.send(400, "text/plain", "Missing channel");
        return;
      }
      if (!doc.hasOwnProperty("state")) {
        server.send(400, "text/plain", "Missing channel");
        return;
      }

      uint8_t requestedChannel = (int)doc["channel"];
      if ((bool)doc["state"]) {
        enable_motor(requestedChannel, true);
        delay(100);
        relative_function_pulses(requestedChannel, false, MAX_SPEED[requestedChannel - 1], ACCELERATION, PULSES_PER_REVOLUTION * 25);
      } else {
        emergency_stop(requestedChannel);
        delay(100);
        enable_motor(requestedChannel, false);
      }
    }

    server.send(200, "text/plain", "Command received");
  });

  server.on("/setchannelschedulingdata", HTTP_POST, []() {
    Serial.println("setchannelschedulingdata");

    if (server.hasArg("plain")) {

      String body = server.arg("plain");
      Serial.println(body);

      JSONVar doc = JSON.parse(body);

      if (JSON.typeof(doc) == "undefined") {
        server.send(400, "text/plain", "Invalid JSON");
        return;
      }
      if (!doc.hasOwnProperty("channel")) {
        server.send(400, "text/plain", "Missing channel");
        return;
      }
      uint8_t channel = (uint8_t)doc["channel"] - 1;

      if (channel >= NUM_CHANNELS) {
        server.send(400, "text/plain", "Invalid channel");
        return;
      }

      Serial.println(channel);
      for (int i = 0; i < NUM_DOSE_SETTINGS; i++) {
        dosingData[channel].dose[i].minute = (uint8_t)doc["dose"][i]["minute"];
        dosingData[channel].dose[i].hour = (uint8_t)doc["dose"][i]["hour"];

        dosingData[channel].dose[i].monday = (bool)doc["dose"][i]["monday"];
        dosingData[channel].dose[i].tuesday = (bool)doc["dose"][i]["tuesday"];
        dosingData[channel].dose[i].wednesday = (bool)doc["dose"][i]["wednesday"];
        dosingData[channel].dose[i].thursday = (bool)doc["dose"][i]["thursday"];
        dosingData[channel].dose[i].friday = (bool)doc["dose"][i]["friday"];
        dosingData[channel].dose[i].saturday = (bool)doc["dose"][i]["saturday"];
        dosingData[channel].dose[i].sunday = (bool)doc["dose"][i]["sunday"];

        dosingData[channel].dose[i].volume_ul = (uint32_t)doc["dose"][i]["volume_u_l"];
      }
      dosingData[channel].checksum = calculate_channel_checksum(&dosingData[channel]);
      // write EEPROM
      write_eeprom_data();
      server.send(200, "text/plain", "/");
    } else {
      server.send(200, "text/plain", "No json received");
    }
  });

  server.on("/get_serial_log", HTTP_GET, []() {
    JSONVar logData;
    int start_idx = (frame_buffer_count < FRAME_BUFFER_SIZE) ? 0 : frame_buffer_head;
    int count = 0;

    for (int i = 0; i < frame_buffer_count && count < FRAME_BUFFER_SIZE; i++) {
      int idx = (start_idx + i) % FRAME_BUFFER_SIZE;
      char frameStr[256] = "";
      char hexStr[10];

      for (size_t j = 0; j < frame_buffer[idx].length; j++) {
        snprintf(hexStr, 10, "%02X ", frame_buffer[idx].frame[j]);
        strcat(frameStr, hexStr);
      }

      // compute human readable timestamp from stored millis()
      unsigned long now_ms = millis();
      long delta_ms = (long)(now_ms - frame_buffer[idx].timestamp_ms);
      time_t now_t = time(NULL);
      time_t frame_t = now_t - delta_ms / 1000;
      struct tm timeinfo;
      localtime_r(&frame_t, &timeinfo);
      char timeStr[22];
      snprintf(timeStr, sizeof(timeStr), "%04d-%02d-%02d %02d:%02d:%02d",
               timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
               timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);

      logData[count]["timestamp_ms"] = frame_buffer[idx].timestamp_ms;
      logData[count]["timestamp"] = timeStr;
      logData[count]["type"] = frame_buffer[idx].is_response ? "RX" : "TX";
      logData[count]["data"] = frameStr;
      logData[count]["length"] = (int)frame_buffer[idx].length;
      count++;
    }

    String jsonString = JSON.stringify(logData);
    server.send(200, "application/json", jsonString);
  });

  // Start server
  server.begin();
  for (;;) {
    server.handleClient();
    ArduinoOTA.handle();
    esp_task_wdt_reset();
    esp_task_wdt_reset_user(WebTaskWatchdog);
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