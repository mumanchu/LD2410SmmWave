///////////////////////////////////////////////////////////////////////////////
// Example for LD2410SmmWave Library for LD2410S mmWave Sensors
// Copyright (C) https://muman.ch + https://github.com/mumanchu, 2026.12.04
// If you re-use this software, please include the above copyright notice
// 
// For details see github
// https://github.com/mumanchu/LD2410SmmWave
// 
// For LD2410B and LD2410C sensors, use this library
// https://github.com/mumanchu/LD2410mmWave


// Comment this out to hide the debug output
#define DEBUG


// The usual 'Serial' is for the Serial Monitor so you can see the data

// 'Serial1' is used for the mmWave sensor's UART, but the pins may be 
// different on each microcontroller board. Here are some examples...

#if defined(ARDUINO_SAM_DUE)
// The Arduino Due has Serial1 on TX1 (18) and RX1 (19), connect these to RX 
// and TX of the sensor
// !!!NOTE!!!  
// If you select "No Optimisation" for the Arduino Due, then the build may
// fail with this message:
//  "HardwareSerial.h:26: undefined reference to vtable for HardwareSerial"
// It's a problem with the board package code. Set it to "Default Optimisation",
// do a 'Clean solution' and re-build. Or use the fix described here:
// https://learn.adafruit.com/proper-step-debugging-atsamd21-arduino-zero-m0/paths-and-optimizations#fixing-some-core-files-2469468-17
#endif

#if defined(ARDUINO_ARCH_STM32)
// On the STM32F103 Nucleo board, 'Serial' is the USB port
// so we use USART1, TX=D8 (PA9), RX=D2 (PA10) for the mmWave sensor
//HardwareSerial Serial1(USART1);
Uart Serial1(USART1);
#endif

#if defined(ARDUINO_ARCH_AVR)
// SoftwareSerial will not work at 115200 baud on AVR processors
//TODO
#endif

#if defined(ARDUINO_SAMD_ZERO)
// Arduino Zero has 'Serial1' on pin 0 (RX) and pin 1 (TX), so you don't need 
// to do anything. 'Serial' is the USB port, so connect your Serial Monitor to 
// the port called 'Atmel Corp. EDBG CMSIS-DAP'
#endif

#if defined(ARDUINO_ARCH_ESP32)
// For the ESP32s, Serial1's pins can be defined
// see the code in setup() below
#endif


// For LD2410SmmWave library debug output
#ifdef DEBUG
void LogError(char* msg, char* file, unsigned int line)
{
	char buf[100];
	char* fname = strrchr(file, '\\');
	fname = fname ? fname + 1 : file;
	sprintf(buf, "%lu %s, %s (%u)", millis(), msg, fname, line);
	Serial.println(buf);
	Serial.flush();
}
#define LD2410S_LOGERROR(s) LogError(s, __FILE__, __LINE__)
#define LD2410S_PRINT(s) { Serial.print(s); Serial.flush(); }
#define LD2410S_PRINTLN(s) { Serial.println(s); Serial.flush(); }
#else
#define LD2410S_LOGERROR(s)
#define LD2410S_PRINT(s)
#define LD2410S_PRINTLN(s)
#endif

// The LD2410SmmWave Library
#define LD2410S_ENABLE_CONFIG
#include "LD2410SmmWave.h"
LD2410SmmWave sensor;


// return false to abort
bool autoUpdateCallback(int percentX100)
{
	Serial.println(percentX100);

	return true;
}


void setup()
{
	// Use different pins for Serial logging on the STM32 Nucleo-64 boards,
	// else Serial is the USB port which is also used for download
	#ifdef ARDUINO_NUCLEO_64
	Serial.setTx(PC_10);
	Serial.setRx(PC_11);
	#endif

	// Serial Monitor port
	Serial.begin(115200);
	delay(3000);

	// PuTTY clear screen and scrollback
	// comment this out if not using PuTTY
	Serial.print("\033[2J\033[H\033[3J");
	Serial.flush();

	Serial.println("\n\rLD2410SmmWave Started...\n\r");
	Serial.flush();

	// mmWave sensor port, 115200bps
	Serial1.begin(115200);

	// initialize the sensor, check firmware version
	// puts sensor into configuration mode
	if (!sensor.begin(&Serial1)) {
		Serial.println("sensor.begin() failed");
		Serial.flush();
		while (1) yield();
	}

	bool ok = false;

	// read some data
	char serialNumber[16];
	ok = sensor.getSerialNumber(serialNumber);
	Serial.print("Serial number=");
	Serial.println(serialNumber);

	char fwVersion[16];
	ok = sensor.getFirmwareVersion(fwVersion);
	Serial.print("Firmware version=");
	Serial.println(fwVersion);
	Serial.flush();

	LD2410SmmWave::Parameters params;
	ok = sensor.getParameters(&params);

	byte triggerThresholds[16];
	ok = sensor.getTriggerThresholds(triggerThresholds);

	byte holdThresholds[16];
	ok = sensor.getHoldThresholds(holdThresholds);

	// minimal or standard reporting
	// the report mode must be configured each time,
	// it is not saved in nonvolatile memory,
	// the default is minimal report mode
	//sensor.setStandardReportMode(false);	// minimal reports
	// call this to enable standard report mode
	sensor.setStandardReportMode(true);	// standard reports

	ok = sensor.beginReportMode();

	Serial.println("\n\r********************\n\r");
}


void loop()
{
	char buf[64];

	// standard or minimal message polling
	if (sensor.standardReports) {
		LD2410SmmWave::StandardReportMessage reportMessage;
		if (sensor.pollStandardReports(&reportMessage)) {
			//Serial.println(reportMessage.occupiedState);
			Serial.println();
			for (int gate = 0; gate < 16; ++gate) {
				ulong e = reportMessage.energyValues[gate];
				sprintf(buf, "%-2i e=%-8lu db=%.02f", gate, e, sensor.energyToDb(e));
				Serial.println(buf);
				Serial.flush();
			}
		}
	}
	else {
		uint presence, distance;
		if (sensor.pollMinimalReports(&presence, &distance)) {
			sprintf(buf, "presence=%u distance=%u  ", presence, distance);
			Serial.println(buf);
			Serial.flush();
		}
	}

	// on/offline handling, 5 second timeout
	// we should get a poll response at least every 2 seconds
	static bool offline = false;
	if ((millis() - sensor.lastResponseTime) > 5000 && sensor.lastResponseTime != 0) {
		// sensor is off line
		if (!offline) {
			Serial.println("Sensor offline");
			Serial.flush();
			offline = true;
		}
	}
	else if (offline) {
		// sensor back online
		Serial.println("Sensor online");
		Serial.flush();
		offline = false;
	}
}

