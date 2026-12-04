#pragma once

///////////////////////////////////////////////////////////////////////////////
// Arduino Library for HLK-LD2410S 24GHz mmWave Sensor
// Human Presence Radar Sensing Module with S3KM1110 chip
// 
// Copyright (C) https://muman.ch + https://github.com/mumanchu, 2026.12.04
// If you re-use this software, please include the above copyright notice
// 
// For details see github project
// https://github.com/mumanchu/LD2410SmmWave

/*
This is ONLY for the HLK-LD2410S. 
For LD2410B and LD2410C boards, use this library,
https://github.com/mumanchu/LD2410mmWave

Manual for new firmware v1.1.1 - Manual is "V1.00, 2024/8/23"
Section numbers in the source code refer to *this* document
https://muman.ch/pub/HLK-LD2410S-serial-communication-protocol-V1.00.pdf
https://muman.ch/pub/HLK-LD2410S-operation-guide-1.0.pdf

Hi-Link Product Documents
https://hlktech.net/index.php?id=1176

HLK-LD2410S Documents, Windows app and latest v1.1.1 firmware
https://drive.google.com/drive/folders/1wC8KC-DaNavNbpeVouZ1HdiBzZ9YrAcg

*/


#include <Arduino.h>

// No need for the xxx_t definitions, just use the C++ standards
typedef unsigned char byte;     // always 8 bits
typedef unsigned int uint;      // 16 or 32 bits, all code should work for both!
typedef unsigned long ulong;    // always 32 bits
typedef unsigned short ushort;  // always 16 bits


// For error reporting to the Serial Monitor, define these before 
// #include "LD2410SmmWave.h", as shown in the example sketch
#ifndef LD2410S_LOGERROR 
#define LD2410S_LOGERROR(s)
#define LD2410S_PRINT(s)
#define LD2410S_PRINTLN(s)
#endif


class LD2410SmmWave
{
protected:
	Stream* stream;

	// for receive() state machine
	int rxState;
	int rxMsgIndex;
	int rxFrameIndex;
	int rxMsgLength;		// length of received message data
	byte rxMsg[128];		// received message, 128 = receive buffer size
	bool cmdResponse;		// true = command response, false = report message
	ulong rxMsgStartTime;	// timestamp of start of message, milliseconds

	// for minimal report message polling, see pollMinimalReports()
	byte pollMsg[3];
	uint pollState;

	// frame start/end bytes
	static const byte cmdFrameStart[4];
	static const byte cmdFrameEnd[4];
	static const byte repFrameStart[4];
	static const byte repFrameEnd[4];

	// Values in 'Parameters' structure are in sequence, with these numbers
	const byte paramNumbers[6] = { 0x05, 0x0A, 0x06, 0x02, 0x0C, 0x0B };

public:
	// Use 1-byte structure member packing to optimize memory usage
	#pragma pack(push)
	#pragma pack(1)

	// General parameter, for get/setParameters()
	struct Parameters {				// [default]
		byte farthestGate;			// 0x05, maximum range, 1..16 x 0.7m [12 = 8.4m]
		byte nearestGate;			// 0x0A, minimum range, 0..16 x 0.7m [leave at 0]
		byte unoccupiedDelay;		// 0x06, 10..120 seconds [40]
		byte stateReportRate;		// 0x02, 0.5..8Hz = 5..80 [5]
		byte distanceReportRate;	// 0x0C, 0.5..8Hz = 5..80 [5]
		byte responseSpeed;			// 0x0B, 5=normal, 10=fast [5]
	};

	// Standard report message data, for pollStandardReports(), 2.1
	struct StandardReportMessage {
		byte dataType;				// ?? always 0x01
		byte occupiedState;			// 0|1 = unoccupied, 2|3 = occupied
		ushort distance;			// in cm
		ushort reserved;			// ??
		ulong energyValues[16];		// 32-bit raw energy values for each gate,
	};								// convert to decibels with energyToDb()

	#pragma pack(pop)	// back to default structure member packing

	// This may be useful if the protocol changes, set by beginConfigurationMode()
	// for my board it is 3
	short protocolVersion;

	// Two firmware behaviours: new=1.1.1, old=1.1.0 & 1.0.1
	// >>> only NEW firmware v1.1.1 is supported <<<
	// set by getFirmwareVersion()
	bool oldFirmware;

	// Which polling method to use, pollMinimalReports() or pollStandardReports(), 
	// see setStandardReportMode()
	bool standardReports;	// false = minimal reports, true = standard reports

	// Timestamp of last message received, use this for 'sensor off line' detection
	ulong lastResponseTime;

	// Methods
	bool begin(Stream* stream);
	bool getFirmwareVersion(char* fwVersion /*15 chars + NUL*/);
	bool beginConfigurationMode();
	bool beginReportMode();
	bool setStandardReportMode(bool standardReportMode);
	bool setSerialNumber(const char* serialNumber /*8 chars + NUL*/);
	bool getSerialNumber(char* serialNumber /*8 chars + NUL*/);
	bool setParameters(const Parameters* parameters);
	bool getParameters(Parameters* parameters);

	// Threshold values are in decibels (10..95), NOT energy values
	bool setTriggerThresholds(const byte* triggerThresholds /*[16]*/);
	bool getTriggerThresholds(byte* triggerThresholds /*[16]*/);
	bool setHoldThresholds(const byte* holdThresholds /*[16]*/);
	bool getHoldThresholds(byte* holdThresholds /*[16]*/);

	bool autoUpdateThresholds(int triggerThresholdFactor, 
		int holdThresholdFactor, int scanningTime,
		bool (*callback)(int percent));

	// Report message polling
	bool pollMinimalReports(uint* occupiedState, uint* distance);
	bool pollStandardReports(StandardReportMessage* reportMessage);

	// Convert the standard report message energy values to decibels
	float energyToDb(ulong e) { return e == 0 ? 0.0f : log10f((float)e) * 10.0f; }
	ulong dbToEnergy(float db) { return (ulong)(powf(10.0f, db / 10.0f) + 0.5f); }

protected:
	// 'ushort' is *always* 16 bits (uint16_t is not needed)
	ushort getShort(uint offset) { return *(ushort*)(rxMsg + offset); }

	bool receiveFullMessage();
	bool sendCommandAndGetResponse(const byte* command, byte length);
	bool receiveMessage(byte b);
	bool writeThresholds(byte command, const byte* thresholds /*[16]*/);
	bool readThresholds(byte command, byte* thresholds /*[16]*/);
	bool pollAutoUpdateThresholdReport(int* percent);
};

// Message frame start and end sequences
const byte LD2410SmmWave::cmdFrameStart[4] = { 0xFD, 0xFC, 0xFB, 0xFA };
const byte LD2410SmmWave::cmdFrameEnd[4]   = { 0x04, 0x03, 0x02, 0x01 };
const byte LD2410SmmWave::repFrameStart[4] = { 0xF4, 0xF3, 0xF2, 0xF1 };
const byte LD2410SmmWave::repFrameEnd[4]   = { 0xF8, 0xF7, 0xF6, 0xF5 };


// Call this from setup(), after Serialx.begin(baudRate)
// the device is in 'configuration mode' on return, even if 
// you don't want to configure it
bool LD2410SmmWave::begin(Stream* stream)
{
	this->stream = stream;
	rxState = 0;
	pollState = 0;
	standardReports = false;
	lastResponseTime = 0;
	oldFirmware = false;

	// the sensor needs a startup time after it powers up,
	// else communications fails
	while (millis() < 5000)
		yield();

	// we can't read the firmware vesrion unless in configuration mode
	if (!beginConfigurationMode())
		return false;

	// check the firmware version
	char fwVersion[16];
	if (!getFirmwareVersion(fwVersion))
		return false;

	// only new firmware versions are supported (>= 1.1.1)
	if (oldFirmware) {
		LD2410S_LOGERROR("firmware < 1.1.1, not supported");
		return false;
	}
	return true;
}

// Enable configuration mode command, 2.2.3
// The sensor is usually in 'Radar Data Output Mode', where it continuously 
// reports its status. This command ends radar data output mode and puts 
// the sensor into 'Command Mode' so it stops sending reports ans is ready 
// to receive commands.
// NOTE!! Config mode turns off automatically if no command is received 
// within 3 seconds. Causes trouble when debugging if using breakpoints.
bool LD2410SmmWave::beginConfigurationMode()
{
	static const byte cmd[4] = { 0xFF, 0x00, 0x01, 0x00 };

	if (!sendCommandAndGetResponse(cmd, sizeof(cmd))) {
		protocolVersion = 0;
		return false;
	}
	if (rxMsgLength != 8) {
		LD2410S_LOGERROR("invalid rxMsgLength");
		return false;
	}
	// can we use this instead of the fw version?
	protocolVersion = getShort(4);

	// warn if the receive buffer size is not as expected
	short bufferSize = getShort(6);
	if (bufferSize != sizeof(rxMsg)) {
		LD2410S_LOGERROR("incorrect rx buffer size");
	}
	return true;
}

// End configuration mode command, 2.2.4
// Starts report mode
// NOTE: If already in report mode it will get no response ("ack timeout")
bool LD2410SmmWave::beginReportMode()
{
	// note: manual has send data and ACK telegrams switched
	static const byte cmd[] = { 0xFE, 0x00 };
	return sendCommandAndGetResponse(cmd, sizeof(cmd));
}

// Select minimal (default) or standard report messages, 2.2.1
bool LD2410SmmWave::setStandardReportMode(bool standardReportMode)
{
	byte cmd[] = { 0x7A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
	if (standardReportMode)
		cmd[4] = 0x01;
	if (!sendCommandAndGetResponse(cmd, sizeof(cmd)))
		return false;
	standardReports = standardReportMode;
	return true;
}

// Read firmware version command, 2.2.2
// char fwVersion[16] : for example, "1.1.1"
// also sets up 'bool oldFirmware' because distance gate handling is different
bool LD2410SmmWave::getFirmwareVersion(char* fwVersion /*15 chars + NUL*/)
{
	*fwVersion = '\0';
	static const byte cmd[2] = { 0x00, 0x00 };
	if (!sendCommandAndGetResponse(cmd, sizeof(cmd)))
		return false;
	if (rxMsgLength != 14) {
		LD2410S_LOGERROR("invalid rxMsgLength");
		return false;
	}
	// these are not used
	ulong equipmentType = *(ulong*)(rxMsg + 2);
	ushort versionType = getShort(6);
	
	// two firmware behaviours: old=1.1.0 & 1.0.1, new=1.1.1
	// this library only supports NEW firmware, because the distance gate 
	// settings and messages are different
	ulong v = (rxMsg[8] << 16) + (rxMsg[10] << 8) + rxMsg[12];
	oldFirmware = v < 0x00010101;

	// only the LS byte of each value is used (is it binary or BCD?)
	sprintf(fwVersion, "%u.%u.%u", rxMsg[8], rxMsg[10], rxMsg[12]);
	return true;
}

// The serial number can be updated, 2.2.5
// must be a valid 8-digit number
bool LD2410SmmWave::setSerialNumber(const char* serialNumber /*8 chars*/)
{
	if (serialNumber == NULL || strlen(serialNumber) != 8) {
		LD2410S_LOGERROR("bad param");
		return false;
	}
	byte cmd[12];
	memset(cmd, 0, sizeof(cmd));
	cmd[0] = 0x10;		// command
	cmd[2] = 0x08;		// length
	strncpy((char*)(cmd + 4), serialNumber, 8);
	return sendCommandAndGetResponse(cmd, 12);
}

// Read the 8-digit serial number, 2.2.6
// default is "12345678"
// this fails if the programmed serial number is invalid
bool LD2410SmmWave::getSerialNumber(char* serialNumber /* 8 chars + NUL*/)
{
	*serialNumber = '\0';
	static const byte cmd[2] = { 0x11, 0x00 };
	if (!sendCommandAndGetResponse(cmd, sizeof(cmd)))
		return false;
	short snLength = getShort(4);
	if (rxMsgLength != 14 || snLength != 8) {
		LD2410S_LOGERROR("invalid rxMsgLength or snLength");
		return false;
	}
	strncpy(serialNumber, (char*)(rxMsg + 6), 8);
	serialNumber[8] = '\0';
	return true;
}

// Write the general parameters, 2.2.7
// NOTE max range is 8m, so only the first 12 distance gates are effective
bool LD2410SmmWave::setParameters(const Parameters* parameters)
{
	// don't write invalid parameters
	bool ok = true;

	//TODO gate numbers 0..15 (16 gates) or 0..16 (17 gates)?

	if (parameters->farthestGate < 1 || parameters->farthestGate > 16)
		ok = false;
	if (parameters->nearestGate > 16)
		ok = false;
	if (parameters->unoccupiedDelay > 120)
		ok = false;
	if (parameters->stateReportRate < 5 || parameters->stateReportRate > 80)
		ok = false;
	if (parameters->distanceReportRate < 5 || parameters->distanceReportRate > 80)
		ok = false;
	if (parameters->responseSpeed != 5 && parameters->responseSpeed != 10)
		ok = false;
	if (!ok) {
		LD2410S_LOGERROR("invalid parameter");
		return false;
	}
	byte cmd[2 + (6 * 6)];
	memset(cmd, 0, sizeof(cmd));
	*cmd = sizeof(cmd);				// command message length

	// each parameter is 6 bytes: nn nn vv 00 00 00 
	// nn nn = parameter number
	// vv    = value, 0..255
	byte* pCmd = cmd + 2;
	const byte* pParam = (const byte*)parameters;
	for (uint i = 0; i < 6; ++i) {
		*pCmd = paramNumbers[i];
		pCmd += 2;
		*pCmd = *pParam++;
		pCmd += 4;
	}
	if (pCmd - cmd != sizeof(cmd)) {
		LD2410S_LOGERROR("bug");
		return false;
	}
	return sendCommandAndGetResponse(cmd, sizeof(cmd));
}

// Read general parameters, 2.2.8
bool LD2410SmmWave::getParameters(Parameters* parameters)
{
	static const byte cmd[] = { 
		0x71, 0x00, 
		0x05, 0x00, 0x0A, 0x00,	0x06, 0x00,	// ushort parameter numbers
		0x02, 0x00, 0x0C, 0x00, 0x0B, 0x00
	};
	if (!sendCommandAndGetResponse(cmd, sizeof(cmd)))
		return false;
	if (rxMsgLength != 4 + (6 * 4)) {
		LD2410S_LOGERROR("invalid rxMsgLength");
		return false;
	}
	// return all parameter values (bytes)
	// response contains 4 bytes per value, but we only need the 1st byte
	byte* pMsg = rxMsg + 4;
	byte* pParams = (byte*)parameters;
	for (uint i = 0; i < 6; ++i) {
		*pParams++ = *pMsg;
		pMsg += 4;
	}
	return true;
}

// Read/write Trigger and Hold thresholds, 2.2.10 .. 2.2.13
// value range is 10..95, so we can use 1 byte instead of 32-bits
bool LD2410SmmWave::setTriggerThresholds(const byte* triggerThresholds /*[16]*/)
{
	return writeThresholds(0x72, triggerThresholds);
}
bool LD2410SmmWave::getTriggerThresholds(byte* triggerThresholds /*[16]*/)
{
	return readThresholds(0x73, triggerThresholds);
}
bool LD2410SmmWave::setHoldThresholds(const byte* holdThresholds /*[16]*/)
{
	return writeThresholds(0x76, holdThresholds);
}
bool LD2410SmmWave::getHoldThresholds(byte* holdThresholds /*[16]*/)
{
	return readThresholds(0x77, holdThresholds);
}

// Protected shared read/write threshold methods
// note: threshold values are NOT in integer log format as with the LD2410
bool LD2410SmmWave::writeThresholds(byte command, const byte* thresholds /*[16]*/)
{
	byte cmd[2 + (6 * 8 * 2)];
	memset(cmd, 0, sizeof(cmd));
	cmd[0] = command;
	byte* pCmd = cmd + 2;

	for (uint gate = 0; gate < 16; ++gate) {
		byte t = *thresholds++;
		if (t < 10 || t > 95) {
			LD2410S_LOGERROR("invalid threshold");
			return false;
		}
		*pCmd = gate;
		pCmd += 2;
		*(ulong*)pCmd = t;
		pCmd += 4;
	}
	if (pCmd - cmd != sizeof(cmd)) {
		LD2410S_LOGERROR("internal error #411");
		return false;
	}
	return sendCommandAndGetResponse(cmd, sizeof(cmd));
}

bool LD2410SmmWave::readThresholds(byte command, byte* thresholds /*[16]*/)
{
	byte cmd[34];
	memset(cmd, 0, sizeof(cmd));
	cmd[0] = command;
	byte* p = cmd + 2;
	for (uint gate = 0; gate < 16; ++gate) {
		*p = gate;
		p += 2;
	}
	if (!sendCommandAndGetResponse(cmd, sizeof(cmd)))
		return false;
	if (rxMsgLength != 4 + (16 * 4)) {
		LD2410S_LOGERROR("invalid rxMsgLength");
		return false;
	}
	p = rxMsg + 4;
	for (int gate = 0; gate < 16; ++gate) {
		byte b = *p;
		if (b < 10 || b > 95) {
			//TODO is 0 a valid value?
			LD2410S_LOGERROR("threshold value overflow");
			b = b < 10 ? 10 : 95;
		}
		*thresholds++ = b;
		p += 4;
	}
	return true;
}

// Automatically update the threshold values for a static unoccupied scene, 2.2.9
// The 'calibrates' the threshold values with what the sensor 'sees'.
// This is a blocking method, it does not return until it is complete.
// However, the 'callback(percent)' function is called regularly. This can 
// be used to implement a user interface to display the progress, and handle 
// an event (cancel button, etc) to abort the process.
// triggerThresholdFactor : db, default = 2
// holdThresholdFactor    : db, default = 1
// scanningTime           : seconds, default = 120
bool LD2410SmmWave::autoUpdateThresholds(int triggerThresholdFactor,
	int holdThresholdFactor, int scanningTime, 
	bool (*callback)(int percent))
{
	// only works for new firmware v1.1.1
	if (oldFirmware)
		return false;

	// configuration mode is needed to send the command
	if (!beginConfigurationMode())
		return false;

	// start auto update thresholds command
	byte cmd[8];
	memset(cmd, 0, sizeof(cmd));
	cmd[0] = 0x09;		// command
	*(ushort*)(cmd + 2) = (ushort)triggerThresholdFactor;
	*(ushort*)(cmd + 4) = (ushort)holdThresholdFactor;
	*(ushort*)(cmd + 6) = (ushort)scanningTime;
	if (!sendCommandAndGetResponse(cmd, sizeof(cmd)))
		return false;

	// report mode is need to receive the progress messages
	if (!beginReportMode())
		return false;

	// receive progress reports until it reaches 100%
	ulong timeout = (scanningTime + 10) * 1000;
	ulong startTime = millis();
	while (1) {
		int percent;
		if (pollAutoUpdateThresholdReport(&percent)) {
			// received a message
			if (callback != NULL) {
				if (!(*callback)(percent))
					return false;	// user aborted
			}
			if (percent >= 100)
				break;				// all done, success
		}
		if ((millis() - startTime) > timeout) {
			LD2410S_LOGERROR("auto update timeout");
			return false;
		}
	}
	return true;
}
bool LD2410SmmWave::pollAutoUpdateThresholdReport(int* percent)
{
	*percent = -1;
	if (!receiveFullMessage())
		return false;
	if (rxMsgLength != 3) {
		LD2410S_LOGERROR("invalid rxMsgLength auto");
		return false;
	}
	if (rxMsg[0] != 3) {
		LD2410S_LOGERROR("invalid dataType");
		return false;
	}
	*percent = rxMsg[1];	// 0..100
	return true;
}

// Accumulate and validate next full message
// returns true if full message received, false if no valid message or 
// message not fully received
bool LD2410SmmWave::receiveFullMessage()
{
	while (stream->available()) {
		int b = stream->read();
		if (b < 0)		// (this should never happen)
			break;
		if (receiveMessage(b)) {
			// full message received
			lastResponseTime = millis();
			return true;
		}
	}
	// no message, or message not fully received
	return false;
}

// Poll "standard" report messages
// standard reporting sends a 70-byte message up to 8 times a second
// it's probably not neccessary to process all of the messages!
bool LD2410SmmWave::pollStandardReports(StandardReportMessage* reportMessage)
{
	if (!receiveFullMessage())
		return false;
	if (rxMsgLength != 0x46 || rxMsgLength != sizeof(StandardReportMessage)) {
		LD2410S_LOGERROR("invalid rxMsgLength standard");
		return false;
	}
	// return the data,
	// structure has same binary format as message data
	memcpy((byte*)reportMessage, rxMsg, sizeof(StandardReportMessage));
	return true;
}

// Poll "minimal" report messages
// minimal reporting sends a 5-byte message up to 8 times a second
// it's probably not necessary to process all the messages!
// 6E pp dd dd 62
// pp    = 0/1 = unoccupied, 2/3 = occupied
// dd dd = distance in cm, ls byte first
bool LD2410SmmWave::pollMinimalReports(uint* occupiedState, uint* distance)
{
	while (stream->available()) {
		int b = stream->read();
		if (b < 0) {				// should never happen
			pollState = 0;
			break;
		}

		#ifdef DEBUG
		// display received characters in hex
		if (b == 0x6E && pollState == 0)
			LD2410S_PRINTLN();
		char buf[8];
		sprintf(buf, "%02X ", b);
		LD2410S_PRINT(buf);
		#endif

		switch (pollState) {
		case 0:
			if (b == 0x6E)			// start characteur
				pollState = 1;
			break;
		case 1:						// presence state byte
		case 2:						// distance ls byte
		case 3:						// distance ms byte
			pollMsg[pollState - 1] = b;
			++pollState;
			break;
		case 4:
			pollState = 0;
			if (b == 0x62) {		// end characteur
				lastResponseTime = millis();
				// return the data
				*occupiedState = pollMsg[0];;
				*distance = *(ushort*)(pollMsg + 1);
				return true;		// valid message received
			}
			break;
		default:
			pollState = 0;
			break;
		}
	}
	// no message, or message not fully received
	return false;
}

// Send a command and await the response
// returns true if everything's ok, false if something's wrong
bool LD2410SmmWave::sendCommandAndGetResponse(const byte* command, byte length)
{
	// return 0s if it fails
	memset(rxMsg, 0x00, sizeof(rxMsg));

	#ifdef DEBUG
	// print transmitted message
	char buf[16];
	LD2410S_PRINT(">>> FD FC FB FA ");
	sprintf(buf, "%02X 00 ", (byte)length);
	LD2410S_PRINT(buf);
	for (int i = 0; i < length; ++i) {
		sprintf(buf, "%02X ", command[i]);
		LD2410S_PRINT(buf);
	}
	LD2410S_PRINTLN("04 03 02 01");
	#endif

	// clear the receive buffer
	while (stream->available())
		stream->read();

	// send command
	stream->write(cmdFrameStart, 4);
	stream->write((byte)length);
	stream->write((byte)0x00);		// MS byte of length is always 0
	stream->write(command, length);
	stream->write(cmdFrameEnd, 4);

	// wait for ack response, or timeout
	rxState = 0;
	ulong startms = millis();
	//bool gotResponse = false;
	while (1) {
		if (receiveFullMessage())
			break;
		if (millis() - startms > 1000) {
			LD2410S_LOGERROR("ack timeout");
			return false;
		}
	}
	if (rxMsgLength < 4) {
		LD2410S_LOGERROR("invalid rxMsgLength");
		return false;
	}
	// check for command ack bytes: |<command-byte> 0x01|0x00 0x00|
	if (rxMsg[0] != command[0] || rxMsg[1] != 0x01) {
		LD2410S_LOGERROR("invalid response");
		return false;
	}
	// 0x00 0x00 = ack
	// 0x01 0x00 = nak
	if (getShort(2) != 0) {
		LD2410S_LOGERROR("nak response");
		return false;
	}
	return true;
}

// Simple state machine to receive response frames
// returns true when a new message is available
// only the message body is stored in rxMsg[]
bool LD2410SmmWave::receiveMessage(byte b)
{
	#ifdef DEBUG
	// print received message
	if (rxState == 0 && (b == cmdFrameStart[0] || b == repFrameStart[0]))
		LD2410S_PRINT("<<< ");
	char buf[8];
	sprintf(buf, "%02X ", b);
	LD2410S_PRINT(buf);
	#endif

	switch (rxState) {
	case 0:
		// look for report frame or ack frame start byte
		if (b == cmdFrameStart[0]) {
			// start of command response (ack/nak)
			cmdResponse = true;
		startMsg:
			rxMsgLength = 0;
			rxFrameIndex = 1;
			rxState = 1;
			rxMsgStartTime = millis();
			break;
		}
		if (b == repFrameStart[0]) {
			// start of standard mode report message
			cmdResponse = false;
			goto startMsg;
		}
		break;
	case 1: {
		// receive start frame
		if (b == (cmdResponse ? cmdFrameStart : repFrameStart)[rxFrameIndex]) {
			if (++rxFrameIndex == 4)
				rxState = 2;
			break;
		}
		rxState = 0;
		break;
	}
	case 2:
		// receive message length LS byte
		rxMsgLength = b;
		rxState = 3;
		break;
	case 3:
		// receive message length MS byte
		rxMsgLength += (short)b << 8;
		rxMsgIndex = 0;
		rxState = 4;
		break;
	case 4:
		// receive message body and store in rxMsg
		if (rxMsgIndex >= sizeof(rxMsg)) {
			LD2410S_LOGERROR("rxbuf overflow");
			rxState = 0;
			break;
		}
		rxMsg[rxMsgIndex++] = b;
		// message received, next is the end frame
		if (rxMsgIndex == rxMsgLength) {
			rxFrameIndex = 0;
			rxState = 5;
		}
		break;
	case 5:
		// receive end frame
		if (b == (cmdResponse ? cmdFrameEnd : repFrameEnd)[rxFrameIndex]) {
			if (++rxFrameIndex == 4) {
				// full message received
				LD2410S_PRINTLN();
				rxState = 0;
				return true;
			}
			// more end frame characters to receive
			break;
		}
		// incorrect end frame character, resync
		rxState = 0;
		break;
	default:
		LD2410S_LOGERROR("invalid rxState");
		rxState = 0;
		break;
	}
	return false;
}


