# Arduino Library for HLK-LD2410S 24GHz mmWave Sensor

** **PRELIMINARY** **

**Presence Radar Sensing Module with ICL1112 chip.**

There are (at least) three versions of the LD2410 sensor module, the LD2410B, LD2410C and LD2410S. _This library is only for the LD2410S version._ These all use the ICLEGEND ICL111x chips, but have slightly different firmware.

The LD2410B and LD2410C boards look the same but have different communications protocols. Use the [LD2410mmWave Library](https://github.com/mumnachu/LD2410mmWave) for these. 

The WaveShare HMMD-mmWave-Sensor (LD2420) looks the same too, but appearances can be deceptive. Use the [HMMDmmWave Library](https://github.com/mumanchu/HMMDmmWave) for that one.

<img height="300" alt="LD2410S Board" src="images/hlk-ld2410s.jpg" />

(OT1 = TX)

This board uses a binary UART protocol at a fixed speed of 115200 bps. Either `HardwareSerial` or `SoftwareSerial` can be used. If you have an MCU running at less that 120MHz you should use `HardwareSerial`, because it will probably be too slow for `SoftwareSerial` at 115200 bps.

All settings are stored in nonvolatile memory, so they only need to be programmed/configured once. Use this library's `setXXX()` commands or the Hi-Link/ICLEGEND configuration application described below.


## Configuration and Report Mode, Standard and Minimal Report Messages

The sensor can either be in _Configuration Mode_, ready to receive configuration commands, or in _Report Mode_ where it sends _status report messages_ several times a second.

The `beginConfigurationMode()` and `endConfigurationMode()` methods control the mode. The sensor must be put into configuration mode before any configuration commands are sent, and taken out of configuration mode so it begins sending report messages. 

The _report messages_ sent by the sensor can be either _minimal_ or _standard_ format. Minimal messages contain just two values, the occupied state and the distance (cm). Standard messages contain this data, plus the energy values for each _distance gate_. 

Which type of report message is sent is configured with `setStandardReportMode()`.

Report messages are polled by calling `pollMinimalReports()` or `pollStandardReports()` from `loop()`. The polling rate depends on the `stateReportRate` and `distanceReportRate` parameters (0.5..8Hz).


## Distance Gates, Trigger Thresholds and Hold Thresholds

These mmWave sensors use the concept of _distance gates_. Each distance gate is a 0.7m (70cm) _radius_ from the sensor, with a detection angle of about 120 degrees. The number of distance gates (max. 16, or 12 for the 2401S) can be configured to define the maximum range of the sensor, see `farthestGate` and `nearestGate`. 

<img height="300" alt="LD2410S Mounting" src="images/ld2410s-sensor-mounting.jpg" />

For the LD2410S, the distance gates are 0.7m, not the 1m shown in the diagram above.

Each distance gate returns an energy value in the _standard mode_ report messages. The energy value of each gate provides the approximate distance of an object. Higher energy values mean it is moving faster (or is bigger). Low energy values means the object is stationary (static). The sensor can tell approximately how far away a moving object is, but not its angular location. You can convert the raw energy values to decibels using `energyToDb()`. (Note that the threshold values are already in decibels.)

To filter out noise (unwanted radar reflections), a _trigger threshold_ is used for each distance gate. The state will be set to _occupied_ when all the gates' energy levels are at or beyond their trigger threshold values. 

Each distance gate also has a _hold threshold_. After the trigger threshold is reached, the energy level must fall below the hold threshold value before that distance gate is assumed to be unoccupied. This provides hysteresis to prevent multiple triggers.

If all the gates' energy levels are below both threshold values then the status becomes _unoccupied_ after the `unoccupiedDelay` period, see the `Parameters` structure.

Threshold and energy values are in decibels, 10..95. These are configured either with the `HLK-LD2410S_TOOL.exe` application, or with the library's `writeTriggerThresholds()` and `writeHoldThresholds()` methods.


> [!NOTE]
> The maximum number of distance gates for the LD2410S is 12 (not 16), so the maximum range is 8.4m. \
> The minimum distance gate should be kept at 0, because the sensor cannot completely block the energy from the preceding distance gates. \
> You could triangulate the precise positions of multiple objects on an X/Y axis by using two sensors, and some fancy software (coming soon from _mumanchu_).

<!--
• Trigger Threshold (Initial Detection). This is a higher energy bar. When a room is empty, the radar ignores minor background disturbances (like air currents or slight vibrations) and waits for a strong signal—such as someone walking in—before switching the status to "occupied".
• Hold Threshold (Maintaining Presence). Once the sensor is triggered, it lowers its requirement to this secondary threshold. Because a person who is sleeping, reading, or typing generates much weaker radar reflections than someone walking, the lower hold threshold allows the sensor to pick up micro-movements like breathing.
• Clearing the Room. As long as your subtle movements stay above the hold threshold, the sensor keeps the lights or automation on. Once the signal drops below the hold threshold (meaning you left), the sensor starts a countdown timer (often called the absence delay or fading time) before reporting the room as empty.
-->

## Configuration Application (HLK-LD2410S_TOOL.exe)

You do not really need this library to use the LD2410S. The sensor can be configured with this Hi-Link/ICLEGEND Windows application, and the OT2 output can be polled to indicate occupied/unoccupied. But if you need more detailed information then you must poll the report messages via the UART interface.

The configuration application can be downloaded from the Hi-Link website, see the link at the end of this page. It was written by the chip manufacturer, ICLEGEND. It's not digitally signed but it contains the official publisher information in the metadata.

For firmware version 1.1.1, you must use application version v1.3.0.1 or later. This application is also used to update the firmware. 

It's a nice application and I have had no problems with it. 

The LD2410S sensor is connected directly to the PC's USB port using a USB-Serial adapter. It is recommended to use the Hi-Link adapter because this provides the 3.3V power for the sensor. WARNING! Other USB-Serial adapters only provide 5V (often labeled VCC), which will destroy the sensor! (Note that I have not tested this ;-)

<img height="300" alt="HLK-LD2410S-TOOL(v1.3.0.1)" src="images/hlk-ld2410s-tool.jpg" />

The Operation Guide document describes how to use it. See link at end of page. The screenshots in the document are in Chinese, but the application itself is available in English.

All parameters and thresholds can be entered manually. Or you can use the 'Gen. Threshold' feature to automatically configure the thresholds for a static/unoccupied scene (recommended).


## Firmware Versions

There seem to be three official firmware versions. 

_v1.0.1_ and _v1.1.0_ are old versions. These are not supported by this library because the threshold settings are different.

_v1.1.1_ is the latest version. Only this version is supported by this library.

If you have one of the older versions, you can update the firmware using the Hi-Link/ICLEGEND application, as described in the Operation Guide 1.0. This requires a USB-to-UART converter which is also able to supply the board's 3.3V power. This special converter can usually be purchased with the mmWave board, from the official Hi-Link store on AliExpress.


## Strange Error

When I first connected the board, it returned an undocumented ASCII message. The protocol should be binary, so the communications routines just ignored the message. 

The message was: ```Error: unsupport dataType```

I'm not sure why this happened, but I ran the configuration application and re-programmed the settings. After that, everything worked as expected.

I guess the settings were invalid (had not been programmed?), and updating them corrected the values and fixed the problem. 


## Class Reference

Full descriptions of each method can be found in the source code [LD2410SmmWave.h](src/LD2410SmmWave.h). The descriptions are not duplicated here.

The library is in a single include file, not in two separate `.h` and `.cpp` files. This is fine if you want to access the class from a single source file, which is the usual case. If you need to access it from more than one source file, then move the code into its own `.cpp` file.

```cpp
class LD2410SmmWave
{
public:
    // Use 1-byte structure member packing to optimize memory usage
    #pragma pack(push)
    #pragma pack(1)

    // General parameter, for get/setParameters()
    struct Parameters {             // [default]
        byte farthestGate;          // 0x05, maximum range, 1..16 x 0.7m [12 = 8.4m]
        byte nearestGate;           // 0x0A, minimum range, 0..16 x 0.7m [leave at 0]
        byte unoccupiedDelay;       // 0x06, 10..120 seconds [40]
        byte stateReportRate;       // 0x02, 0.5..8Hz = 5..80 [5]
        byte distanceReportRate;    // 0x0C, 0.5..8Hz = 5..80 [5]
        byte responseSpeed;         // 0x0B, 5=normal, 10=fast [5]
    };

    // Standard report message data, for pollStandardReports(), 2.1
    struct StandardReportMessage {
        byte dataType;              // ?? always 0x01
        byte occupiedState;         // 0|1 = unoccupied, 2|3 = occupied
        ushort distance;            // in cm
        ushort reserved;            // ??
        ulong energyValues[16];     // 32-bit raw energy values for each gate,
    };                              // convert to decibels with energyToDb()

    #pragma pack(pop)	// back to default structure member packing

    // This may be useful if the protocol changes, set by beginConfigurationMode()
    // for my board it is 3
    short protocolVersion;

    // Two firmware behaviours: new=1.1.1, old=1.1.0 & 1.0.1
    // >>> only NEW firmware v1.1.1 is supported <<<
    // set by getFirmwareVersion()
    bool oldFirmware;

    // Which polling method to use, pollMinimalReports() or pollStandardReports(), 
    // see setReportMode()
    bool standardReports;	// false = minimal reports, true = standard reports

    // Timestamp of last report message, use this for 'sensor off line' detection
    ulong lastReportTime;

    // Methods
    bool begin(Stream* stream);
    bool getFirmwareVersion(char* fwVersion /*15 chars + NUL*/);
    bool beginConfigurationMode();
    bool endConfigurationMode();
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
    bool autoUpdateThreshold(ushort triggerFactor, ushort distanceFactor,
        ushort scanningTime);

    // Report message polling
    bool pollMinimalReports(uint* occupiedState, uint* distance);
    bool pollStandardReports(StandardReportMessage* reportMessage);

    // Convert the standard report message energy values to decibels
    float energyToDb(ulong e) { return e == 0 ? 0.0f : log10f((float)e) * 10.0f; }
    ulong dbToEnergy(float db) { return (ulong)(powf(10.0f, db / 10.0f) + 0.5f); }
};
```

## Example Sketch

The example sketch reads some data values, then starts polling the sensor and processes the report messages. Messages and report data is output to the Serial Monitor.

Two serial ports are needed, one for the sensor `Serial1` and one for the Serial Monitor `Serial`. The example code may not work for all MCUs, but several common MCUs are supported via the `#if defined(xxx)` statements.

You will need full debug features to view all the parameter and threshold values, or you can add additional `Serial.print()` statements yourself.

The example configures the sensor for Standard Report mode, so the detailed report messages are sent. You can comment/uncomment the `sensor.setStandardReportMode(true/false)` lines to select the report message format.

When `DEBUG` is defined, the example sketch outputs all the communications data in hex to the Serial Monitor. You can disable that by commenting out the `#define DEBUG` line at the start of the sketch.


## References

**LD2410S Communication Protocol V1.00, 2024/8/23** \
for new firmware v1.1.1 \
Section numbers in the source code refer to *this version* of the document \
https://muman.ch/pub/HLK-LD2410S-serial-communication-protocol-V1.00.pdf

**LD2410S Operation Guide V1.0** \
This document describes the Hi-Link/ICLEGEND Windows application for configuration and firmware updates, and contains lots of useful information. \
https://muman.ch/pub/HLK-LD2410S-operation-guide-1.0.pdf

Hi-Link Product Documents \
https://hlktech.net/index.php?id=1176

HLK-LD2410S Documents, Windows app and latest v1.1.1 firmware \
https://drive.google.com/drive/folders/1wC8KC-DaNavNbpeVouZ1HdiBzZ9YrAcg

Hi-Link HLK-LD2410S 24GHz mmWave Sensor \
on the AliExpress Hi-Link Module Store \
https://de.aliexpress.com/item/1005006165214992.html

ICLEGEND Chip \
https://www.iclegend.com/en/product/ICL1112/


## Revision History

| Date       | Version  | Notes        |
|:---------- |:---------| :----------- |
| 2026.12.03 | 0.0.0    | Preliminary  |


<br/>

## Joke of the Week 

_"As a grow older, I remember more and more about less and less, and soon I will remember everything about nothing at all."_

