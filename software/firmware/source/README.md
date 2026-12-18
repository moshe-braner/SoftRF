# SoftRF firmware build instructions

### Note:

This version of SoftRF is currently only compiled for [ESP32](https://github.com/moshe-braner/SoftRF/tree/master/software/firmware/source#esp32) (T-Beam)
 and [nRF52840](https://github.com/moshe-braner/SoftRF/tree/master/software/firmware/source#nrf52840)
    (T-Echo, M1, M3m T1000-E, and X1).

This version of SoftRF is currently compiled on PlatformIO, see the platformio.ini file (in source/SoftRF) for details.

Previously it was compiled on the Arduino IDE.  The compilation instructions below are for that environment.  The SoftRF.ino file has been renamed main.c and moved to the "src" subfolder.  The SoftRF.ino is a stub that includes main.c.  It may be possible to compile the source code as it is in Arduino.  Or you may need to reverse that change or make other adjustments in the source.

<br>

## ESP32

1. Follow [these official instructions](https://github.com/espressif/arduino-esp32/blob/master/docs/en/installing.rst)
  to install Arduino IDE and [the appropriate Arduino ESP32 Core](https://github.com/espressif/arduino-esp32/releases/tag/2.0.3) (2.0.3)
2. Become familiar with IDE and **DoIt ESP32 DevKit** by building and uploading of a basic **Blink** sketch:<br>
```
int ledPin = 2; // use pin 14 for TTGO T-Beam rev.05 or higher   

void setup()
{
    pinMode(ledPin, OUTPUT);
    Serial.begin(115200);
}

void loop()
{
    Serial.println("Hello, world!");
    digitalWrite(ledPin, HIGH);
    delay(500);
    digitalWrite(ledPin, LOW);
    delay(500);
}
```

3. When you are done with the lesson, close your **Arduino** application
4. open ``<My Documents>`` (Windows) or ``<Home>`` (Linux) directory
5. create **Arduino** sub-directory
6. transfer full content of **SoftRF** and **libraries** GitHub folders into the sub-directory:

    [SoftRF](https://github.com/moshe-braner/SoftRF/tree/master/software/firmware/source/SoftRF) &nbsp;&nbsp;**-->** ``<My Documents>``/Arduino/SoftRF <br>
    [libraries](https://github.com/moshe-braner/SoftRF/tree/master/software/firmware/source/libraries) **-->** ``<My Documents>``/Arduino/libraries <br>

7. start **Arduino** application again
8. open **SoftRF** sketch from _File_ -> _Open_ menu
9. Select _Tools_ -> _Board_ ->  _ESP32_ _Dev_ _Module_
10. Select _Tools_ -> _Flash_ _Mode_ ->  _DIO_
11. Select _Tools_ -> _Flash_ _Size_ ->  _4MB_
12. Select _Tools_ -> _Partition_ _Scheme_ ->  _Minimal_ _SPIFFS_
13. Select _Tools_ -> _Flash_ _Frequency_ ->  _80MHz_
14. Select _Tools_ -> _CPU_ _Frequency_ ->  _160MHz_
15. Select _Tools_ -> _PSRAM_ ->  _Enabled_
16. _Sketch_ -> _Upload_

<br>

## nRF52840

1. Follow [these official instructions](https://github.com/adafruit/Adafruit_nRF52_Arduino#recommended-adafruit-nrf52-bsp-via-the-arduino-board-manager)
  to install Arduino IDE (I use version 1.8.16) and [Arduino Core for Adafruit Bluefruit nRF52 Boards](https://github.com/adafruit/Adafruit_nRF52_Arduino/releases/tag/1.2.0) (I use version 1.2.0)
2. open ``<My Documents>`` (Windows) or ``<Home>`` (Linux) directory
3. create **Arduino** sub-directory
4. transfer full content of **SoftRF** and **libraries** GitHub folders into the sub-directory:

    [SoftRF](https://github.com/moshe-braner/SoftRF/tree/master/software/firmware/source/SoftRF) &nbsp;&nbsp;**-->** ``<My Documents>``/Arduino/SoftRF <br>
    [libraries](https://github.com/moshe-braner/SoftRF/tree/master/software/firmware/source/libraries) **-->** ``<My Documents>``/Arduino/libraries <br>

5. start **Arduino** application
6. open **SoftRF** sketch from _File_ -> _Open_ menu
7. Select _Tools_ -> _Board_ ->  _Nordic_ _nRF52840DK_ _(PCA10056)_
8. Select _Tools_ -> _Bootloader_ ->  _0.3.2_  _SoftDevice_  _s140_  _6.1.1_
9. Select _Tools_ -> _Debug_ ->   _Level_ _0_  _(Release)_
10. Select _Tools_ -> _Port_ ->  ``<your nRF52840 port device name>``
11. try to build and upload using _Sketch_ -> _Upload_
