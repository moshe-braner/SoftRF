# SoftRF

DIY, multifunctional, compatible, sub-1 GHz ISM band radio based proximity awareness system for general aviation.
<br>
[User Guide](https://github.com/moshe-braner/SoftRF/blob/master/software/firmware/documentation/SoftRF_MB_user_guide.txt)
<br>

### Important Notice:

This repository has been cleaned up on December 15, 2026 using git filter-repo to drastically reduce the storage size.  Binaries now are only posted as ["releases"](https://github.com/moshe-braner/SoftRF/releases).  If you have forked or cloned this repository in the past you will need to do that over again.  Do not merge from here into an old clone!  All the commit SHAs have changed.  But the history remains.
<br>

<p><img src="https://github.com/moshe-braner/SoftRF/blob/master/software/firmware/documentation/T-Beam_MB149_.jpg"></p>

### Latest major additions:

* vMB215: correct and extrapolate traffic positions, support Thinknode M1
* vMB210: supports the Seeed X1 and LR2021, including ADS-B reception
* vMB208: supports FANET messaging and connected apps
* vMB204: allows FANET+PAW+FLR+ADSL multiprotocol mode, revised relaying again
* vMB203: supports FLARM (PFLAM) messaging
* vMB202: using RadioLib, now supports the Sensecap T1000-E and Thinknode M3
* vMB179: added FANET id_method, auto-region by default, buzz at first GNSS fix
* vMB174: dual-protocol FANET (or PAW) plus FLARM (or ADS-L) modes
* vMB172: dual-protocol FLARM/ADS-L reception, some relaying in ADS-L protocol
* vMB171: revised relaying of ADS-B traffic, including "relay only" mode 
* vMB159: capability to periodically transmit in an alternate protocol
* vMB155: collect statistics on reception range by relative direction 
* vMB153: record compressed flight logs in flash memory
* vMB152: settings stored in an editable text file
* vMB138: supports using add-on GNSS modules, on the T-Beam
* vMB130: supports the GNS5892R ADS-B receiver module, on the T-Beam
* vMB120: supports the latest 2024 radio protocol

### Beyond Lyusupov's version:

* Collision prediction for circling aircraft
* Optional multi-protocol operation
* Can set aircraft ID for self, ID to ignore, and ID to follow
* Support 3-level collision alarms via buzzer
* Can configure two simultaneous NMEA output destinations
* Settable baud rate for serial output
* Estimates wind while circling, uses for collision prediction
* Corrected frequency hopping and time slots
* Airborne devices can relay radio packets from landed aircraft
* Can adjust SoftRF settings within T-Echo (without an app)
* Winch mode ("aircraft type") with variable reported altitude

### And on the T-Beam specifically: 

* Louder buzzer via 2-pin differential drive, or external
* Collision-danger traffic VOICE warnings!
* Includes strobe-control logic
* Second serial port and data bridging
* Option to connect to ambient WiFi network instead of creating one
* Option to send data as TCP client instead of TCP server
* Specify server's IP address for TCP client, and choice of 2 ports
* Ability to use WiFi TCP & UDP NMEA outputs simultaneously
* These WiFi options allow wireless output to XCvario
* Detect and use OLED display on either I2C port
* Option to add an LR2021 second radio module for ADS-B reception

### What is here:

Source code (here), and [compiled binaries](https://github.com/moshe-braner/SoftRF/releases), for ESP32 (classic T-Beam - NOT the "Supreme"!) and nRF52840 (T-Echo, M1, M3, X1 & T1000-E).  Note: Binaries are now posted as ["releases"](https://github.com/moshe-braner/SoftRF/releases).  The old binaries folder has been removed.  Note: a new T1000-E or X1 requires [downgrading the bootloader](https://raw.githubusercontent.com/moshe-braner/SoftRF/refs/heads/master/software/firmware/documentation/SoftRF_MB_user_guide.txt) before loading SoftRF.  More information on firmware installation is [here](https://github.com/moshe-braner/SoftRF/blob/master/software/firmware/documentation/README-binaries.md).
<br>

[Documentation files](https://github.com/moshe-braner/SoftRF/tree/master/software/firmware/documentation).
<br>

Modified version of [SkyView](https://github.com/moshe-braner/SoftRF/tree/master/software/firmware/binaries/ESP32/SkyView)
<br>
[SkyStrobe](https://github.com/moshe-braner/SoftRF/tree/master/software/firmware/binaries/ESP32/SkyStrobe) - a controller for a visibility strobe (and more)
<br>

For discussions join the [SoftRF Community](https://groups.google.com/g/softrf_community).
<br>

For additional info see also [Lyusupov's repository](https://github.com/lyusupov/SoftRF) from which this version was originally forked.

