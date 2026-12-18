## Binaries are now posted as ["releases"](https://github.com/moshe-braner/SoftRF/releases)

# First-time firmware installation procedure

## ESP32

1. Take ESP32 flash download tool from this location: https://www.espressif.com/en/support/download/other-tools <br>
You might also need to install a [driver for the CP210X USB to UART bridge from Silicon Labs](https://www.silabs.com/products/development-tools/software/usb-to-uart-bridge-vcp-drivers) prior to first use of the ESP32 tool ;
2. Download appropriate version of the SoftRF firmware from [this location](https://github.com/moshe-braner/SoftRF/releases) and unzip the archive so you have a .bin file;

3. Download the additional needed files from [this location](https://github.com/moshe-braner/SoftRF/tree/master/software/app/Flashing) and unzip the archive;

4. Select COM port, enter partition files and addresses, select options ;<br>

   Here is an example:<br>

![](https://github.com/moshe-braner/SoftRF/blob/master/software/firmware/documentation/ESP32-Flasher-1.JPG)


5. Press **START** button and wait for completion.

For some boards you may need to push **BOOT** button in order to activate flash download mode.<br>
"Stock" modules may also require to apply full flash memory erase (use **ERASE** UI "button") prior to first flashing with SoftRF's firmware.

<br>

## nRF52840

The board typically comes with factory pre-installed [Adafruit_nRF52_Bootloader](https://github.com/adafruit/Adafruit_nRF52_Bootloader).<br>
In order to simplify the firmware transfer, the bootloader emulates a "USB Mass Storage" interface.

Note: the nRF52 devices may have one of two versions of the bootloader/SoftDevice.  The T-Echo and M1 come with version 6.1.  The T1000-E and X1 come with version 7.3.0.  Each version requires a binary that was compiled for that version.  Installing the wrong version will put your device in an unusable state.  (It is possible to recover.)  On a device with version 7.3.0 one can "downgrade" the version to 6.1.1, and vice versa.  There are advantages and disadvantages to each version.  To downgrade, follow the instructions on this easy-to-use page set up by Vlad Belayev:
    * https://skysignals.app/mysoftrf/flasher.html

or the more complicated method from these pages from Linar Yusupov:
    * T1000E: https://github.com/lyusupov/SoftRF/wiki/Card-Edition.-Quick-start
    * X1: https://github.com/lyusupov/SoftRF/wiki/Card-Edition-Mark-III.-Quick-start

To upgrade, can use https://skysignals.app/mysoftrf/flasher.html, which can also upgrade version 7.3.0 (a new T1000E, for example) to a newer bootloader version 2.6 (while the SoftDevice stays at 7.3).  The newer bootloader allows easier entry into DFU mode (see below).

To install SoftRF:

0. be absolutely sure you know which version SoftDevice you have, 6.1.1 or 7.3.0.  If you don't know, get it into DFU mode (see below) and then open and read the file INFO_UF2.TXT.  If you want to upgrade or downgrade the version, use https://skysignals.app/mysoftrf/flasher.html - but do not have that page choose the version of SoftRF for you (unless you want to use Vlad's version, of course).  Otherwise:

1. Download an appropriate version of the SoftRF firmware from [this location](https://github.com/moshe-braner/SoftRF/releases).  Get the nRF52 file with a name that ends with "v6" or "v7" as appropriate - THIS IS CRITICAL.  Un-ZIP it so you have a .uf2 file;

2. Connect the SoftRF device to your PC by means of a USB cable;

3. Enter "DFU mode", using the procedure that fits your device:
    * on the T-Echo or M1, double click (two clicks within 0.5 seconds) the RESET button
    * on the M3, press and hold the button for close to 20 seconds
    * on the T1000-E, flip the magnetic USB connector twice while holding the button pressed
         (see short video here: https://github.com/lyusupov/SoftRF/wiki/Card-Edition.-Quick-start )
    * on the X1, plug the USB connector twice while holding the button pressed
         (see short video here: https://github.com/lyusupov/SoftRF/wiki/Card-Edition-Mark-III.-Quick-start )
    * on the T1000-E or X1 with the upgrade to bootloader 2.6 (along with SoftDevice 7.3),
         connect to a computer via a USB cable, press and hold the button as the device starts,
         and keep holding for 3 seconds until the "drive" appears on the computer
    * or, for any of these devices, if SoftRF version MB202 or later is already installed:
          - connect from https://skysignals.app/mysoftrf/flasher.html (which can also downgrade the bootloader)
          - or connect from https://skysignals.app/mysoftrf and click "enter DFU"
          - or send it the NMEA sentence $PSRFC,DFU*2F

4. A virtual storage device labeled TECHOBOOT, T1000-E, X1 or ThinknodeM1/3 will then appear in your "File manager" as a "drive".

5. Drag the downloaded firmware UF2 file by your pointing device and drop it into the virtual disk that opened. Wait until the file transfer is complete, the virtual disk will disappear as the device reboots.

<br>

<img src="https://github.com/moshe-braner/SoftRF/blob/master/software/firmware/documentation/Badge-2.jpg" height="302" width="800">

<br>

