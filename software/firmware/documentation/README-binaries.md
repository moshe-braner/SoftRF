## Binaries are now posted as ["releases"](https://github.com/moshe-braner/SoftRF/releases)

# First-time firmware installation procedure

## ESP32

1. Take ESP32 flash download tool from this location: https://www.espressif.com/en/support/download/other-tools <br>
You might also need to install a [driver for the CP210X USB to UART bridge from Silicon Labs](https://www.silabs.com/products/development-tools/software/usb-to-uart-bridge-vcp-drivers) prior to first use of the ESP32 tool ;
2. Download appropriate version of the SoftRF firmware from [this location](https://github.com/moshe-braner/SoftRF/releases) and unzip the archive ;

3. Download the additional needed files from [this location](https://github.com/moshe-braner/SoftRF/tree/master/software/app/Flashing) and unzip the archive so you have a .bin file;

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

Note: The T1000-E and X1 come with a bootloader that is not compatible with this version of SoftRF.  One needs to "downgrade" the bootloader and "soft device" to version 6.1.1.  Can follow the instructions on this easy-to-use page set up by Vlad Belayev:
    https://skysignals.app/mysoftrf/flasher.html
or the more complicated method from these pages from Linar Yusupov:
    T1000E: https://github.com/lyusupov/SoftRF/wiki/Card-Edition.-Quick-start
    X1: https://github.com/lyusupov/SoftRF/wiki/Card-Edition-Mark-III.-Quick-start

To install SoftRF (once the device has the bootloader version 6.1.1):

1. Download an appropriate version of the SoftRF firmware from [this location](https://github.com/moshe-braner/SoftRF/releases) and unZIP it so you have a .uf2 file;

2. Connect the SoftRF device to your PC by means of a USB cable;

3. Enter "DFU mode", using the procedure that fits your device:
    * on the T-Echo or M1, double click (two clicks within 0.5 seconds) the RESET button
    * on the M3, press and hold the button for close to 20 seconds
    * on the T1000-E, flip the magnetic USB connector twice while holding the button pressed
         (see short video here: https://github.com/lyusupov/SoftRF/wiki/Card-Edition.-Quick-start )
    * on the X1, plug the USB connector twice while holding the button pressed
         (see short video here: https://github.com/lyusupov/SoftRF/wiki/Card-Edition-Mark-III.-Quick-start )
    * or, for any of these devices, if version MB202 or later is already installed:
          - connect from https://skysignals.app/mysoftrf/flasher.html (which can also downgrade the bootloader)
          - or connect from https://skysignals.app/mysoftrf and click "enter DFU"
          - or send it the NMEA sentence $PSRFC,DFU*2F

4. A virtual storage device labeled TECHOBOOT, T1000-E, X1 or ThinknodeM1/3 will then appear in your "File manager".

5. Drag the downloaded firmware file by your pointing device and drop it into the virtual disk that opened. Wait until the file transfer is complete, the virtual disk will disappear as the device reboots.

<br>

<img src="https://github.com/moshe-braner/SoftRF/blob/master/software/firmware/documentation/Badge-2.jpg" height="302" width="800">

<br>

