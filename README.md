# NXP Application Code Hub
[<img src="https://mcuxpresso.nxp.com/static/icon/nxp-logo-color.svg" width="100"/>](https://www.nxp.com)

## Vital Health Signal Visual Monitor On FRDM-A-S32K344
This demo showcases a real-time health monitoring system built on the FRDM-S32K344 evaluation board. It reads photoplethysmography (PPG) data from a MAX30101 optical sensor — capturing green, red, and infrared LED channels via the hardware LPI2C peripheral — and processes the raw signals to compute heart rate (BPM) and blood oxygen saturation (SpO2) in real time. The results are displayed on an SSD1306 OLED screen driven through a FlexIO-based software I2C channel, featuring a live dashboard with a scrolling waveform graph, an animated heart icon that pulses on each detected beat, and continuously updated BPM and SpO2 readings. Finger presence is detected dynamically using a signal-strength threshold, allowing the system to transition between an idle prompt and active monitoring mode. The example illustrates how biomedical signal processing principles — including digital filtering, adaptive amplitude scaling, beat detection with hysteresis, and ratio-based SpO2 estimation — are applied on an embedded Cortex-M7 platform, emphasising the integration of dual I2C interfaces (hardware LPI2C and FlexIO I2C), GPIO control, and eMIOS timer services to replicate the core functionality of a wearable pulse oximeter
[<br><img src="images/demo.png" width="400"/>](./images/demo.png)

#### Boards: FRDM-A-S32K344
#### Categories: Sensor, Graphics
#### Peripherals: I2C, FlexIO
#### Toolchains: S32 Design Studio IDE

## Table of Contents
1. [Software and Tools](#step1)
2. [Hardware](#step2)
3. [Setup](#step3)
4. [Results](#step4)
5. [Support](#step5)
6. [Release Notes](#step6)

## 1. Software and Tools<a name="step1"></a>
This example was developed using the FRDM Automotive Bundle for S32K3 + S32M27. To download and install the complete software and tools ecosystem, use the following link:
- [ FRDM Automotive S32K3 + S32M27 Board Installation Package](https://www.nxp.com/app-autopackagemgr/automotive-software-package-manager:AUTO-SW-PACKAGE-MANAGER?currentTab=0&selectedDevices=S32K3&applicationVersionID=203)

## 2. Hardware<a name="step2"></a>
### 2.1 Required Hardware
- Personal Computer
- Type-C USB cable
  
| Boards | Images |
| ----------- | ------- |
| - [FRDM-A-S32K344](https://www.nxp.com/design/design-center/development-boards-and-designs/S32K344MINI-EVB) | <img src="images/FRDM-A-S32K344.png" width="400"> |
| - [FRDM K64 click shield](https://www.mikroe.com/frdm-k64-click-shield) | <p align="center"><img src="images/frdm-k64-click.jpg" width="400"/> |
| - [Heart Rate 4 click](https://www.mikroe.com/heart-rate-4-click#/264-clickid-no) <br> - [OLED B click](https://www.mikroe.com/oled-b-click) | <p align="center"><img src="images/heart-rate-4-click.png" width="200"/>  <img src="images/oled-b-click.png" width="200"/> |

### 2.2 Hardware Connections
| FRDM-A-S32K344   | Header Pin |I/O| FRDM Shield  | Click Board   | Click Pin | Description  |
|------------------|------------|---|--------------|---------------|-----------|--------------|
| PTD2 GPIO  | JA1 pin 1   | → | D2           | Heart Rate 4 Click | INT       | Interrupt Pin|
| PTC6 LPI2C1_SDA  | J2 pin 17  | → | D14          | Heart Rate 4 Click   | SDA       | I2C SDA Pin  |
| PTC7 LPI2C1_SCL  | J2 pin 19  | → | D15          | Heart Rate 4 Click   | SCL       | I2C SCL Pin  |
| GND              | JA3 pin 13 | → | GND          | Heart Rate 4 Click | GND       | Ground       |
| VDD_PERH         | JA3 pin 7  | → | 3.3V         | Heart Rate 4 Click | 3V3       | Power Supply |
| PTA3 GPIO     | JA1 pin 11   | ← | D5           | OLED B Click   | D/C       | I2C Slave Address Selection Pin|
| PTA13 GPIO     | J4 pin 5   | ← | A2           | OLED B Click   | RST       | Reset Pin|
| PTC10 GPIO     | J2 pin 3   | ← | D9           | OLED B Click   | CS       | Communication Enable Pin|
| PTA14 FlexIO_D3  | J4 pin 11  | → | A4          | OLED B Click   | SDA       | FlexIO I2C SDA Pin  |
| PTE0 FlexIO_D14  | J4 pin 9  | → | A5          | OLED B Click   | SCL       | FlexIO I2C SCL Pin  |
| GND              | JA3 pin 11 | → | GND          | OLED B Click   | GND       | Ground       |
| VDD_PERH         | JA3 pin 7  | → | 3.3V         | OLED B Click   | 3V3       | Power Supply |

### 2.3 Debugger Connection
- Connect the Type-C USB cable to PC and FRDM-A-S32K344 board for power supply and debugging

## 3. Setup<a name="step3"></a>

### 3.1 Import the Project into S32 Design Studio IDE
1. Open S32 Design Studio IDE, in the Dashboard Panel, choose **Import project from Application Code Hub**.
[<p align="center"><img src="images/import_project_1.png" width="400"/></p>](./images/import_project_1.png)

2. You can find the demo you need by searching for the name directly. Open the project, click the **GitHub link** from this window, S32 Design Studio IDE will automatically retrieve project attributes then click **Next>**.
[<p align="center"><img src="images/import_project_3.png" width="600"/></p>](./images/import_project_3.png)

3. Select **main** branch and then click **Next>**.
4. Select your local path for the repo in **Destination->Directory** window. The S32 Design Studio IDE will clone the repo into this path, click **Next>**.

5. Select **Import existing Eclipse projects** then click **Next>**.

6. Select the project in this repo (only one project in this repo) then click **Finish**.
### 3.2 Generating, Building and Running the Example
1. In Project Explorer, right-click the project and select **Update Code and Build Project**. This will generate the configuration (Pins, Clocks, Peripherals), update the source code and build the project using the active configuration (e.g. Debug_FLASH).
Make sure the build completes successfully and the *.elf file is generated without errors.
[<p align="center"><img src="images/update_and_build.png" width="200"/></p>](./images/update_and_build.png)
Press **Yes** in the **SDK Component Management** pop-up window to continue.

2. Go to **Debug** and select **Debug Configurations**. There will be a debug configuration for this project:
[<p align="center"><img src="images/Debug_config.png" width="200"/></p>](./images/Debug_config.png)

        Configuration Name                  Description
        -------------------------------     -----------------------
        $(example)_debug_flash_pemicro      Debug the FLASH configuration using PEmicro probe

    Select the desired debug configuration and click on **Debug**. Now the perspective will change to the **Debug Perspective**.
    Use the controls to control the program flow.

## 4. Results<a name="step4"></a>
The demo combines a MAX30101 optical sensor with an SSD1306 OLED display to deliver a compact, real-time health monitoring system:

- **Startup Animation:** On power-up, a boot animation plays on the OLED before the system transitions into the idle dashboard.

- **Finger Detection:** Simply placing a finger on the MAX30101 is all it takes to begin a session — the sensor is detected automatically and a short calibration phase runs to baseline the signal, ensuring the BPM and SpO2 readings that follow are as accurate as possible before being displayed.

- **Heart Rate & SpO2:** Green, red, and infrared PPG channels are continuously read from the sensor FIFO and processed to produce a live BPM and blood-oxygen (SpO2) reading, both displayed in real time on the info panel.

- **Scrolling Waveform:** A live PPG waveform scrolls across the right half of the screen, auto-scaling to the signal amplitude and drawing connected line segments for a smooth, continuous trace.

- **Beat Animation:** Every detected heartbeat pulses a heart icon — switching from outline to filled and back — providing instant visual feedback with each beat.

- **Auto Reset on Finger Removal:** Lifting the finger automatically resets the display, waveform, and processing pipeline, leaving the system cleanly ready for the next measurement with no user interaction needed.
[<p align="center"><img src="images/results.gif" width=400/></p>](./images/result.gif)

## 5. Support<a name="step5"></a>
For general technical questions related to NXP microcontrollers, please use the *NXP Community Forum*.
#### Project Metadata

<!----- Boards ----->
[![Board badge](https://img.shields.io/badge/Board-FRDM&ndash;A&ndash;S32K344-blue)]()

<!----- Categories ----->
[![Category badge](https://img.shields.io/badge/Category-SENSOR-yellowgreen)](https://mcuxpresso.nxp.com/appcodehub?category=sensor)
[![Category badge](https://img.shields.io/badge/Category-GRAPHICS-yellowgreen)](https://mcuxpresso.nxp.com/appcodehub?category=motor_control)

<!----- Peripherals ----->
[![Peripheral badge](https://img.shields.io/badge/Peripheral-FLEXIO-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=flexio)
[![Peripheral badge](https://img.shields.io/badge/Peripheral-I2C-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=i2c)

<!----- Toolchains ----->
[![Toolchain badge](https://img.shields.io/badge/Toolchain-S32%20DESIGN%20STUDIO%20IDE-orange)](https://mcuxpresso.nxp.com/appcodehub?toolchain=s32_design_studio_ide)

Questions regarding the content/correctness of this example can be entered as Issues within this GitHub repository.

>**Warning**: For more general technical questions regarding NXP Microcontrollers and the difference in expected functionality, enter your questions on the [NXP Community Forum](https://community.nxp.com/)

[![Follow us on Youtube](https://img.shields.io/badge/Youtube-Follow%20us%20on%20Youtube-red.svg)](https://www.youtube.com/NXP_Semiconductors)
[![Follow us on LinkedIn](https://img.shields.io/badge/LinkedIn-Follow%20us%20on%20LinkedIn-blue.svg)](https://www.linkedin.com/company/nxp-semiconductors)
[![Follow us on Facebook](https://img.shields.io/badge/Facebook-Follow%20us%20on%20Facebook-blue.svg)](https://www.facebook.com/nxpsemi/)
[![Follow us on Twitter](https://img.shields.io/badge/X-Follow%20us%20on%20X-black.svg)](https://x.com/NXP)

## 6. Release Notes<a name="step6"></a>
| Version | Description / Update                           | Date                        |
|:-------:|------------------------------------------------|----------------------------:|
| 1.0     | Initial release on Application Code Hub        | June 10<sup>th</sup> 2026     |
| 1.1     | Updated to FRDM Automotive S32K3 + S32M27 (RTD 7.0.1)        |August 24<sup>th</sup> 2026|