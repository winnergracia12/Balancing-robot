# Balancing Robot Project

## Conversation Notes and Current Decisions

**Purpose:** Record the hardware connections and firmware architecture
decisions made during the planning conversation. This document describes
the agreed structure and design direction; it is not an implementation
or a verified wiring schematic.

------------------------------------------------------------------------

## 1. Project overview

The project is a two-wheel balancing robot using:

-   STM32F411CEU6 Black Pill as the main balancing controller.
-   ESP32-C3 as the Wi-Fi and web-dashboard controller.
-   Two 6 V N20 geared DC motors with integrated quadrature encoders.
-   One HW-627 DRV8833 dual H-bridge motor-driver module.
-   One GY-LSM6DS3 IMU breakout.
-   Two 18650 cells in a 2S1P battery configuration.
-   Two separate buck converters: 6 V for the motor-driver supply and 5
    V for compatible logic-board inputs.

The two firmware projects will be independent and developed using
**Arduino IDE**.

## 2. Hardware and power architecture

### 2.1 Battery and regulators

The battery is a 2S1P pack:

-   Nominal voltage: approximately 7.4 V.
-   Fully charged voltage: 8.4 V.

Power distribution:

``` text
2S1P 18650 Battery
        |
       BMS
        |
   Fuse + Main Switch
        |
    VBAT_PROT
       /   \
      /     \
 Buck 6 V  Buck 5 V
    |          |
    |          +----> STM32 5V/VIN input, if supported by board
    |          +----> ESP32-C3 5V/VIN input, if supported by board
    |
    +---------------> HW-627 motor supply (VCC)

STM32 3.3 V rail ---> IMU, potentiometers and encoder supply,
                      only where the module specifications permit.

All system grounds share a common reference.
```

Important power notes:

-   Do not connect the 6 V and 5 V regulator outputs together.
-   Do not power the 6 V motors directly from the 2S battery.
-   Verify that each development board supports power input through its
    selected 5V/VIN pin.
-   Verify the N20 encoder's supply-voltage range and output logic
    before connecting it to STM32 GPIO.
-   Select buck converters based on measured/verified continuous current
    and transient requirements, including motor startup/stall current
    and ESP32 Wi-Fi peaks.
-   A BMS is battery protection, not a voltage regulator or a substitute
    for a suitable 2S Li-ion charger.

### 2.2 HW-627 DRV8833 module

The selected motor driver is the HW-627 dual H-bridge module.

The intended channel assignment is:

  -----------------------------------------------------------------------
  Driver pin                          Connection
  ----------------------------------- -----------------------------------
  IN1                                 STM32 PB4

  IN2                                 STM32 PB5

  IN3                                 STM32 PB0

  IN4                                 STM32 PB1

  OUT1                                Left motor M1

  OUT2                                Left motor M2

  OUT3                                Right motor M1

  OUT4                                Right motor M2

  VCC                                 6 V buck output, subject to module
                                      rating

  GND                                 Common ground

  EEP / sleep-control pad             Intended driver enable control;
                                      confirm exact board labeling and
                                      jumper behavior

  ULT / fault pad                     Intended fault-status signal;
                                      confirm exact board labeling and
                                      electrical behavior
  -----------------------------------------------------------------------

The board's silkscreen and actual jumper configuration must be checked
before wiring. In particular, verify whether the sleep/enable pad is
pulled high by a solder jumper and whether the module exposes the fault
output as expected. Do not connect STM32 PB12 to the sleep-control pad
until the jumper arrangement and logic are confirmed.

The driver's actual current capability must be checked against the
specific N20 motor's stall current and the module's thermal limits.

### 2.3 N20 motor and encoder connector

The user's motor photograph shows a six-pin connector labeled:

`M1, GND, C1, C2, VCC, M2`

The intended functions are:

  Motor connector pin   Function
  --------------------- ---------------------
  M1                    DC motor terminal 1
  GND                   Encoder ground
  C1                    Encoder channel 1
  C2                    Encoder channel 2
  VCC                   Encoder supply
  M2                    DC motor terminal 2

Keep the two motor terminals separate from the encoder supply and signal
pins.

Intended connections:

**Left motor** - M1 → DRV8833 OUT1 - M2 → DRV8833 OUT2 - GND → common
ground - C1 → STM32 PA0 - C2 → STM32 PA1 - VCC → verified encoder supply

**Right motor** - M1 → DRV8833 OUT3 - M2 → DRV8833 OUT4 - GND → common
ground - C1 → STM32 PB6 - C2 → STM32 PB7 - VCC → verified encoder supply

The connector's pin labels are taken from the user's photograph. Confirm
the motor manufacturer's pinout and encoder voltage before applying
power. Do not assume all N20 encoder variants use the same supply
voltage or signal arrangement.

### 2.4 STM32F411 pin mapping

The current proposed STM32 pin allocation is:

  -----------------------------------------------------------------------
  STM32 pin               Net / function          Connection
  ----------------------- ----------------------- -----------------------
  PB4                     DRV_AIN1                HW-627 IN1

  PB5                     DRV_AIN2                HW-627 IN2

  PB0                     DRV_BIN1                HW-627 IN3

  PB1                     DRV_BIN2                HW-627 IN4

  PA0                     ENC_L_A                 Left encoder C1

  PA1                     ENC_L_B                 Left encoder C2

  PB6                     ENC_R_A                 Right encoder C1

  PB7                     ENC_R_B                 Right encoder C2

  PB8                     IMU_SCL                 GY-LSM6DS3 SCL

  PB9                     IMU_SDA                 GY-LSM6DS3 SDA

  PA2                     ADC_KP                  Kp potentiometer wiper

  PA3                     ADC_KI                  Ki potentiometer wiper

  PA4                     ADC_KD                  Kd potentiometer wiper

  PA9                     STM_TX                  UART TX to ESP32-C3 RX

  PA10                    STM_RX                  UART RX from ESP32-C3
                                                  TX

  PB12                    DRV_nSLEEP              Driver sleep/enable, if
                                                  confirmed on the HW-627

  PB13                    DRV_nFAULT              Driver fault input, if
                                                  exposed and
                                                  electrically compatible
  -----------------------------------------------------------------------

Other planned connections:

-   IMU: 3.3 V, GND, SCL and SDA, subject to breakout specifications.
-   Three linear 10 kΩ potentiometers: outer terminals to 3.3 V and GND;
    wipers to PA2, PA3 and PA4.
-   UART: cross TX to RX and connect grounds.
-   Keep STM32 GPIO and ADC signals within their permitted voltage
    limits.

This pin mapping is a project proposal and still needs to be checked
against the exact Black Pill board revision and selected Arduino core
pin definitions.

### 2.5 ESP32-C3 UART

The ESP32-C3 development-board variant has not yet been confirmed.

GPIO4 (ESP TX) and GPIO5 (ESP RX) were discussed as candidate UART pins,
not as a final assignment. Confirm the actual board pinout and avoid
pins with boot-strapping or board-specific restrictions before
finalizing the wiring.

UART wiring:

-   STM32 PA9 TX → ESP32-C3 RX.
-   ESP32-C3 TX → STM32 PA10 RX.
-   GND → GND.

Use 3.3 V UART logic. Do not apply 5 V to UART GPIO pins.

------------------------------------------------------------------------

## 3. Firmware architecture

### 3.1 Controller responsibilities

**STM32F411CEU6** - Owns the real-time balancing control loop. - Reads
the IMU. - Reads both wheel encoders. - Estimates the robot's
inclination angle. - Runs the PID controller. - Controls the two motors
through the HW-627. - Enforces safety conditions and motor shutdown. -
Exchanges commands and telemetry with the ESP32-C3 over UART.

**ESP32-C3** - Manages Wi-Fi. - Hosts the web dashboard. - Provides the
user interface for monitoring and parameter adjustment. - Exchanges
commands and telemetry with the STM32 over UART. - Does not own the
real-time balancing loop.

The STM32 remains responsible for balancing even when the ESP32 or Wi-Fi
connection is unavailable.

### 3.2 Development environment

  Controller      IDE           Framework
  --------------- ------------- -------------------------
  STM32F411CEU6   Arduino IDE   STM32duino Arduino core
  ESP32-C3        Arduino IDE   Arduino-ESP32 core

The projects are separate Arduino IDE sketches. Each sketch has its own
`.ino` file and can be compiled and uploaded independently.

### 3.3 File organization preference

The user prefers a simple structure:

-   Do not create too many header files.
-   Use `.ino` and `.h` files for now.
-   Do not introduce `.cpp` files unless project complexity later makes
    them useful.
-   Keep each module's responsibility clear.
-   Avoid unnecessary abstractions and excessive file splitting.

A header-only organization is acceptable for this small initial project.
If non-inline function definitions in headers are included by multiple
translation units, care is required to avoid multiple-definition/linker
errors. Keep implementation definitions in one place per sketch or use
appropriate `inline` definitions where needed.

------------------------------------------------------------------------

## 4. Current agreed folder structure

``` text
BalancingRobot/
│
├── README.md
│
├── docs/
│   ├── hardware_pinout.md
│   ├── system_architecture.md
│   └── uart_protocol.md
│
├── STM32_Balancing/
│   ├── STM32_Balancing.ino
│   ├── config.h
│   ├── MotorControl.h
│   ├── Sensors.h
│   ├── BalanceControl.h
│   └── Communication.h
│
└── ESP32C3_Communication/
    ├── ESP32C3_Communication.ino
    ├── config.h
    ├── WiFiWeb.h
    ├── Communication.h
    └── data/
        ├── index.html
        ├── style.css
        └── script.js
```

### 4.1 STM32 file responsibilities

  -----------------------------------------------------------------------
  File                                Responsibility
  ----------------------------------- -----------------------------------
  `STM32_Balancing.ino`               Arduino `setup()` and `loop()`
                                      entry point

  `config.h`                          STM32 pin mapping and robot
                                      configuration

  `MotorControl.h`                    HW-627 control, motor direction and
                                      PWM

  `Sensors.h`                         IMU and both encoder interfaces

  `BalanceControl.h`                  Angle estimation, PID and
                                      balance-control coordination

  `Communication.h`                   UART communication with ESP32-C3
  -----------------------------------------------------------------------

### 4.2 ESP32-C3 file responsibilities

  -----------------------------------------------------------------------
  File                                Responsibility
  ----------------------------------- -----------------------------------
  `ESP32C3_Communication.ino`         Arduino `setup()` and `loop()`
                                      entry point

  `config.h`                          ESP32-C3 GPIO, Wi-Fi and server
                                      configuration

  `WiFiWeb.h`                         Wi-Fi, mDNS and asynchronous web
                                      server

  `Communication.h`                   UART protocol, commands and
                                      telemetry

  `data/index.html`                   Dashboard structure

  `data/style.css`                    Dashboard styling

  `data/script.js`                    Dashboard interactions and live
                                      updates
  -----------------------------------------------------------------------

------------------------------------------------------------------------

## 5. ESP32-C3 web-server libraries

The planned web-server includes follow the user's previous ESP32
project.

Initial include list:

``` cpp
#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ESPAsyncWebServer.h>

#include "config.h"
#include "WiFiWeb.h"
#include "Communication.h"
```

Library decisions:

  Header                  Purpose
  ----------------------- --------------------------
  `Arduino.h`             Arduino core
  `WiFi.h`                Wi-Fi connectivity
  `ESPmDNS.h`             Local hostname discovery
  `ESPAsyncWebServer.h`   Asynchronous HTTP server

The user does not want an explicit `#include <AsyncTCP.h>` in the main
sketch, based on their previous working project. The asynchronous
networking dependency may still be required by the installed
ESPAsyncWebServer library package for the selected ESP32-C3 core. Keep
the sketch includes minimal and verify library compatibility during
compilation.

Other headers from the user's previous project, such as
`ModbusMaster.h`, `FFat.h`, `ArduinoJson.h`, `esp_wifi.h`,
`Adafruit_NeoPixel.h` and `TinyGPS++.h`, are not automatically part of
this robot's requirements. Add them only if a specific feature needs
them.

------------------------------------------------------------------------

## 6. Planned development sequence

The intended implementation order is:

1.  **Motor-driver test:** verify STM32 GPIO, PWM, motor direction and
    HW-627 operation with wheels safely raised.
2.  **Encoder test:** verify C1/C2 signals and calculate left/right
    wheel RPM.
3.  **IMU test:** read accelerometer and gyroscope data from the
    GY-LSM6DS3.
4.  **Angle estimation:** implement and validate a complementary filter.
5.  **PID controller:** implement the balancing control calculations.
6.  **Safety logic:** add angle limits, sensor validity checks, driver
    fault handling and motor shutdown.
7.  **UART communication:** exchange commands and telemetry between
    STM32 and ESP32-C3.
8.  **Web dashboard:** display angle, RPM, PID values, operating mode
    and connection/fault status.

Motor outputs should remain disabled during initial setup and sensor
validation. Do not enable balancing until motor direction, encoder
readings, IMU orientation, safety behavior and power ratings have been
verified.

------------------------------------------------------------------------

## 7. Decisions still requiring confirmation

  -----------------------------------------------------------------------
  Item                                Current status
  ----------------------------------- -----------------------------------
  Exact ESP32-C3 development-board    Not confirmed
  model                               

  ESP32-C3 UART GPIO assignment       GPIO4/GPIO5 are candidates only

  Exact HW-627 sleep/enable and fault Must verify board silkscreen,
  pin behavior                        jumper and electrical behavior

  N20 encoder supply voltage and      Must verify motor variant/datasheet
  output levels                       

  N20 motor stall current             Not yet established

  Buck converter current ratings      Must be selected/verified

  Exact Black Pill board revision and Must verify
  pin mapping                         

  IMU breakout voltage, regulator and Must verify
  I²C pull-ups                        
  -----------------------------------------------------------------------

------------------------------------------------------------------------

## 8. Current project baseline

The current baseline is:

-   Two separate Arduino IDE projects.
-   STM32 Arduino core for STM32F411CEU6.
-   Arduino-ESP32 for ESP32-C3.
-   STM32 handles balancing and motor control.
-   ESP32-C3 handles Wi-Fi, asynchronous web server and dashboard.
-   ESPAsyncWebServer and ESPmDNS are the planned web-server libraries.
-   Keep the folder structure small.
-   Prefer `.ino` and `.h` files for now; no separate `.cpp` files at
    this stage.
-   Use the existing proposed STM32 pin mapping, subject to hardware
    verification.
-   Use a 6 V motor supply and a separate 5 V logic supply from the
    protected 2S1P battery distribution.
-   No firmware implementation has been requested as part of this
    structure-only planning decision.

**This document records the design discussion and current decisions.
Hardware-dependent details remain provisional until the exact modules
and board variants are verified.**
