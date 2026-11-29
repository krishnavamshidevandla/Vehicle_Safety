# Connected Vehicle Safety

This is a connected-vehicle demonstrator developed for the
GlobalLogic project. It combines sensor acquisition on an STM32
microcontroller, CAN communication with a Raspberry Pi, a local PySide6
driver dashboard, and cloud connectivity through ThingsBoard MQTT.

The prototype demonstrates how vehicle telemetry and road-condition
information can be collected, presented locally, and shared with a cloud
platform. It also supports receiving a cloud crash alert and forwarding
it to the local dashboard.
Prototype notice: This is a demonstrator, not a production
automotive safety system. Its distance thresholds and risk labels are
prototype rules and have not been validated for real-world vehicle
safety.

<img width="2193" height="734" alt="image" src="https://github.com/user-attachments/assets/ee2b213b-3fe6-44d6-b044-54b54d0796a6" />

## High Level System Flow

Vehicle A detects rain --> Gas Pedal/Throttle will increase its stiffness to prevent driver speeding up (represented by DualSense controller) + Warning message audio playback --> send rain alert to Cloud platform (Thingsboard) via MQTT --> Vehicle B receives the rain alert at its local dashboard

Vehicle B detects IMU shake --> wait for several seconds --> speaker will ask driver "Are you OK?" --> if no response from the driver --> send alert to Cloud platform (Thingsboard) via MQTT and the servo motor is activated to demonstrate opening of windows/doors --> Vehicle A receives the crash alert at its local dashboard

## System overview

Main components (Vehicle A)
  | Component | Role |
  |---|---|
  | STM32 firmware (VehicleA.c) | Reads the rain and ultrasonic distance sensors, communicates over CAN through an MCP2515, receives throttle commands, and generates PWM output for variable speed control |
  | Raspberry Pi integration (GLC.py) | Bridges the DualSense controller, CAN bus, local audio/haptic feedback, and ThingsBoard MQTT |
  | Driver dashboard (GLD.py) | Displays throttle, rain, front distance, proximity status, CAN connection status, and cloud crash alerts |
  | ThingsBoard | Receives vehicle telemetry and sends the shared cloud_crash_alert attribute to the Raspberry Pi High-level data flow |
              
The dashboard reads CAN telemetry independently and receives cloud crash alerts over UDP. The Raspberry Pi integration process is responsible for forwarding the cloud alert to the dashboard.

### **Main components (Vehicle B)**

| Component                            | Role                                                                                                                                                                                                       |
| ------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| STM32 firmware (VehicleB.c)          | Reads IMU data from the LSM9DS1, detects potential crashes, manages the driver-response timeout, controls audio playback, activates the servo motor after crash confirmation, and handles radar activation |
| LSM9DS1 IMU                          | Measures vehicle acceleration and angular velocity to detect abnormal movement or shaking                                                                                                                                                                                                 |
| HW-104 audio amplifier module        | Amplifies the DAC audio output signal to drive the external speaker                                                                                                                                        |
| SG90 servo motor                     | Provides a physical response when a crash is confirmed                                                                                                                                                                                                                                                                                                                                                    |
| Driver dashboard (PySide6)           | Displays live sensor telemetry, potential-crash notifications, driver-response status, and cloud crash alerts                                                                                              |
| ThingsBoard                          | Receives confirmed crash notifications from Vehicle B through MQTT, sends the shared `cloud_crash_alert` attribute to Vehicle A, and provides shared-attribute updates that trigger radar activation       |

The dashboard receives live sensor telemetry and potential-crash notifications directly from the STM32 over UDP. When a potential crash is detected, the STM32 uses DAC + DMA to play the stored audio warning prompt through the HW-104 amplifier and speaker, asking the driver if they are okay. If the driver acknowledges using the physical button (SWT1) within the response window, the warning is cancelled. Otherwise, the event is treated as a confirmed crash, published to ThingsBoard through MQTT, and the SG90 servo motor is activated. When Vehicle B receives the relevant shared-attribute update from ThingsBoard, it activates the TinyRad radar to measure distance.
## **Hardware and interfaces**

The source code and prototype hardware establish the following hardware interfaces and components:

- **STM32 microcontroller (STM32F407G-DISC1)** with GPIO, timers, SPI, I2C, DAC, DMA, Ethernet, and I2S-related peripherals.
- **LSM9DS1 IMU sensor** connected over I2C for acceleration and gyroscope measurements used in crash detection.
- **HC-SR04 ultrasonic distance sensor** for measuring the distance to objects in front of the vehicle.
- **Digital rain sensor** for detecting rain conditions.
- **MCP2515 CAN controller** connected to the STM32 over SPI.
- **CAN interface on the Raspberry Pi**, exposed in Linux as `can0`.
- **USB-connected Sony DualSense controller** with built-in speaker, used for throttle input and haptic feedback.
- **HW-104 audio amplifier module** connected to the STM32 DAC output for amplifying the crash-warning audio signal.
- **External speaker** connected to the HW-104 amplifier for audible driver warnings.
- **STM32 DAC + DMA** for playing stored audio samples from internal memory.
- **SG90 servo motor** controlled through a GPIO-based PWM-style signal to demonstrate the vehicle response after crash confirmation.
- **TinyRad radar sensor** for radar-based distance measurement, activated through the cloud shared-attribute workflow.
- **Driver acknowledgement button (SWT1)** connected to the STM32 GPIO to allow the driver to cancel the crash warning.
- **Ethernet interface** on the STM32 for network connectivity and communication with ThingsBoard.
- **Local PySide6 driver dashboard** receiving vehicle telemetry and crash events over UDP.
- **ThingsBoard Cloud** for MQTT telemetry, confirmed crash notifications, and shared-attribute communication.
- **Motor or motor-driver input** driven by PWM from STM32 TIM3 channel 2 on PC7 (Vehicle A).

*Note: The Raspberry Pi, DualSense controller, MCP2515, and rain sensor belong to Vehicle A. The LSM9DS1, DAC + DMA audio path, HW-104 amplifier, SG90 servo, SWT1 button, and TinyRad belong to Vehicle B.*

<img width="2317" height="1236" alt="image" src="https://github.com/user-attachments/assets/07996886-5ebb-4c92-b4b8-6d9fecfe2e20" />
<img width="2320" height="1284" alt="image" src="https://github.com/user-attachments/assets/ac9d25b6-5820-4a99-9119-f94f1bd5a0e7" />


https://github.com/user-attachments/assets/5cdf6c11-e7ea-4a32-968d-4cc4a0cc6789

## Cloud dashboard
<img width="2487" height="1432" alt="image" src="https://github.com/user-attachments/assets/952be53a-b602-4f42-949d-b174ca9542e6" />
<img width="2815" height="1438" alt="image" src="https://github.com/user-attachments/assets/b71fc453-057e-4cd5-85e9-37a31ef1fc3e" />

## Local Dashboard Vehicle B
<img width="1920" height="1140" alt="Vehicle_B1" src="https://github.com/user-attachments/assets/9a87966b-55fe-47d9-8435-b0a53d76676b" />
<img width="1920" height="1140" alt="image" src="https://github.com/user-attachments/assets/dedb9d66-b675-4e93-99bb-855dfc2498c1" />




