# Vehicle_Safety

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

System overview
Main components
  Component                           Role
  STM32 firmware (STM32side.c)      Reads the rain and ultrasonic
distance sensors, communicates over
CAN through an MCP2515, receives
throttle commands, and generates
PWM output

  Raspberry Pi integration (GLC.py) Bridges the DualSense controller,
CAN bus, local audio/haptic
feedback, and ThingsBoard MQTT

  Driver dashboard (GLD.py)         Displays throttle, rain, front
distance, proximity status, CAN
connection status, and cloud crash
alerts
ThingsBoard                         Receives vehicle telemetry and
sends the shared
cloud_crash_alert attribute to
the Raspberry Pi
High-level data flow
                 ┌──────────────────────────┐
                 │       STM32 board        │
                 │                          │
                 │ Rain sensor              │
                 │ HC-SR04 distance sensor  │
                 │ MCP2515 CAN controller   │
                 └────────────┬─────────────┘
                              │ CAN
                              ▼
┌────────────────────────────────────────────────────────────┐
│                       Raspberry Pi                         │
│                                                            │
│  DualSense ── throttle command ──► CAN ──► STM32           │
│                                                            │
│  CAN telemetry ──► rain / distance processing              │
│        │                         │                         │
│        │                         ├──► local audio + haptic │
│        │                         │                         │
│        ├──► PySide6 dashboard    └──► ThingsBoard MQTT     │
│        │                              ▲                    │
│        └──────────────────────────────┘                    │
│                                                            │
│  ThingsBoard crash attribute ──► UDP ──► dashboard        │
└────────────────────────────────────────────────────────────┘
The dashboard reads CAN telemetry independently and receives cloud crash
alerts over UDP. The Raspberry Pi integration process is responsible for
forwarding the cloud alert to the dashboard.
