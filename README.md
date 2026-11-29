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

Vehicle A detects rain --> Gas Pedal/Throttle will increase its stiffness to prevent driver speeding up (represented by DualSense controller) --> send rain alert to Cloud platform (Thingsboard) via MQTT --> Vehicle B receives the rain alert at its local dashboard

Vehicle B detects IMU shake --> wait for several seconds --> speaker will ask driver "Are you OK?" --> if no response from the driver --> send alert to Cloud platform (Thingsboard) via MQTT --> Vehicle A receives the rain alert at its local dashboard

## System overview

Main components (Vehicle A)
  | Component | Role |
  |---|---|
  | STM32 firmware (STM32side.c) | Reads the rain and ultrasonic distance sensors, communicates over CAN through an MCP2515, receives throttle commands, and generates PWM output for variable speed control |
  | Raspberry Pi integration (GLC.py) | Bridges the DualSense controller, CAN bus, local audio/haptic feedback, and ThingsBoard MQTT |
  | Driver dashboard (GLD.py) | Displays throttle, rain, front distance, proximity status, CAN connection status, and cloud crash alerts |
  | ThingsBoard | Receives vehicle telemetry and sends the shared cloud_crash_alert attribute to the Raspberry Pi High-level data flow |
              
The dashboard reads CAN telemetry independently and receives cloud crash alerts over UDP. The Raspberry Pi integration process is responsible for forwarding the cloud alert to the dashboard.

