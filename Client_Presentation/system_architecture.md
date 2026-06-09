# TableBot V4 System Architecture

This document provides a comprehensive overview of the TableBot V4's system architecture, suitable for client presentations. It maps out the networking topology, hardware component layout, and the underlying software control loop.

## 1. High-Level Network Topology

The robot operates as a completely self-contained local network. The Main ESP32 creates a WiFi Hotspot (Access Point) that acts as the router for both the user's control device (Smartphone/Laptop) and the Visual Node (ESP32-CAM).

```mermaid
graph TD
    User[📱 Client Device<br/>Smartphone / Laptop]
    
    subgraph TableBot Internal Network
        MainAP[🧠 Main ESP32<br/>WiFi Access Point<br/>192.168.4.1]
        VisualNode[📷 Visual Node<br/>ESP32-CAM<br/>192.168.4.2]
    end

    User -->|Connects to WiFi SSID: TableBot| MainAP
    VisualNode -->|Connects to WiFi SSID: TableBot| MainAP
    
    User <-->|HTTP GET/POST /cmd<br/>Control & Telemetry| MainAP
    VisualNode -->|HTTP MJPEG Stream<br/>Port 81| User
    
    classDef client fill:#3b82f6,stroke:#1e40af,stroke-width:2px,color:#fff;
    classDef main fill:#10b981,stroke:#047857,stroke-width:2px,color:#fff;
    classDef cam fill:#f59e0b,stroke:#b45309,stroke-width:2px,color:#fff;
    
    class User client;
    class MainAP main;
    class VisualNode cam;
```

---

## 2. Hardware Architecture Layout

The physical hardware architecture is split into navigation (sensors), logic/processing (ESP32), and actuation (L298N/Motors).

```mermaid
graph TD
    %% Power
    Battery[(🔋 7.4V Li-Ion Battery)]
    Boost[⚡ XL6009<br/>Buck/Boost Converter<br/>Output: 5V]
    
    %% Brain
    ESP32[🧠 Main ESP32 Controller]
    
    %% Actuation
    L298N[🔌 L298N Motor Driver]
    MotorL((⚙️ Left Motor<br/>GM25-370CA))
    MotorR((⚙️ Right Motor<br/>GM25-370CA))
    
    %% Sensors
    IMU[🧭 MPU6050<br/>Gyro/Accelerometer]
    EncL[🔄 Left Hall Encoder]
    EncR[🔄 Right Hall Encoder]
    Ultra[🔊 HC-SR04<br/>Ultrasonic Sensor]
    IRFront[🚨 Front IR Sensors<br/>L / R]
    IRRear[🚨 Rear IR Sensors<br/>L / R]

    %% Wiring connections
    Battery -->|Raw 7.4V| L298N
    Battery -->|Raw 7.4V| Boost
    Boost -->|Regulated 5V| ESP32
    
    ESP32 -->|PWM/Logic IN1-IN4| L298N
    L298N -->|High Current OUT1/OUT2| MotorL
    L298N -->|High Current OUT3/OUT4| MotorR
    
    IMU -->|I2C SDA/SCL| ESP32
    EncL -->|Interrupt Pins| ESP32
    EncR -->|Interrupt Pins| ESP32
    Ultra -->|Echo/Trig| ESP32
    IRFront -->|Digital Signals| ESP32
    IRRear -->|Digital Signals| ESP32
    
    classDef power fill:#ef4444,stroke:#991b1b,stroke-width:2px,color:#white;
    classDef brain fill:#10b981,stroke:#047857,stroke-width:2px,color:#fff;
    classDef action fill:#6366f1,stroke:#4338ca,stroke-width:2px,color:#fff;
    classDef sensor fill:#8b5cf6,stroke:#5b21b6,stroke-width:2px,color:#fff;
    
    class Battery,Boost power;
    class ESP32 brain;
    class L298N,MotorL,MotorR action;
    class IMU,EncL,EncR,Ultra,IRFront,IRRear sensor;
```

---

## 3. Software Control Loop (Autonomous System)

The autonomous system employs an Outer Sensor Loop for navigation and safety, and an Inner Dual-PID Loop for physical motor stability (straight-line driving).

```mermaid
flowchart TD
    subgraph WebServer [🌐 ESP32 Async Web Server]
        CmdInput(HTTP Command Inbox)
        TelemOutput(JSON Telemetry Outbox)
    end

    subgraph ReactiveCleaner [🤖 Autonomous Logic Engine / State Machine]
        State[Current State:<br/>FWD, REVERSE, TURN]
        ObstacleCheck{Ultrasonic<br/>Distance < 15cm?}
        EdgeCheck{Front/Rear IR<br/>Detects Cliff?}
        
        State --> ObstacleCheck
        State --> EdgeCheck
        
        ObstacleCheck -- Yes --> TriggerTurn[Trigger Evasion Maneuver]
        EdgeCheck -- Yes --> TriggerTurn
        
        TriggerTurn --> |Emergency Brake!| MotorLib
    end

    subgraph DualPID [⚙️ MotorControl.cpp: Dual-PID Controller]
        InputReq(Requested Speed & Direction)
        
        InputReq --> InnerPID
        InputReq --> OuterPID
        
        InnerPID{Inner Envelope:<br/>Motor Synchronizer}
        Enc[Left vs Right Encoder Ticks] --> InnerPID
        InnerPID --> |Adjusts PWM Base| OuterPID
        
        OuterPID{Outer Envelope:<br/>Heading Locker}
        Gyro[MPU6050 Yaw Angle] --> OuterPID
        
        OuterPID --> |Final Motor PWM Output| L298N(L298N Hardware)
    end

    CmdInput --> |Manual / Auto Mode| ReactiveCleaner
    ReactiveCleaner --> |Target Velocities| DualPID
    DualPID --> |Raw Telemetry| TelemOutput
    ReactiveCleaner --> |Current Status| TelemOutput
```

### Key Technical Aspects to Emphasize to the Client:
1.  **Dual-Node Wireless System:** The camera computation is completely decoupled from the motor processing. The robot will not experience lag or crashes when the camera processes heavy image data, ensuring safety features always trigger instantly.
2.  **Safety First `Motor.brake()`:** Rather than sliding to a stop, the L298N actively shorts the motor phases to instantly freeze the robot upon detecting a table edge.
3.  **Active Gyroscopic Compensation (Dual-PID):** Unlike cheap toys, the TableBot actively monitors the rotational discrepancy between its wheels using Hall encoders, and pairs that data with an MPU6050 6-axis gyroscope to guarantee mathematical straight lines.
