# Smart Elevator Control System

This repository contains the firmware and hardware logic for an intelligent elevator system. The project focuses on advanced sensor integration, optimized I/O management, and proportional environmental control using Arduino.

You can test the system directly in your browser without any hardware setup:
**[Run on Wokwi Simulation](https://wokwi.com/projects/463117341624855553)**

## 📸 System Schematic

![System Diagram](./simulation_preview.png)
*Figure 1: Full circuit implementation in Wokwi.*

## 📌 Key Features

*   **Optimized I/O Management:** Uses **74HC165** (Parallel-to-Serial) for floor calls and **74HC595** (Serial-to-Parallel) for cabin lighting, reducing the required digital pins.
*   **Proportional (P) Climate Control:** A stepper motor (A4988 driver) acts as a proportional valve, adjusting cabin temperature based on the error magnitude relative to the setpoint (24°C).
*   **Intelligent Lighting:** LDR-based illumination that adjusts an 8-LED array with built-in **hysteresis** to prevent flickering.
*   **Occupancy Awareness:** HC-SR04 ultrasonic sensor manages a **power-saving mode**, disabling lights when the cabin is empty.
*   **Dual-Display HMI:** Two I2C LCDs (0x27 and 0x26) separating travel information from real-time environmental data.
*   **Safety First:** Real-time monitoring of critical temperature and humidity levels with emergency protocols (strobe lights and motor lockout).

## 🛠️ Hardware Components

*   **Microcontroller:** Arduino Uno
*   **Sensors:** DHT22 (Temp/Hum), HC-SR04 (Ultrasonic), LDR (Light)
*   **Actuadores:** Servo Motor (Cabin movement), Stepper Motor + A4988 (Climate), 8-LED Array
*   **ICs:** 74HC165 (Input Shift Register), 74HC595 (Output Shift Register)
*   **Displays:** 2x LiquidCrystal I2C (16x2 and 20x4)

## 🚀 How to Run

1.  Clone this repository.
2.  Open the `.ino` file in the Arduino IDE or import it into [Wokwi](https://wokwi.com).
3.  Install required libraries: `DHT sensor library`, `LiquidCrystal I2C`, and `Servo`.
4.  Compile and upload to your board.

## 📝 Project Context
This project was developed to demonstrate the integration of digital electronics and control theory, moving away from simple "ON/OFF" logic towards a more efficient Proportional control system.

## 📄 Author
This project was developed for academic and prototyping purposes by Javier Serrano Jodral.
