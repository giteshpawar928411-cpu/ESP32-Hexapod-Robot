ESP32 HEXAPOD ROBOT

18-Servo Bluetooth Controlled Walking Robot

Project Overview

This project is an ESP32-based six-legged walking robot developed using 18 MG90S servo motors and two PCA9685 servo driver modules.

Hardware Components

- ESP32 Development Board
- 18 × MG90S Servo Motors
- 2 × PCA9685 Servo Drivers
- 18650 Lithium-ion Batteries
- DC-DC Buck Converters

Pin Configuration

Connection| ESP32
SDA| GPIO 21
SCL| GPIO 22
PCA9685 1| 0x40
PCA9685 2| 0x41

Features

- Forward and backward movement
- Left and right movement
- Rotation control
- Bluetooth wireless communication
- Adjustable movement speed
- Tripod gait mechanism

Bluetooth Commands

Command| Action
0| Home / Stop
1| Forward
2| Backward
3| Right
4| Left
5| Rotate Left
6| Rotate Right
S15–S100| Speed Control

Bluetooth Name: "ESP32_HEXAPOD"

Software & Libraries

- Arduino IDE
- Adafruit PWM Servo Driver Library
- ESP32 BluetoothSerial
- Wire Library

Project Status

completed

Developer

Gitesh Pawar

Electronics and Telecommunication Engineering Student
R. C. Patel Institute of Technology, Shirpur
