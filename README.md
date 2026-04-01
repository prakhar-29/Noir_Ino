# 🤖 Noir_Ino – Arduino Control Codes  

This repository contains Arduino (ESP32) codes used for controlling different subsystems of the rover.  

---

## 📁 Files  

- `6wheel.ino` → Drive control for 6-wheel rover  
- `bevel_arm.ino` → Robotic arm control  
- `bno085microros.ino` → IMU (BNO085) integration with micro-ROS  
- `hogger.ino` → Hogger control in Abex Mission  
- `Abex_sensors.ino` → Abex module code to gather sensor data during Abex Mission 
---

## ⚙️ Hardware Used  

- ESP32 Microcontroller  
- BNO085 IMU    

---

## 🔗 ROS 2 Integration  

This project uses **micro-ROS for communication with ROS 2 (Humble)**.  

⚠️ **Important:**  
Use **only the micro_ros_arduino library built for ROS 2 Humble** to ensure compatibility.  

---

## 📦 micro-ROS Setup  

Install the official micro-ROS Arduino library:  
https://github.com/micro-ROS/micro_ros_arduino  

Make sure you are using the **Humble-compatible version**.  

---

## 🚀 Usage  

1. Open the `.ino` file in Arduino IDE  
2. Select **ESP32 board**  
3. Connect your microcontroller  
4. Upload the code  

---

## 👨‍💻 Author  

- [Jival Dhingra](https://github.com/jivalz)  

---

## 🤝 Team  

Team Drishti – IRC 2026  
