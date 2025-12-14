# Autonomous Driving in Dynamic Conditions (CARLA + Docker)

This project implements a modular autonomous driving stack in **CARLA Simulator** with a focus on **dynamic driving conditions**, such as:

- Pedestrians violating traffic rules (jaywalking)
- Low-friction surfaces (e.g., black ice)
- Adverse weather (rain, fog, low visibility)
- Adaptive cruise control, autonomous emergency braking, and lane keeping

The setup is designed specifically for **Apple Silicon Macs (M1/M2/M3)** using:

- **CARLA 0.9.15 (Windows build via Winery)**
- **Linux Python client via Docker (amd64)**

---

## System Architecture

- **CARLA Server**:  
  Runs as a Windows binary via **Winery (Wine)** on macOS

- **Python Client**:  
  Runs inside a **Linux Docker container** using the CARLA Linux Python API

This separation avoids native macOS limitations and provides a stable, research-grade environment.

---

## Steps to Run the Program

### 1. Install Winery

Install Winery (Sikarugir App) from:

https://github.com/Sikarugir-App

This is used to run the **Windows CARLA simulator** on macOS.

---

### 2. Install a Compatible CARLA Version

Download and install:

- **CARLA 0.9.15**
- Compatible with **Apple Silicon Macs**

> Newer versions are significantly heavier and less stable under Wine on Apple Silicon.

---

### 3. Follow the Apple Silicon CARLA Setup Guide

Follow the instructions in the provided PDF exactly:

**[CARLA instructions PDF](https://github.com/user-attachments/files/21182231/CARLA.Server.on.Apple.Silicon.Mac.pdf)**

Make sure that when configuring the CARLA executable path, you include the port:

```text
-carla-port=2000
```

### 4. Dockerfile instructions

- Install compatible docker version
- Run this in your workspace directory where you have cloned this repository to build the image

```bash
docker build --platform=linux/amd64 --no-cache -t carla-python .
```

- To run the interactive console for our container

```bash
docker run -it \
  --platform=linux/amd64 \
  --net=host \
  -v "[enter your folder path here]:/workspace" \
  carla-python
```

- Once the console is active, follow these commands to test out and run the code (Enter these lines one by one)

```text
ls  // to check if the files are present
python3.7 // to enter the python interactive console
import carla
print(carla)

// then finally to run the test files
exit() // to exit python interactive console
python 3.7 [file_name].py
```
