# ASA-Lab

### Smart Thermal–Optical System for Pharmaceutical Stability Assessment

Biomedical Engineering Graduation Project  
University of Tripoli | Department of Biomedical Engineering | 2026

## Project Overview

ASA-Lab is a low-cost embedded experimental platform designed
to investigate the effects of temperature and humidity on
pharmaceutical stability, using aspirin as a model compound.

The system integrates intelligent environmental control,
colorimetric measurements, wireless communication, and
computational data analysis within a single experimental platform.

## Key Features

- Enhanced PID-based temperature control
- Adaptive relative humidity regulation
- Controlled environmental exposure
- TCS34725-based colorimetric analysis
- Real-time wireless monitoring
- Mobile and desktop control interfaces
- Experimental timing and sampling reminders
- Automated data acquisition and export
- MATLAB-based experimental analysis
- Sensor fault detection and protective shutdown

## Hardware Components

| Component | Function |
|---|---|
| Arduino Uno | Environmental control |
| ESP32 | Wireless communication and optical sensing |
| DS18B20 | Temperature measurement |
| DHT22 | Relative humidity measurement |
| BTS7960 | Heater power regulation |
| PTC Heater | Controlled heat generation |
| Humidifier | Humidity regulation |
| TCS34725 | Colorimetric measurements |
| GC9A01 | Local graphical display |

## Experimental Performance

| Performance Indicator | Result |
|---|---:|
| Designed temperature range | 25–45 °C |
| Temperature tolerance criterion | ±0.5 °C |
| Best recorded temperature RMSE | 0.0205 °C |
| Maximum overshoot reduction at 45 °C | 87.9% |
| Calibration range | 0–100 mg/L |
| Calibration R² | 0.9901 |

The results demonstrate promising thermal regulation and
colorimetric calibration performance under the investigated
experimental conditions.

## Software Architecture

- Arduino IDE – Embedded firmware development
- C/C++ – Control algorithms
- Python – Desktop application and data acquisition
- HTML, CSS, and JavaScript – Wireless dashboard
- MATLAB – Experimental data analysis

## Repository Structure

    ASA-Lab/
    ├── Arduino_ASA_Lab/
    ├── ESP32_ASA_Lab/
    ├── Tests/
    ├── ASA_Lab_Analyzer_WiFi.py
    ├── ASA_Lab_Storage_Preview.html
    ├── README_AR.txt
    └── README_AR_WiFi.txt

## Research Objectives

- Evaluate temperature and humidity control performance.
- Investigate aspirin degradation under environmental exposure.
- Develop a low-cost optical measurement approach.
- Explore preliminary screening of storage-related degradation.

## Project Status

Hardware and software implementation completed.
Experimental pharmaceutical assessment and analytical
verification are ongoing.

## Disclaimer

ASA-Lab is an academic research prototype.
It is not a validated pharmaceutical quality-control instrument
and must not be used to determine medication safety or expiry.

## Acknowledgments

Department of Biomedical Engineering,
University of Tripoli, Libya.
