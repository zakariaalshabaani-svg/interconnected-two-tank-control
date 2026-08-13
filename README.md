# Interconnected Two-Tank Liquid Level Control Using Full-State Feedback and Fuzzy Logic

## 📌 Project Overview

This project presents the design, implementation, and experimental evaluation of advanced control strategies for a coupled two-tank liquid level system.

The main objective is to regulate the water level in the second tank at a desired reference value using two different control approaches:

* Full State Feedback Controller with Integral Action (FSF-I)
* Incremental Fuzzy Logic Controller (FLC)

The project combines experimental system identification, discrete state-space modeling, modern control design, intelligent control, and real-time implementation using Arduino and MATLAB.

The controllers were implemented and evaluated experimentally on a physical two-tank system under comparable operating conditions.

---

## 🎯 Project Objectives

The main objectives of this project are:

* Design and construct a practical coupled two-tank experimental system.
* Develop a calibration procedure for the pressure sensors.
* Determine a stable operating point for the real system.
* Obtain a discrete state-space model using experimental system identification.
* Verify the controllability of the identified system.
* Design a Full State Feedback Controller with Integral Action.
* Design an Incremental Fuzzy Logic Controller.
* Implement both controllers on an Arduino Uno platform.
* Evaluate controller performance using quantitative performance indicators.
* Compare the performance of the modern and intelligent control approaches.

---

## ⚙️ Experimental System

The experimental platform consists of two interconnected water tanks.

A DC water pump supplies water to the first tank, while water flows between the tanks through an interconnecting pipe. The water levels are measured using hydrostatic pressure sensors.

The second tank level is selected as the controlled output, while the water levels of both tanks are used as system state variables.

### Main Hardware Components

* Two interconnected tanks
* 12 V DC water pump
* Two 0–40 kPa pressure sensors
* TM7711 signal-conditioning / ADC modules
* Arduino Uno
* MOSFET pump driver circuit
* Flyback protection diode
* 12 V power supply
* USB Serial communication with MATLAB

The experimental system uses discrete-time control and MATLAB R2018a for data processing and controller development.

---

## 🧠 Control Architecture

### 1. System Identification

Instead of relying exclusively on a theoretical mathematical model, experimental data were collected from the real system around a stable operating point.

A discrete state-space model was then identified directly from the measured experimental data.

The identified model was used as the basis for the modern controller design.

---

### 2. Full State Feedback with Integral Action

The FSF-I controller uses the system state variables together with an integral action to improve reference tracking and reduce steady-state error.

The controller design process includes:

* State-space modeling
* Controllability analysis
* Augmented system construction
* Pole placement
* Feedback gain calculation
* Integral gain design
* Experimental implementation

This controller achieved the best quantitative performance among the two implemented controllers under the operating conditions considered in this project.

---

### 3. Incremental Fuzzy Logic Controller

The second control strategy is an Incremental Fuzzy Logic Controller.

The controller uses two input variables:

* Tracking error
* Change in tracking error

and produces an incremental change in the PWM signal.

The control signal is updated according to:

```text
PWM(k) = PWM(k-1) + ΔPWM
```

This incremental structure was selected to produce smoother control action and reduce sudden changes in pump speed.

The fuzzy controller was implemented using a Mamdani inference approach and was optimized for practical execution on the Arduino Uno.

---

## 📊 Controller Comparison

The controllers were experimentally evaluated under the same operating conditions and reference point.

| Performance Indicator | FSF-I | Fuzzy Logic | Best  |
| --------------------- | ----: | ----------: | ----- |
| RMSE (cm)             | 0.046 |       0.063 | FSF-I |
| MAE (cm)              | 0.039 |       0.055 | FSF-I |
| SSE                   | 0.014 |       0.028 | FSF-I |
| Overshoot (%)         |   ≈ 0 |        0.91 | FSF-I |
| Mean PWM              | 109.5 |       111.1 | FSF-I |

The experimental results show that the FSF-I controller achieved better quantitative performance, particularly in terms of tracking accuracy and error reduction.

The Fuzzy Logic Controller, however, demonstrated smoother control action and greater flexibility when dealing with the nonlinear characteristics of the physical system.

The reported experimental comparison is based on the average results of three experiments for each controller.

---

## 🔬 Experimental Workflow

```text
Physical Two-Tank System
          ↓
Sensor Calibration
          ↓
Initial System Characterization
          ↓
Operating Point Determination
          ↓
Experimental Data Collection
          ↓
System Identification
          ↓
Discrete State-Space Model
          ↓
Controllability Analysis
          ↓
        ┌─────────────────────┐
        │                     │
        ↓                     ↓
      FSF-I                  FLC
        │                     │
        ↓                     ↓
  Pole Placement       Fuzzy Rule Design
        │                     │
        └──────────┬──────────┘
                   ↓
          Arduino Implementation
                   ↓
          Experimental Testing
                   ↓
          Performance Evaluation
                   ↓
          Controller Comparison
```

---

## 🛠️ Software & Tools

* MATLAB R2018a
* Arduino IDE
* MATLAB/Simulink
* System Identification
* State-Space Control
* Fuzzy Logic Control
* Serial USB Communication

---

## 📁 Repository Structure

```text
interconnected-two-tank-control/
│
├── README.md
│
├── MATLAB/
│   ├── modeling/
│   ├── system_identification/
│   ├── calibration/
│   ├── controllers/
│   │   ├── full_state_feedback_integral/
│   │   └── fuzzy_logic/
│   └── results/
│
├── Arduino/
│   └── full_state_feedback_integral/
│
├── Documentation/
│   ├── project_report.pdf
│   ├── system_diagram.png
│   └── experimental_setup.png
│
└── LICENSE
```

---

## 📈 Performance Evaluation

Controller performance was evaluated using quantitative indicators including:

* Root Mean Square Error (RMSE)
* Mean Absolute Error (MAE)
* Steady-State Error (SSE)
* Overshoot
* Mean PWM

The experimental results demonstrated that both controllers successfully regulated the water level of the second tank and maintained stable operation.

## The FSF-I controller achieved the lowest error indicators and approximately zero overshoot, while the Fuzzy Logic Controller produced smoother control behavior.

## 📚 Documentation

The repository contains:

### MATLAB

MATLAB files related to:

* Sensor calibration
* System identification
* State-space modeling
* Controller design
* Fuzzy logic analysis
* Experimental data processing
* Performance evaluation

### Arduino

Arduino code used for:

* Sensor data acquisition
* Real-time control implementation
* PWM generation
* Serial communication
* Experimental controller execution

### Documentation

The documentation folder contains the complete graduation project report, system diagrams, experimental setup, and selected results.

---

## 🎓 Academic Project

**Bachelor's Graduation Project**

**Department:** Electrical and Electronic Engineering
**Specialization:** Automatic Control Engineering
**University:** University of Gharian
**Year:** 2026

### Authors

* Zakaria Khaled AlShabaani

**Supervisor:** A. Nasser Shweikat

---

## 📌 Key Contribution

The main contribution of this project is the practical integration of:

**Experimental System Identification + Modern State-Space Control + Intelligent Fuzzy Control**

within a low-cost real-time platform based on Arduino and MATLAB.

The project provides a direct experimental comparison between a model-based FSF-I controller and an intelligent Fuzzy Logic controller on a real coupled two-tank system.

---

## 📜 License

This project was developed for academic and educational purposes.
