# 🤖 Embedded AI Textile Defect Rejection System (STM32F401RE + ESP32-CAM)

## 🌟 Project Overview

This project implements a cost-effective, real-time automated visual inspection system for **textile stain detection** using embedded Artificial Intelligence (AI). The system integrates a Convolutional Neural Network (CNN) model, trained on the Edge Impulse platform, directly onto a resource-constrained STM32 microcontroller.

The main processing unit (STM32) communicates with an ESP32-CAM (image acquisition) via high-speed SPI/DMA, performs inference in **102 ms**, and actuates a servo mechanism for automated cloth sorting.

### Key Features

- **Edge AI Deployment:** CNN model is deployed on the STM32F401RE (Cortex-M4) for low-latency, real-time inference
- **High-Speed Communication:** Uses **SPI with DMA** (Direct Memory Access) for non-blocking transfer of 2304-byte, 48×48 grayscale images between the STM32 (Master) and ESP32-CAM (Slave)
- **Robust Architecture:** Implemented with a **Finite State Machine (FSM)** design for reliable control flow, including comprehensive error handling and timeout protection
- **Automated Sorting:** Classifies samples as "STAIN" (Defective) or "DEFECT_FREE" (OK) and uses a PWM-controlled servo motor for automated physical rejection

---

## ⚙️ System Architecture & Components

The system follows a Master-Slave topology coordinating sensing, processing, and actuation.

### Hardware Components

| Component | Specification | Function |
|:----------|:--------------|:---------|
| **Main Controller** | STM32F401RE (84 MHz ARM Cortex-M4) | Runs the FSM, CNN inference, and controls peripherals |
| **Camera Module** | ESP32-CAM with OV2640 sensor | Captures 96×96 grayscale images and acts as an SPI Slave |
| **Actuator** | Standard Hobby Servo Motor | Used for automated cloth sorting (LEFT/RIGHT positions) |
| **Display** | 16x2 I2C LCD | Provides real-time status and confidence scores |
| **Sensor** | Capacitive Touch Sensor | Triggers the cloth detection interrupt (EXTI0) |

### Communication Protocol

Communication between the STM32 (Master) and ESP32-CAM (Slave) is a two-phase, 2311-byte transaction using SPI:

1. **Phase 1 (CAPTURE):** STM32 sends `"CAPTURE"` (7 bytes); ESP32 captures and downsamples the image
2. **Phase 2 (GET IMG):** STM32 sends `"GET IMG"` (7 bytes); ESP32 transmits the **2304-byte** 48×48 grayscale image data

---

## 🧠 Embedded AI Model

The Convolutional Neural Network (CNN) was trained using Edge Impulse Studio for binary classification.

| Parameter | Value | Constraint Relevance |
|:----------|:------|:---------------------|
| **Input Image Size** | 48×48 pixels (Grayscale) | Downsampled from 96×96 to reduce data size from 9216 to 2304 bytes |
| **Inference Time** | **102 ms** | Achieves real-time operation (cycle time 3.5-4 seconds) |
| **Peak RAM Usage** | 36.4 KB (37.9% of 96 KB available) | Confirms suitability for the STM32F401RE |
| **Flash Usage** | 80.8 KB (15.8% of 512 KB available) | Very efficient memory footprint |

### Classification Architecture

1. **Input:** 2304 features (48×48 grayscale)
2. **Layers 1 & 2:** Two Conv2D layers (16 filters, 3×3 kernel) with pooling
3. **Intermediate:** Flatten layer, followed by a 16-neuron Dense layer
4. **Regularization:** Dropout layer (25% rate)
5. **Output:** 2 neurons with Softmax activation

---

## 🛠️ Implementation Details

### STM32 (Master) Firmware (`main.cpp`)

- **IDE:** STM32CubeIDE
- **Peripherals Initialized:** I2C1 (LCD), SPI2 (ESP32-CAM), DMA1 (SPI2 TX/RX), TIM2 (PWM Servo)
- **SPI Configuration:** Master Mode, Baud Rate Prescaler 32, Clock Polarity Low, Clock Phase 1st Edge
- **Image Processing:** `Convert_Image_To_Features` normalizes the 2304 raw image bytes to floating-point features by dividing by 255.0 for CNN input
- **State Logic:** The core `while(1)` loop manages the FSM transitions based on interrupts (`cloth_detected_flag`) and DMA completion flags (`dma_transfer_complete`)

### ESP32-CAM (Slave) Firmware (`spi_test.ino`)

- **IDE:** Arduino IDE
- **SPI Configuration:** Slave Mode 1 (`CPOL=0, CPHA=1`), using `VSPI_HOST`
- **Image Acquisition:** The `init_camera()` function configures the OV2640 sensor for 96×96 Grayscale capture at 20 MHz
- **Processing Pipeline:** `capture_and_process_image()` captures the frame, and `downsample_to_48x48()` performs nearest-neighbor interpolation to create the 48×48 image buffer
- **Slave Logic:** The `loop()` continuously waits for a master transaction using `spi_slave_transmit()`

---

## 📌 Next Steps

1. **Clone the Repository:** Get the code onto your local machine
2. **STM32 Setup:** Import the STM32CubeIDE project (`main.cpp`) and configure CubeMX to ensure all peripherals (SPI2, I2C1, TIM2, DMA) match the report's settings
3. **ESP32 Setup:** Load `spi_test.ino` into the Arduino IDE and flash the ESP32-CAM
4. **Hardware Connection:** Wire the SPI, I2C, Servo, and Sensor according to the pin configurations in the report (Tables V, VI, and VII)

---

## 📄 Additional Information

For detailed pin configurations, timing diagrams, and performance metrics, please refer to the complete project documentation.