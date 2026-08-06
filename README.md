# NXP-Cup-Autonomous-Car-From-A-to-Z 🏎️🤖

Welcome to the ultimate, ground-up guide to building and programming a high-performance autonomous race car for the NXP Cup!

Whether you are a complete beginner holding a microcontroller for the first time, or an intermediate student looking to push your car to its absolute limits, this repository is built for you. We don't just give you the final code; we explain **why** and **how** everything works, from the physics of the hardware to bare-metal C++ programming.

> **💡 The Philosophy of this Course:**
> We believe in learning by understanding the roots. Instead of running into frustrating hardware conflicts or burning out servos and fixing them later, this guide is designed proactively. We will build the system step-by-step, ensuring you understand exactly what every register, pin, and algorithm does before moving forward.

---

## 🛠️ The Hardware Stack

Before we write any code, we need to know our machine. This project utilizes the official NXP Cup hardware ecosystem:

* **The Brains:** NXP Kinetis K64F Microcontroller (MK64FN1M0VLL12) featuring a 120 MHz ARM Cortex-M4 core.
* **The Shield:** RDDRONE-CUPK64 expansion board used to interface with motors and sensors.
* **The Muscle:** Standard NXP Cup chassis, rear DC motors, and an internal **MC33887 H-Bridge** driver to control speed and direction.
* **The Steering:** Recommended standard steering servo for precise directional control.
* **The Power:** 7.4V LiPo Battery providing high current for motors and regulated power for logic.
* **The Eyes:** **Pixy2 Line Scan Camera** communicating via SPI to detect track vectors.
* **The Environment Sensors:** Ultrasonic sensors for obstacle detection, plus the onboard IMU (Accelerometer, Magnetometer, Gyroscope) for inertia and orientation.

---

## 🏁 The Rules of the Game

Before planning anything, know what you are being asked to build. The NXP Cup imposes a strict specification, and several of our design decisions exist purely to satisfy it.

**What the car must do**

* Complete one valid lap of the circuit, **fully autonomous** — no remote control of any kind.
* Detect a white cubic obstacle and come to an **emergency stop within 10 cm of it**.
* Navigate using an **optical camera**. This is mandatory, not a suggestion — which is why the Pixy2 is central to everything that follows.

**What the car must be**

* An **NXP microcontroller**. Chassis is free, but the brain is not.
* A maximum of **4 motors**.
* A single battery, **12 V and 6000 mAh maximum**.

**How you are scored**

Classification is on the stopwatch, with a system of penalties and bonuses layered on top. Leaving the track costs you. Failing to stop at the obstacle costs you. A clean, slightly slower lap beats a fast lap that ends in the barrier.

> 💡 **Why this shapes the whole course:** the scoring is why Module 7 exists. It would be easy to write a faster car than ours. It is much harder to write one that reliably finishes, and finishing is what the rules reward.

---

## 📚 Course Roadmap

This repository is structured as a chronological course. We highly recommend following the modules in order:

### **[Module 1: Hardware Deep-Dive & The Physical Build](#module-1-hardware-deep-dive--mcu-fundamentals-️)**
Get to know the chassis, the motors, and the silicon. We break down the difference between a physical pin, an electrical signal, and an internal MCU interface (GPIO, SPI, I2C, PWM). Includes schematics and wiring photos!

### **[Module 2: The Pin Muxing Architecture (Getting it Right)](#module-2-the-pin-muxing-architecture-)**
Learn how to configure the K64F's internal multiplexer. We'll dive into bare-metal coding to assign `ALT` modes and fix notorious hardware conflicts—specifically preventing the default FRDM-K64F UART and Ethernet settings from hijacking our motor control pins.

### **[Module 3: Low-Level Control (ADC & PWM)](#module-3-low-level-control-adc--pwm-️)**
Time to make things move. We cover:
* **Analog-to-Digital Conversion (ADC):** Reading potentiometers to test input systems.
* **FlexTimer (FTM):** Configuring the timer modules (FTM0 & FTM2) to generate precise PWM signals (20kHz for motors, 50-100Hz for servos).

### **[Module 4: Machine Vision & Memory Management (Pixy2)](#module-4-machine-vision--memory-management-pixy2-️)**
Interfacing with the Pixy2 camera via SPI. We tackle C++ memory management, explaining why we use dynamic `std::vector` containers instead of fixed arrays to prevent crashes, and how to filter out visual noise (like sun glare) using Euclidean norm calculations.

### **[Module 5: Control Theory (Building the Custom PID)](#module-5-control-theory-building-the-custom-pid-)**
From basic line-following to advanced stability. We build a custom PID controller and solve the dreaded "Waddling" (oscillation) problem using an advanced mathematical concept called **Integral Decay**, which naturally bleeds off error accumulation in straightaways.

### **[Module 6: F1-Style Racing Algorithms](#module-6-f1-style-racing-algorithms-)**
Taking the training wheels off. We implement predictive algorithms:
* **Lookahead:** Dissociating the "Head" and "Tail" of a vector for better reaction times.
* **Asymmetry:** Calculating the geometry of the track to predict curves before entering them.
* **Apex Targeting:** Dynamically shifting the track's center point with an artificial offset to cut corners like a real race car.

### **[Module 7: Hardware Security & Robustness](#module-7-hardware-security--robustness-️)**
How to make your car bulletproof. We implement a software **"Servo Saver"** incorporating:
* **Deadband:** Ignoring micro-jitters to prevent overheating.
* **Low-Pass Filter:** Soft-starting servo movements to protect gears.
* **Watchdog:** An emergency timeout to cut motor power if the car loses sight of the track.

### **[Module 8: The Complete Firmware, Line by Line](#module-8-the-complete-firmware-line-by-line-)**
Everything assembled into one file. We walk the finished `nxpcup_ARC_c++.cpp` from top to bottom, with every constant traced back to the module that justified it, and the build-flash-drive sequence to get it running.

### **[Module 9: Where This Goes Next](#module-9-where-this-goes-next-)**
The roads we mapped but did not finish: polynomial track modelling by least squares, adaptive control (MRAC) using the onboard gyroscope, behavioural cloning with a neural network on the FRDM-MCXN947, and Model Predictive Control on the S32K144.

### **Appendices**
Full pin map, a constant reference telling you what breaks when each value is wrong, a symptom-to-solution troubleshooting index, the KiCad files, and the complete project reports.

---

## 🚀 How to Use This Repository

Each module contains detailed `README` explanations, schematic images to trace connections, and the heavily commented C++ code required for that step.

**What's in here:**

* **`README.md`** — the whole course. Modules 1 to 9 plus appendices, in order.
* **`code/`** — the final firmware (`nxpcup_ARC_c++.cpp`) and pin routing (`pin_mux.c`), cleaned and commented.
* **`project/`** — the complete MCUXpresso project, ready to import: ARC framework, Pixy2 library, drivers, everything.
* **`reports/`** — the fourteen technical reports written during the project, in chronological order.
* **`Kicad/`** — schematic and MCU symbol/footprint.
* **`pic/`** — photographs, schematics and screenshots referenced throughout.

> 💡 **In a hurry?** If you already have a working car and just want the lessons, read [Module 2 §4](#4--conflict-1-ethernet-owns-your-motor-pins)–6 (pin conflicts), [Module 4 §5](#5--the-bug-that-cost-us-months)–7 (the bug that cost us months), and Module 7 (how not to destroy your servo). Those three sections contain most of the pain.


---


# Module 1: Hardware Deep-Dive & MCU Fundamentals 🏎️🧠

Welcome to Module 1! Before we write a single line of C++ code, we need to understand the physical machine we are building. You cannot program a microcontroller effectively if you don't understand how it connects to the physical world.

In this module, we will explore the NXP Cup chassis, the power delivery, the processing brain, and the crucial theory of how microcontrollers communicate with hardware.

---

## 1. The Physical Build: Chassis, Power, and Steering

The NXP Cup car is a standard robotic racing platform. Here is what makes up the physical foundation:

* **The Chassis & Drive:** We use the standard NXP Cup car chassis equipped with rear DC motors to provide propulsion. 
* **The Steering:** Directional control is handled by a standard analog steering servo. Unlike the drive motors which spin continuously, the servo expects a precise signal to hold a specific angle.
* **The Power Source:** The entire system is powered by a **7.4V LiPo (Lithium Polymer) battery**. This battery provides the high current necessary for the motors while also being regulated down to 3.3V/5V to safely power the logic board.


<img src="pic/20251208_162616.jpg" width="400">

---

## 2. The Brains: Microcontroller & Shield

To control the car, we use a two-board stacked architecture: the MCU (Microcontroller Unit) and the Shield.

### The Microcontroller: NXP Kinetis K64F
At the heart of our system is the **Kinetis K64F** (specific chip: `MK64FN1M0VLL12`). 
* It features an **ARM Cortex-M4** core.
* It runs at a blazing fast **120 MHz**, giving us plenty of processing power to run complex math (like PID controllers and image processing) in real-time.

### The Shield: RDDRONE-CUPK64
We stack the **RDDRONE-CUPK64** expansion board on top of the K64F. This board acts as a bridge between the delicate 3.3V logic of the MCU and the high-power physical world.
* **The H-Bridge (MC33887):** A microcontroller cannot provide enough current to spin a DC motor directly. The shield includes an internal **MC33887 h-bridge driver**. The MCU sends low-power logic signals to the H-bridge, and the H-bridge safely routes the high-current 7.4V battery power to the motors.

> [RDDRONE-CUPK64](https://www.nxp.com/part/RDDRONE-CUPK64)

---

## 3. The Eyes & Ears: Sensors

To drive autonomously, the car needs to see the track and sense its own physics.

### Pixy2 Camera (Vision)
The main sensor is the [Pixy2 Line Scan Camera](https://pixycam.com/pixy2/). We use it to detect the edges of the track. It communicates with our board using the **SPI** (Serial Peripheral Interface) bus, specifically SPI1.

### Ultrasonic Sensors (Obstacle Detection)
To comply with NXP Cup rules, we integrate ultrasonic sensors to detect obstacles on the track, preventing collisions.

### Internal IMU (Inertial Measurement Unit)
The RDDRONE board includes built-in sensors to detect the car's motion:
* **Accelerometer & Magnetometer:** Connected to pins `PTB2` (ACC_INT1) and `PTB3` (ACC_INT2). They communicate data via the I2C0 bus on pins `PTE24` and `PTE25`.
* **Gyroscope:** Connected to pins `PTD0` (GYR_INT1) and `PTD1` (GYR_INT2).

>📖 **Further Reading:** Check out the official [RDDRONE Design Files](https://www.nxp.com/design/design-center/development-boards-and-designs/RDDRONE-CUPK64?#design-resources) for specific hardware constraints and competition rules regarding sensor placement.


<a href="pic/SPF-47762.PDF">
  <img src="pic/schem.png" width="400" alt="Sensor Wiring Diagram">
</a>

Click the image to open the full PDF.

---

## 4. Embedded Systems Theory: Pins vs. Signals vs. Interfaces

Before we write code in the next module, you must understand these three fundamental concepts:

1. **A Pin:** This is the physical metal contact on the microcontroller or electronic component. Its only job is to physically transport an electrical signal (Input or Output).
2. **A Signal:** This is the actual electrical information flowing through the pin. It can be Digital ($0/1$), Analog (variable voltage), or Periodic (like a PWM wave).
3. **An Interface / Bus:** This is the internal hardware module inside the microcontroller that defines *how* we communicate. 

**Crucial Rule:** The Interface is NOT the Pin. An interface is the internal manager, and it can be routed to use one or multiple pins. 

Here are the interfaces we will use in this project:
* **GPIO (General Purpose Input/Output):** The simplest interface. It reads a digital $0$ or $1$ (Input) or outputs a $0$ or $1$ (Output). We use this to enable/disable the motor driver.
* **PWM (Pulse Width Modulation):** Generates a periodic rectangular wave with a variable duty cycle. We use this to control the *speed* of the DC motors and the *angle* of the steering servo.
* **ADC (Analog to Digital Converter):** Converts a varying analog voltage into a digital number.
* **SPI (Serial Peripheral Interface):** A fast, synchronous, 4-wire bus (MOSI, MISO, SCK, CS). We use this to talk to the Pixy2 camera.
* **I2C (Inter-Integrated Circuit):** A 2-wire bus (SDA, SCL). Used for our onboard IMU sensors.

---

## 5. The Software Bridge: What is an SDK?

Before we start writing code, we need to talk about the **SDK (Software Development Kit)**. 

### What is an SDK?
An SDK is a collection of software tools, pre-written libraries, and hardware drivers provided by the manufacturer. Instead of forcing you to write complicated, low-level "bare-metal" code to turn on a single pin by manually changing memory registers (like writing `PORTD->PCR[5] = ...`), an SDK gives you easy-to-read functions (like `PORT_SetPinMux(...)`). It acts as a translator between your C++ logic and the silicon. 

### The Problem: The Missing SDK
Here is the catch: NXP provides an official SDK called MCUXpresso, but **there is no specific SDK built exactly for our RDDRONE-CUPK64 shield**. 

### The Solution: The "FRDM-K64F" Workaround
As recommended by the NXP Cup Gitbook, we use a clever workaround. Because our car's brain is the Kinetis K64F microcontroller (MK64FN1M0), we select the SDK for a different, very popular development board called the **FRDM-K64F**. Since they share the exact same chip, the core software works perfectly!

### The Consequence: Default Configurations
However, using a different board's SDK introduces a massive hidden problem. The FRDM-K64F SDK comes pre-loaded with default pin configurations for *its own* hardware features. For example:
* It automatically configures pins for an Ethernet port.
* It automatically configures pins `PTB16` and `PTB17` for UART0 (Serial communication/Debugging).

**Why is this a problem?** Because on our RDDRONE-CUPK64 car, those exact same pins are physically wired to our motor controller's enable switches and fault status readers! If the SDK secretly configures them for Ethernet or UART, our motors become completely uncontrollable.

---

### ⏭️ Next Step: Taking Back Control
Now that we know our hardware and understand that our SDK is secretly trying to configure pins for a different board, we have to fight back! 

Join us in **[Module 2: The Pin Muxing Architecture](#module-2-the-pin-muxing-architecture-)**, where we will dive into bare-metal C programming to delete the FRDM-K64F defaults and manually route the K64F's internal multiplexer to our motors and sensors.

---


# Module 2: The Pin Muxing Architecture 🔌🧠

Welcome to Module 2! At the end of Module 1 we discovered an uncomfortable truth: our SDK belongs to a different board, and it is quietly configuring pins for hardware our car does not have. Worse, the pins it steals are exactly the ones our motors need.

In this module we take that control back. We will set up the toolchain, open `pin_mux.c`, and rewrite it by hand until every pin on the K64F points at *our* hardware and nothing else. By the end you will have a board that boots cool, and motors that answer when you call them.

---

## 0. Setting Up Your Workshop

Before we can edit anything, we need somewhere to edit it.

* **The IDE:** Download and install **MCUXpresso IDE** from NXP. This is the official environment for Kinetis chips, and it is free.
* **The SDK:** Open the **SDK Builder** on the NXP website, select the **FRDM-K64F** board (remember Module 1 — same chip, different board), and download the full pack. Drag the resulting `.zip` straight onto the *Installed SDKs* panel in MCUXpresso.
* **The Framework:** This course builds on the ARC framework provided with the NXP Cup example project. It gives you a clean three-layer split: `Interfaces/` talks to registers, `Modules/` wraps those into drivers like `mTimer` and `mSwitch`, and `Applications/` is where your car logic lives.

> 📖 **Further Reading:** The [NXP Cup Gitbook](https://nxp.gitbook.io/nxpcup) is the official starting point and worth reading front to back before you begin.

### ⚠️ Your USB Cable Will Not Flash This Board

This surprises almost everyone. On a plain FRDM-K64F you drag a binary onto a USB drive and you are done. On our stacked CUPK64 setup that path is not available.

You need a **J-Link debug probe** connected to the board's **JTAG header**. This is not optional, and it is not just for flashing — it is also how you halt the core, read memory, and step through code when something goes wrong. Buy or borrow one before you start.

---

## 1. Two Traps Before You Compile Anything

Both of these cost us days. Neither is your fault. Read them now and you will recognise them instantly.

### Trap 1: The C / C++ Border

Our `main` file is C++ (we want `std::vector` and the Pixy2 library). The NXP drivers underneath are plain C. C++ mangles function names during compilation; C does not. If you let a C++ header leak into a C source file, the linker will look for a mangled name that was never created and fail with an error that points nowhere useful.

The rule is simple: **C++ code may include C headers, but only inside an `extern "C"` block. C code may never include a C++ header.**

```cpp
/* In your .cpp file: wrap every C driver include */
extern "C" {
#include "board.h"
#include "pin_mux.h"
#include "Modules/mTimer.h"
}

/* C++ libraries go outside the block */
#include <vector>
#include "Pixy/Pixy2SPI_SS.h"
```

We spent an afternoon chasing a build failure in `iFlextimer.c` for exactly this reason: a C++ header had found its way into a `.c` file. The fix was to strip that file back to pure C.

### Trap 2: The Function That Isn't There

The ARC framework declares `mDelay_DelayMs()` but does not always ship an implementation. You will not find out until the linker complains.

The quick workaround is a busy-wait loop of `NOP` instructions, and it will get you moving. It is also wrong: the timing drifts with compiler optimisation settings and burns the CPU doing nothing. The correct fix is to reimplement it on the **PIT (Periodic Interrupt Timer)**, a hardware timer that counts accurately regardless of what the core is doing.

Do the NOP version today if you must. Replace it with the PIT version before you tune anything, because in Module 7 that delay becomes the thing keeping your servo alive.

---

## 2. What ALT0–ALT7 Actually Are

Now to the heart of this module.

The MK64F has hundreds of internal functions — timers, serial buses, converters — and roughly a hundred physical pins. The numbers do not add up, so NXP put a **multiplexer** behind every single pin: a small switch that decides which of up to eight internal functions is connected to the outside world.

Those eight choices are called **alternatives**, written `ALT0` through `ALT7`. Roughly:

| Alternative | Typical role |
|---|---|
| `ALT0` | Analog / ADC (the digital buffer is disconnected) |
| `ALT1` | GPIO |
| `ALT2` | SPI and other communication |
| `ALT3` | UART, PWM, trace |
| `ALT4` | Timers and PWM |
| `ALT5`–`ALT7` | Special functions |

The exact meaning changes per pin — you always check the reference manual. `PTD5`, for example, can be GPIO, a UART line, `SPI1_SCK`, or `FTM0_CH5`. For the Pixy2 we want `SPI1_SCK`, which on that pin is `ALT2`.

**Crucial Rule:** a pin has no fixed identity. It is whatever you last told the multiplexer it is. Configuring the pin mux *is* deciding what your board can do.

---

## 3. SDK Call vs Raw Register

There are two ways to set a multiplexer, and you should be able to read both.

```c
/* The SDK way: readable, and what we use */
PORT_SetPinMux(PORTD, 5U, kPORT_MuxAlt2);

/* The bare-metal way: exactly the same result */
PORTD->PCR[5] = (PORTD->PCR[5] & ~PORT_PCR_MUX_MASK) | PORT_PCR_MUX(2);
```

Every pin owns a 32-bit **Pin Control Register**, `PCR`. The `MUX` field inside it holds the alternative number. The bare-metal line reads the register, clears the `MUX` bits, and writes the new value back — masking rather than overwriting, so the pull-up and drive-strength settings stored in the same register survive.

Two details of the SDK syntax:

* **`5U` is the pin index, not the port.** `PORT_SetPinMux(PORTD, 5U, ...)` means `PTD5`. The `U` marks the literal as unsigned, which is what the function signature expects.
* **`kPORT_MuxAlt2`, `kPORT_MuxAsGpio`, `kPORT_PinDisabledOrAnalog`** are constants from the `port_mux_t` enum in `fsl_port.h`. They map to 2, 1 and 0 respectively. `kPORT_MuxAsGpio` is just a friendlier name for `ALT1`.

---

## 4. ⛔ Conflict #1: Ethernet Owns Your Motor Pins

Here is the first collision, and it is the one that made our board run hot.

The generated `pin_mux.c` contains a function called `BOARD_InitENETPins()`. It configures the FRDM-K64F's Ethernet port, and to do that it claims:

* `PTA16` → Ethernet TXD0
* `PTA17` → Ethernet TXD1
* `PTB1` → Ethernet MDC

On the RDDRONE-CUPK64, those three pins are wired to the **H-bridge disable line, the H-bridge enable line, and the motor current sense input**.

**Why is this a problem?** Because the Ethernet peripheral and the motor driver are now fighting over the same copper. The MCU drives signals the H-bridge was never meant to receive, the enable line floats to a state nobody chose, and the chip dissipates power it should not be dissipating. This is the overheating we saw on the very first test, before we had written a single line of car code.

**The fix:** delete the function. Not part of it — all of it.

```c
/* BOARD_InitENETPins() has been removed entirely.
 * There is no Ethernet on this car, and its pins are our motor pins. */
```

Because nothing in `BOARD_InitBootPins()` calls it, removing the definition is safe. The same applies to `BOARD_InitSDHCPins()` and `BOARD_InitUSBPins()` — no SD card, no USB device, hundreds of lines of noise gone.

---

## 5. ⛔ Conflict #2: UART0 Owns Your Fault Pins

The second collision is sneakier, because your code looks correct and still does not work.

The MC33887 reports its own health on two lines, `FAULT_MA` and `FAULT_MB`, wired to `PTB16` and `PTB17`. We want them as digital inputs so the software can tell when the driver has tripped.

Set them to GPIO in `BOARD_InitPins()` and they will still refuse to read. The Pin Mux tool even shows a red **"Resource Conflict"** error and blocks the assignment.

**The reason is ordering.** Look at the boot sequence:

```c
void BOARD_InitBootPins(void)
{
    BOARD_InitPins();            /* your configuration runs here */
    BOARD_InitDEBUG_UARTPins();  /* ...and is overwritten here   */
}
```

`BOARD_InitDEBUG_UARTPins()` routes `PTB16` and `PTB17` to `UART0` (`ALT3`) so the debug console works on the FRDM-K64F. It runs *second*, so it wins. Your GPIO setting existed for a few microseconds and then vanished.

**The fix:** empty the UART function, keeping only the clock gate so nothing else breaks.

```c
void BOARD_InitDEBUG_UARTPins(void)
{
    CLOCK_EnableClock(kCLOCK_PortB);
    /* UART0 routing removed: PTB16 and PTB17 carry the H-bridge fault
     * status on this board and must stay GPIO. */
}
```

Yes, this costs you the serial console. Take the trade. Module 5 will show you that printing from the control loop is unusable anyway — a single `printf` costs more time than an entire loop iteration — and we will replace it with something better: the Pixy2's own RGB LED as a status light.

---

## 6. ⛔ Conflict #3: `board.h` Already Defined SW3

The third collision is a naming fight rather than an electrical one.

The standard `board.h` defines `BOARD_SW3_GPIO`, `BOARD_SW3_PORT` and friends, pointing at the FRDM-K64F's own push-button on Port A. Our shield has its own switches on Port C. Define yours and the compiler warns about redefinition, then quietly keeps whichever it saw first.

**The fix:** tell the preprocessor to forget before you tell it to remember.

```c
#undef BOARD_SW3_GPIO
#undef BOARD_SW3_PORT
#undef BOARD_SW3_PIN

#define BOARD_SW3_GPIO GPIOC
#define BOARD_SW3_PORT PORTC
#define BOARD_SW3_PIN  11U
```

`#undef` on a macro that does not exist is harmless, so this is safe to write even if a future SDK drops the definition.

---

## 7. Finding the Switches

We did not find `PTC9`–`PTC12` by reading a datasheet. We found them by guessing wrong twice.

The starter code referenced `kSw1`, `kSw2` and so on with no definitions behind them. We tried `PTB11`. Nothing. We tried `PTC16`. Nothing. Only after tracing the shield by hand did we confirm the four switches sit on **`PTC9`, `PTC10`, `PTC11` and `PTC12`**, active low, needing internal pull-ups.

> ⚠️ **A trap we fell into later:** `PTB11` is not a harmless wrong guess. Later in the build it becomes the echo input for the ultrasonic sensor. Had we left a stale switch definition there, we would have had two subsystems on one pin and a bug that only appeared once obstacle detection was added.

Here is the whole block, written once as a loop instead of four copy-pasted stanzas:

```c
void BOARD_InitButtonsPins(void)
{
    CLOCK_EnableClock(kCLOCK_PortC);

    gpio_pin_config_t sw_config = {
        .pinDirection = kGPIO_DigitalInput,
        .outputLogic  = 0U
    };

    const port_pin_config_t sw_pin_config = {
        kPORT_PullUp,                 /* switches are active low */
        kPORT_FastSlewRate,
        kPORT_PassiveFilterDisable,
        kPORT_OpenDrainDisable,
        kPORT_LowDriveStrength,
        kPORT_MuxAsGpio,
        kPORT_UnlockRegister
    };

    for (uint32_t pin = 9U; pin <= 12U; pin++) {
        GPIO_PinInit(GPIOC, pin, &sw_config);
        PORT_SetPinConfig(PORTC, pin, &sw_pin_config);
        PORT_SetPinInterruptConfig(PORTC, pin, kPORT_InterruptFallingEdge);
    }
}
```

The pull-up matters. Without it an unpressed switch leaves the pin floating, and a floating input reads whatever electrical noise happens to be nearby — your car will arm itself.

---

## 8. Motor A or Motor B?

One more thing to get right before we leave this file: which pins actually drive your motor.

The CUPK64 exposes two motor channels, and the schematic naming is easy to misread:

| Signal | Pin | Channel |
|---|---|---|
| `PWM_MA_IN1` | `PTC1` | Motor A input 1 |
| `PWM_MA_IN2` | `PTC4` | Motor A input 2 |
| `PWM_MB_IN1` | `PTC2` | Motor B input 1 |
| `PWM_MB_IN2` | `PTC3` | Motor B input 2 |

Our first attempt used the Motor B pair with `PTC2` as PWM and `PTC3` as a plain GPIO direction bit. It worked, in the sense that the wheel turned. But it also meant one direction had smooth speed control and the other had none.

The MC33887 does not want a speed pin and a direction pin. It wants **two PWM inputs**, and the difference between them sets both speed and direction. So both pins go to FlexTimer channels:

```c
PORT_SetPinMux(PORTC, 1U, kPORT_MuxAlt4);   /* FTM0_CH0 - forward */
PORT_SetPinMux(PORTC, 4U, kPORT_MuxAlt4);   /* FTM0_CH3 - reverse */
```

We will unpack the truth table behind this in Module 3. For now: both inputs are PWM, on `ALT4`, and we use Motor A.

---

## 9. The Complete Pin Map

This is the routing we ended up with. Print it and keep it next to the car.

| Subsystem | Pin | Configuration | Role |
|---|---|---|---|
| **Motor & H-Bridge** | `PTC1` | `ALT4` (FTM0_CH0) | PWM forward (IN1) |
| | `PTC4` | `ALT4` (FTM0_CH3) | PWM reverse (IN2) |
| | `PTA15` | GPIO output | Motor direction (D1_MA) |
| | `PTA16` | GPIO output | Driver disable (D1_MB) |
| | `PTA17` | GPIO output | H-bridge enable (EN_MOT) |
| | `PTB16` | GPIO input | Fault status A — *UART0 conflict resolved* |
| | `PTB17` | GPIO input | Fault status B — *UART0 conflict resolved* |
| | `PTB1` | `ALT0` (ADC0_SE9) | Motor current sense (I_MB) |
| **Pixy2 (SPI1)** | `PTD4` | `ALT2` (SPI1_PCS0) | Chip select |
| | `PTD5` | `ALT2` (SPI1_SCK) | Clock |
| | `PTD6` | `ALT2` (SPI1_MOSI) | MCU → camera |
| | `PTD7` | `ALT2` (SPI1_MISO) | Camera → MCU |
| **Servos** | `PTB18` | `ALT3` (FTM2_CH0) | Steering servo |
| | `PTB19` | `ALT3` (FTM2_CH1) | Second servo channel |
| **Ultrasonic** | `PTB10` | GPIO output | Trigger |
| | `PTB11` | GPIO input | Echo |
| **Switches** | `PTC9`–`PTC12` | GPIO input, pull-up | SW1 to SW4 |
| **Status LEDs** | `PTB21` | GPIO output | Blue |
| | `PTB22` | GPIO output | Red |
| | `PTE26` | GPIO output | Green |
| **IMU (I2C0)** | `PTE24` | `ALT5` (I2C0_SCL) | Clock, open drain |
| | `PTE25` | `ALT5` (I2C0_SDA) | Data, open drain |
| **Debug** | `PTA2` | `ALT7` | SWO trace output |

---

## 10. What Is *Not* In This File

Look carefully at the table above, then look at your `pin_mux.c`. The SPI1 and FTM2 rows are missing.

This is deliberate, and it confused us for a while. In the ARC framework, the low-level interface drivers configure their own pins when they open. `iSpi.c` muxes `PTD4`–`PTD7` inside `mSpi_Open()`. `iFlextimer.c` muxes `PTB18` and `PTB19` when the servo timer starts.

So if you go hunting for a `BOARD_InitPixyPins()` function because a report or a tutorial mentioned one, you will not find it in the final code. The pins are still configured — just somewhere else, by the driver that owns them.

**The lesson:** when a pin seems unconfigured, grep the whole project for its port and number before assuming it was forgotten.

---

## 11. The Four Compile Errors You Will Hit

The generated file is not clean. These four came out of a single afternoon:

1. **Duplicate function.** `BOARD_InitButtonsPins` appeared twice, once from the tool and once from us. Delete the redundant copy — keep only the `PTC9`–`PTC12` version.
2. **A stray space.** The Ethernet block contained `kPORT_LowDrive strength` instead of `kPORT_LowDriveStrength`. The compiler reports an undeclared identifier and points at the wrong thing. If you delete the Ethernet function as in Section 4, this one disappears with it.
3. **Undeclared macro.** `SOPT2_RMIISRC_EXTAL` is referenced in the clock configuration but never defined in this SDK version. Replace it with its numeric value, `0U`.
4. **Redefinition warnings.** Any macro that `board.h` already owns — `BOARD_SW3_GPIO` is the common one. Fix with `#undef`, as in Section 6.

None of these are deep. All of them are the kind of thing that stops a beginner cold at 11 p.m., which is exactly why they are listed here.

---

## 12. ✅ Verifying With a Multimeter

Never move on from a hardware configuration you have not measured. This takes five minutes.

**Test the GPIO outputs.** Write directly to the Port Data Output Register and watch the pin:

```c
GPIOA->PDOR |=  (1U << 17);   /* EN_MOT high */
GPIOA->PDOR &= ~(1U << 17);   /* EN_MOT low  */
```

Put a multimeter between `PTA17` and ground. Toggling that bit should swing the reading between roughly 0 V and 3.3 V. When we ran this the first time we measured **5.20 V** on the enable line — proof that the signal was reaching the H-bridge through the level shifter, and that the pin was finally ours.

**Test the thermals.** Power the board, leave it idle for two minutes, then touch the MCU. It should be cool. If it is warm, something is still fighting over a pin — go back to Section 4.

**Test the switches.** Read `kSw1` in a loop and toggle an LED. Press the switch, LED changes. No press, no change, no flicker.

Only when all three pass do you have a board you can trust.

---

### ⏭️ Next Step: Making Things Move

The pins are ours. The board runs cool. Nothing is fighting for control of the multiplexer any more — and that means we can finally put a signal on those motor pins and watch a wheel spin.

Join us in **[Module 3: Low-Level Control (ADC & PWM)](#module-3-low-level-control-adc--pwm-️)**, where we configure the FlexTimer modules to generate precise PWM, decode the MC33887's truth table, and — before we let a single volt near the steering servo — put three protective limits in place that will save you the burnt resistor we did not avoid.

---


# Module 3: Low-Level Control (ADC & PWM) ⚙️🔊

Welcome to Module 3! The pins are ours, the board runs cool, and nothing is fighting for the multiplexer. Time to make things move.

In this module we generate our first real signals. We will configure the FlexTimer modules to produce precise PWM, decode the truth table that makes an H-bridge spin a motor, and read an analog voltage with the ADC. And before we let a single volt reach the steering servo, we will install three protective limits — because this is the module where we destroyed hardware, and you are not going to.

---

## 1. What PWM Really Is

A microcontroller pin has exactly two output states: 0 V and 3.3 V. That is a poor way to control a motor, which wants anything in between.

**Pulse Width Modulation** solves this by switching very fast and varying *how long* the pin stays high in each cycle. Two numbers describe the signal:

* **Period:** how long one complete on-off cycle lasts. Its inverse is the **frequency**.
* **Duty cycle:** the fraction of that period spent high, from 0 % to 100 %.

A motor coil cannot react to a signal switching thousands of times per second. It responds to the *average* voltage, which is simply the supply voltage multiplied by the duty cycle. At 50 % duty on a 7.4 V supply the motor behaves as if it were fed 3.7 V.

A servo is different. It does not average anything. It measures the *width of the high pulse* and moves to the angle that width encodes — typically 1 ms for full left, 1.5 ms for centre, 2 ms for full right. Same peripheral, completely different meaning.

Keep that distinction in mind: **for motors the duty cycle is the message; for servos the pulse width is the message.**

---

## 2. The MC33887 Truth Table

Our motors are driven by the shield's built-in **MC33887** H-bridge. It will not do anything until you satisfy its logic, and the order matters.

| Pin | Required state | Meaning |
|---|---|---|
| `EN` (`PTA17`) | **High** (3.3 V) | Wakes the driver out of sleep mode |
| `D1` (`PTA16`) | **Low** (0 V) | Keeps the outputs active instead of tri-state |
| `IN1` (`PTC1`) | PWM | Forward drive |
| `IN2` (`PTC4`) | PWM | Reverse drive |

Two traps live in this table.

**Trap one: tri-state is not neutral.** If `D1` is high, the outputs go to high impedance — electrically disconnected. The motor coasts, the current sense reads nothing, and it looks exactly like a broken wire. We chased that for an afternoon.

**Trap two: `IN1` and `IN2` are a pair, not a switch.** As we said in Module 2, both are PWM inputs. Direction and speed both come from the *difference* between them:

* `IN1` at 60 %, `IN2` at 0 % → forward at 60 %
* `IN1` at 0 %, `IN2` at 60 % → reverse at 60 %
* Both at 0 % → coast
* Both at 100 % → brake

Driving `IN2` as a plain GPIO works, but throws away half your control resolution.

---

## 3. FTM0 for the Motors at 20 kHz

The K64F generates PWM with its **FlexTimer Modules (FTM)**. An FTM is a counter that repeatedly counts from 0 up to a value you choose, called `MOD`, then wraps around. Each channel compares the counter against its own threshold, `CnV`, and drives the pin high or low accordingly. `MOD` sets the frequency; `CnV` sets the duty cycle.

The frequency formula:

$$MOD = \frac{f_{bus}}{f_{PWM}} - 1$$

With a 60 MHz peripheral bus and a 20 kHz target:

$$MOD = \frac{60\,000\,000}{20\,000} - 1 = 2999$$

**Why 20 kHz?** Two reasons, both practical.

* **It is above human hearing.** Run a motor at 1 kHz and it sings — a loud, ugly whine that gets old within a minute of testing.
* **It smooths the current.** The motor's inductance filters the switching. Higher frequency means the current ripple is smaller and the torque is steadier.

Using the SDK:

```c
ftm_config_t ftmInfo;
FTM_GetDefaultConfig(&ftmInfo);
ftmInfo.prescale = kFTM_Prescale_Divide_1;
FTM_Init(FTM0, &ftmInfo);

ftm_chnl_pwm_signal_param_t ftmParam;
ftmParam.chnlNumber      = kFTM_Chnl_0;      /* PTC1 */
ftmParam.level           = kFTM_HighTrue;
ftmParam.dutyCyclePercent = 0;               /* always start stopped */

FTM_SetupPwm(FTM0, &ftmParam, 1U, kFTM_EdgeAlignedPwm,
             20000U, CLOCK_GetFreq(kCLOCK_BusClk));
FTM_StartTimer(FTM0, kFTM_SystemClock);
```

Note `dutyCyclePercent = 0`. Never initialise a motor channel to anything else. A board that lurches the instant you press reset is a board that will eventually run off the bench.

---

## 4. ⚠️ The Clock Trap

This is the single most common PWM bug, and it is worth its own section.

The K64F has several clock domains. The **core clock** runs at 100–120 MHz. The **peripheral bus clock** that actually feeds the FlexTimers runs at half that — 50 or 60 MHz depending on your configuration.

Plug the core clock into the `MOD` formula and every period you generate will be exactly twice what you intended. Your 20 kHz motor drive becomes 40 kHz. Your 100 Hz servo signal becomes 200 Hz, which is outside what an analog servo accepts, and it will twitch or simply refuse to move.

The symptom is maddening because the code looks right and the maths looks right. Only the constant is wrong.

**The fix:** never hard-code the frequency. Ask the SDK:

```c
CLOCK_GetFreq(kCLOCK_BusClk)
```

If you are writing to registers directly, print that value once at startup and write it on a sticky note. Ours is 60 MHz for FTM0 and 50 MHz for FTM2 — and the fact that those two differ is exactly why the trap catches people.

---

## 5. FTM2 for the Servos at 100 Hz

The servos are on `FTM2`, and they need a much slower signal: a period of 10 ms, so 100 Hz.

Try the direct approach and it fails. The counter is 16 bits, so `MOD` cannot exceed 65535:

$$MOD = \frac{50\,000\,000}{100} - 1 = 499\,999 \quad \text{— far too large}$$

The answer is the **prescaler**, a divider sitting between the bus clock and the counter. With a prescaler of 128:

$$f_{FTM} = \frac{50\,000\,000}{128} = 390\,625 \text{ Hz}$$

$$MOD = \frac{390\,625}{100} - 1 \approx 3905$$

That fits comfortably. Now the pulse widths:

* 1 ms is 10 % of a 10 ms period → `CnV` ≈ 390
* 1.5 ms is 15 % → `CnV` ≈ 586
* 2 ms is 20 % → `CnV` ≈ 781

**Why 100 Hz and not the classic 50 Hz?** Analog servos accept a refresh period anywhere from about 10 ms to 20 ms. Choosing the fast end of that window halves the worst-case delay between deciding to steer and the servo hearing about it. In Module 7 you will see that 100 Hz is also the *upper* limit — go faster and the servo overheats. It is the sweet spot, and we found it the expensive way.

---

## 6. Mapping −1.0 … +1.0 to a Pulse

Raw `CnV` values are a terrible thing to have scattered through your control code. The ARC framework wraps them, and the whole rest of this course speaks in normalised floats:

```c
mTimer_SetMotorDuty(left, right);   /* each -1.0 (full reverse) .. +1.0 (full forward) */
mTimer_SetServoDuty(channel, pos);  /* -1.0 (full left) .. 0.0 (centre) .. +1.0 (full right) */
```

Inside, the servo mapping is a straight linear interpolation from the range −1…+1 onto the duty range 0.10…0.20, then a multiply by `MOD`:

```
duty = 0.15 + (position × 0.05)
CnV  = duty × MOD
```

The call chain is `main → mTimer → iFlextimer → FTM2 registers`. When something misbehaves, that is the ladder you climb: check your value at the top, check the duty in the middle, check `CnV` at the bottom.

---

## 7. 🔥 Read This Before You Power the Servo

Stop here. This section exists because we did not have it.

Partway through development, the car's steering started buzzing and then went dead. The cause was **R28**, a 1 Ω current-sense resistor on the servo supply line. It had burned open.

Here is the arithmetic. A servo pushing against its mechanical limit draws its **stall current** — for ours, roughly 2 A. Through a 1 Ω resistor:

$$P = R \cdot I^2 = 1 \times 2^2 = 4 \text{ W}$$

A standard surface-mount resistor of that size dissipates about **0.25 W** before it cooks. We were putting **sixteen times** that through it. It did not fail because we were unlucky. It failed because the physics gave it no other option.

What put the servo into stall? Two things working together:

1. **No amplitude limit.** The control loop asked for angles beyond what the steering linkage could physically reach. The servo obeyed, hit the chassis, and kept pulling.
2. **No rate limit.** The loop was running at several kilohertz. Every cycle sent a slightly different command, so the servo motor reversed direction dozens of times a second, heating its own electronics from the inside.

Neither is exotic. Both are three lines of code. Write them now.

---

## 8. Three Guard Rails, Right Now

You do not need the full theory yet — Module 7 has it. You need the limits in place before the first movement.

### Guard rail 1: Amplitude limit

Find your mechanical stop by hand. Power the board, disconnect the servo horn, then reconnect it and slowly command larger angles until the wheels stop turning further. Whatever value that is, back off slightly and hard-clamp it:

```c
#define SERVO_MAX_LIMIT   1.00f    /* set to YOUR measured limit */

if (steering >  SERVO_MAX_LIMIT) steering =  SERVO_MAX_LIMIT;
if (steering < -SERVO_MAX_LIMIT) steering = -SERVO_MAX_LIMIT;
```

Start conservative — 0.45 or 0.50 — and raise it only once you have physically confirmed the wheels clear the chassis at full lock.

### Guard rail 2: Rate limit

One line at the bottom of the main loop:

```c
mDelay_DelayMs(10);      /* pins the whole control loop to ~100 Hz */
```

That is the `mDelay_DelayMs` from Module 2. If you are still on the NOP version, this is the moment it starts to matter.

### Guard rail 3: Deadband

Ignore corrections too small to be real:

```c
#define DEAD_BAND   2.00f

if (fabsf(error) < DEAD_BAND) {
    error = 0.0f;
}
```

The effect is immediate and audible. Without a deadband, a stationary car with the camera running sits there buzzing. With it, the servo is silent and cold on straights.

> ⚠️ **A trap we fell into later:** we added all three of these *after* burning R28, as a reaction. Adding them before the first servo command costs nothing and removes an entire class of failure. This is what the philosophy at the top of this repository means in practice.

---

## 9. Finding Servo Zero, Direction and Channel

Three small calibrations, each of which will waste an hour if you skip it.

**Zero.** No steering linkage is perfectly centred. Command 0.0 and look at the wheels; if they point slightly left, add a constant offset:

```c
#define SERVO_OFFSET   -0.10f    /* mechanical trim — measure yours */
```

**Direction.** We had a memorable session where the electronic differential was clearly working — the outside wheel sped up correctly — while the front wheels steered the *wrong way*. The fix is a minus sign on the servo command only, leaving the differential untouched:

```c
mTimer_SetServoDuty(1, -filteredSteering + SERVO_OFFSET);
```

**Channel.** `mTimer_SetServoDuty()` takes a channel index, and which physical connector it maps to depends on how your servo is plugged in. `FTM2_CH0` is `PTB18`, `FTM2_CH1` is `PTB19`. If your servo does not respond at all, try the other index before you suspect the wiring.

---

## 10. Reading a Potentiometer With the ADC

Before the camera exists, you still want to drive the car — to check the motors, feel the throttle response, and confirm the H-bridge is happy. A potentiometer on the ADC gives you that.

A potentiometer is a variable voltage divider. Wire it between 0 V and 3.3 V and its wiper delivers a voltage proportional to shaft angle:

$$V_{out} = V_{ref} \times \frac{\theta}{\theta_{max}}$$

The K64F's **ADC** is a 16-bit successive-approximation converter. It maps 0–3.3 V onto 0–65535:

| Input | Result |
|---|---|
| 0 V | 0 |
| 1.65 V | ≈ 32768 |
| 3.3 V | 65535 |

Reading it is a three-step handshake:

```c
iAd_SelectChannel(kADC_SE3);                        /* 1. pick the channel   */
while (iAd_GetCompleteConvStatus() == false)        /* 2. wait for COCO flag */
    ;
aRet = iAd_GetResult();                             /* 3. read the value     */
```

That `while` loop is **polling**, and it blocks the processor for the few microseconds the conversion takes. For bring-up and manual driving that is completely fine. For a real-time control loop it is waste, and the K64F offers ADC interrupts and DMA to avoid it. We never needed them — but if you later add many analog channels, that is where to look.

---

## 11. Normalising to a Motor Command

The motor driver wants −1.0 to +1.0, not 0 to 65535. The conversion:

$$V = \frac{ADC}{-32768} + 1.0$$

Walk it through:

* `ADC = 0` (0 V) → $0 + 1 = +1.0$ — full forward
* `ADC = 32768` (1.65 V, centre) → $-1 + 1 = 0.0$ — stopped
* `ADC = 65535` (3.3 V) → $-2 + 1 = -1.0$ — full reverse

The negative divisor is not a mistake. It flips the sense of the potentiometer to match how ours is physically wired. If yours turns the wrong way, change the sign — that is the whole fix.

Wire it straight through and you have a drivable car:

```c
mTimer_SetMotorDuty(mAd_Read(kPot1), mAd_Read(kPot2));
```

---

## 12. Reading Motor Current on PTB1

One more analog channel worth knowing about. The MC33887 reports how much current it is delivering on a feedback pin, wired to `PTB1` — which is `ADC0_SE9`.

This is the same pin Ethernet tried to steal in Module 2, and now you can see why that mattered: without it you are driving a power stage blind.

What it buys you: a motor that is stalled, jammed against an obstacle, or fighting a locked wheel draws far more current than one spinning freely. Watch that number and you can cut power before anything melts. We will use it in Module 7 as an overcurrent cut-out.

---

## 13. ✅ Verifying With an Oscilloscope

Two tests, and please do them in this order.

**Test the motor PWM — probe `PTC1`.** Command 50 % duty and look at the trace. You should see:

* A square wave at **20 kHz**
* **3.3 V** peak to peak
* **25 µs** of high time per 50 µs period

If the frequency is doubled, go back to Section 4 — you used the core clock.

**Test the servo — no PID attached.** Write a small loop that sweeps the servo slowly from −0.3 to +0.3 and back, with the guard rails from Section 8 in place. Then use your hands and ears:

* **Listen.** At rest it should be *silent*. Any buzz means the deadband is missing or too small.
* **Touch.** After a minute of sweeping, the servo case should be barely warm. Hot means your loop is running too fast — check that `mDelay_DelayMs(10)` is really executing.
* **Watch.** The wheels must never touch the chassis at full command. If they do, lower `SERVO_MAX_LIMIT` immediately.

A servo that is silent and cool at rest is a servo that will survive the season.

---

### ⏭️ Next Step: Giving the Car Eyes

We can drive the car — but only by hand. It has no idea where the track is. To become autonomous it needs to see, and that means the Pixy2.

Join us in **[Module 4: Machine Vision & Memory Management (Pixy2)](#module-4-machine-vision--memory-management-pixy2-️)**, where we wire the camera over SPI, discover that its documented resolution is not the resolution it actually gives you, and confront the single bug that cost us more time than everything else in this project combined.

---


# Module 4: Machine Vision & Memory Management (Pixy2) 👁️🧠

Welcome to Module 4! The car moves, but it moves where you tell it. Now we give it eyes.

The Pixy2 does something remarkable: it runs its own line-detection algorithm on board and hands you clean geometry instead of raw pixels. That is a gift. It is also a trap, because the camera makes decisions on your behalf, and some of those decisions are wrong.

This module contains the most expensive lesson in the entire project. Read Sections 5 through 7 twice.

---

## 1. Wiring the Pixy2 to SPI1

The Pixy2 speaks **SPI**, the fast four-wire bus from Module 1. On our board it lands on `SPI1`:

| Pixy2 pin | Signal | Shield header | MCU pin |
|---|---|---|---|
| 3 | SPI SCK | J1 pin 1 | `PTD5` |
| 1 | SPI MISO | J1 pin 2 | `PTD7` |
| 4 | SPI MOSI | J1 pin 3 | `PTD6` |
| 7 | SPI SS | J1 pin 7 | `PTD4` |
| 2 | Vin | J1 pin 4 | 3.3 V |
| 6 | GND | J1 pin 8 | GND |

Two practical notes.

**The `FrameReady` line.** The shield exposes a `LSC1_FrameReady` signal intended to tell the MCU when a new image is available. We cut that wire and never missed it — the Pixy2 library polls over SPI perfectly well, and one fewer pin is one fewer thing to configure.

**Where the mux happens.** As covered in [Module 2 Section 10](#10-what-is-not-in-this-file), you will not find `PTD4`–`PTD7` in `pin_mux.c`. The ARC driver `iSpi.c` configures them itself when `mSpi_Open()` runs. This is correct behaviour, not an omission.

---

## 2. First Contact With PixyMon

Before writing a line of embedded code, plug the Pixy2 into your PC over USB and open **PixyMon**, the camera's configuration tool.

Select **Program → Line Tracking**. The window now shows your camera's view with detected line segments drawn on top as coloured arrows. Wave a strip of tape in front of it and watch the arrows follow.

This step is not optional, and it is not just a toy. Use it to:

* **Confirm the camera sees your actual track.** Lighting in a lab is not lighting at a competition. Check both.
* **Tune exposure and brightness** until the lines are detected cleanly and the background is not.
* **Build a cross out of tape** and watch how the camera handles an intersection. You will need this in Section 13.
* **Save the settings to the camera.** They persist in the Pixy2's own flash, so your embedded code inherits them.

Ten minutes in PixyMon saves hours of debugging blind on the MCU.

---

## 3. ⚠️ The Resolution Lie

Here is the first thing that will send your car into a wall.

The Pixy2 has a genuinely high-resolution sensor: **1296 × 976** pixels. That number is in the specifications, and it is true. It is also completely irrelevant to you.

To keep the SPI bus fast, the Line Tracking API **downscales the coordinate system dramatically** before sending anything. What you actually receive is:

$$X_{pixy} \in [0, 78] \qquad Y_{pixy} \in [0, 51]$$

We started out assuming a 635-pixel-wide frame and set our centre constant to 317.5. Every error calculation then came out around −300 instead of a value between roughly −39 and +39. The PID saturated instantly, the servo slammed to full lock, and the car drove straight into the barrier every single time.

The whole coordinate system is 78 wide. **The theoretical centre is 39.0.**

```c
#define SCREEN_W    78.0f
#define CENTER_X    39.0f     /* theoretical — see Section 12 for the measured value */
```

Whenever a vision constant behaves as if it is off by a factor of eight, this is why.

---

## 4. Anatomy of a Pixy Vector

The Line Tracking API does not return blobs or pixels. It returns **vectors** — straight line segments it has fitted to what it sees.

> ⚠️ **Naming collision ahead.** The Pixy2 calls its line segments "Vectors". C++ calls its dynamic array `std::vector`. These are completely unrelated. In this module, a capitalised **Vector** is a Pixy line segment; `std::vector` in code font is the container.

Each Vector carries four numbers and two pieces of metadata:

| Field | Meaning |
|---|---|
| `m_x0`, `m_y0` | Coordinates of one endpoint |
| `m_x1`, `m_y1` | Coordinates of the other endpoint |
| `m_index` | A tracking ID the camera tries to keep stable between frames |
| `m_flags` | Status bits, including whether this segment is part of an intersection |

And one crucial detail about the coordinate frame:

**Y grows downwards.** `Y = 0` is the top of the image — the horizon, far from the car. `Y = 51` is the bottom of the image — right in front of the bumper.

This is the opposite of the convention you learned in maths class, and forgetting it is how you end up steering toward the horizon.

---

## 5. 🔴 The Bug That Cost Us Months

Here is the line that looks completely innocent:

```cpp
int nb = pixy.line.getAllFeatures(LINE_VECTOR, 1);

for (int i = 0; i < nb; i++) {
    /* process vectors[i] */
}
```

Read it the way anyone would: *ask the camera for all line features, get back how many there were, loop over them.*

That is not what happens. **`getAllFeatures()` does not return a count.**

Open `Pixy2Line.h` and follow it through. The function builds its return value like this:

```cpp
if (ftype == LINE_VECTOR) {
    vectors    = (Vector *)fdata;
    numVectors = fsize / sizeof(Vector);
    res |= LINE_VECTOR;              /* <-- a flag, not a tally */
}
else if (ftype == LINE_INTERSECTION) {
    res |= LINE_INTERSECTION;
}
```

And the constants behind those flags:

```cpp
#define LINE_VECTOR        0x01
#define LINE_INTERSECTION  0x02
#define LINE_BARCODE       0x04
```

The return value is a **bitmask of which feature types were found**. Ask for vectors, find any, and you get back `0x01` — the number **1** — whether the camera detected one vector or six.

So the loop bound was always 1.

**Our code examined `vectors[0]` and nothing else, on every single frame, for months.**

---

## 6. 🔴 What It Looks Like From the Driver's Seat

This is what makes it so hard to catch: **nothing crashes and nothing looks broken.** The camera works. The car follows the line. There is no error, no warning, no `NaN`. The car just performs far worse than it should, and every symptom points somewhere else.

Look back at what this module has been building. `AnalyzeTrack()` sorts segments into a left edge and a right edge, keeps the nearest candidate on each side, and hands both to the controller so it can centre the car between them.

With only `vectors[0]` visible, **none of that can ever happen.** One vector cannot be two edges. `LineL.valid` and `LineR.valid` were never both true at the same time, which meant:

* **Lane centering never ran.** The car sat permanently in single-line mode, reconstructing an imaginary opposite edge from an assumed track width — even on a wide-open straight with both edges plainly in view.
* **Curvature prediction was crippled.** The asymmetry estimator in Module 6 compares left and right lengths. With one line it falls back to a crude angle estimate, so predictive braking barely functioned.
* **The line we did get was the camera's choice, not ours.** The entire argument in Section 10 for taking that decision away from the camera was undone by a loop bound.

On track the behaviour was simply *erratic*. The car cornered well one way and ran wide the other. It braked late. It occasionally lunged at a reflection. Every one of those symptoms looks like a **tuning** problem — so we tuned:

* Lowered $K_p$, raised $K_d$, adjusted the apex offset, slowed the car down.
* Rewrote the curvature fusion weights. Twice.
* Re-measured `CENTER_X` and the track width, assuming a calibration error.

None of it worked, because the controller was doing excellent work with one eye closed.

> 🔴 **The lesson worth more than any algorithm in this repository:** when a control loop misbehaves in a way that tuning does not fix, stop tuning and check what your perception layer is actually handing you. Printing `nb` once a second would have found this in an afternoon. A perception bug wearing a control-tuning costume can absorb an unlimited amount of effort.

---

## 7. 🔴 The One-Line Fix

The count you want is a public member sitting right there on the object:

```cpp
pixy.line.getAllFeatures(LINE_VECTOR, 1);   /* ignore the return value */

int nb = pixy.line.numVectors;              /* THIS is the real count */
```

That is the whole fix. One line, and the car finally sees both edges of the track.

The moment it went in, everything downstream began working as designed. Lane centering engaged. The asymmetry estimator produced meaningful curvature. Predictive braking started firing *before* corners instead of during them. The blue single-line LED stopped being permanently lit — which, in hindsight, had been the symptom staring at us the whole time.

**Write it this way from your very first camera read.** The return value of `getAllFeatures()` is useful for exactly one thing: checking *whether* a feature type was present at all.

```cpp
int8_t found = pixy.line.getAllFeatures(LINE_ALL_FEATURES, 1);

if (found & LINE_VECTOR)       { /* at least one vector this frame */ }
if (found & LINE_INTERSECTION) { /* we are at a junction */ }
```

Used as a flag it is genuinely handy. Used as a count it silently costs you most of your vision.

> ⚠️ **A related trap, worth knowing about.** The Pixy2 does not guarantee which endpoint of a Vector comes first — `(m_x0, m_y0)` is not always the end nearest the car. Our shipped code uses `y0` directly as the proximity measure and works in practice, but if you ever see the car turning in early on corners, this is the next thing to check. The defensive version is four lines. Y grows downward, so the larger Y is always nearer:
>
> ```cpp
> Point_t tail = (y0 > y1) ? Point_t{x0, y0} : Point_t{x1, y1};
> Point_t head = (y0 > y1) ? Point_t{x1, y1} : Point_t{x0, y0};
> ```

---

## 8. Rejecting Glare With the Euclidean Norm

Real tracks are not clean. Sunlight reflects off the surface, ceiling lights cast bright patches, and the seams between track sections look like short dark lines. The Pixy2 dutifully reports all of them as Vectors — typically 3 to 5 pixels long.

Feed those to a PID and the servo takes a violent, pointless swipe every time a reflection drifts past.

The filter is one of the oldest tricks in geometry. Compute each segment's actual length:

$$L = \sqrt{(x_1 - x_0)^2 + (y_1 - y_0)^2}$$

and throw away anything too short to be a real track edge:

```cpp
#define MIN_LINE_LENGTH   12.0f

float len = getLength(p0, p1);
if (len < MIN_LINE_LENGTH) {
    continue;                   /* noise — ignore this Vector entirely */
}
```

We began at 15.0 and settled on **12.0** after finding that genuine track edges partially cut off at the frame boundary were being rejected along with the glare. Tune this against your own lighting: too high and you throw away real data at the edges of the image; too low and reflections get through.

Note *where* this filter sits — inside the perception function, before any control code runs. Bad data should never reach the PID at all.

---

## 9. Left, Right, and Winner-Takes-All

We are not following one line. We are centring the car between two, which means we need to know which detected segment is the left edge and which is the right.

The classification is simple: compare the segment's **tail** X coordinate against the frame centre.

But there is a second question. What if three segments land on the left — a real edge, a reflection that survived the filter, and a fragment of an intersection? Which one is the left edge?

**Winner takes all: keep the one whose tail is closest to the car.**

```cpp
if (tail.x < CENTER_X) {
    if (tail.y > bestLeftY) {       /* larger Y = nearer = better */
        left->tail   = tail;
        left->head   = head;
        left->length = len;
        left->valid  = true;
        bestLeftY    = tail.y;
    }
}
```

The reasoning is the same as the Lookahead principle you will meet in Module 6: for knowing *where you are right now*, the nearest information is the only information that matters. Something two metres ahead is interesting for planning and useless for staying on the road.

---

## 10. Taking the Decision Back: `getAllFeatures()`

The Pixy2 library offers a convenient function called `getMainFeatures()`. It asks the camera to pick the single most important line and return just that.

It is tempting. It is also handing your most important decision to a device that cannot see the whole problem.

The camera's heuristic — usually the longest segment starting near the bottom of the frame — works fine on a clean straight. It fails exactly where you need it most:

* **At an intersection**, it may latch onto the crossing branch.
* **On glare**, if a bright reflection is momentarily longer than the real edge, it returns the reflection.
* **When the real line briefly drops out**, it substitutes something else without telling you.

And when it switches, it switches abruptly. One frame you are tracking the left edge; the next you are tracking a reflection two feet away. The error jumps, the PID reacts violently, and the car darts sideways.

The alternative gives you everything:

```cpp
pixy.line.getAllFeatures(LINE_VECTOR, 1);
int nb = pixy.line.numVectors;
```

Now *you* decide. Every filter in this module — the length threshold, the left/right split, the winner-takes-all selection — only exists because you have the full picture. The intelligence moves from the camera into your ARM Cortex-M4, which is exactly where it belongs.

---

## 11. `std::vector` and Not a Fixed Array

A small but genuine C++ lesson.

The obvious way to hold the detected lines is a fixed array:

```cpp
Vector myLines[5];      /* what if there are six? */
```

Computer vision does not cooperate with fixed sizes. One frame contains no lines at all. The next, approaching a crossroads, contains six. A fixed array leaves you two bad options: make it large and waste memory on a chip that does not have much, or make it small and write past the end — which on a microcontroller does not throw a tidy exception. It silently corrupts whatever sits next in RAM, and your car develops a mysterious fault three functions away.

`std::vector` is a dynamic array that grows as needed:

```cpp
#include <vector>

std::vector<Vector> detected;
for (int i = 0; i < nb; i++) {
    detected.push_back(pixy.line.vectors[i]);
}
```

`push_back()` handles the memory. You cannot overflow it.

**What our shipped code actually does**, now that the count is correct, is index the library's own buffer directly:

```cpp
int nb = pixy.line.numVectors;
for (int i = 0; i < nb; i++) {
    float x0 = pixy.line.vectors[i].m_x0;
    /* ... */
}
```

This is safe *because* `numVectors` is the buffer's true length — the library sized it itself. The array and the count come from the same place, so they cannot disagree. Note that this is exactly the property the Section 5 bug destroyed: with a hard-coded or mis-read bound, indexing a library buffer directly becomes a memory-safety problem as well as a logic one.

Copy into a `std::vector` when you need the data to **outlive the call** — the Pixy2 library reuses its buffer on the next request, so anything you keep across frames must be your own copy. For a single-frame read like ours, indexing in place is correct and free.

> 💡 **On using C++ at all:** many embedded courses insist on pure C. Here the C++ side earns its place through the Pixy2 library and cleaner structuring. Just remember the `extern "C"` rule from Module 2.

---

## 12. Calibrating `CENTER_X` and Track Width

Two constants that you must measure rather than copy.

**`CENTER_X` — the optical centre.** Theoretically 39.0, half of 78. In practice the camera is never mounted perfectly square, and a tiny mounting angle shifts the whole image. Put the car exactly in the middle of a straight, read the computed centre position, and use that number. Ours came out at **37.0**.

```c
#define CENTER_X   37.00f     /* measured, not calculated */
```

**`TRACK_WIDTH_STD` — the lane width in Pixy pixels.** Needed in Section 9 of Module 6 to reconstruct a missing edge. We initially assumed 60 px from the physical track dimensions and geometry. Measured on the actual track it was **44.22 px** — the difference coming from camera height, tilt and lens distortion, none of which the paper calculation knew about.

```c
#define TRACK_WIDTH_STD   44.22f    /* measured on our car, on our track */
```

**Measure both on your own car.** Camera height, tilt angle and mounting position all change these numbers. Copying ours will make your car drive slightly wrong in a way that is very hard to diagnose.

---

## 13. ⚠️ What the Pixy2 Does at a Crossroads

One last behaviour to know before you leave this module.

Lay two strips of tape in a cross and watch it in PixyMon. When the camera reaches the intersection and has no instruction about which way to go, **it consistently takes the rightmost branch.**

This is not a bug and you cannot turn it off. It is the camera's default, and it is worth knowing for two reasons:

* **It is predictable.** A deterministic default is something you can design around.
* **It is not necessarily what you want.** If your track has a decision point, you must detect it — the `m_flags` field marks intersection segments — and override the camera by choosing a Vector yourself.

We did not need intersection handling for our track layout. If yours has one, this is where you start, and PixyMon is where you test it.

---

### ⏭️ Next Step: Closing the Loop

We can see the track. We can measure how far off-centre we are, in pixels, several times a second. What we cannot yet do is turn that number into a steering command that keeps the car on the road instead of oscillating down it like a duck.

Join us in **[Module 5: Control Theory (Building the Custom PID)](#module-5-control-theory-building-the-custom-pid-)**, where we build the controller from first principles, discover why a textbook PID makes our car waddle out of every corner, and fix it with a technique that quietly forgets the past.

---


# Module 5: Control Theory (Building the Custom PID) 📐🎯

Welcome to Module 5! We can see the track and we can drive the wheels. This module is the bridge between them.

We will build the main control loop, meet the classic PID controller, and then discover why the textbook version is not good enough for a car that spends its life alternating between corners and straights. The fix is one line long and it has a name most control courses never mention.

---

## 1. Closing the Loop

Every autonomous system runs the same four-beat cycle, and the order is not negotiable:

```
perceive  →  decide  →  act  →  wait
```

In our firmware:

```cpp
for (;;)
{
    AnalyzeTrack(pixy, &LineL, &LineR);   /* perceive */
    /* ... compute error, run PID ...  */  /* decide   */
    mTimer_SetMotorDuty(mLeft, mRight);    /* act      */
    mDelay_DelayMs(10);                    /* wait     */
}
```

The `wait` is not idleness. As Module 3 established, it is what pins the loop to 100 Hz and keeps the servo alive. Every other stage is allowed to be fast; this one must not be.

### The dead-man handle

Never let a car arm itself on power-up. Our switches gate the actuators:

* **SW1 and SW2 together** arm the motors.
* **SW3** arms the steering.

```cpp
if (mSwitch_ReadSwitch(kSw1) && mSwitch_ReadSwitch(kSw2)) {
    mTimer_SetMotorDuty(mLeft, mRight);
} else {
    mTimer_SetMotorDuty(0.0f, 0.0f);
    integral = 0.0f;              /* reset state while disarmed */
    filteredSteering = 0.0f;
    currentSpeed = 0.0f;
}
```

Note the resets in the `else` branch. A controller that keeps accumulating state while the car sits on the bench will lurch the moment you arm it. Disarmed means genuinely idle.

### Smoothing a noisy signal

The camera output jitters by a pixel or two even on a perfectly straight line. The cheapest useful filter is a **moving average** over a small circular buffer:

```cpp
#define MOYENNAGE 4

samples[0][p] = currentErrorX;
p = (p + 1) % MOYENNAGE;

MeanErrorX = 0;
for (int i = 0; i < MOYENNAGE; i++) MeanErrorX += samples[0][i];
MeanErrorX /= MOYENNAGE;
```

It costs almost nothing and removes most of the tremble. It is not free, though: averaging four samples at 100 Hz delays your reaction by roughly 20 ms. Keep the window small. We used 4 and would not go beyond 6.

---

## 2. ⚠️ Never `printf` in the Loop

This one deserves its own section because the symptom is so misleading.

Our car developed a distinct **lag**. Steering commands arrived visibly late; the car reacted to a corner it had already half entered. Every measurement said the control maths was fine.

The culprit was a single `printf` inside `for(;;)`.

Sending characters over UART is glacial compared to a 120 MHz Cortex-M4, and the standard implementation *blocks* — the CPU sits there waiting for each byte to shift out. One debug line can cost more milliseconds than an entire loop iteration is supposed to take. We were not running at 100 Hz. We were running at whatever the serial port allowed.

**Delete every `printf` from the main loop.** Not comment it out behind a flag you might forget — delete it.

You still need to know what the car is thinking, so use something that costs nothing. The Pixy2 has an RGB LED:

```cpp
if (emergencyStop)       pixy.setLED(255, 0, 0);   /* red   — stopped   */
else if (singleLineMode) pixy.setLED(0, 0, 255);   /* blue  — one edge  */
else                     pixy.setLED(0, 255, 0);   /* green — tracking  */
```

You can read that from across the room while the car is moving, which is more than a serial console ever gave you. Add the board's own LEDs on `PTB21`, `PTB22` and `PTE26` if you want more states.

> 💡 **Why this is also good news:** in Module 2 we gave up UART0 to free the H-bridge fault pins and it felt like a sacrifice. It was not. We could not have used it anyway.

---

## 3. What We Tried First: The Cubic Steering Law

Before any PID, our first working steering law was a single expression:

$$u = \left(\frac{\epsilon_x}{36}\right)^3$$

```cpp
float normX = (float)MeanErrorX / SENSIBILITE_X;
if (abs(MeanErrorX) < 80) {
    Serv = normX * normX * normX;
} else {
    Serv = (MeanErrorX > 0) ? 1.0f : -1.0f;   /* saturate */
}
```

The idea is genuinely elegant. Cubing a number smaller than 1 shrinks it; cubing a number larger than 1 grows it. So small errors on a straight produce almost no steering — the car tracks calmly — while large errors in a corner produce a strong response.

It drove. It was also a dead end, for three reasons:

1. **No memory.** In a long constant-radius corner, a steady error produces a steady output — but the car needs *sustained* steering to hold a curve, and the cubic law offers nothing to build that up. It understeers through long bends.
2. **No damping.** Nothing in the expression cares how fast the error is changing, so there is no way to slow the response as you approach centre. The car overshoots and hunts.
3. **One knob.** The only tuning parameter is the divisor. Make the car more responsive in corners and it also becomes twitchy on straights. The two behaviours are coupled and cannot be separated.

A PID solves all three by splitting the response into three independently tunable terms. That is the whole reason it has survived a century.

---

## 4. How a PID Turns a Car That Only Knows "Go Straight"

Here is a question that stalls almost everyone learning this:

> *A PID's entire job is to drive the error to zero. Zero error means the car is centred and going straight. So how does it ever turn?*

The answer is that **the corner arrives as a disturbance, not a command.**

Walk through it:

1. The car is centred on a straight. Error is 0. The controller outputs 0. Wheels straight.
2. A left-hand corner begins. The car keeps going straight, so relative to the track it drifts toward the outside — the right.
3. In the camera image, the lane centre now sits to the *right* of the car. The measured error becomes positive.
4. The controller sees positive error and steers left to cancel it.
5. The car turns. That is the entire mechanism.

The controller never knows there is a corner. It knows only that it has drifted and must correct. Follow a curved track continuously and the correction is continuous — which, viewed from outside, looks exactly like driving around a bend.

This is worth internalising, because it explains why a pure PID always lags slightly: it cannot act until the error exists. Module 6 is about breaking that limitation.

---

## 5. What P, I and D Each Do in a Corner

Three terms, three jobs. The car makes each one concrete.

$$u(t) = K_p\,e(t) + K_i\!\int\! e(t)\,dt + K_d\,\frac{de(t)}{dt}$$

**Proportional — the reflex.** Output proportional to current error. It initiates the turn. Bigger error, harder steer. Alone, it is jumpy and always leaves a small standing error in a sustained corner.

**Integral — the muscle.** Accumulates error over time. In a long constant-radius bend, P alone settles at a small persistent offset; I keeps growing until that offset is squeezed out, holding the wheels turned without needing the error to grow. It is what lets the car hold a steady arc.

**Derivative — the damper.** Responds to the *rate* of change of error. As the car swings back toward centre, D sees the error shrinking fast and pushes back, easing the correction before it overshoots. Without D you get oscillation; with D you get a car that settles.

In code, the discrete form is direct:

```cpp
float P = error * KP_STEER;
float D = (error - prevError) * KD_STEER;
integral += error * KI_STEER;

float rawSteering = P + D + integral;
prevError = error;
```

---

## 6. ⚠️ Waddling: Integral Windup by Its Real Name

We had a symptom that consumed a weekend. Coming out of a corner onto a straight, the car would not settle. It kept steering slightly, correcting, over-correcting — swaying down the straight like a duck. We called it **waddling**.

The cause is a classic, and the muscle that helps in a corner is what hurts on exit.

Through a long bend, the integral term grows steadily — that is its job. But when the car straightens and the error drops to zero, **the integral does not**. It is a sum of everything that came before, and that history is still sitting there. So the controller keeps commanding steering for a corner that no longer exists. It only unwinds once the car has drifted far enough the *other* way to accumulate opposite error — which produces a new overshoot, and the cycle repeats.

The textbook name is **integral windup**. The textbook fix is anti-windup clamping: stop accumulating once the integral exceeds a threshold.

That helps, but it is blunt. It stops the integral getting *worse* while doing nothing to clear what has already built up.

---

## 7. Integral Decay: $I_k = 0.90\,I_{k-1} + \epsilon_k K_i$

Our fix is one line, and it is the piece of this project we are proudest of.

Instead of only *adding* to the integral, **multiply it down on every cycle first**:

```cpp
integral = integral * 0.90f;      /* forget 10 % of the past, every cycle */
integral += error * KI_STEER;     /* then accumulate the present */
```

Formally:

$$I_k = \left(I_{k-1} \times \underbrace{0.90}_{\lambda}\right) + \left(\epsilon_k \times K_i\right)$$

The factor $\lambda = 0.90$ is a **forgetting factor**, and it changes the character of the term completely.

* **While error persists** — mid-corner — new error arrives every cycle and the integral holds its useful value. The muscle still works.
* **Once error disappears** — on the straight — nothing is added, and the multiply erodes the accumulated value geometrically. At 100 Hz, 10 % per cycle means the memory is essentially gone within about 200 ms.

Control engineers call this a **leaky integrator**. The integral now has a natural time horizon: it remembers the recent past strongly and the distant past not at all — which is exactly what you want from a car that alternates between corners and straights every few seconds.

The waddling stopped completely. Corner exits became clean.

We keep a saturation clamp as well, as a second line of defence:

```cpp
if (integral >  0.15f) integral =  0.15f;
if (integral < -0.15f) integral = -0.15f;
```

---

## 8. ⚠️ Why $K_d > K_p$ Here

Look at our final gains and something looks wrong:

| Gain | Shipped default | Tuned on track |
|---|---|---|
| $K_p$ | 0.040 | 0.040 |
| $K_d$ | 0.040 | up to 0.050 |
| $K_i$ | 0.000 | 0.001 – 0.002 |

In most control problems — temperature, level, pressure — the derivative gain is a small fraction of the proportional gain. Here they are **equal**, and our best track results came from pushing $K_d$ *above* $K_p$, to a ratio of 1.25.

This is not a mistake. It is compensation for **latency**.

The pipeline from photons to steering is not instant. The camera exposes and processes a frame, the data crosses SPI, our loop computes, and the servo physically moves. Add it up and roughly **15 ms** passes between the world changing and the wheels responding — plus the 20 ms our moving average adds.

Latency is destabilising. By the time you react to an error, the car has already moved further. React proportionally to a stale measurement and you consistently over-correct, which is oscillation.

The derivative term is the antidote because it works on the *trend*. It effectively extrapolates: "error is 5 and shrinking by 2 per cycle, so it will be near zero shortly — ease off now." That short-range prediction buys back the delay.

The practical rule: **the more latency in your loop, the more derivative you need relative to proportional.** If your camera or processing is slower than ours, expect an even higher ratio.

We ship $K_d = K_p$ as a calm, stable baseline that works on any track. Raise $K_d$ from there when you want more speed and the car starts to hunt.

---

## 9. Integral Saturation and Deadband Bleed

One interaction worth spelling out, because it is easy to get wrong.

In Module 3 we added a deadband — errors below 2.0 px are forced to zero so the servo does not buzz. But zeroing the *error* leaves the *integral* untouched, and a stale integral will happily steer the car while the error input reads zero.

So when we enter the deadband, we bleed the integral too:

```cpp
if (fabsf(error) < DEAD_BAND) {
    error = 0.0f;
    integral *= 0.8f;     /* faster decay inside the deadband */
}
```

`0.8` rather than the usual `0.90` — being inside the deadband is strong evidence the car is genuinely straight, so accumulated history should clear faster.

---

## 10. The Full Block Diagram

The complete steering chain, in order:

```
                    ┌──────────────┐
   target offset ──►│  Apex Logic  │ (Module 6)
                    └──────┬───────┘
                           │
  centre position ──► ( − ) ──► ε ──► ┌───────────────┐
                                      │  PID + Decay  │
                                      └───────┬───────┘
                                              │ u_raw
                                              ▼
                                      ┌───────────────┐
                                      │  Low-pass H(z)│  u_f = 0.4·u_f + 0.6·u_raw
                                      └───────┬───────┘
                                              │ u_smooth
                                              ▼
                                      ┌───────────────┐
                                      │  Saturation   │  ±SERVO_MAX_LIMIT
                                      └───────┬───────┘
                                              │
                                              ▼
                                        servo + offset
```

Two blocks after the PID matter as much as the PID itself. The **low-pass filter** stops abrupt command changes from stripping servo gears; the **saturation** stops the controller asking for angles the steering cannot reach. Both are covered fully in Module 7.

---

## 11. The Tuning Recipe, In Order

Tuning three interacting gains at once is guesswork. Do it in this sequence and it becomes methodical. **Change one thing at a time and drive between every change.**

1. **Turn off everything clever.** Set `APEX_OFFSET` to 0. You are tuning the controller, not the racing line.
2. **Start with P only.** Set $K_i = 0$ and $K_d = 0.01$.
3. **Raise $K_p$** from something small — 0.015 is a good start — in steps of **0.002**. Stop when the car follows the line but has begun to oscillate slightly. That oscillation point is your reference.
4. **Raise $K_d$** gradually until the oscillation damps out. This is where you will find, as we did, that $K_d$ ends up near or above $K_p$.
5. **Add a trace of $K_i$** — 0.001 or 0.002, no more. Its only job is removing the small standing error in long bends. Too much and the waddling returns even with decay.
6. **Turn the racing line back on.** Restore `APEX_OFFSET` and adjust it for your track.

If the car is unstable at step 3 no matter how small $K_p$ gets, stop tuning and go back to [Module 4 Section 7](#7--the-one-line-fix). Check your endpoint sorting. We learned that the hard way.

---

## 12. Setting Your Own Numbers

You will notice in the published firmware:

```c
#define APEX_OFFSET   0.00f
#define KI_STEER      0.000f
```

**Zero is the neutral default, not a recommendation.** These two constants are the ones you change most often — they depend on the track layout, the surface grip, and how aggressively you want to run on a given day. Shipping them at zero means the code always starts from a known, calm, safe baseline. You dial them in before each run using the recipe above.

Everything else in the constant block is a measured property of *our* car and *our* track. Treat those as starting points and measure your own.

---

### ⏭️ Next Step: Driving Like a Racer

We now have a car that follows a line cleanly and exits corners without waddling. That is a good line follower. It is not yet a race car.

A race car does not wait to be pushed off line before reacting. It sees the corner coming, brakes before entering, and cuts to the inside.

Join us in **[Module 6: F1-Style Racing Algorithms](#module-6-f1-style-racing-algorithms-)**, where we stop reacting and start predicting.

---


# Module 6: F1-Style Racing Algorithms 🏁🧠

Welcome to Module 6! Taking the training wheels off.

Everything so far has been **reactive**: the car waits until it is off-line, then corrects. That is a perfectly good line follower and it will complete a lap. It will not be fast, because a reactive system is always one step behind the track.

A real driver does something different. They look ahead, recognise the corner before reaching it, brake on the straight, and take the shortest path through. This module builds all three of those behaviours.

---

## 1. Line Following vs Lane Centering

Our first vision code followed the single strongest Vector. It worked on straights and failed spectacularly in corners.

The reason is that in a bend, the two track edges no longer look alike. The inside edge foreshortens into a short steep segment; the outside edge stays long and sweeping. Whichever one the "main" Vector happened to be, the car would suddenly jump to the other — and the computed error would leap by twenty pixels in a single frame. The car twitched violently at exactly the moment it needed to be smooth.

The fix is conceptual before it is technical: **stop following a line, start centring in a lane.**

We already built the machinery in Module 4 — `AnalyzeTrack()` identifies a distinct left edge and right edge on every frame. The target is the midpoint between their tails:

$$Pos_{centre} = \frac{x_{tail,L} + x_{tail,R}}{2}$$

The car now tracks an abstraction — the middle of the road — that stays continuous through a corner even as the two edges change shape. No more jumping.

---

## 2. The Lookahead Principle

Each Vector gives us two points, and Module 4 taught us to tell them apart reliably. Now we put them to different uses:

* **The Tail** — largest Y, nearest the bumper.
* **The Head** — smallest Y, toward the horizon.

The rule we settled on is one every driving instructor teaches:

> **Look far, steer near.**

**Steer with the Tail.** Lateral error for the PID uses tail coordinates exclusively. Why not the Head, which sees further? Because of latency. As Module 5 explained, roughly 15–35 ms passes between seeing something and the wheels responding. Compute your position error against a point a metre and a half up the track and you will steer toward where the road *will* be — and turn in far too early. The Tail is the only honest answer to "where am I right now?"

**Predict with the Head.** Speed and corner detection use the overall geometry — the angle of the segments and their relative lengths — which is dominated by where the Heads sit. This tells you what is *about* to happen, which is exactly what you need for braking.

Two questions, two data sources. Mixing them up is what produced Early Apex.

---

## 3. Curvature From Asymmetry

Here is the trick that makes prediction possible, and it comes free with perspective.

Stand on a straight road and both edges recede symmetrically. Now stand at the entry to a left-hand bend: the **inside (left) edge curves away quickly** and its visible portion is short. The **outside (right) edge sweeps around** and stays long in view.

That length difference appears **before the car is off-centre**. It is a leading indicator.

We capture it as a normalised asymmetry:

$$A = \frac{L_{left} - L_{right}}{L_{left} + L_{right} + 1}$$

```cpp
float asymmetry = (LineL.length - LineR.length)
                / (LineL.length + LineR.length + 1.0f);
```

Reading it:

* $A < 0$ — left edge shorter → **left-hand corner**
* $A > 0$ — right edge shorter → **right-hand corner**
* $A \approx 0$ — **straight**

Dividing by the sum normalises the result to roughly −1…+1 regardless of how much track is visible, so it behaves the same whether you are looking down a long straight or into a tight bend. The `+ 1.0f` in the denominator is a guard: if both lines are momentarily lost, lengths are zero and this prevents a division by zero from producing `NaN` — and a single `NaN` will poison every downstream calculation silently.

---

## 4. Sensor Fusion for $\kappa$

Asymmetry is one clue. The **angle** of the segments relative to vertical is another — in a corner both edges lean. Neither is perfect alone: angle is noisy on short segments, asymmetry is unreliable when one edge is clipped by the frame edge.

So we fuse them:

$$\kappa_{raw} = (0.6 \times \theta_{mean}) + (1.6 \times A)$$

```cpp
float angleMean = (LineL.angle + LineR.angle) / 2.0f;
curvatureRaw = (angleMean * 0.6f) + (asymmetry * 1.6f);
```

The weights came from testing, not theory. Asymmetry gets more than twice the influence because it proved the earlier and more reliable indicator; the angle term mainly steadies the estimate when asymmetry is ambiguous.

Then we low-pass the result, because curvature should not change abruptly:

```cpp
lastKnownCurvature = (lastKnownCurvature * 0.5f) + (curvatureRaw * 0.5f);
```

This also gives us **curvature memory**. When the camera drops a frame, the estimate degrades gracefully instead of snapping to zero and unsettling the car.

---

## 5. Predictive Braking (Feed-Forward)

With $\kappa$ in hand, speed stops being a constant.

Reactive braking — slow down once you notice you are off-line — is always too late. **Feed-forward** control acts on the prediction, before the error exists:

$$V_{target} = V_{max} - |\kappa| \times (V_{max} - V_{corner}) \times K_{brake}$$

```cpp
float severity = fabsf(Car.curvature);
speedTarget = MAX_SPEED - (severity * (MAX_SPEED - CORNER_SPEED) * 1.2f);
if (speedTarget < CORNER_SPEED) speedTarget = CORNER_SPEED;
```

Our values:

| Constant | Value | Meaning |
|---|---|---|
| `MAX_SPEED` | 0.60 | Straight-line speed |
| `CORNER_SPEED` | 0.35 | Guaranteed floor in a bend |
| brake aggression | 1.20 | How hard curvature bites (inline) |

The floor matters. Without it, a hard corner could compute a target near zero and the car would stop dead mid-track. Below about 0.35 there is not enough momentum to carry through the bend anyway.

Because $\kappa$ rises while the car is still on the straight approaching the corner, **the braking happens before turn-in.** That is the entire point.

---

## 6. Speed Ramps and Traction Control

> 📌 **Status: designed and tested, not in the published firmware.** Our shipped `main.cpp` applies `speedTarget` directly. The ramps below were developed and validated separately and are the first upgrade we would make. They are described here so you can add them — the whole change is four lines.

Applying a speed target instantly is a mistake in both directions.

Jump from 0.35 to 0.60 on corner exit and the rear wheels break traction — they spin, the car goes nowhere, and worse, the electronic differential loses its grip on the chassis. Jump the other way and you get an abrupt weight transfer that upsets the car mid-entry.

So we ramp, **asymmetrically**:

```cpp
#define ACCEL_RATE   0.02f      /* gentle  — traction control */
#define BRAKE_RATE   0.10f      /* sharp   — corner entry     */

if (speedTarget > currentSpeed) currentSpeed += ACCEL_RATE;
else                            currentSpeed -= BRAKE_RATE;
```

Five times faster to slow down than to speed up. The reasoning is asymmetric because the consequences are:

* **Accelerating too fast** costs traction, which costs lap time and control.
* **Braking too slowly** costs you the corner entirely.

At 100 Hz, 0.02 per cycle means roughly a quarter second from corner speed to full speed — smooth, but not sluggish.

---

## 7. The Electronic Differential

A real car has a mechanical differential letting the outside wheel turn faster through a bend. Ours has two independently driven rear wheels, so we can do it in software — and do it better, by actively *helping* the car rotate.

$$V_{left} = V + u \times K_{diff} \qquad V_{right} = V - u \times K_{diff}$$

```cpp
#define DIFF_STRENGTH   0.17f

float mLeft  = currentSpeed + (filteredSteering * DIFF_STRENGTH);
float mRight = currentSpeed - (filteredSteering * DIFF_STRENGTH);
```

In a right-hand turn the steering command is positive, so the left (outside) wheel speeds up and the right (inside) wheel slows. The resulting torque difference yaws the chassis into the corner, and the front wheels have far less work to do.

The payoff is real: the same corner can be taken faster, and the steering servo works less hard — which, as Module 7 explains, is also a longevity benefit.

`DIFF_STRENGTH` is worth tuning carefully. Too low and you gain nothing. Too high and the car becomes twitchy on straights, because even small steering corrections start moving the rear. We landed on 0.17.

---

## 8. Apex Targeting

The last piece of racing behaviour. So far the car aims for the geometric centre of the lane, which is safe and slow. A racing driver aims for the **apex** — the inside of the corner — because a wider-radius path can be taken faster.

We do it by lying to the controller. Detect a corner, and shift the setpoint:

```cpp
#define APEX_OFFSET     0.00f    /* set per track; 12.0 is a good starting value */
float targetOffset = 0.0f;
if (Car.curvature > 0.35f) targetOffset = -APEX_OFFSET;
else if (Car.curvature < -0.35f) targetOffset = APEX_OFFSET;

error = (centerPos - CENTER_X) - targetOffset;
```

### ⚠️ Get the sign right

This is where it is easy to build a car that deliberately drives into the wall. The offset is **subtracted** from the error, so its sign is the *opposite* of the direction you want to go.

**Right-hand corner ($\kappa > 0.35$):** we want the car to move right, which needs a *positive* error. To increase the error, we must subtract a negative number.

$$\epsilon = Pos - Centre - (-12) = \epsilon_{natural} + 12 \quad \Rightarrow \quad \text{Offset} = -12.0$$

**Left-hand corner ($\kappa < -0.35$):** we want a *negative* error, so we subtract a positive number.

$$\epsilon = Pos - Centre - (+12) = \epsilon_{natural} - 12 \quad \Rightarrow \quad \text{Offset} = +12.0$$

If your car hugs the outside of every corner instead of the inside, you have the sign backwards. Flip it.

The threshold of 0.35 exists so the offset only engages in genuine corners. Without it, the car would drift off-centre on every slight camber change on a straight.

---

## 9. Single-Line Mode: Inventing the Missing Edge

In a tight bend, one edge leaves the frame entirely. Two lines become one, and the midpoint formula has nothing to work with.

The naive responses are both bad: hold the last known centre and the car flies straight on; treat the visible line as the centre and it drives directly onto the edge.

The right answer is to **reconstruct the edge you cannot see**, using the lane width you measured in Module 4:

$$C_v = \begin{cases}
\dfrac{x_{tail,L} + x_{tail,R}}{2} & \text{both edges visible} \\[2ex]
x_{tail,L} + \dfrac{W_{std}}{2} + \delta & \text{left edge only} \\[2ex]
x_{tail,R} - \dfrac{W_{std}}{2} - \delta & \text{right edge only}
\end{cases}$$

```cpp
else if (LineL.valid) {
    centerPos = LineL.tail.x + (TRACK_WIDTH_STD / 2.0f) + 5.0f;
}
else if (LineR.valid) {
    centerPos = LineR.tail.x - (TRACK_WIDTH_STD / 2.0f) - 5.0f;
}
```

The extra $\delta = 5.0$ px is a **safety bias**. Half the track width would place the car dead centre; the extra push moves it slightly *away* from the edge it can still see. When you are running on one piece of information, err toward the middle of the road.

We also slow down in this mode:

```c
#define SINGLE_LINE_SPEED   0.40f
```

Less information should mean less speed. That is true of cars and of engineers.

---

## 10. The Alternative We Rejected: Polynomial Regression

Honesty about a road not taken.

A more principled approach to all of this is to stop working with discrete segments and fit a **curve** to every detected point using least squares:

$$x(y) = a y^2 + b y + c$$

Each coefficient has a direct physical meaning: $c$ is lateral offset, $b$ is heading angle, $a$ is curvature. One fit would replace the asymmetry estimator, the angle fusion, *and* the endpoint sorting problem, all at once.

We built the maths and did not ship it, for one reason: **it needs points, and on a real track the points keep disappearing.** In exactly the situations where guidance matters most — tight bends, one edge out of frame, partial occlusion — the point cloud collapses to a handful of samples clustered together, and a quadratic fit through those is wildly unstable. Vector sorting plus asymmetry degrades gracefully. The polynomial does not.

That said, it is genuinely the better architecture once you have the sensor coverage to support it. Module 9 sets out how to build it properly, including the unit tests to write first.

---

### ⏭️ Next Step: Making It Survive

Our car now predicts corners, brakes before them, cuts to the apex, and helps itself rotate with the rear wheels. It is fast.

It is also, right now, capable of destroying itself. A servo asked for too much will burn a resistor. A car that loses sight of the track will accelerate into a wall at full speed. Speed without protection is just an expensive way to break things.

Join us in **[Module 7: Hardware Security & Robustness](#module-7-hardware-security--robustness-️)**, where we build the five-layer Servo Saver in full, add a watchdog, and make the car safe enough to actually race.

---


# Module 7: Hardware Security & Robustness 🛡️🔥

Welcome to Module 7! How to make your car bulletproof.

In Module 3 we installed three guard rails before the servo ever moved, and we promised the theory later. This is later. Here we build the complete **Servo Saver** — five layers, each targeting a specific physical failure mode — then add the watchdog and the fault handling that keep the whole car alive when something goes wrong at speed.

None of this makes the car faster. All of it makes the car *finish*.

---

## 1. The Three Ways a Servo Dies

Steering servos are the most failure-prone component on an NXP Cup car. They die in three distinct ways, and each needs a different defence.

**Jitter — death by heat.** The servo's internal H-bridge reverses direction every time the command changes sign. Feed it a signal that trembles around neutral and it reverses dozens of times a second, dissipating power internally on every switch. Nothing moves visibly. The electronics quietly cook. This is the most common failure and the least obvious — the only warning is a faint buzz and a warm case.

**Gear stripping — death by shock.** The gear train is plastic or soft brass. Command a step change from full left to full right and the motor delivers peak torque instantly into a stationary gearbox. Teeth shear. One violent command can do it.

**Stall current — death by current.** Ask for an angle the linkage cannot reach and the motor pushes against a hard stop forever. It stops rotating, back-EMF collapses, and current rises to the **stall current** — for our servo, around 2 A. That is the failure that burned R28, and here is the arithmetic once more:

$$P = R \cdot I^2 = 1\,\Omega \times (2\,\text{A})^2 = 4\text{ W}$$

against a component rated for roughly 0.25 W. Sixteen times over. There was never a chance.

Five software layers answer these three threats. They run in the order below, each operating on the output of the last.

---

## 2. Layer 1: Filtering Before the Loop

**Threat: jitter, at the source.**

The first layer is not in the servo code at all — it is in `AnalyzeTrack()`, and we built it back in Module 4.

Sun glare and track seams generate short parasitic Vectors. If those reach the controller, the computed error jumps, and the servo takes a hard swipe at nothing. The cheapest possible protection is to never let bad data enter the loop:

```cpp
float len = getLength(p0, p1);
if (len < MIN_LINE_LENGTH) {
    continue;                   /* noise — never reaches the PID */
}
```

> 💡 **The general principle:** filter at the earliest possible point. Every layer downstream of bad data has to work harder to undo it, and none of them can undo it perfectly.

---

## 3. Layer 2: The Deadband

**Threat: jitter from quantisation.**

Even with clean vision, the error will not sit still. The Pixy2 reports integer pixel coordinates, so a perfectly centred car produces a computed error that flickers: +0.2, −0.3, +0.1, −0.2. A textbook PID treats every one of those as a real error and issues a correction.

The result is a servo changing direction fifty times a second while the car drives dead straight. Invisible, inaudible except for a faint buzz — and fatal over a season.

The **deadband** declares a zone where error is defined to be zero:

```cpp
#define DEAD_BAND   2.00f

if (fabsf(error) < DEAD_BAND) {
    error = 0.0f;
    integral *= 0.8f;      /* bleed the integral too — see Module 5 §9 */
}
```

The effect is dramatic and immediately verifiable: **on a straight, the servo goes completely silent and stays cold.**

Choosing the width is a trade-off. Too narrow and jitter gets through. Too wide and the car develops genuine slop — it will wander within the deadband before correcting. 2.0 px out of a 78-px frame is about 2.5 % of the image, which we found to be the point where buzzing stops and tracking is still tight.

---

## 4. Layer 3: The IIR Smoothing Filter

**Threat: gear stripping.**

Even with valid, non-jittery commands, the PID can produce a genuine step — a real corner arriving suddenly, or an emergency correction. Sending that straight to the servo is a hammer blow to the gear train.

A **first-order IIR low-pass filter** turns every step into a ramp:

$$u_f[k] = \alpha \cdot u_f[k-1] + (1 - \alpha) \cdot u_{raw}[k]$$

```cpp
filteredSteering = (filteredSteering * 0.4f) + (rawSteering * 0.6f);
```

With $\alpha = 0.4$: each output is 40 % memory and 60 % new command. A step from 0.0 to 1.0 arrives as 0.60, then 0.84, then 0.94 — reaching the target in a few cycles rather than one. At 100 Hz that is a few tens of milliseconds, which is imperceptible to a driver and an enormous relief to a gearbox.

Two properties make this the right filter for the job:

* **It is one line and one variable.** No buffer, no history array.
* **It never overshoots.** The output always moves monotonically toward the input, which cannot be said of every smoothing scheme.

The car also *drives* better. The motion becomes organic rather than robotic, which improves tyre grip — abrupt steering inputs break front-end traction on a small chassis.

---

## 5. Layer 4: Amplitude Limit (Anti-Stall)

**Threat: stall current. This is the layer that saves the resistor.**

The controller has no idea your steering linkage has a physical limit. If the geometry stops at 0.50 and the PID asks for 0.80, the servo will spend the entire corner pushing against the chassis, drawing stall current the whole way.

The defence is a hard clamp, applied last, after everything else:

```cpp
#define SERVO_MAX_LIMIT   1.00f

if (filteredSteering >  SERVO_MAX_LIMIT) filteredSteering =  SERVO_MAX_LIMIT;
if (filteredSteering < -SERVO_MAX_LIMIT) filteredSteering = -SERVO_MAX_LIMIT;
```

### Finding your limit, safely

Our published value is 1.00, and that is **not** a value you should copy blindly.

Do it in this order:

1. **Start at 0.45.** Deliberately conservative — this is roughly where our linkage sat before we measured properly.
2. **With the car on blocks and motors disarmed**, command steering to the limit in both directions.
3. **Look at the wheels.** Do they touch the chassis, the body, or a wire? If yes, lower the limit and repeat.
4. **Listen.** A servo holding against a stop makes a distinct strained hum. If you hear it, you are already in stall.
5. **Raise in steps of 0.05**, repeating steps 2–4, until you find the true mechanical limit. Then back off one step and keep it.

We raised ours to 1.00 only after physically confirming the wheels clear everything at full lock. If yours do not, yours does not go to 1.00. There is no prize for a larger number.

---

## 6. Layer 5: Rate Limiting

**Threat: jitter, thermal.**

The K64F runs its control loop at several kilohertz if you let it. An analog servo expects a new command every 10–20 ms. Send commands ten times faster than that and its internal controller never settles — it is perpetually chasing a target that moved before it arrived, drawing current continuously.

One line fixes it:

```cpp
mDelay_DelayMs(10);
```

$$f_{loop} \approx \frac{1}{0.010} = 100\text{ Hz}$$

100 Hz is the sweet spot: fast enough that steering feels immediate, slow enough that the servo settles between commands. It is also, not coincidentally, the FTM2 PWM frequency we chose in Module 3 — one control decision per PWM frame, which is exactly right.

> ⚠️ **This delay is load-bearing.** It looks like the most deletable line in the file. Someone optimising for responsiveness will remove it, the car will feel marginally sharper for one session, and the servo will die. Comment it in your own code so nobody removes it by accident.

---

## 7. The Watchdog

Servo protection keeps the steering alive. This keeps the car alive.

If the camera loses the track entirely — the car has left the surface, the lighting failed, a wheel lifted — the last computed steering angle keeps being applied and the motors keep their last speed. The car exits the track at full speed in a straight line.

A **watchdog** counts consecutive frames with no valid line and cuts power when the count is too high:

```cpp
#define LOST_TIMEOUT   10        /* 10 cycles × 10 ms = 100 ms */

if (!LineL.valid && !LineR.valid) lostCounter++;
else                              lostCounter = 0;

bool emergencyStop = (lostCounter > LOST_TIMEOUT);

if (emergencyStop) {
    speedTarget = 0.0f;
    error = 0.0f;          /* release the servo to centre */
    pixy.setLED(255, 0, 0);
}
```

Three details matter.

**Why 100 ms.** A single dropped frame is normal — a shadow, a seam, a bump. Stopping on one would make the car undrivable. Ten consecutive failures is not noise; it means the track is genuinely gone. At racing speed the car covers a short, survivable distance in 100 ms.

**Why the error is zeroed too.** Cutting the motors is not enough. Without this, the servo stays locked at its last angle, holding under load with nothing to do — the exact stall condition Layer 4 exists to prevent.

**Why the counter resets on any valid line.** A single good frame proves the car is still on track.

---

## 8. Curvature Memory

The watchdog handles total loss. Brief dropouts need something gentler.

If curvature snapped to zero on every missed frame, the car would twitch straight mid-corner. Instead we hold the last estimate:

```cpp
else {
    curvatureRaw = lastKnownCurvature;    /* nothing visible — coast on memory */
}
lastKnownCurvature = (lastKnownCurvature * 0.5f) + (curvatureRaw * 0.5f);
```

The car keeps behaving as though the corner it was in is still there, because it almost certainly is. The low-pass then decays that belief naturally if data does not return, and after ten frames the watchdog takes over anyway. Three tiers: fresh data, remembered data, stop.

---

## 9. Resetting State When Disarmed

A subtle failure that will bite you on the second day of testing.

When the arming switches are released, cutting motor duty is not enough. Every piece of accumulated state is still there — the integral, the smoothing filter's memory, the current speed, the lost-frame counter. Re-arm the car and it acts on a snapshot of a situation that ended minutes ago, and it lurches.

```cpp
else
{
    mTimer_SetMotorDuty(0.0f, 0.0f);
    integral         = 0.0f;
    filteredSteering = 0.0f;
    currentSpeed     = 0.0f;
    lostCounter      = 0;
}
```

**Rule: anything that accumulates must be resettable, and disarming must reset it.**

---

## 10. Overcurrent Cut-Out

The drive motors deserve the same protection as the servo.

`PTB1` (`ADC0_SE9`) carries the MC33887's current feedback, as introduced in [Module 3 Section 12](#12-reading-motor-current-on-ptb1). A stalled drive motor — wheel jammed against a barrier, car wedged, gearbox seized — draws far more current than one spinning freely, and it will draw it indefinitely.

The logic is the watchdog pattern applied to current:

1. Sample `ADC0_SE9` once per loop.
2. Low-pass it — motor current is electrically noisy and a single sample means little.
3. If the filtered value exceeds a threshold for several consecutive cycles, cut motor duty and latch into an error state.
4. Signal it. Red LED, and require a disarm-rearm cycle to clear.

Use *consecutive cycles*, not a single reading. Inrush current at startup will trip a naive threshold instantly.

> ⚠️ **Status: this one is unfinished on our car.** We validated the pin and the ADC path but never completed the cut-out logic before the deadline. It is the highest-value safety item still outstanding, and it is a good first contribution for whoever picks this project up.

---

## 11. Reading the H-Bridge Fault Pins

Remember `PTB16` and `PTB17` — the pins we fought UART0 for in Module 2? This is what they are for.

The MC33887 monitors itself for overtemperature, undervoltage and short circuits, and reports on these two lines. They cost nothing to read:

```cpp
bool faultA = (GPIOB->PDIR & (1U << 16)) == 0;   /* active low */
bool faultB = (GPIOB->PDIR & (1U << 17)) == 0;

if (faultA || faultB) {
    mTimer_SetMotorDuty(0.0f, 0.0f);
}
```

The driver knows it is in trouble before any software heuristic could infer it. Listening is free.

---

## 12. The Ultrasonic Obstacle Stop

Competition requirement, not optional: after a valid lap the car must stop within 10 cm of a white obstacle.

The sensor is a standard ultrasonic pair on `PTB10` (trigger) and `PTB11` (echo) — the same `PTB11` we nearly wasted on a switch back in Module 2.

The measurement is time-of-flight:

1. Pulse `PTB10` high for 10 µs.
2. The sensor emits a burst and raises `PTB11`.
3. Measure how long `PTB11` stays high.
4. Distance in cm ≈ echo time in µs ÷ 58.

Two practical notes. Use a hardware timer, not a busy-wait loop, or you will block the control loop for milliseconds at a time. And require several consecutive readings below threshold before stopping — ultrasonic sensors produce spurious short readings, and a false stop mid-lap is a wasted run.

---

## 13. Battery and Bench Safety

The car is not the only thing that can be damaged.

**LiPo batteries.** A 7.4 V LiPo stores real energy and fails energetically. Charge and store in a **fire-resistant LiPo bag**, every time. Never charge unattended. A pack that is swollen, punctured or has been deeply discharged is finished — isolate it and take it to proper battery recycling. Do not put it in a bin.

**Bench discipline.**

* **First power-up of any new build: motors disarmed.** Verify with a multimeter before anything can move.
* **Car on blocks** for every first run of new firmware. Wheels off the ground.
* **Start slow.** Reduce `MAX_SPEED` to 0.30 for the first laps on any new algorithm. Raise it once you trust it.
* **Keep a hand on the arming switch.** It is your emergency stop and it is faster than any watchdog.
* **Label your batteries** with charge cycles and date. A tired pack sags under load and produces electrical faults that look exactly like software bugs.

---

## 14. ✅ The Full-Lap Checklist

Run this before every session. It takes two minutes and has caught real problems for us more than once.

**Before power on**

- [ ] Battery charged, not swollen, securely mounted
- [ ] All connectors seated; nothing can reach a wheel or the drivetrain
- [ ] Camera lens clean and mount tight
- [ ] Arming switches in the off position

**Power on, car on blocks**

- [ ] MCU cool after two minutes idle (if warm → pin conflict, [Module 2 §4](#4--conflict-1-ethernet-owns-your-motor-pins))
- [ ] Pixy2 LED green — camera detecting the track
- [ ] Servo silent and centred at rest (if buzzing → deadband, §3)
- [ ] Steering sweeps freely, no contact at full lock (if contact → limit, §5)
- [ ] Motors respond to arming and stop cleanly on disarm

**On track**

- [ ] `MAX_SPEED` reduced for the first laps of new firmware
- [ ] Watchdog verified: lift the car off the track, motors must stop within ~100 ms
- [ ] Hand on the arming switch for the whole run

**After the session**

- [ ] Servo case cool to the touch (if hot → something is wrong, do not run again)
- [ ] Battery removed and stored in its bag
- [ ] Note what you changed and what happened — future you will need it

---

### ⏭️ Next Step: The Whole Thing, In One Place

Every subsystem now exists: pin routing, PWM, vision with sorted endpoints, a decaying PID, predictive racing logic, and five layers of protection.

Join us in **[Module 8: The Complete Firmware, Line by Line](#module-8-the-complete-firmware-line-by-line-)**, where we put it all together and walk through the finished code with every constant traced back to the module that justified it.

---


# Module 8: The Complete Firmware, Line by Line 📄🔍

Welcome to Module 8! Everything is built. Now we assemble it.

This module walks the finished `main.cpp` top to bottom. Nothing here is new — every decision was justified in an earlier module, and every constant carries a reference back to where it came from. Think of this as the map that turns seven modules of theory into one file you can compile.

The complete source is in [`code/nxpcup_ARC_c++.cpp`](code/nxpcup_ARC_c++.cpp), with the pin routing in [`code/pin_mux.c`](code/pin_mux.c). The full MCUXpresso project, including the ARC framework and the Pixy2 library, is under [`project/`](project/).

---

## 1. File Layout and Includes

The file opens with the C/C++ border from Module 2:

```cpp
extern "C" {
#include <stdio.h>
#include <math.h>
#include "board.h"
#include "pin_mux.h"
#include "MK64F12.h"
#include "Modules/mTimer.h"
#include "Modules/mCpu.h"
#include "Modules/mSwitch.h"
#include "Modules/mSpi.h"
#include "Modules/mDelay.h"
}

#include "Pixy/Pixy2SPI_SS.h"
```

Every C driver sits inside `extern "C"`. Every C++ header sits outside. Get this wrong and the linker fails with a message that points nowhere — [Module 2 Section 1](#1-two-traps-before-you-compile-anything).

---

## 2. The Constant Block

Every tunable lives at the top of the file. Nothing is buried in the logic.

| Constant | Value | Purpose | Justified in |
|---|---|---|---|
| `MIN_LINE_LENGTH` | 12.0 | Reject glare and seams | [M4 §8](#8-rejecting-glare-with-the-euclidean-norm) |
| `SCREEN_W` | 78.0 | Real Pixy2 frame width | [M4 §3](#3-️-the-resolution-lie) |
| `CENTER_X` | 37.0 | Measured optical centre | [M4 §12](#12-calibrating-center_x-and-track-width) |
| `TRACK_WIDTH_STD` | 44.22 | Measured lane width, in px | [M4 §12](#12-calibrating-center_x-and-track-width) |
| `MAX_SPEED` | 0.60 | Straight-line speed | [M6 §5](#5-predictive-braking-feed-forward) |
| `CORNER_SPEED` | 0.35 | Guaranteed floor in a bend | [M6 §5](#5-predictive-braking-feed-forward) |
| `SINGLE_LINE_SPEED` | 0.40 | Reduced speed on one edge | [M6 §9](#9-single-line-mode-inventing-the-missing-edge) |
| `KP_STEER` | 0.04 | Proportional gain | [M5 §11](#11-the-tuning-recipe-in-order) |
| `KD_STEER` | 0.040 | Derivative gain — beats latency | [M5 §8](#8-️-why-k_d--k_p-here) |
| `KI_STEER` | 0.00 | Integral gain — set per track | [M5 §12](#12-setting-your-own-numbers) |
| `APEX_OFFSET` | 0.00 | Racing line — set per track | [M6 §8](#8-apex-targeting) |
| `DIFF_STRENGTH` | 0.17 | Electronic differential | [M6 §7](#7-the-electronic-differential) |
| `DEAD_BAND` | 2.00 | Anti-jitter zone | [M7 §3](#3-layer-2-the-deadband) |
| `SERVO_MAX_LIMIT` | 1.00 | **Measure yours** — anti-stall | [M7 §5](#5-layer-4-amplitude-limit-anti-stall) |
| `SERVO_OFFSET` | −0.1 | Mechanical trim | [M3 §9](#9-finding-servo-zero-direction-and-channel) |
| `LOST_TIMEOUT` | 10 | Watchdog, ≈100 ms | [M7 §7](#7-the-watchdog) |

A few values live inline rather than as named constants: the integral decay factor `0.90`, its saturation limit `0.15`, the deadband bleed `0.8`, the servo smoothing `0.4 / 0.6`, the curvature fusion weights `0.6 / 1.6`, the apex threshold `0.35`, the brake aggression `1.2`, and the loop delay `10` ms. Promoting them to `#define`s is a worthwhile first tidy-up.

Three of these are **not** transferable to your car. `CENTER_X` and `TRACK_WIDTH_STD` depend on how your camera is mounted. `SERVO_MAX_LIMIT` depends on your steering geometry and can destroy hardware if copied. Measure all three.

---

## 3. Data Structures

Three small structs carry everything:

```cpp
typedef struct { float x, y; } Point_t;
typedef struct { Point_t head, tail; float length, angle; bool valid; } LineData_t;
typedef struct { float curvature; } CarState_t;
```

`LineData_t` deserves a note. It carries `head` and `tail` as named fields rather than raw endpoint pairs, so no code downstream of `AnalyzeTrack()` ever has to think about which Pixy endpoint was which. The question is answered once, at the boundary.

That is a design principle worth stealing: **resolve ambiguity where the data enters, so the rest of your program cannot reintroduce it.**

---

## 4. `AnalyzeTrack()` in Full

The perception function. Five jobs, in order.

```cpp
void AnalyzeTrack(Pixy2SPI_SS &pixy, LineData_t *left, LineData_t *right) {

    pixy.line.getAllFeatures(LINE_VECTOR, 1);

    int nb = pixy.line.numVectors;          /* the count — NOT the return value */

    left->valid = false; left->length = 0; right->valid = false; right->length = 0;
    int bestLeftY = -1, bestRightY = -1;

    if (nb > 0) {
        for (int i = 0; i < nb; i++) {
            float x0 = pixy.line.vectors[i].m_x0; float y0 = pixy.line.vectors[i].m_y0;
            float x1 = pixy.line.vectors[i].m_x1; float y1 = pixy.line.vectors[i].m_y1;

            float len = sqrtf(powf(x1 - x0, 2) + powf(y1 - y0, 2));

            if (len < MIN_LINE_LENGTH) {
                continue;
            }

            float mx = (x0 + x1) / 2.0f;
            float my = y0;

            if (mx < CENTER_X) {
                if (my > bestLeftY) {
                    left->tail = {x0, y0}; left->head = {x1, y1};
                    left->length = len;
                    left->angle  = getAngle(left->head, left->tail);
                    left->valid  = true; bestLeftY = my;
                }
            } else {
                if (my > bestRightY) {
                    right->tail = {x0, y0}; right->head = {x1, y1};
                    right->length = len;
                    right->angle  = getAngle(right->head, right->tail);
                    right->valid  = true; bestRightY = my;
                }
            }
        }
    }
}
```

Reading it as five steps:

1. **Read everything, then read the count separately.** `getAllFeatures()` fills the buffer; `numVectors` says how full it is. Conflating the two is the [Module 4 §5](#5--the-bug-that-cost-us-months) bug.
2. **Invalidate first.** Both edges are marked invalid before the loop. A stale `valid` flag from the previous frame is worse than no data at all.
3. **Filter.** Segments shorter than `MIN_LINE_LENGTH` are glare or seams and never reach the controller ([M4 §8](#8-rejecting-glare-with-the-euclidean-norm)).
4. **Classify.** Midpoint X against `CENTER_X` splits left from right.
5. **Select, winner-takes-all.** Keep only the candidate with the largest Y — nearest the bumper — per side ([M4 §9](#9-left-right-and-winner-takes-all)).

Everything downstream trusts this function completely. That is why it does the paranoid work.

---

## 5. The Main Loop in Full

Nine stages, each mapping to a module.

**Stage 1 — Perceive.**
```cpp
AnalyzeTrack(pixy, &LineL, &LineR);
```

**Stage 2 — Watchdog** ([M7 §7](#7-the-watchdog)).
```cpp
if (!LineL.valid && !LineR.valid) lostCounter++;
else                              lostCounter = 0;
bool emergencyStop = (lostCounter > LOST_TIMEOUT);
```

**Stage 3 — Predict curvature** ([M6 §3](#3-curvature-from-asymmetry)–4). Both edges → asymmetry fusion. One edge → its angle plus a bias. Neither → last known value. Then low-pass.

**Stage 4 — Locate the lane centre** ([M6 §9](#9-single-line-mode-inventing-the-missing-edge)). Midpoint if both edges, reconstruction with lane width if one, last valid position otherwise.

**Stage 5 — Apply the racing line** ([M6 §8](#8-apex-targeting)).
```cpp
float targetOffset = 0.0f;
if (Car.curvature > 0.35f) targetOffset = -APEX_OFFSET;
else if (Car.curvature < -0.35f) targetOffset = APEX_OFFSET;

error = (centerPos - CENTER_X) - targetOffset;
```

**Stage 6 — Deadband** ([M7 §3](#3-layer-2-the-deadband)). Zero the error and bleed the integral inside the tolerance band.

**Stage 7 — Speed** ([M6 §5](#5-predictive-braking-feed-forward)). Emergency stop → 0. Single line → `SINGLE_LINE_SPEED`. Otherwise scaled by curvature, with `CORNER_SPEED` as a hard floor. The asymmetric ramps of [M6 §6](#6-speed-ramps-and-traction-control) are not in this build and are the natural next addition.

**Stage 8 — PID with decay** ([M5 §7](#7-integral-decay-i_k--090i_k-1--epsilon_k-k_i)).
```cpp
float P = error * KP_STEER;
float D = (error - prevError) * KD_STEER;

integral = integral * 0.90f;            /* decay before accumulating */
integral += error * KI_STEER;

if (integral >  0.15f) integral =  0.15f;
if (integral < -0.15f) integral = -0.15f;

float rawSteering = P + D + integral;
prevError = error;
```

**Stage 9 — Actuate.** Smooth, saturate, differential, servo, LED, delay.
```cpp
filteredSteering = (filteredSteering * 0.4f) + (rawSteering * 0.6f);

if (filteredSteering >  SERVO_MAX_LIMIT) filteredSteering =  SERVO_MAX_LIMIT;
if (filteredSteering < -SERVO_MAX_LIMIT) filteredSteering = -SERVO_MAX_LIMIT;

/* ... arming check, differential, motor duty ... */

mTimer_SetServoDuty(1, -filteredSteering + SERVO_OFFSET);

mDelay_DelayMs(10);
```

Note the minus sign on the servo command ([M3 §9](#9-finding-servo-zero-direction-and-channel)) and the delay that must never be deleted ([M7 §6](#6-layer-5-rate-limiting)).

---

## 6. Build, Flash, Drive

**Build.** Import `project/MK64F12_Project` into MCUXpresso with the FRDM-K64F SDK installed. Everything is already in place — the ARC framework, the Pixy2 library, our `pin_mux.c` and the main file. Confirm the main file is compiled as C++.

**Flash.** Connect the J-Link to the JTAG header and start a debug session. USB will not work ([M2 §0](#0-setting-up-your-workshop)).

**First run, on blocks.**

1. Power on with both arming switches off.
2. Watch the Pixy2 LED. Green means it sees the track. Red means it does not — check lighting and lens.
3. Arm steering only (SW3). Move a line in front of the camera; the servo should follow smoothly and silently.
4. Arm the motors (SW1 + SW2). Wheels should spin, and slow when you present a curved line.
5. Disarm. Everything must stop immediately.

**First run, on track.** Drop `MAX_SPEED` to 0.30. Complete three clean laps. Then raise it in steps of 0.05, and re-run the Module 7 checklist between each step.

**If the blue LED is on all the time**, the car is only ever seeing one edge. Check `numVectors` first ([M4 §7](#7--the-one-line-fix)) before touching a single gain. We are still saying this because we wish someone had said it to us.

---

### ⏭️ Next Step: The Roads We Did Not Finish

The car works. It is fast, it is safe, and it finishes laps.

It is also, architecturally, a reactive controller with some clever prediction bolted on. There are better ways to do this, and we mapped several of them without having time to build them.

Join us in **[Module 9: Where This Goes Next](#module-9-where-this-goes-next-)**, where we hand over the plans — polynomial track modelling, adaptive control with the gyroscope, and two entirely different approaches on two other NXP boards.

---


# Module 9: Where This Goes Next 🔭🚀

Welcome to Module 9, the last one.

Everything up to here is finished work — built, debugged, raced. This module is different. These are the roads we surveyed and did not have time to walk. The mathematics is worked out, the implementation is planned, and each one is described precisely enough that you can pick it up and build it.

If you are the next person on this project, this is your inbox.

---

## 1. Road 1: Modelling the Track as a Curve

Our perception treats the track as two straight segments. Real tracks are curves, and a straight-line approximation is a real limitation — especially on long, gentle bends where the segments barely lean.

The better model fits a curve through every detected point. In the camera frame, with Y as depth and X as lateral position:

$$x(y) = a\,y^2 + b\,y + c$$

Each coefficient means something physical, which is what makes this beautiful:

| Coefficient | Meaning | Replaces |
|---|---|---|
| $c$ | Lateral offset at $y = 0$ | The centre-position calculation |
| $b$ | Heading angle relative to the track | The angle term in curvature fusion |
| $a$ | Curvature intensity ($R \approx 1/2a$) | The asymmetry estimator |

One fit yields all three, from the same data, with no ordering ambiguity — the sorting problem from Module 4 simply cannot occur, because points are points.

### The mathematics

Given $N$ points $(x_i, y_i)$, solve the least-squares system:

$$Y = M \cdot \Theta \qquad \Rightarrow \qquad \Theta = (M^T M)^{-1} M^T Y$$

where $Y$ is the vector of $x_i$, $M$ is the matrix of powers of $y_i$, and $\Theta = [a, b, c]^T$.

For a quadratic, $M^T M$ is only 3×3, which means this is genuinely tractable on a Cortex-M4 with an FPU.

---

## 2. Road 1 Continued: Implementing It on the MCU

Build it in this order. **Do not move to step $N+1$ until step $N$ passes its test.**

**Step 1 — A tiny matrix library.** `Matrix3x3` and `Vector3` types, matrix-vector multiply, and 3×3 inversion via the explicit determinant formula. Cramer's rule is fine at this size and avoids implementing Gaussian elimination.

**Step 2 — `PolyFit()`.** Signature:

```c
void PolyFit(Point_t points[], int n, float *a, float *b, float *c);
```

It builds the sums $\sum y^2$, $\sum y^3$, $\sum y^4$, $\sum x$, $\sum xy$, $\sum xy^2$, fills $M^T M$ and $M^T Y$, inverts, multiplies.

**Step 3 — Unit tests, before any hardware.** Non-negotiable, and easy:

* Three collinear points at $x = 0$ → expect $a \approx 0$, $b \approx 0$, $c \approx 0$.
* Points on $x = y^2$ → expect $a \approx 1$, $b \approx 0$, $c \approx 0$.
* Points on $x = 5$ → expect $a \approx 0$, $b \approx 0$, $c \approx 5$.
* **Degenerate input:** all points at the same $y$. $M^T M$ is singular. Confirm you detect this and bail out rather than returning `NaN`.

That last one is the failure mode that will actually happen on a track — a nearly horizontal line gives you exactly that degeneracy.

**Step 4 — Feed it real points.** Modify `AnalyzeTrack()` to collect all valid points into a `Point_t cloud[10]` instead of reducing to head and tail.

**Step 5 — Swap it in, one variable at a time.** Replace only the PID's `error` input with $c$. Leave curvature on the old estimator. Drive a regression test — the car must follow the line at least as well as before. Only then replace curvature with $a$.

> ⚠️ **The reason we did not ship this** ([Module 6 §10](#10-the-alternative-we-rejected-polynomial-regression)) is worth repeating: the fit needs a healthy spread of points, and on a real track lines vanish constantly. Before replacing anything, instrument the code to log how many valid points you actually get per frame, in corners, at speed. If the answer is often fewer than five, the polynomial will be less stable than what you already have.

---

## 3. Road 2: Adaptive Control With the IMU

Every controller in this project is **open-loop with respect to the chassis**. We command a steering angle and assume the car turns. On a slippery surface it does not — it understeers, and nothing in the code notices.

The RDDRONE board has a gyroscope. Using it closes that loop.

**Model Reference Adaptive Control (MRAC)** compares what the car *should* be doing against what it *is* doing.

**Step 1 — Predict.** From the kinematic bicycle model, with wheelbase $L \approx 0.26$ m:

$$\omega_{ref} = \frac{V}{L}\tan(\delta_{servo})$$

**Step 2 — Measure.** Read the gyroscope's Z axis: $\omega_{mes}$.

**Step 3 — Compare.** $e(t) = \omega_{mes}(t) - \omega_{ref}(t)$. Non-zero means the car is not doing what it was told — it is sliding.

**Step 4 — Adapt.** Adjust the differential gain in response:

$$K_{diff}(t+1) = K_{diff}(t) - \gamma \cdot e(t) \cdot \text{sgn}(\delta)$$

```c
if (fabsf(err) > SLIP_TOLERANCE) {
    DIFF_STRENGTH += 0.001f * sgn(err);   /* not turning enough — push harder */
} else {
    DIFF_STRENGTH = 0.17f;                /* back to nominal */
}
```

The car now tunes itself. Understeering into a corner, it automatically increases rear-wheel differential to help rotate. On a grippier surface it backs off. This is the single biggest performance idea in this document.

---

## 4. Road 2 Continued: Getting the IMU Talking

Do this in a **separate blank project**. Do not risk breaking working car firmware while learning a new bus.

1. **Configure I2C0** on `PTE24` (SCL) and `PTE25` (SDA) at 400 kHz. Both are open-drain and need pull-ups — the pin configuration is already in `pin_mux.c` (`BOARD_InitACCELPins`).
2. **Write `I2C_ReadRegister(address, reg)`** and read `WHO_AM_I`. It returns a fixed value — `0xC7` for the FXOS8700. If you do not see it, stop and fix the bus. Nothing else will work until this does.
3. **Read the gyroscope axes** as raw `int16` and convert to degrees per second using the datasheet sensitivity — for example 0.061 mdps/LSB.
4. **Calibrate zero.** At startup, with the car stationary, average 100 samples and store the result as an offset. Subtract it from every subsequent reading. Skip this and your gyro will report a slow constant rotation while sitting still, and the MRAC loop will chase it forever.

One useful detail we found: `mGyro.c` calls `iI2C_Config()`, which configures the pins for the accelerometer and magnetometer as well. All three devices share the bus. Get one talking and you have got all three.

---

## 5. Road 3: Learning to Drive Instead of Being Told

A completely different philosophy: instead of writing an algorithm, train a network to imitate a good driver. This is **behavioural cloning**, and a teammate proved the hardware pipeline for it on the **FRDM-MCXN947**.

The hard part is not the neural network. It is getting images off a camera without saturating the processor.

**The problem.** The MCX N947 has no dedicated camera port (no CSI peripheral).

**The solution.** Emulate one. The **FlexIO** module is configurable enough to mimic the OV7670's parallel interface (`PCLK`, `HREF`, `VSYNC`, 8 data bits), and the **SmartDMA** coprocessor moves pixels from FlexIO straight into RAM. CPU involvement: zero. `CTIMER2` generates the 12 MHz master clock the sensor needs.

The architecture is event-driven — the main loop polls a flag that SmartDMA raises when a complete frame has landed. That leaves the Cortex-M33 and the eIQ Neutron NPU free for inference.

**Why the OV7670 rather than a smart camera?** Deliberately, for the learning. A Raspberry Pi or an OpenMV would move the whole problem off the microcontroller. The OV7670 forces you to build the entire acquisition pipeline yourself, which is the point of the exercise.

**The remaining work:**

1. **Collect data.** Drive laps under the PID from Module 5 and capture image/steering pairs via **FreeMASTER**. Thousands of them, in varied lighting.
2. **Train.** Two approaches, both viable:
   * *Classification* with eIQ Portal — sort images into left/centre/right, train MobileNet, quantise to INT8, export to the NPU. Simple, and the output is coarse.
   * *Regression* with TensorFlow/Keras — a CNN in the style of NVIDIA's end-to-end model, ending in a single `Dense(1)` neuron with no activation, trained on MSE. Continuous steering output, much smoother.
3. **Deploy** to the Neutron NPU and run it alongside the classical controller as a safety fallback.

**The honest lesson from this axis:** an embedded AI project is roughly 80 % data engineering. The network is the easy part.

---

## 6. Road 4: Model-Based Design and MPC

A third axis explored the **S32K144** with MATLAB/Simulink and NXP's **Model-Based Design Toolbox**, and it worked well.

Instead of writing C, you build the control loop as a Simulink block diagram, simulate it, and generate embedded C automatically. Three MBDT blocks did most of the work: MCU configuration, PWM output, and a quadrature decoder reading a wheel encoder.

That gave us something the CUPK64 car never had: **true closed-loop speed control**. Our main car commands a duty cycle and hopes; with an encoder you measure actual wheel speed and regulate it. Uphill, on carpet, with a flat battery — the car holds the speed you asked for.

**Where it leads.** Simulink's Automated Driving Toolbox includes a **Lane Keeping Assist** block implementing **Model Predictive Control**. MPC does what a PID fundamentally cannot: it holds an internal model of the car, predicts several steps into the future, and optimises the command sequence subject to explicit constraints.

We validated it in simulation. Deploying it needs three things: a dynamic model matched to our chassis (wheelbase, mass, small-scale tyre behaviour), real-time lane curvature and lateral deviation from the perception system, and confirmation that the S32K144 can carry the computational load.

---

## 7. Pure Pursuit: The Missing Middle Step

Between PID and MPC sits a geometric controller that is much simpler than either and better than a PID at speed: **Pure Pursuit**.

Instead of correcting lateral error, it picks a target point a fixed **lookahead distance** ahead on the path and computes the steering angle of the circular arc that reaches it. That is the whole algorithm — a handful of trigonometry, no gains to tune beyond the lookahead distance.

It handles high speed better than a PID because the lookahead distance can scale with velocity: look further ahead when moving faster, exactly as a human driver does. It is also the natural reference controller for generating clean training data for Road 3.

If you only build one thing from this module, build this one. It is an afternoon of work and an immediate improvement.

---

## 8. Mechanical Work Still Owed

Not everything left over is software.

Our camera is bolted rigidly to the chassis, so every bump transmits straight into the sensor. CMOS sensors use a **rolling shutter** — the image is read out row by row rather than all at once — so vibration during readout skews the image. Straight lines come out bent, and the perception code faithfully steers toward a corner that does not exist.

The fix is a **3D-printed camera mount with silentblocs** — small rubber isolators between mount and chassis. Model it in CAD, print it, and tune the pitch angle while you are at it: more downward tilt gives more precise near-field tracking, less tilt sees further ahead for prediction. The angle is a genuine engineering trade-off between Module 6's two needs, and it deserves an experiment.

---

## 9. Closing: What We Would Do Differently on Day One

If we started this project again tomorrow, six things would change:

1. **Verify the sensor's actual output format before writing any algorithm.** The Pixy2 resolution error ([M4 §3](#3-️-the-resolution-lie)) and the endpoint ordering bug ([M4 §5](#5--the-bug-that-cost-us-months)) were both failures to check what we were really being given. Print your raw inputs and stare at them before you trust them.
2. **Write the safety limits before the first movement.** R28 burned because protection was a reaction. Three lines of clamping, written first, would have saved a component and a week.
3. **Read the whole `pin_mux.c` before running anything.** The FRDM defaults were hostile from the first boot. Twenty minutes of reading would have saved the overheating that opened the project.
4. **Instrument early, with LEDs not `printf`.** We spent weeks tuning a controller that was being fed the wrong number. A single status LED reflecting the sign of the error would have exposed it in an afternoon.
5. **Test each layer in isolation.** Our worst debugging sessions all involved three unverified subsystems at once. Bring up perception with the motors disarmed. Bring up steering with the camera disconnected. Combine only what you have proved.
6. **Write it down the same day.** Every report in `reports/` was written while the problem was fresh, and this tutorial exists only because of them. Weeks later, you remember that something broke — not the register value that fixed it.

---

## 🏁 Thank You

This repository is the record of one team's season: what worked, what burned, and what we would tell our past selves. It exists because the teams before us left notes, and because we wanted to leave better ones.

If it saves you a burnt resistor or a week of tuning a controller that was never the problem, it has done its job.

Now go build something faster than ours.

---


# Appendix A: Full Pin Map Reference 📌

Every pin, in one table. Print it and keep it with the car.

| Subsystem | Pin | Configuration | Role |
|---|---|---|---|
| **Motor & H-Bridge** | `PTC1` | `ALT4` (FTM0_CH0) | PWM forward (IN1) |
| | `PTC4` | `ALT4` (FTM0_CH3) | PWM reverse (IN2) |
| | `PTA15` | GPIO output | Motor direction (D1_MA) |
| | `PTA16` | GPIO output | Driver disable (D1_MB) |
| | `PTA17` | GPIO output | H-bridge enable (EN_MOT) |
| | `PTB16` | GPIO input | Fault status A — *UART0 conflict resolved* |
| | `PTB17` | GPIO input | Fault status B — *UART0 conflict resolved* |
| | `PTB1` | `ALT0` (ADC0_SE9) | Motor current sense (I_MB) |
| **Pixy2 (SPI1)** | `PTD4` | `ALT2` (SPI1_PCS0) | Chip select |
| | `PTD5` | `ALT2` (SPI1_SCK) | Clock |
| | `PTD6` | `ALT2` (SPI1_MOSI) | MCU → camera |
| | `PTD7` | `ALT2` (SPI1_MISO) | Camera → MCU |
| **Servos** | `PTB18` | `ALT3` (FTM2_CH0) | Servo channel 0 |
| | `PTB19` | `ALT3` (FTM2_CH1) | Servo channel 1 — *steering on our car* |
| **Ultrasonic** | `PTB10` | GPIO output | Trigger |
| | `PTB11` | GPIO input, IRQ | Echo |
| **Switches** | `PTC9` | GPIO input, pull-up | SW1 — motor arm |
| | `PTC10` | GPIO input, pull-up | SW2 — motor arm |
| | `PTC11` | GPIO input, pull-up | SW3 — steering arm |
| | `PTC12` | GPIO input, pull-up | SW4 — spare |
| **Status LEDs** | `PTB21` | GPIO output | Blue |
| | `PTB22` | GPIO output | Red |
| | `PTE26` | GPIO output | Green |
| **IMU (I2C0)** | `PTE24` | `ALT5` (I2C0_SCL) | Clock, open drain |
| | `PTE25` | `ALT5` (I2C0_SDA) | Data, open drain |
| **Debug** | `PTA2` | `ALT7` | SWO trace output |

**Deliberately not configured in `pin_mux.c`:** `PTD4`–`PTD7` and `PTB18`/`PTB19`. The ARC drivers `iSpi.c` and `iFlextimer.c` mux those themselves when they open. See [Module 2 §10](#10-what-is-not-in-this-file).

**Deleted from the generated file:** `BOARD_InitENETPins()`, `BOARD_InitSDHCPins()`, `BOARD_InitUSBPins()`. Ethernet is the one that matters — it claimed `PTA16`, `PTA17` and `PTB1`. See [Module 2 §4](#4--conflict-1-ethernet-owns-your-motor-pins).

---


# Appendix B: Constant Reference 🎚️

Every tunable, what it does, and what goes wrong when it is set badly.

| Constant | Default | Sensible range | Symptom if too low | Symptom if too high |
|---|---|---|---|---|
| `MIN_LINE_LENGTH` | 12.0 | 8 – 20 | Reflections steer the car | Real edges rejected at frame boundary |
| `SCREEN_W` | 78.0 | fixed | — | — (this is the Pixy2 frame width, not a tunable) |
| `CENTER_X` | 37.0 | **measure** | Car tracks left of centre | Car tracks right of centre |
| `TRACK_WIDTH_STD` | 44.22 | **measure** | Drifts toward visible edge in single-line mode | Drifts away from it |
| `MAX_SPEED` | 0.60 | 0.30 – 0.80 | Slow lap | Cannot brake in time for corners |
| `CORNER_SPEED` | 0.35 | 0.25 – 0.45 | Stops mid-corner | Runs wide in tight bends |
| `SINGLE_LINE_SPEED` | 0.40 | 0.30 – 0.50 | Crawls whenever an edge is lost | Leaves track in tight corners |
| `KP_STEER` | 0.04 | 0.015 – 0.06 | Understeers, cuts corners late | Oscillates on straights |
| `KD_STEER` | 0.040 | 0.02 – 0.08 | Overshoot and hunting | Twitchy, amplifies camera noise |
| `KI_STEER` | 0.00 | 0.000 – 0.003 | Standing error in long bends | Waddling returns even with decay |
| `APEX_OFFSET` | 0.00 | 0 – 15 | Safe but slow, stays mid-lane | Cuts corners, drops a wheel off track |
| `DIFF_STRENGTH` | 0.17 | 0.10 – 0.25 | Front tyres do all the work | Twitchy on straights, rear steps out |
| `DEAD_BAND` | 2.00 | 1.0 – 3.5 | Servo buzzes and heats on straights | Car wanders within the band |
| `SERVO_MAX_LIMIT` | 1.00 | **measure** | Cannot reach full lock in tight bends | 🔥 Stall current, burnt components |
| `SERVO_OFFSET` | −0.1 | **measure** | Car pulls one way on a straight | Car pulls the other way |
| `LOST_TIMEOUT` | 10 | 5 – 20 | Stops on a single bad frame | Runs too far after leaving the track |

**Inline values worth knowing:** integral decay `0.90`, integral clamp `±0.15`, deadband bleed `0.8`, servo smoothing `0.4 / 0.6`, curvature fusion `0.6 / 1.6`, curvature low-pass `0.5 / 0.5`, apex threshold `0.35`, brake aggression `1.2`, single-line bias `5.0` px, loop delay `10` ms.

> ⚠️ **Three constants must be measured on your own car, never copied:** `CENTER_X`, `TRACK_WIDTH_STD` and `SERVO_MAX_LIMIT`. The first two depend on camera mounting; the third can destroy hardware.

---


# Appendix C: Troubleshooting Index 🔍

Symptom on the left, cause and module on the right.

### Board and build

| Symptom | Likely cause | Where |
|---|---|---|
| MCU hot after a minute idle | Ethernet config claiming motor pins | [M2 §4](#4--conflict-1-ethernet-owns-your-motor-pins) |
| Motors ignore all commands | `EN` low or `D1` high | [M3 §2](#2-the-mc33887-truth-table) |
| Fault pins read noise | UART0 still owns `PTB16`/`PTB17` | [M2 §5](#5--conflict-2-uart0-owns-your-fault-pins) |
| "Resource Conflict" in Pin Mux tool | Two peripherals on one pin | [M2 §5](#5--conflict-2-uart0-owns-your-fault-pins) |
| `BOARD_SW3` redefinition warning | `board.h` defines it on Port A | [M2 §6](#6--conflict-3-boardh-already-defined-sw3) |
| Undeclared `SOPT2_RMIISRC_EXTAL` | Missing macro in this SDK version | [M2 §11](#11-the-four-compile-errors-you-will-hit) |
| Linker cannot find a driver symbol | C++ header pulled into a `.c` file | [M2 §1](#1-two-traps-before-you-compile-anything) |
| `mDelay_DelayMs` undefined | Not implemented in the ARC framework | [M2 §1](#1-two-traps-before-you-compile-anything) |
| Cannot flash over USB | This board needs J-Link over JTAG | [M2 §0](#0-setting-up-your-workshop) |

### Signals

| Symptom | Likely cause | Where |
|---|---|---|
| PWM frequency exactly double | Core clock used instead of bus clock | [M3 §4](#4-️-the-clock-trap) |
| Servo twitches or ignores commands | Refresh rate outside 50–100 Hz | [M3 §5](#5-ftm2-for-the-servos-at-100-hz) |
| Servo does not move at all | Wrong FTM2 channel index | [M3 §9](#9-finding-servo-zero-direction-and-channel) |
| Car pulls to one side on a straight | `SERVO_OFFSET` not trimmed | [M3 §9](#9-finding-servo-zero-direction-and-channel) |
| Differential correct, wheels steer wrong way | Missing minus sign on servo command | [M3 §9](#9-finding-servo-zero-direction-and-channel) |
| Motor lurches on reset | PWM channel initialised non-zero | [M3 §3](#3-ftm0-for-the-motors-at-20-khz) |

### Vision

| Symptom | Likely cause | Where |
|---|---|---|
| **Blue LED on permanently** | **`getAllFeatures()` return used as count** | **[M4 §5](#5--the-bug-that-cost-us-months)** |
| Error values around ±300 | Assuming 635 px frame width | [M4 §3](#3-️-the-resolution-lie) |
| Car darts sideways at reflections | `MIN_LINE_LENGTH` too low | [M4 §8](#8-rejecting-glare-with-the-euclidean-norm) |
| Car takes the wrong branch at a junction | Pixy2 defaults to the rightmost | [M4 §13](#13-️-what-the-pixy2-does-at-a-crossroads) |
| Predictive braking never fires | Only one edge detected — see first row | [M4 §5](#5--the-bug-that-cost-us-months) |
| Car turns in early on corners | Endpoint ordering — check the near end | [M4 §7](#7--the-one-line-fix) |

### Control

| Symptom | Likely cause | Where |
|---|---|---|
| Waddling on straights after a corner | Integral windup | [M5 §6](#6-️-waddling-integral-windup-by-its-real-name) |
| Reacts late to everything | `printf` in the main loop | [M5 §2](#2-️-never-printf-in-the-loop) |
| Oscillates no matter how low $K_p$ goes | Perception problem, not tuning | [M4 §6](#6--what-it-looks-like-from-the-drivers-seat) |
| Understeers through long bends | $K_i$ too low, or no integral at all | [M5 §11](#11-the-tuning-recipe-in-order) |
| Hugs the outside of every corner | Apex offset sign reversed | [M6 §8](#8-apex-targeting) |
| Wheelspin on corner exit | No acceleration ramp | [M6 §6](#6-speed-ramps-and-traction-control) |

### Hardware survival

| Symptom | Likely cause | Where |
|---|---|---|
| 🔥 Burnt resistor on the servo line | Stall current, no amplitude limit | [M7 §5](#5-layer-4-amplitude-limit-anti-stall) |
| Servo warm after a session | Loop faster than 100 Hz | [M7 §6](#6-layer-5-rate-limiting) |
| Servo buzzes when car is straight | Deadband missing or too narrow | [M7 §3](#3-layer-2-the-deadband) |
| Stripped servo gears | No output smoothing filter | [M7 §4](#4-layer-3-the-iir-smoothing-filter) |
| Car accelerates off the track | Watchdog missing | [M7 §7](#7-the-watchdog) |
| Lurches when re-armed | State not reset on disarm | [M7 §9](#9-resetting-state-when-disarmed) |

---


# Appendix D: KiCad Component Files ⚡

A note on scope first: **this project designed no hardware.** The car is the stock NXP Cup chassis with the RDDRONE-CUPK64 shield, so everything in this repository is firmware and algorithms. The `Kicad/` folder is not a board design — it is the MCU component, kept here for anyone who wants to start one.

It contains:

* **`MK64FN1M0VLL12/`** — the schematic symbol (`.kicad_sym`) and the 100-pin LQFP footprint (`QFP50P1600X1600X170-100N.kicad_mod`) for the microcontroller, with import instructions in `how-to-import.htm`.
* **`Schematic/`** — a KiCad project with that symbol placed on an otherwise empty sheet. A starting point and nothing more: no circuit is drawn, and the board file is empty.

To reuse the symbol in your own design, add the `MK64FN1M0VLL12` folder as a library through *Preferences → Manage Symbol Libraries*, then place `U?` from it.

**If what you need is the actual wiring**, the official RDDRONE-CUPK64 schematic is the document to open, not anything in this folder. It is the authority on which shield pin reaches which MCU pin, and it is what we traced by hand to find the switches in [Module 2 §7](#7-finding-the-switches).

> 📖 [RDDRONE-CUPK64 design resources](https://www.nxp.com/design/design-center/development-boards-and-designs/RDDRONE-CUPK64#design-resources)

---


# Appendix E: The Reports 📚

Everything in this tutorial was reconstructed from technical reports written during the project, as each problem was solved. They are in [`reports/`](reports/), rewritten in LaTeX and in chronological order.

| # | Report | Date | What it adds |
|---|---|---|---|
| 00 | Signals, Pins and Interfaces | Dec 2025 | The vocabulary: pin vs signal vs interface vs bus, and every peripheral we use |
| 01 | Pin Multiplexing for the RDDRONE-CUPK64 | Dec 2025 | The first `pin_mux.c` rewrite and the Ethernet conflict |
| 02 | Propulsion Control via FlexTimer | Jan 2026 | MC33887 truth table, FTM0 at 20 kHz, oscilloscope validation |
| 03 | Analog Motor Control via ADC | Jan 2026 | 16-bit polling ADC, potentiometer normalisation |
| 04 | Resolving the UART0 Conflict on PTB16/PTB17 | Jan 2026 | Why the fault pins would not read, and the fix |
| 05 | Corner Prediction and the Electronic Differential | Jan 2026 | Switch hunt, compile errors, cubic steering, first look-ahead |
| 06 | From Line Following to F1-Style Control | Jan 2026 | The 78×51 resolution discovery, apex, waddling, servo failure |
| 07 | System Engineering: Perception and Control | Jan 2026 | Block diagrams, single-line reconstruction, feed-forward braking |
| 08 | Lookahead Strategy and Apex Optimisation | Jan 2026 | Head/tail duality, how a PID actually turns, sign conventions |
| 09 | The Servo Saver | Jan 2026 | The five protection layers in full |
| 10 | Hardware Failure Analysis and Performance Control | Jan 2026 | R28 burn analysis, PID tuning, speed ramps, driver conflicts |
| 11 | Pixy2 Line Tracking in C++ | Feb 2026 | Feature structures, memory management, `getAllFeatures()` |
| 12 | The Fusion Architecture | Feb 2026 | Perception and control merged into the final firmware |
| 13 | Roadmap: Polynomial Modelling and Adaptive Control | Feb 2026 | Least-squares track fitting, bicycle model, MRAC with the IMU |

All reports are by **MOURADI Souhail**, translated from the original French and typeset for this repository.
