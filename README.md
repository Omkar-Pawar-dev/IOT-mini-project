
# NodeMCU ESP8266 Desktop Study Guide (IoT Mini Project)

An IoT mini-project built on the **NodeMCU ESP8266** microcontroller that serves as a compact **desktop study guide**, published here as the canonical source referenced in my academic submission.

---

## Why This Repository Is Here

This repository exists to fulfill the source-code and reproducibility requirement for my coursework submission while keeping the implementation inspectable outside a static document:

- **Submission traceability:** The link in my submitted report/file points directly to this repository so evaluators can verify the exact sketch, configuration notes, and wiring assumptions used during testing.
- **Reproducibility over screenshots:** PDFs and lab sheets freeze code at a single moment; version control preserves revision history, comments, and fixes.
- **Separation of concerns:** Keeps firmware and hardware documentation cleanly organized rather than buried inside an assignment archive.

---

## Why It Was Created

Traditional study aids—printed notes, browser tabs, or phone timers—compete for attention during long revision blocks. Building a dedicated desktop study guide on an ESP8266 explores two goals at once:

1. **Practical IoT engineering:** Practice embedded setup, hardware-software boundaries, safe power/rail handling, and serial/network workflows on constrained hardware.
2. **Low-friction study support:** Turn a microcontroller desk unit into a focused study companion rather than leaving a dev board idle after a basic blink/sensor lab.

---

## What It Does

- Provides a structured **desktop study guide** workflow anchored around the NodeMCU ESP8266 platform.
- Documents the hardware baseline, board configuration, and expected runtime behavior so another developer (or grader) can audit the logic without guessing.
- Acts as a clean starting point for adding study prompts, session cues, status indicators, or telemetry hooks later.

> **Scope & Evolution Note:** Earlier prototyping explored simple water-tank telemetry logic; the active direction in this repository centers on the desktop study guide implementation.

---

## Hardware & Software Stack

| Layer | Component / Tool | Notes |
| :--- | :--- | :--- |
| Microcontroller | NodeMCU (ESP8266) | Verify 3.3V vs. USB/VIN rail limits before wiring peripherals |
| IDE / Toolchain | Arduino IDE (ESP8266 board package) | Standard serial monitor for boot & runtime logs |
| Connectivity | Wi-Fi (802.11 b/g/n) | Optional / configurable depending on active build flags |
| Version Control | Git & GitHub | Linked from the submitted coursework file |

---

## Project Structure

```text
.
├── README.md              # Project overview, rationale, and setup guide
├── src/                   # Main firmware / sketch files (e.g., study_guide.ino)
├── docs/                  # Wiring notes, pin tables, or submission references
└── .gitignore             # Ignores local secrets, build artifacts, and temp files
```

---

## Getting Started

1. **Clone the repository**
   ```bash
    git clone https://github.com/Omkar-Pawar-dev/IOT-mini-project.git
    cd IOT-mini-project
   ```
2. **Install ESP8266 support in Arduino IDE**
   - Open **File → Preferences** and add the official ESP8266 boards manager URL if not already present.
   - Install **esp8266 by ESP8266 Community** via **Boards Manager**.
3. **Select board and port**
   - Choose your matching **NodeMCU 1.0 (ESP-12E Module)** profile and the active USB serial port.
4. **Configure & flash**
   - Review any Wi-Fi/credential placeholders (never commit real secrets).
   - Compile and upload, then open the **Serial Monitor** at the sketch's baud rate (commonly `115200`).

---

## Safety & Engineering Notes

- **Logic levels:** ESP8266 GPIOs are 3.3V-tolerant; use level shifting or voltage dividers where required by external modules.
- **Secrets hygiene:** Keep API keys, tokens, and personal SSIDs/passwords out of tracked files (use a local config header excluded by `.gitignore`).

---

## Academic Submission Reference

- **Course / Context:** IoT Mini Project (Semester V / SPPU IT coursework)
- **Author:** Omkar Ganesh Pawar (`Omkar-Pawar-dev`)
- **Submission Status:** Linked in the submitted coursework file; code reflects the version referenced at submission time.

---

## Future Improvements

- Add a pin-by-pin wiring diagram and sample Serial Monitor output capture.
- Support modular study profiles (focus intervals, topic checklists, or recap cues).
- Add automated syntax/compile checks via GitHub Actions.
```


