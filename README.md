# G10-Cold-Storage-Monitor

WIF3008 Real-Time Systems Group Project (Group 10) — Single-board ESP32-C3 FreeRTOS cold-storage monitoring system simulated on Wokwi. The system monitors temperature readings against an **8.0 °C threshold**, drives a red alarm LED (**GPIO 4**) within a **20 ms strict deadline** on threshold crossings, and compares **FIFO** vs. **Urgent-First** link message-selection policies.

## Repository Structure
```text
G10-Cold-Storage-Monitor/
├── wokwi/
│   ├── sketch.ino        # Main ESP32-C3 FreeRTOS firmware
│   └── diagram.json      # Wokwi circuit configuration (ESP32-C3 + Red LED on GPIO 4)
├── logs/
│   ├── baseline_no_cpu_work.txt
│   ├── part2_normal.txt
│   └── part2_stress.txt
└── README.md             # Build & test reproducibility guide