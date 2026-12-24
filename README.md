# G10-Cold-Storage-Monitor

WIF3008 Real-Time Systems Group Project (Group 10) — Single-board ESP32-C3 FreeRTOS cold-storage monitoring system simulated on Wokwi. The system monitors temperature readings against an **8.0 °C threshold**, drives a red alarm LED (**GPIO 4**) within a **20 ms strict deadline** on threshold crossings, and compares **FIFO** vs. **Urgent-First** link message-selection policies.

- **Final Wokwi Project Link:** https://wokwi.com/projects/483350080988702721

## Repository Structure
```text
G10-Cold-Storage-Monitor/
├── wokwi/
│   ├── sketch.ino                 # Final unified ESP32-C3 FreeRTOS firmware
│   └── diagram.json               # Wokwi circuit (ESP32-C3 + Red LED on GPIO 4)
├── docs/
│   └── architecture.png           # System architecture & message path diagram
├── logs/
│   ├── baseline_no_cpu_work.txt   # Baseline timing check (0 µs CPU work)
│   ├── part2_normal.txt           # Part 2 Normal workload (1 ms temp, 5 ms status)
│   ├── part2_stress.txt           # Part 2 Stress workload (16.5 ms temp, 5 ms status)
│   ├── part3_fifo.txt             # Part 3 Replay — FIFO policy
│   └── part3_urgent_first.txt     # Part 3 Replay — Urgent-First policy
└── README.md