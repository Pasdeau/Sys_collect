# ADS1298 PPG Data Acquisition System

A real-time multi-wavelength PPG (photoplethysmography) data acquisition system using Nordic nRF5340 and Texas Instruments ADS1298 ADC.

## System Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                      nRF5340-DK                             │
│  ┌─────────┐    ┌─────────┐    ┌─────────────────────────┐  │
│  │ Buttons │───▶│  Main   │───▶│   Transport (BLE/UART)  │──┼──▶ PC
│  └─────────┘    │  Logic  │    └─────────────────────────┘  │
│                 └────┬────┘                                 │
│                      │ SPI                                  │
│  ┌─────────┐    ┌────▼────┐    ┌─────────────────────────┐  │
│  │ AD8403  │◀───│ ADS1298 │◀───│   LED Driver (4-ch)     │  │
│  │  (Pot)  │    │  (ADC)  │    │  660/735/810/940 nm     │  │
│  └─────────┘    └─────────┘    └─────────────────────────┘  │
└─────────────────────────────────────────────────────────────┘
```

**Key Features:**
- 8 kSPS, 24-bit resolution (4 channels: CH5, CH6, CH7, CH8)
- 4-LED wavelength cycling (2 DRDY per LED step)
- BLE 2M PHY or 1 Mbaud UART transport
- Real-time Python visualization (PyQtGraph / Matplotlib)
- Optional CSV data logging

## Hardware Requirements

<div align="center">

| Component | Description |
|:---------:|:-----------:|
| nRF5340-DK | Nordic development kit |
| ADS1298 | TI 8-channel 24-bit ADC |
| AD8403 | Quad digital potentiometer (LED brightness) |
| LEDs | 660nm, 735nm, 810nm, 940nm |

</div>

### Pin Configuration (nRF5340)

<div align="center">

| Signal | Pin | Description |
|:------:|:---:|:-----------:|
| SPI SCK | P1.08 | ADS1298 clock |
| SPI MOSI | P1.09 | ADS1298 data in |
| SPI MISO | P1.07 | ADS1298 data out |
| SPI CS | P1.06 | ADS1298 chip select |
| DRDY | P1.10 | Data ready interrupt |
| PWDN/RESET | P1.00 | Power down / reset |
| LED0-3 | P0.04-07 | LED control (active low) |

</div>

## Software Dependencies

### Firmware
- [nRF Connect SDK](https://www.nordicsemi.com/Products/Development-software/nRF-Connect-SDK) v2.x
- Zephyr RTOS

### Python Receiver
```bash
pip install pyserial bleak numpy pyqtgraph PyQt6 matplotlib
```

## Build Instructions

### UART Mode (Default)
```bash
cd ncs_spi
west build -b nrf5340dk/nrf5340/cpuapp -p
west flash
```

### BLE Mode
```bash
cd ncs_spi
west build -b nrf5340dk/nrf5340/cpuapp -p -- -DSTREAM_TRANSPORT_BLE=1
west flash
```

## Usage

### Firmware Controls

<div align="center">

| Button | Function |
|:------:|:--------:|
| BTN1 | CH7-only mode: cycle through LED1→LED2→LED3→LED4→DARK→STOP |
| BTN2 | Brightness + (when idle) |
| BTN3 | Brightness − (when idle) |
| BTN4 | Toggle 4-LED chase mode streaming |

</div>

### Python Receiver

1. **Configure** `ads1298_serial.py`:
   ```python
   TRANSPORT = "ble"   # or "uart"
   VIS_LIB = "pg"      # or "mpl" for matplotlib
   SAVE_CSV = False    # set True to save data to CSV
   ```

2. **Run**:
   ```bash
   python ads1298_serial.py
   ```

3. **Keyboard shortcuts**:
   - `1-5`: Select LED bucket for CH7 display (LED1-4 + DARK)
   - `P`: Pause/resume
   - `S`: Save snapshot
   - `V`: Toggle 4-LED preview

4. **Display layout**:
   - Top row: CH5, CH6 (continuous waveforms)
   - Middle row: CH7 (LED-demuxed), CH8 (continuous)
   - Bottom row: 4 preview windows (LED1-4 buckets)

## Protocol

### Frame Format
Each sample: 4 channels × 3 bytes = 12 bytes (big-endian signed 24-bit)

### Control Packets

<div align="center">

| Magic | Type | Length | Payload |
|:-----:|:----:|:------:|:-------:|
| `0xA55AF00D` | `0x53` (SYNC) | 3 | version, channels, phase |
| `0xA55AF00D` | `0x54` (TIME) | 9 | uptime_ms, frame_count, phase |

</div>

## Contributors

- **Wenzheng Wang** — Creator
- **Dr. Julien Denoulet** — Co-supervisor
- **Prof. Sylvain Feruglio** — Supervisor

## License

This project is licensed under the Apache License 2.0. See [LICENSE](LICENSE) for details.
