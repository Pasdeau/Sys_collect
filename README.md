# Sys_collect

Multi-node data acquisition stack for the nRF5340DK + ADS1298 platform. The current repository reflects the full working chain:

- `ncs_spi/`: acquisition node firmware
- `ncs_relay/`: BLE central / UART bridge firmware
- `ads1298_serial.py`: host-side receiver, visualization, and online processing

The recommended path is:

`acquisition node -> BLE NUS -> relay node -> UART/USB -> host PC`

![System architecture](docs/figures/system_architecture.png)

## What Is In This Repo

```text
Sys_collect/
├── ncs_spi/                 # Acquisition node (ADS1298 + LED phase control + BLE/UART streaming)
├── ncs_relay/               # Relay node (BLE central -> UART forwarder)
├── ads1298_serial.py        # Host receiver / live viewer
├── peak_analyzer.py         # Optional EMI peak analysis helper
├── requirements.txt         # Python dependencies for the host tool
└── docs/figures/            # Architecture, timing and waveform figures
```

## Current System Summary

### Acquisition node

- Platform: `nRF5340DK`
- Analog front-end: `ADS1298`
- Optical emitter: `MTMD6788594SMT6`
- Active LED set used here: `770 nm`, `810 nm`, `850 nm`, `950 nm`
- Optical receiver chain: three `TSL12S` receiver channels for `CH5-CH7`
- Extra analog input: `CH8` kept as a continuous reference / auxiliary channel
- Transport options:
  - `BLE NUS` for the normal relay-based workflow
  - `UART` for direct bench testing

### Relay node

- Platform: `nRF5340DK`
- Role: BLE central
- Function: scan, connect, negotiate link parameters, subscribe to NUS notifications, forward raw bytes to UART
- Recommended when running the full-rate system continuously

### Host node

- Runtime: Python 3
- Input: UART from the relay, or optional direct BLE
- Functions:
  - stream decoding
  - phase-aware demultiplexing
  - DARK subtraction
  - live plotting
  - optional CSV logging
  - optional HR / RR estimation
  - optional EMI peak reporting

## Acquisition Model

The acquisition firmware streams four ADS1298 channels (`CH5-CH8`) at `4 kSPS`.

- `CH5-CH7`: optical channels
- `CH8`: continuous reference / auxiliary channel
- `phase=0..3`: `LED1..LED4`
- `phase=4`: `DARK`

Each raw frame is `13 bytes`:

- `4 channels x 3 bytes` signed 24-bit samples
- `1 byte` phase tag

The default chase pattern is:

- `5 phases`: `LED1 -> LED2 -> LED3 -> LED4 -> DARK`
- `4 DRDY` periods per phase
- `1.0 ms` per phase at `4 kSPS`
- `5.0 ms` per full cycle
- `200 demultiplexed samples/s` per LED bucket after the default host aggregation

Control packets are inserted on frame boundaries with magic `0xA55AF00D`:

- `SYNC ('S')`: stream format / phase sync
- `TIME ('T')`: uptime and frame counter heartbeat

## LED Phase Timing

![LED timing](docs/figures/led_timing.png)

The firmware stamps the current phase before the ISR advances the LED state. That lets the host demultiplex by per-frame metadata instead of assuming a perfect fixed cycle.

## Build And Flash

### 1. Acquisition node (`ncs_spi`)

Default build: BLE transport enabled.

```bash
cd ncs_spi
west build -b nrf5340dk/nrf5340/cpuapp/ns --sysbuild -p always -- \
  -DCONF_FILE=prj.conf \
  -DDTC_OVERLAY_FILE=nrf5340dk_nrf5340_cpuapp.overlay \
  -DSTREAM_TRANSPORT_BLE=ON
west flash
```

Direct UART build for bench tests:

```bash
cd ncs_spi
west build -b nrf5340dk/nrf5340/cpuapp/ns --sysbuild -p always -- \
  -DCONF_FILE=prj.conf \
  -DDTC_OVERLAY_FILE=nrf5340dk_nrf5340_cpuapp.overlay \
  -DSTREAM_TRANSPORT_BLE=OFF
west flash
```

### 2. Relay node (`ncs_relay`)

The relay is currently built as the non-secure application target.

```bash
cd ncs_relay
west build -b nrf5340dk/nrf5340/cpuapp/ns --sysbuild -p always -- \
  -DCONF_FILE=prj.conf \
  -DDTC_OVERLAY_FILE=nrf5340dk_nrf5340_cpuapp.overlay
west flash
```

## Bring-Up Sequence

### Recommended full system path

1. Flash `ncs_spi` on the acquisition DK.
2. Flash `ncs_relay` on the relay DK.
3. Connect the relay DK to the host PC over USB.
4. Install host dependencies:

```bash
python3 -m pip install -r requirements.txt
```

5. Start the relay:
   - press `BTN1` on the relay DK to start scan/connect
6. Start the host:

```bash
python3 ads1298_serial.py
```

7. Start acquisition:
   - press `BTN4` on the acquisition node for normal chase streaming

### Optional direct paths

- Direct BLE:
  - keep the acquisition node in BLE mode
  - set `TRANSPORT = "ble"` in `ads1298_serial.py`
  - connect from the host directly without the relay
- Direct UART:
  - rebuild `ncs_spi` with `STREAM_TRANSPORT_BLE=OFF`
  - connect the acquisition node directly over USB/UART
  - keep `TRANSPORT = "uart"`

## Node Controls

### Acquisition node buttons

| Button | Action |
| --- | --- |
| `BTN1` | CH7-only stepping: `LED1 -> LED2 -> LED3 -> LED4 -> DARK -> STOP` |
| `BTN2` | Increase LED brightness when idle or in single-phase mode |
| `BTN3` | Decrease LED brightness when idle or in single-phase mode |
| `BTN4` | Toggle full chase streaming |

### Relay node buttons and LEDs

| Control | Meaning |
| --- | --- |
| `BTN1` | Start scan / reconnect |
| `BTN2` | Disconnect or stop scanning |
| `LED1` | Blinking while scanning |
| `LED2` | On when connected and NUS notifications are subscribed |

## Host Tool

The host script is configured near the top of [`ads1298_serial.py`](ads1298_serial.py).

Important defaults:

- `TRANSPORT = "uart"`
- `PORT = "auto"`
- `PD_AGG_DRDY = 4`
- `ENABLE_DARK_SUBTRACT = True`
- `ENABLE_PD_LPF = True`
- `VITAL_ENABLE = True`

Run it with:

```bash
python3 ads1298_serial.py
```

Or override the phase aggregation from the command line:

```bash
python3 ads1298_serial.py --pd-agg-drdy 2
```

### Host shortcuts

| Key | Action |
| --- | --- |
| `1` | View CH5 only in the LED-phase panels |
| `2` | View CH6 only in the LED-phase panels |
| `3` | View CH7 only in the LED-phase panels |
| `4` | Show all three optical channels |
| `0` | Toggle bottom panel between `CH8` and `DARK` |
| `d` | Toggle `PD_AGG_DRDY` between `4` and `2` |
| `P` | Pause / resume plotting |

## Example Waveforms

Raw phase-separated PPG:

![Raw PPG](docs/figures/ppg_raw.png)

Filtered view after DARK subtraction and host-side conditioning:

![Filtered PPG](docs/figures/ppg_filtered.png)

## Practical Notes

- The acquisition overlay in this repo uses the corrected wavelength naming for the active `MTMD6788594SMT6` dies: `770 / 810 / 850 / 950 nm`.
- The host demultiplexes by the phase byte carried in every frame. It does not rely on an assumed fixed cycle on the PC side.
- `peak_analyzer.py` is optional. If it is present, the host can print simple EMI peak-to-noise diagnostics during long runs.
- The relay is the preferred path for sustained BLE streaming because it keeps the BLE central role and link negotiation on a controlled nRF5340 platform instead of on the desktop.

## License

This project is licensed under the Apache License 2.0. See [`LICENSE`](LICENSE) for details.
