# NOAA/AOML Dropsonde GPS & Environmental Logger

ESP32-C3 based low-power telemetry acquisition system designed for measuring depth-averaged currents in the Gulf Stream. This instrument captures 1 Hz GPS positioning, BME280/BMP280 environmental telemetry, and calibrated battery input voltage (`Vin`), logs data reliably to a microSD card, and hosts an offline Captive Portal web dashboard for live monitoring, calibration, file extraction, and geographic/sensor visualization.

## Overview
The Dropsonde Logger is built as a sealed, field-ready marine instrument. It uses a zero-latch low-power architecture: the system automatically logs and hosts its Wi-Fi dashboard while active, enters true ESP32-C3 Deep Sleep (`~10–40 µA`) on command from the web dashboard, and wakes cleanly via a single magnetic reed switch with a 2-second software hold verification to reject EMI, shock, or accidental magnet brushes.

The offline web interface includes a Leaflet-based bathymetric map viewer (`viewer.html`), uPlot sensor & derivative charts (`plot.html`) with automatic timestamp extrapolation for unsynced 1970-epoch segments, a 3-point bench calibration tool (`calibrate.html`), and the NOAA Florida Current cruise plan (`plan.html`).

## Key Features
*   **Low-Power Deep Sleep & Peripheral Switching:** Cuts power to the GPS and BME280 modules via an `IRLD024` low-side MOSFET on `GPIO 8`, isolates I2C/UART/ADC pins to High-Z to prevent backfeed, unmounts FATFS cleanly, and latches SD `CS` (`GPIO 10`) `HIGH` for `< 100 µA` SPI standby.
*   **Two-Stage Reed-Switch Wakeup (`IO2`):** Waking from Deep Sleep via `GPIO 2` requires the magnet to remain present continuously for **2.0 seconds** before energizing `GPIO 8`, mounting the SD card, or starting Wi-Fi—spurious spikes or brief bumps return to Deep Sleep in `< 100 ms`.
*   **1 Hz GPS & Environmental Logging:** Synchronizes internal RTC via NEO-6M `$GPRMC` sentences (preserving RTC time across Deep Sleep cycles) and falls back to 1970-epoch uptime if satellite lock is unavailable. Simultaneously logs `GPSDATA_*.txt` and `BMEDATA_*.txt`.
*   **Calibrated Battery Voltage (`Vin`) Monitoring:** Averages 50 consecutive 12-bit `ADC1_CH4` (`GPIO 4`) readings per 1 Hz cycle, applies an Exponential Moving Average (EMA) filter, and converts raw counts to Volts (`Vin = m * rawADC + b`, 2-decimal precision). Calibration coefficients default to `m = 0.0028`, `b = 0.1522` and persist in ESP32 NVS flash.
*   **Interactive 3-Point Bench Calibration:** Dedicated `.WEB/calibrate.html` page displays live EMA/instantaneous raw ADC counts with a stability indicator, lets the operator enter 3 multimeter-measured voltages (e.g., 6 V, 8 V, 10 V), computes the Ordinary Least-Squares fit (`m`, `b`, `R²`), and saves the new equation to NVS.
*   **Always-On uPlot Sensor Charts:** Plots Temperature, Relative Humidity, Internal Air Pressure, Input Voltage, `dT/dt`, and `dP/dt`. Automatically extrapolates timestamps backward/forward from valid GPS-synced points for any 1970-epoch segments (or plots elapsed `+HH:MM:SS` if 100% unsynced) and highlights unsynced regions with shaded bands and dashed start/end markers.
*   **Captive Portal Dashboard:** Hosts a local Wi-Fi Access Point (`DROPSONDE_WIFI`) with a Captive DNS server (`http://aomldropsonde.com`) and a split-file metadata architecture (`.txt`, `_meta.txt`, `_note.txt`) for fast dashboard loading and SD corruption resistance.
*   **Interactive Map Viewer & Target Updates:** Plots recorded GPS tracks over bathymetric GeoJSON contours with drift speed, heading, and fix quality, and supports live `targets.csv` uploads from the dashboard.

## Hardware Configuration
This project is configured for the **SparkFun Pro Micro ESP32-C3**.

| Component | ESP32-C3 Pin | Pro Micro Label | Note |
| :--- | :--- | :--- | :--- |
| **SD CLK** | `GPIO 0` | `A0` | SPI Clock (SCK) |
| **SD MOSI** | `GPIO 1` | `A1` | SPI Master Out Slave In (DI) |
| **Wakeup Reed Switch** | `GPIO 2` | `A2` (`IO2`) | Active-LOW RTC wakeup (2s hold verify; `100 kΩ` pull-up + `1 kΩ` series + `100 nF` cap recommended) |
| **SD MISO** | `GPIO 3` | `A3` | SPI Master In Slave Out (DO) |
| **Vin Battery ADC** | `GPIO 4` | `A4` | `ADC1_CH4` (50-sample avg + EMA, works concurrently with Wi-Fi) |
| **I2C SDA** | `GPIO 5` | `SDA / 5` | BME280 / BMP280 Data (isolated High-Z in sleep) |
| **I2C SCL** | `GPIO 6` | `SCL / 6` | BME280 / BMP280 Clock (isolated High-Z in sleep) |
| **GPS RX** | `GPIO 7` | `7` | `UART1 RXD` ← Connects to GPS Module TX (TX unused; isolated High-Z in sleep) |
| **Peripheral Power** | `GPIO 8` | `8` | Drives `IRLD024` low-side MOSFET gate (`HIGH` = ON, `LOW` = OFF; `100 kΩ` pull-down to GND) |
| **SD CS** | `GPIO 10` | `10` | SPI Chip Select (remapped from `GPIO 4` to free `ADC1_CH4`; held `HIGH` in sleep) |

## Software Dependencies & Build Instructions
Built using **Espressif IoT Development Framework (ESP-IDF v6.1)**.

Core ESP-IDF components and local modules:
*   `esp_driver_uart`, `esp_driver_gpio`, `esp_driver_spi`, `esp_driver_i2c`
*   `esp_adc`, `esp_hw_support`, `nvs_flash`
*   `fatfs`, `sdmmc`, `esp_wifi`, `esp_http_server`
*   `minmea` (NMEA 0183 parsing), `bmp280` (environmental sensor driver), `ema_filter` (EMA smoothing), `dns_server` (Captive Portal DNS)

### Building & Flashing (USB-C)
```bash
idf.py build flash monitor
```

### Flashing via UART (`GPIO 20` / `GPIO 21`)
If flashing with a **3.3 V** USB-to-UART adapter instead of USB-C:
1. Connect Adapter `TX → RX (GPIO 20)`, `RX → TX (GPIO 21)`, and `GND → GND`.
2. **Strapping Pin Note:** Because `GPIO 8` has a `100 kΩ` pull-down for the `IRLD024` gate, temporarily pull `GPIO 8` `HIGH` (e.g., `10 kΩ` to `3.3 V`) during reset so the ESP32-C3 can enter UART Download Boot mode.
3. Hold `BOOT` (`GPIO 9` LOW), tap `RST`, release `BOOT`, and run:
   ```bash
   idf.py -p COMx -b 460800 flash
   ```

## Operations Guide

### 1. Waking Up & Dashboard Access
*   **Wake from Deep Sleep:** Hold a magnet over the `IO2` (`GPIO 2`) reed switch for at least **2 seconds**. The ESP32-C3 verifies the hold, energizes `GPIO 8` (GPS + BME280), mounts the SD card, begins logging automatically, and starts the Wi-Fi Access Point.
*   **Connect:** Join Wi-Fi network `DROPSONDE_WIFI` (Password: `dropsonde`).
*   **Open Dashboard:** A captive portal prompt should appear automatically; otherwise navigate to `http://aomldropsonde.com` (or `http://192.168.4.1`).

### 2. Logging & Deployment Notes
*   On boot/wakeup, the logger immediately creates a chronologically named deployment pair (`GPSDATA_YYMMDDhhmmss.txt` and `BMEDATA_YYMMDDhhmmss.txt`).
*   Live GPS telemetry and sensor health pills (`T`, `RH`, `P`, `Vin`) refresh every 500 ms.
*   Click **"+ Start New Deployment File"** to rotate logs and attach an optional note (up to 255 characters; auto-saves after 60 s of inactivity).

### 3. Entering Deep Sleep Mode
*   Scroll to the bottom of the dashboard and press and hold the greyed-red **"Sleep Mode (Hold 2s)"** button for 2 seconds until the progress bar completes.
*   In the confirmation modal, type **`sleep`** and click **Enter Sleep Mode**.
*   The firmware flushes and closes all SD files, saves final metadata, powers down the GPS and BME280 via `GPIO 8`, unmounts the SD card, shuts down Wi-Fi, and enters Deep Sleep.

### 4. Calibrating `Vin`
*   Connect the dropsonde to an adjustable DC power supply and a multimeter.
*   In the **Map Targets** card near the bottom of the dashboard, click **Vin Calibration** to open `.WEB/calibrate.html` in a new tab.
*   Set 3 distinct input voltages (e.g., ~6 V, ~8 V, ~10 V), enter each exact multimeter reading, wait for the stability badge to turn green, and click **Log Raw ADC** for each point.
*   Verify the calculated slope (`m`), intercept (`b`), and `R²`, then click **Confirm & Save to Memory** to store the calibration permanently in NVS.

## SD Card File Structure
The microSD card (FAT32) uses the following directory layout:
*   `/DATA/`: Raw telemetry logs:
    *   `GPSDATA_YYMMDDhhmmss.txt`: Two-line NMEA positioning data.
    *   `BMEDATA_YYMMDDhhmmss.txt`: CSV environmental & battery log (`Timestamp,Temperature(C),Humidity(%),Pressure(mbar),Voltage(V)`).
*   `/.META/`: Hidden metadata folder for fast dashboard rendering:
    *   `GPSDATA_..._meta.txt`: Line counts, timestamp bounds, and min/avg/max sensor statistics.
    *   `GPSDATA_..._note.txt`: User-submitted deployment notes.
*   `/.WEB/`: Offline web assets (must be copied to the SD card):
    *   `27n-50c005t.geojson`: Bathymetry depth contours for map rendering.
    *   `calibrate.html`: 3-point `Vin` ADC bench calibration interface.
    *   `leaflet.css` & `leaflet.js`: Leaflet mapping engine.
    *   `plan.html`: Official NOAA dropsonde cruise plan document.
    *   `plot.html`: uPlot sensor & derivative viewer with 1970-epoch timestamp extrapolation and boundary markers.
    *   `targets.csv`: Map deployment target coordinates (updatable via dashboard).
    *   `uPlot.iife.min.js` & `uPlot.min.css`: Lightweight plotting engine.
    *   `viewer.html`: Leaflet-based GPS track visualization viewer.

## Extras & Testing Tools
Included in the `Extras` directory are tools for testing and visualization:
*   **`gpsdata_generator.py`**: Python simulator that models Gulf Stream drift and internal housing thermodynamics, generating synthetic `GPSDATA_*.txt`, `BMEDATA_*.txt`, and `_meta.txt` files inside timestamped directories (`sim_YYYYMMDD_HHMMSS`) ready to copy onto the SD card.
*   **`viewer.html`**: Standalone Leaflet map viewer for rendering recorded NMEA `.txt` tracks, drift speed, heading, and bathymetric contours.
*   **`targets.csv`**: Example target waypoint file uploadable via the dashboard's **Upload** button.
*   **`plan.html`**: Formatted NOAA Florida Current Dropsonde Cruise Plan accessible from the dashboard.

## Images
### Main Dashboard
<img width="959" height="413" alt="dashboard_1" src="https://github.com/user-attachments/assets/eafaaaec-69a1-4121-84b1-2facc4efaae4" />
<img width="959" height="413" alt="dashboard_2" src="https://github.com/user-attachments/assets/feb8b5d4-31b8-4016-b24b-a93ab6e8210a" />

### Sensor Plots
<img width="959" height="410" alt="plot_1" src="https://github.com/user-attachments/assets/8ee7039d-e608-4664-b96c-164a013b3e92" />
<img width="959" height="411" alt="plot_2" src="https://github.com/user-attachments/assets/93380173-99e1-46cd-8303-700f54a51312" />
<img width="958" height="332" alt="plot_3" src="https://github.com/user-attachments/assets/96cd39d8-e11c-4a27-bdfd-945dbd208773" />

### New Deployment
<img width="959" height="334" alt="new-deployment-notes" src="https://github.com/user-attachments/assets/6b441f4d-f643-4b3b-ab17-5c1759081c30" />

### Bathymetry map w/ stations and GPS data
<img width="956" height="413" alt="map-viewer" src="https://github.com/user-attachments/assets/d4f72be9-4701-4701-a8dd-d8b2d0d00697" />

### Surface velocity estimates
<img width="580" height="209" alt="gps-markers-drift-speed" src="https://github.com/user-attachments/assets/9c6d87e2-1ec0-4c50-9740-ed4dd44994b5" />

### Hardware
<img width="1195" height="896" alt="dropsonde_system" src="https://github.com/user-attachments/assets/89ad80ec-9f72-4ac8-b827-a001164237ba" />
