# Improved SlimeVR nRF Firmware (Fuimini V1 + Fuimini V2 + Holyiot-21017)

Custom-tuned, fixed-TDMA SlimeVR nRF firmware for:

- **Fuimini V1** (`promicro_uf2/nrf52840/fuiminiv1`) — ICM-45686 over I2C, no magnetometer, `sw0` on `P0.31`, external 32.768 kHz IMU clock on `P0.29`
- **Fuimini V2** (`fuiminiv2_uf2/nrf52833`) — LSM6DSV over SPI3, no magnetometer, RGB LED (`LED_TRI_COLOR`) + 3.3V LDO enable on `P0.00`, hardware `INT1` (`P0.30`) enabled for DRDY + Wake-on-Motion sleep
- **Holyiot-21017 Receiver** (`holyiot_21017/nrf52840`) — nRF52840 + SKY66112 PA/LNA FEM

## Building via GitHub Actions

1. Push this directory (`firmware_ci_repo`) to a GitHub repository (`main` branch).
2. Open the **Actions** tab — the **Build Improved SlimeVR nRF Firmware** workflow runs automatically (or trigger it manually via **Run workflow**).
3. Download the **SlimeVR-Improved-Firmware** artifact containing:
   - `Fuimini_V1_ICM45686_Tracker.uf2`
   - `Fuimini_V2_LSM6DSV_Tracker.uf2`
   - `Holyiot_21017_Receiver.hex`
   - `SHA256SUMS.txt`

## Preserved Button Controls (Matches `b30` & Macroplastics Manual)

- **1 press (when off):** Power on
- **2 presses:** IMU zero-rate calibration (place flat and still)
- **3 presses:** Enter pairing mode
- **4 presses:** Enter UF2 firmware update mode (mounts as USB drive)
- **Press & hold ~1 second, then release:** Shut down (LED fades off)
- **Press & hold 5 seconds (from off or while running):** Enter pairing mode (LED slow-blinks after 1 s)

## Flashing & First-Time TDMA Setup

- **Requirement:** SlimeVR Server **v0.13.2 or later** (latest stable recommended).
- **Receiver (`Holyiot_21017_Receiver.hex`):** Flash using Nordic nRF Connect for Desktop (Programmer) or `nrfutil` with the dongle in DFU bootloader mode.
- **Trackers (`.uf2`):** Put each tracker into UF2 update mode (**4 quick button presses**, or hold button while plugging in USB), then drag-and-drop the matching `.uf2` file onto the USB drive.
- **One-Time Re-Pairing:** After flashing the receiver and trackers, press **3 times** (or **hold 5 seconds**) on each tracker within ~1–2 meters of the plugged-in Holyiot receiver.
- After pairing, place each tracker flat and still and press **2 times** (or run 6-side calibration over USB serial) to lock in gyro/accel zero offsets.
