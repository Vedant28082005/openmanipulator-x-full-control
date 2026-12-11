# Running on Windows with Docker

The app has desktop windows and talks to a USB adapter, so it runs through
WSL2: Windows shows the windows (WSLg) and `usbipd-win` hands the U2D2 over.

## One-time setup

1. Windows 11, or Windows 10 with an up-to-date WSL. In PowerShell:
   ```powershell
   wsl --install -d Ubuntu
   wsl --update
   ```
2. Install Docker Desktop, then turn on
   **Settings > Resources > WSL integration > Ubuntu**.
3. In the **Ubuntu** terminal (not PowerShell):
   ```bash
   git clone -b no-web https://github.com/Vedant28082005/openmanipulator-x-full-control.git
   cd openmanipulator-x-full-control
   ```

## Simulation only

```bash
docker compose up --build
```

If the 3D window is slow or fails to open, run the control panel alone:

```bash
docker compose run --rm omx --no-viewer
```

## With the real arm

1. Install usbipd-win (PowerShell): `winget install usbipd`
2. Plug in the U2D2 and find its bus ID: `usbipd list`
3. In an **administrator** PowerShell, once: `usbipd bind --busid <BUSID>`
4. Each time you plug it in: `usbipd attach --wsl --busid <BUSID>`
5. In Ubuntu, check that `ls /dev/ttyUSB0` finds it. If not: `sudo modprobe ftdi_sio`
6. Lower the adapter's latency (the 16 ms default can cause stutter):
   ```bash
   echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
   ```
7. Start the app:
   ```bash
   docker compose -f compose.yaml -f compose.arm.yaml up --build
   ```

If the adapter appears under another name, set it, for example
`OMX_PORT=/dev/ttyUSB1`.

## Limits

- A gamepad is not passed into the container.
- USB over `usbipd` adds delay, so motion may be less smooth than on Linux.
  Support the arm the first time you enable torque.
