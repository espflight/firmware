<div align="center">

# ESPFlight Firmware

**Open-source flight-control firmware for ESP-based drones**

**Learn. Build. Fly.**

[Website](https://espflight.com) · [Build v1.0](https://github.com/espflight/docs/blob/main/BUILD_V1.0.md) · [Documentation](https://espflight.com/docs/) · [Hardware Reference](https://github.com/espflight/hardware) · [Application](https://github.com/espflight/application)

**Firmware v1.0.0**

**Official v1.0 target: ESP8266 / LOLIN(WEMOS) D1 R2 & mini. ESP32 is not an official v1.0 build target.**

</div>

ESPFlight Firmware is the open-source flight-control core of ESPFlight. It handles stabilization, motor control, safety logic, telemetry, configuration, and communication with the ESPFlight Application.

## Features

<table>
  <thead>
    <tr>
      <th>Area</th>
      <th>Features</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><strong>Flight control</strong></td>
      <td>250 Hz control loop · Roll / Pitch / Yaw PID · IMU-based stabilization</td>
    </tr>
    <tr>
      <td><strong>Control modes</strong></td>
      <td>Beginner · Advanced · Head Lock</td>
    </tr>
    <tr>
      <td><strong>Flight functions</strong></td>
      <td>Optional sensor-assisted Takeoff · Altitude Hold · Landing</td>
    </tr>
    <tr>
      <td><strong>Safety</strong></td>
      <td>ARM / DISARM · Motor safety handling · Communication failsafe · Automatic landing failsafe · Tilt safety shutdown</td>
    </tr>
    <tr>
      <td><strong>Communication</strong></td>
      <td>Wi-Fi · UDP discovery · WebSocket control interface · ESPFlight Protocol (EFP)</td>
    </tr>
    <tr>
      <td><strong>Telemetry & setup</strong></td>
      <td>Live telemetry · PID configuration · Flight-state reporting</td>
    </tr>
  </tbody>
</table>

> ESPFlight is an experimental and educational flight-control platform. Validate every hardware configuration carefully before powered flight.

## Quick Start

For the complete v1.0 path from hardware to first controlled flight, see **[Build ESPFlight v1.0](https://github.com/espflight/docs/blob/main/BUILD_V1.0.md)**.

### 1. Configure the firmware

Open `config.h` and review the user and hardware configuration.

Set your Wi-Fi credentials:

```text
YOUR_WIFI_SSID
YOUR_WIFI_PASSWORD
```

Verify that the hardware-related settings match your build before continuing.

### 2. Prepare the build environment

Follow [`BUILDING.md`](BUILDING.md) to install the required Arduino environment, ESP board support, and libraries.

### 3. Build and flash

Open `espflight.ino` in the Arduino IDE, select the correct ESP board, compile the firmware, and upload it to the controller.

### 4. Connect the ESPFlight Application

After the controller joins the configured Wi-Fi network, the ESPFlight Application can discover compatible controllers running ESPFlight Firmware on the local network.

**Communication protocol:** ESPFlight Protocol (EFP)

Use compatible firmware and application builds on a private, trusted local network. The reference control and telemetry transport is not encrypted or authenticated against hostile clients on the same network. Check official [application availability](https://espflight.com/app/) and complete the installation prerequisites before connecting.

## Repository Structure

```text
espflight.ino              Arduino entry point
config.h                   User and hardware configuration
firmware.cpp / .h          Firmware core
flight_control.cpp / .h    Flight-control loop
imu.cpp / .h               IMU handling
pid.cpp / .h               PID control
failsafe.cpp / .h          Safety and failsafe logic
network.cpp / .h           Wi-Fi and communication
altitude.cpp / .h          Altitude-assisted flight
indicators.cpp / .h        Status indicators
```

## Documentation

The following documentation is included with the firmware:

* [`BUILDING.md`](BUILDING.md) — build environment and flashing
* [`VALIDATION.md`](VALIDATION.md) — firmware and hardware validation
* [`ASSISTED_FLIGHT.md`](ASSISTED_FLIGHT.md) — altitude-assisted flight
* [`ERRATA_v1.0.0.md`](ERRATA_v1.0.0.md) — documentation correction for the original v1.0.0 assisted-Landing ramp text

## Safety

ESPFlight controls real motors and flying hardware. Incorrect configuration, hardware faults, software defects, communication loss, or battery problems can cause injury or property damage.

Before powered flight:

* Complete initial bench validation without propellers before attempting flight.
* Verify motor and propeller direction.
* Verify IMU orientation and control directions.
* Verify ARM / DISARM and failsafe behavior.
* Keep people, animals, and property clear of the drone during testing.

Use ESPFlight at your own risk and follow applicable local laws and safety requirements.

## License

ESPFlight Firmware is open-source software licensed under the [MIT License](LICENSE).

You are free to use, modify, distribute, and build upon the firmware, including for commercial projects, subject to the terms of the MIT License.

The ESPFlight name, logo, and other brand assets are not licensed under the MIT License.

See the [`LICENSE`](LICENSE) file for the complete terms.

---

<div align="center">

**ESPFlight Firmware v1.0.0**

**Learn. Build. Fly.**

[espflight.com](https://espflight.com)

</div>
