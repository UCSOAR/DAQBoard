# Board: DAQBoard

> Board-owned facts for AI agents, appended to the generated `AGENTS.md`.
> Peripherals and pins come from `DAQBoard.ioc`. Sensor-to-bus mapping comes from
> `Components/PollingTask.hpp`. Items marked TODO still need a human to fill in.

## Hardware

- MCU: STM32H743ZIT6 (LQFP144)
- Purpose: The purpose of this board is to poll sensors that will feed the live data into a Kalman filter, to have live apogee prediction, + velocity and altitude data for the flight path. Based on apogee prediction, air brakes will be deployed to ensure apogee is not over-shot. The board will also log all sensor data to flash for post-flight analysis.

## Peripherals and buses

| Peripheral | Instance  | Connected to                                             |
| ---------- | --------- | -------------------------------------------------------- |
| SPI        | `hspi1`   | MS5611 barometer (CS `BARO11_CS`, PG9)                   |
| SPI        | `hspi2`   | LSM6DSO32 IMU (CS `IMU32_CS`, PA3)                       |
| SPI        | `hspi3`   | MS5607 barometer (CS `BARO07_CS`, PD4)                   |
| SPI        | `hspi4`   | MMC5983MA magnetometer (CS `MAG_CS`, PE4)                |
| SPI        | `hspi5`   | `.ioc`, not used in `Components/`This will be updated.   |
| SPI        | `hspi6`   | LSM6DSO IMU (CS `IMU16_CS`, PC4) and GPS (CS `GPS_CS`, PB11), shared bus |
| QUADSPI    | `hqspi`   | MX66L1G45G 1 Gb flash (logging)                          |
| FDCAN      | `hfdcan1` | CAN bus (PD0 RX / PD1 TX), `CanAutoNodeDaughter`         |
| UART       | `UART8`   | Debug console (`UART::Debug`, PE0 RX / PE1 TX)           |
| USB        | `USB_OTG_FS` | Will be used eventually for USB-C flashing.                             |
| GPIO       | `ResetPin` (PB9) | Shared sensor reset line, driven high in `run_main()` |
| GPIO       | `IMU16_INT` (PA4) | LSM6DSO interrupt input                          |
| GPIO       | `IMU32A_CS` (PA0) | Not enabled as it is inaccurate, will be incorporated when possible |

## Tasks

| Task          | Purpose                                                              |
| ------------- | -------------------------------------------------------------------- |
| `UARTTask`    | SoarOS UART output (`SOAR_PRINT`)                                    |
| `CubeTask`    | SoarOS system task                                                   |
| `DebugTask`   | Debug UART console on UART8                                          |
| `FlashTask`   | MX66L1G45G QSPI flash operations                                     |
| `PollingTask` | Initializes and polls all sensors, publishes via DataBroker, CAN node |
| `CANTask`     | CAN bus manager                                                      |
| `LoggingTask` | Subscribes to IMU / mag / baro / GPS data and logs it to flash        |

## Board-specific rules

- None as of now. The board is still under development and will have rules added as needed.
