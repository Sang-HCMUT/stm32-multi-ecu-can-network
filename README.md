# STM32 Multi-ECU CAN Bus Firmware (Bare-Metal / HAL)

[![Host Unit Tests](https://github.com/Sang-HCMUT/stm32-multi-ecu-can-network/actions/workflows/ci.yml/badge.svg)](https://github.com/Sang-HCMUT/stm32-multi-ecu-can-network/actions/workflows/ci.yml)

Bare-metal STM32F103C8Tx firmware for **3 ECUs** (**EPS**, **ABS**, **Airbag**) communicating over a **500 kbps CAN 2.0A Bus**, focused on low-level embedded peripheral programming (`bxCAN`, `ADC + DMA`, `EXTI`, `PWM`, `I2C`, `USART`) and real-time fail-safe control.

## Architecture

```mermaid
flowchart TB
    subgraph ECUs["STM32F103C8Tx ECU Nodes"]
        direction LR
        EPS["<b>EPS ECU (0x100)</b><br/>ADC1 + DMA · TIM3_CH1 Servo"]
        ABS["<b>ABS ECU (0x102)</b><br/>EXTI Encoders · TIM3 4x PWM"]
        AIRBAG["<b>Airbag ECU (0x010)</b><br/>I2C2 MPU6050 (±8g) · TIM2_CH1 Buzzer"]
    end

    CAN(["<b>500 kbps CAN 2.0A Bus</b><br/>SN65HVD230 · IDLIST Filter · AutoBusOff"])

    EPS -->|"TX 0x100: Throttle, Brake, Steer"| CAN
    CAN -->|"RX 0x010"| EPS

    ABS -->|"TX 0x102: RPM, ABS Flag"| CAN
    CAN -->|"RX 0x100, 0x010"| ABS

    AIRBAG -->|"TX 0x010: Crash Flag"| CAN
    CAN -->|"RX 0x100, 0x102"| AIRBAG
```

- **EPS (`EPS/`)**: Reads steering & brake potentiometers via `ADC1 + DMA`, smooths servo steering (`TIM3_CH1`) using EMA filtering, hysteresis deadband, and slew-rate limiting, enters a 3 s idle mode (servo PWM off, CAN rate reduced to 500 ms), and transmits `0x100` (50 ms active / 500 ms idle).
- **ABS (`ABS/`)**: Counts wheel encoder pulses via `EXTI` (`PA4`, `PA5`) with atomic critical-section capture (PRIMASK saved and restored around `__disable_irq`), drives 4-channel H-bridge PWM (`TIM3`) with soft-start ramping, performs 10 Hz ABS stutter braking (`brake > 30%`, `RPM < 100`), enforces a `1200 ms` CAN RX timeout fail-safe (checked every 10 ms, so detection within 1200 to 1210 ms), rejects `0x100` frames with a DLC other than 3, and transmits `0x102` (50 ms, RPM saturated to 16 bits).
- **Airbag (`Airbag/`)**: Reads 3-axis acceleration from `MPU6050` (`±8g`, `4096 LSB/g`) over `I2C2` (10 ms timeout), detects impacts (`> 5.0g` via integer squared-magnitude threshold without float/sqrt in the hot path), triggers a 5 s `TIM2_CH1` buzzer alert, broadcasts emergency stop `0x010` (`data[0] = 1`) every 100 ms, and logs CAN bus telemetry plus `CAN_ESR` (`TEC`/`REC`) error counters over `USART1` (115200 bps).
- **CAN Reliability (All Nodes)**: Configured `bxCAN` with `CAN_FILTERMODE_IDLIST` hardware acceptance filtering (`EPS`: `0x010`; `ABS`: `0x100`, `0x010`; `Airbag`: `0x100`, `0x102`) and `AutoBusOff = ENABLE` for automatic bus-off recovery.

## CAN Bus Matrix (500 kbps, Standard ID)

| CAN ID | Producer | Period | Payload |
| :--- | :--- | :--- | :--- |
| `0x010` | Airbag | 500 ms safe heartbeat (`data[0] = 0`) / 100 ms during a crash (`data[0] = 1`) | `[0]`: `0` = safe, `1` = crash emergency stop (highest arbitration priority) |
| `0x100` | EPS | 50 ms / 500 ms | `[0]`: throttle %, `[1]`: brake %, `[2]`: steering (0–255) |
| `0x102` | ABS | 50 ms | `[0–1]`: average RPM (big-endian), `[2]`: `abs_active` |

## Build & Flash (ST-Link SWD / USB-UART TTL)

### 1. Build (CMake + Ninja + `arm-none-eabi-gcc`)
```powershell
cd Airbag   # or EPS / ABS
cmake --preset Debug
cmake --build --preset Debug
```

### 2. Flash to `0x08000000` (`flash_uart.py`)

#### Option A: ST-Link (SWD)
Connect `SWDIO`, `SWCLK`, `GND`, `3V3` (`BOOT0 = 0`) and run:
```powershell
python flash_uart.py --node Airbag --method swd
python flash_uart.py --node EPS --method swd
python flash_uart.py --node ABS --method swd
```
*(Or use `--method auto` to try ST-Link first and automatically fall back to USB-UART.)*

#### Option B: USB-UART TTL (No ST-Link)
1. Wire `USB-UART TX -> PA10`, `USB-UART RX -> PA9`, `GND -> GND`.
2. Set `BOOT0 = 1`, `BOOT1 = 0`, press **RESET**, then run:
```powershell
python flash_uart.py --node Airbag --port COM4
python flash_uart.py --node EPS --port COM4
python flash_uart.py --node ABS --port COM4
```
3. Set `BOOT0 = 0` and press **RESET** to run, or log/export CAN bus telemetry (`115200` bps) to CSV using Python:
```powershell
python flash_uart.py --port COM4 --monitor-only
python tools/can_logger.py --port COM4
```

## Hardware Prototype

![Full 3-ECU CAN Bus Testbench](assets/hw_overview.jpg)

| EPS ECU (`0x100`) | ABS ECU (`0x102`) | Airbag ECU (`0x010`) |
| :---: | :---: | :---: |
| ![EPS ECU](assets/hw_eps.jpg) | ![ABS ECU](assets/hw_abs.jpg) | ![Airbag ECU](assets/hw_airbag.jpg) |
| STM32F103 + Potentiometers + SG90 Servo + SN65HVD230 | STM32F103 + Dual DC Motors + Encoders + SN65HVD230 | STM32F103 + MPU6050 + Buzzer + SN65HVD230 |

### MCU Pinout Configurations (STM32CubeMX)

#### 1. Airbag ECU (`0x010`)
![Airbag ECU Pinout](assets/pinout_airbag.png)

| Peripheral | Pins | Function |
| :--- | :--- | :--- |
| `CAN` | `PB8` (`CAN_RX`), `PB9` (`CAN_TX`) | 500 kbps CAN bus transceiver |
| `I2C2` | `PB10` (`SCL`), `PB11` (`SDA`) | MPU6050 3-axis accelerometer (`±8g`) |
| `TIM2` | `PA0` (`TIM2_CH1`) | Crash alert buzzer PWM |
| `USART1` | `PA9` (`TX`), `PA10` (`RX`) | CAN telemetry & `CAN_ESR` logging (`115200` bps) |
| `SWD` | `PA13` (`SWDIO`), `PA14` (`SWCLK`) | ST-Link debug & flash |

#### 2. EPS ECU (`0x100`)
![EPS ECU Pinout](assets/pinout_eps.jpg)

| Peripheral | Pins | Function |
| :--- | :--- | :--- |
| `CAN` | `PB8` (`CAN_RX`), `PB9` (`CAN_TX`) | 500 kbps CAN bus transceiver |
| `ADC1` | `PA0` (`IN0`), `PA1` (`IN1`) | Steering & brake potentiometers (DMA) |
| `TIM3` | `PA6` (`TIM3_CH1`) | Steering servo PWM (50 Hz: PSC 71, ARR 19999, 1 µs per count, CCR 1000–2000) |
| `USART1` | `PA9` (`TX`), `PA10` (`RX`) | Debug telemetry (`115200` bps) |
| `SWD` | `PA13` (`SWDIO`), `PA14` (`SWCLK`) | ST-Link debug & flash |

#### 3. ABS ECU (`0x102`)
![ABS ECU Pinout](assets/pinout_abs.jpg)

| Peripheral | Pins | Function |
| :--- | :--- | :--- |
| `CAN` | `PB8` (`CAN_RX`), `PB9` (`CAN_TX`) | 500 kbps CAN bus transceiver |
| `EXTI` | `PA4` (`EXTI4`), `PA5` (`EXTI5`) | Dual wheel-speed encoder pulse capture |
| `TIM3` | `PA6` (`CH1`), `PA7` (`CH2`), `PB0` (`CH3`), `PB1` (`CH4`) | 4-channel H-bridge motor PWM |
| `USART1` | `PA9` (`TX`), `PA10` (`RX`) | Debug telemetry (`115200` bps) |
| `SWD` | `PA13` (`SWDIO`), `PA14` (`SWCLK`) | ST-Link debug & flash |

## Verification & Host Testing

Host-based C unit and fail-safe tests reside under `tests/` (using STM32 HAL mocks in `tests/mocks/`) and run automatically via GitHub Actions (`.github/workflows/ci.yml`).

| Test Suite | Target Firmware | Verified Scenarios |
| :--- | :--- | :--- |
| [test_abs.c](tests/test_abs.c) | `ABS/Core/Src/main.c` | `1200 ms` CAN `0x100` timeout cuts all 4 motor PWM channels (boundary: valid at 1199 ms, fail-safe at 1201 ms), Airbag `0x010` (`data[0] = 1`) crash stop & recovery, `10 Hz` ABS stutter braking + `0x102` TX, wrong-DLC `0x100` rejected without refreshing the timeout, PRIMASK restored after pulse capture |
| [test_eps.c](tests/test_eps.c) | `EPS/Core/Src/main.c` | Active steering `0x100` TX, Airbag `0x010` (`data[0] = 1`) crash disables Servo PWM inside the ISR and forces `throttle = 0`, `brake = 100%` (log deferred out of the ISR), `3 s` idle mode |
| [test_airbag.c](tests/test_airbag.c) | `Airbag/Core/Src/main.c` | `1.0g` safe `0x010` (`data[0] = 0`) heartbeat, I2C error resilience, `4.0g` single-axis reading does not trigger, `> 5.0g` impact triggers buzzer (`5000 ms`) + `0x010` (`data[0] = 1`) broadcast, CAN sniffer RX (`0x100`, `0x102`) |

Run locally on Linux / WSL / MSYS2 with `gcc`:
```bash
bash tests/run_tests.sh
```
