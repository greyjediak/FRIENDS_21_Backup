# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Bare-metal STM32CubeIDE firmware for the STM32WB5MMGHX custom PCB. The application reads two LIS2MDL 3-axis magnetometers over SPI1, can print raw sensor samples over USB CDC, can log raw samples to an SPI2 SD card through FatFs, and can switch USB from CDC/COM mode to MSC mass-storage mode so the host can read the SD card.

## Build

Primary method: use STM32CubeIDE `Project > Build Project` or `Ctrl+B`.

CLI build, when STM32CubeIDE make tools are available:

```powershell
& 'C:\ST\STM32CubeIDE_2.1.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.100.202601091506\tools\bin\make.exe' --directory=Debug all
```

The firmware artifact is `Debug/cube.elf`. Do not edit generated `Debug/*.mk` files. After CubeMX regeneration, prefer a CubeIDE clean/build before relying on CLI make because managed build files can become stale after adding USB middleware include paths or source folders.

## USB CDC Commands

USB CDC enumerates as a virtual COM port. Terminal settings can be `115200 8N1` with no flow control, though the baud rate is virtual for CDC.

Current commands handled in `Core/Src/main.c`:

| Command | Behavior |
|---------|----------|
| `d` | Mount SD card if needed, create the next `test_N.txt`, write the CSV header, and start SD logging |
| `s` | Sync/close the active log file and stop SD logging |
| `e` | Stop SD logging, sync/unmount FatFs, switch USB to MSC, and prompt the user to reconnect USB |
| `p` | Enable serial sensor sample printing over USB CDC |
| `x` | Disable serial sensor sample printing over USB CDC |

Sensor samples are not printed by default. When enabled with `p`, CDC output keeps raw XYZ axis values and adds raw magnitude for each sensor. Do not reintroduce milligauss conversion output unless explicitly requested.

## SD Logging

SD logging uses SPI2 through `Core/Src/sd_spi_diskio.c`, FatFs through `Core/Src/diskio.c`, and FatFs sources under `Middlewares/Third_Party/FatFs/src/`.

Log files are named `test_N.txt`. CSV columns are:

```text
ms,s1_x,s1_y,s1_z,s1_mag,s2_x,s2_y,s2_z,s2_mag
```

Magnitude is calculated per sensor as the raw integer square root of:

```text
sqrt(x*x + y*y + z*z)
```

The firmware periodically syncs the log file while logging. Keep normal `d` and `s` logging behavior independent from optional serial sample printing.

## USB CDC/MSC Mode Switching

USB starts in CDC/COM mode. The `e` command stops SD logging, unmounts FatFs, then calls the runtime USB switch path in `USB_Device/App/usb_device.c` so the next USB reconnect exposes the SD card as USB mass storage.

Important files:

| Path | Purpose |
|------|---------|
| `USB_Device/App/usb_device.c` | Runtime class selection and CDC/MSC switching |
| `USB_Device/App/usbd_desc.c` | Dynamic descriptor/PID/product strings for CDC vs MSC |
| `USB_Device/App/usbd_storage_if.c` | MSC block device bridge to FatFs disk I/O |
| `USB_Device/Target/usbd_conf.c` | USB low-level callbacks, including disconnect notification |
| `Middlewares/ST/STM32_USB_Device_Library/Class/MSC/` | ST MSC class middleware |

After an MSC session, CDC restoration is scheduled by two paths inside `USB_Device_Service()` (called from the main loop):

1. **SCSI eject (primary):** When the host sends a SCSI START STOP UNIT command with LOEJ=1 START=0, the ST MSC middleware calls `USB_Device_NotifyMSCEjected()`, which sets `usb_msc_ejected = 1`. The next service pass converts that to `usb_switch_to_cdc_pending = 1` and switches USB to CDC immediately (no physical reconnect required). The CDC message printed is `"USB mass storage ejected; COM port mode restored"`.

2. **Suspend timeout (fallback):** `HAL_PCD_DisconnectCallback` is **never called** by the STM32WB USB FS HAL ISR — the ISR has no disconnect interrupt. Physical cable disconnect is instead detected by monitoring `hUsbDeviceFS.dev_state == USBD_STATE_SUSPENDED` for 5 continuous seconds after MSC has been fully enumerated at least once (`msc_was_configured` guard). CDC restoration is then scheduled. The CDC message printed is `"USB disconnect detected; COM port mode restored"`.

`USB_Device_NotifyDisconnected()` and the `HAL_PCD_DisconnectCallback` hook in `usbd_conf.c` are retained as dead stubs in case a future HAL version calls them, but they are not the active restore mechanism on STM32WB.

`USB_Device_TakeCDCRestoredMessage()` returns `0` (no message ready), `1` (SCSI eject restore), or `2` (disconnect timeout restore). The main loop prints different strings for each reason.

## Code Structure

| Path | Purpose |
|------|---------|
| `Core/Src/main.c` | Application loop, LIS2MDL driver, CDC command handling, SD logging |
| `Core/Inc/main.h` | LIS2MDL register map, GPIO aliases, driver prototypes |
| `Core/Src/sd_spi_diskio.c` | SD-card SPI block I/O |
| `Core/Src/diskio.c` | FatFs disk I/O glue |
| `USB_Device/App/usbd_cdc_if.c` | USB CDC interface and command receive buffer |
| `USB_Device/App/usb_device.c` | USB class init and CDC/MSC switching |
| `USB_Device/App/usbd_storage_if.c` | USB MSC storage callbacks |
| `Drivers/STM32WBxx_HAL_Driver/` | STM32 HAL library; avoid casual edits |
| `cube.ioc` | STM32CubeMX configuration; regenerates HAL init code |

## Peripheral Map

| Peripheral | Function | Key pins |
|------------|----------|----------|
| SPI1 | LIS2MDL magnetometers, CPOL=1, CPHA=2, 8-bit | PB5/PB4/PA5, MOSI/MISO/SCK |
| SPI2 | SD card | PC1/PC2/PD1 |
| ADC1 | Thermistors | PA0 ch5, PC3 ch4 |
| TIM2 | Input capture, remapped to USB SOF | PA15 CH1 |
| USB FS | CDC COM port or MSC mass storage | PA11/PA12 |
| RTC | LSI-clocked | n/a |

CS pins: `MAG_CS1 = PA8`, `MAG_CS2 = PA4`, and SD card CS is `SD_CS`. LEDs are `RED = PB13`, `GREEN = PB14`, and `BLUE = PC6`.

## LIS2MDL Driver

The sensor driver lives in `Core/Src/main.c`. The LIS2MDL sensors share SPI1 and use function pointers for chip-select assert/deassert so only one sensor is selected at a time.

Key helpers:

| Function | Purpose |
|----------|---------|
| `LIS2MDL_CheckWhoAmI` | Reads `WHO_AM_I`; expected value is `0x40` |
| `LIS2MDL_Init` | Configures continuous 20 Hz mode and 4-wire SPI |
| `LIS2MDL_ReadXYZ` | Reads raw signed 16-bit XYZ values |
| `LIS2MDL_MagnitudeRaw` | Calculates raw magnitude from XYZ |

Important: `LIS2MDL_SPI_WriteReg`, `LIS2MDL_SPI_ReadReg`, and `LIS2MDL_SPI_ReadRegs` use `hspi1`; they are not generic SPI utilities.

## CubeIDE Code Generation Rules

The `.ioc` file controls HAL peripheral init. Regenerating from CubeMX overwrites everything outside `/* USER CODE BEGIN ... */` and `/* USER CODE END ... */` fences. Keep hand-written code inside user-code fences or in fully user-managed files.

After CubeMX regeneration, re-check user-code blocks that set chip selects high, enforce mutually exclusive LIS2MDL chip selects, configure LIS2MDL 4-wire SPI, restore SPI1 mode/prescaler, preserve USB CDC command reception, preserve CDC/MSC class switching, and keep FatFs/MSC include paths and source files in the project.
