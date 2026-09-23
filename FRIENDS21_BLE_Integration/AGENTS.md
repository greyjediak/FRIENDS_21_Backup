# Repository Guidelines

## Project Structure & Module Organization

This is an STM32CubeIDE firmware project for an STM32WB5MMGHX custom PCB. Application code lives in `Core/Src/`; project headers live in `Core/Inc/`. The main firmware, LIS2MDL SPI driver, and SD logging command handling are in `Core/Src/main.c`; register constants, GPIO aliases, and prototypes are in `Core/Inc/main.h`. USB CDC/MSC device glue lives under `USB_Device/`, ST USB Device middleware lives under `Middlewares/ST/STM32_USB_Device_Library/`, and FatFs lives under `Middlewares/Third_Party/FatFs/`. STM32 HAL vendor code is under `Drivers/` and should not be edited casually. `cube.ioc`, `.project`, `.cproject`, and `.mxproject` define CubeIDE/CubeMX configuration. Generated build outputs live in `Debug/`. Board references include `lis2mdl.pdf` and `schematic.pdf`.

## Build, Test, and Development Commands

Primary build path: use STM32CubeIDE `Project > Build Project`.

CLI build, when STM32CubeIDE make tools are available:

```powershell
& 'C:\ST\STM32CubeIDE_2.1.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.100.202601091506\tools\bin\make.exe' --directory=Debug all
```

The firmware artifact is `Debug/cube.elf`. Do not edit generated `Debug/*.mk` files; they are derived from CubeIDE settings.

After CubeMX regeneration, prefer a CubeIDE clean/build before relying on CLI make. The checked-in/generated `Debug/*.mk` files can become stale if CubeIDE has not refreshed managed build files, especially after adding USB middleware include paths and source folders.

## Coding Style & Naming Conventions

Use C11-compatible embedded C and STM32 HAL conventions. Keep CubeMX-managed edits inside `/* USER CODE BEGIN ... */` blocks. Match local indentation. Keep register macros uppercase with a peripheral prefix, for example `LIS2MDL_CFG_REG_A_VAL`. Keep private helpers `static`, with clear names such as `CS1_Select()`.

## Testing Guidelines

There is no automated test framework. Verification is by build, debugger, and hardware behavior. Build `Debug/cube.elf` after changes and check warnings. For LIS2MDL work, verify USB CDC output: both sensors should return `WHO_AM_I = 0x40`. Sensor data is printed over USB CDC only after the `p` command and stops after the `x` command. Printed/logged sensor samples use raw XYZ values plus raw magnitude; do not reintroduce milligauss conversion output unless explicitly requested. USB CDC enumerates as a virtual COM port; terminal settings can be `115200 8N1` with no flow control, though the baud rate is virtual for CDC.

## LIS2MDL Notes

The LIS2MDL sensors share `SPI1`; `MAG_CS1 = PA8` and `MAG_CS2 = PA4` are active-low software CS pins. Keep only one CS asserted. The sensors use 4-wire SPI, so write `CFG_REG_C = 0x34` before relying on MISO/SDO reads. Startup diagnostics use `LIS2MDL_DebugWhoAmI()`. Continuous 20 Hz mode uses `CFG_REG_A = 0x84`. SPI1 must use LIS2MDL-compatible settings: CPOL high, CPHA second edge, 8-bit data, software NSS, and a conservative prescaler such as `SPI_BAUDRATEPRESCALER_8`. CubeMX may regenerate SPI1 as mode 0 at a faster prescaler; preserve the USER CODE override in `MX_SPI1_Init()` or re-check it after regeneration. Use `lis2mdl.pdf` as the authority for register changes.

## USB CDC Notes

USB CDC is configured through CubeMX on USB FS (`PA11 = USB_DM`, `PA12 = USB_DP`) and the firmware can switch the USB device class between CDC and MSC at runtime. Runtime initialization should call `MX_USB_Device_Init()`, and `USB_LP_IRQHandler()` must call `HAL_PCD_IRQHandler(&hpcd_USB_FS)`. CDC transmit uses `CDC_Transmit_FS()` from `USB_Device/App/usbd_cdc_if.c`; application wrappers should only transmit after `hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED` and `pClassData != NULL`, and should avoid stack buffers for asynchronous USB transfers. `CDC_Receive_FS()` feeds the application command buffer read by `CDC_ReadCommand()`.

USB CDC commands currently handled in `main.c` are `d` to start SD logging, `s` to stop/sync SD logging, `e` to sync/unmount and switch the next USB session to mass storage, `p` to enable serial sensor sample printing, and `x` to disable serial sensor sample printing. Keep command responses on USB CDC; avoid console/stdout/stderr debug output.

## SD Card and USB MSC Notes

The SD card uses SPI2 through `Core/Src/sd_spi_diskio.c` and FatFs through `Core/Src/diskio.c`. SD logs are named `test_N.txt` and contain CSV columns `ms,s1_x,s1_y,s1_z,s1_mag,s2_x,s2_y,s2_z,s2_mag`. Magnitude is the raw integer square root of `x*x + y*y + z*z` for each sensor.

USB mass storage uses `USB_Device/App/usbd_storage_if.c` to expose the same SD card through the ST MSC class. The `e` command must stop logging, sync/close files, unmount FatFs, then switch USB to MSC so reconnecting USB exposes the SD card as mass storage.

CDC restoration after an MSC session is handled by `USB_Device_Service()` (called from the main loop) via two paths:

1. **SCSI eject (primary):** The ST MSC middleware's `SCSI_StartStopUnit` calls `USB_Device_NotifyMSCEjected()` when the host sends a safe-eject command (LOEJ=1, START=0). `USB_Device_Service()` converts `usb_msc_ejected = 1` into `usb_switch_to_cdc_pending = 1` and immediately stops MSC and starts CDC (no physical cable reconnect required). Serial message: `"USB mass storage ejected; COM port mode restored"`.

2. **Suspend timeout (fallback):** `HAL_PCD_DisconnectCallback` is **never triggered by the STM32WB USB FS HAL ISR** — the ISR handles SUSP, RESET, WKUP, CTR, SOF but has no disconnect event. Physical cable disconnect is instead detected by monitoring `hUsbDeviceFS.dev_state == USBD_STATE_SUSPENDED` for 5 continuous seconds after MSC has been fully enumerated at least once (guarded by `msc_was_configured`). Serial message: `"USB disconnect detected; COM port mode restored"`.

Do not restore the old `HAL_PCD_DisconnectCallback` → `USB_Device_NotifyDisconnected()` pattern as the primary restore path; it is dead code on this HAL. `USB_Device_TakeCDCRestoredMessage()` now returns a reason code: `0` = no message, `1` = SCSI eject, `2` = disconnect timeout.

## Commit & Pull Request Guidelines

No Git history is present, so no project-specific convention can be inferred. Use concise imperative commits, for example `Fix LIS2MDL WHO_AM_I constant`. Pull requests should describe behavior changed, hardware tested, build result, and any CubeMX regeneration.

## Agent-Specific Instructions

Be careful with generated STM32 files. Preserve user-code sections, avoid broad refactors in HAL/vendor code, and do not edit generated `Debug/` makefiles. If CubeMX regenerates code, re-check user-code blocks that set CS high, enforce mutually exclusive chip selects, configure LIS2MDL 4-wire SPI, restore SPI1 mode/prescaler for LIS2MDL, keep USB CDC transmit guarded until the device is configured, preserve the CDC command receive buffer, preserve the CDC/MSC runtime class switch, and keep the SD/MSC storage bridge include paths and source files in the project configuration.
