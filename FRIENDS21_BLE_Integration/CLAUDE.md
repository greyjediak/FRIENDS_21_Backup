# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Bare-metal STM32CubeIDE firmware for the STM32WB5MMGHX custom PCB. The application reads two LIS2MDL 3-axis magnetometers over SPI1, can print raw sensor samples over USB CDC, can log raw samples to an SPI2 SD card through FatFs, and can switch USB from CDC/COM mode to MSC mass-storage mode so the host can read the SD card.

This project is the **BLE integration branch**, forked from `FRIENDS21CDCMSC` to add BLE transmission of magnetometer data. BLE is now integrated — the ST P2P Server template advertises as `P2PSRV1` alongside working USB CDC. The USB layer was restructured first so it survives CubeMX regeneration (see [USB File Ownership](#usb-file-ownership-and-cubemx-regeneration)).

**If USB stops enumerating, read [USB and BLE share CLK48](#usb-and-ble-share-clk48) before anything else.** It is the single non-obvious interaction between the two stacks and it presents as a USB descriptor bug.

## Build

Primary method: use STM32CubeIDE `Project > Build Project` or `Ctrl+B`.

CLI build, when STM32CubeIDE make tools are available:

```powershell
& 'C:\ST\STM32CubeIDE_2.1.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.100.202601091506\tools\bin\make.exe' --directory=Debug all
```

The firmware artifact is `Debug/cube.elf`. Do not edit generated `Debug/*.mk` files. After CubeMX regeneration — or after adding any new source file — prefer a CubeIDE clean/build before relying on CLI make. CubeIDE regenerates `Debug/**/subdir.mk` on project refresh; a CLI make against a stale `subdir.mk` will silently skip new files and fail at link with undefined references.

To syntax-check individual translation units without the managed build (useful when `subdir.mk` is stale), compile with `-fsyntax-only` and the include paths from `.cproject`, defining `USE_HAL_DRIVER`, `STM32WB5Mxx`, and `DEBUG`.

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

## USB File Ownership and CubeMX Regeneration

**This is the most important convention in the project.** All custom USB behavior lives in files CubeMX does not own, so `.ioc` regeneration cannot destroy it.

| File | Owner | Contains |
|------|-------|----------|
| `Core/Src/usb_mode.c` | **User** | CDC/MSC mode state machine, runtime class switch, `MSC_Desc`, `USBD_static_malloc()` |
| `Core/Inc/usb_mode.h` | **User** | `USB_DeviceModeTypeDef`, mode API prototypes, `extern MSC_Desc` |
| `USB_Device/App/usb_device.c` | CubeMX | Pristine. Only `hUsbDeviceFS` and a CDC-only `MX_USB_Device_Init()` |
| `USB_Device/App/usb_device.h` | CubeMX | Pristine except one fenced `#include "usb_mode.h"` in `USER CODE BEGIN INCLUDE` |
| `USB_Device/Target/usbd_conf.c` | CubeMX | `USBD_static_malloc()` deliberately **removed** — see below |
| `USB_Device/App/usbd_desc.c` | CubeMX | Still carries legacy mode-branching; see note below |

Three design points make this work:

1. **The device always boots in CDC mode**, so CubeMX's stock `MX_USB_Device_Init()` body is already the correct boot path. No override is needed, and `usb_device.c` stays pristine.

2. **MSC gets its own descriptor set.** `MSC_Desc` in `usb_mode.c` is passed to `USBD_Init()` on the MSC path. This replaces the older approach of patching the CDC descriptors at runtime from inside `usbd_desc.c`, which could not be protected — that file has no user-code fences inside its descriptor callbacks. `MSC_Desc` reuses the three mode-independent CDC callbacks (LangID, Manufacturer, Serial) verbatim and supplies its own Device/Product/Config/Interface.

3. **`USBD_static_malloc()` lives in `usb_mode.c`, not `usbd_conf.c`.** CubeMX only knows about CDC, so its generated version sizes the buffer for `USBD_CDC_HandleTypeDef` alone — too small for `USBD_MSC_BOT_HandleTypeDef`. That failure is silent: it compiles clean and overruns the buffer the first time the device switches to MSC. Keeping the definition in a user-owned file turns the regression into a **duplicate-definition link error**, which is the intended alarm.

Do not "fix" that link error by deleting the `usb_mode.c` copy. Delete the regenerated one in `usbd_conf.c`.

**Known cleanup pending:** `usbd_desc.c` still contains the old CDC-vs-MSC branching in `USBD_CDC_DeviceDescriptor`, `USBD_CDC_ProductStrDescriptor`, `USBD_CDC_ConfigStrDescriptor`, and `USBD_CDC_InterfaceStrDescriptor`, plus the `USBD_MSC_*` private defines. That code is now **dead in MSC mode** (MSC goes through `MSC_Desc`) but still correct in CDC mode, so the build is green either way. Reverting `usbd_desc.c` to pristine is the last step needed to make the USB layer fully regeneration-proof.

## USB CDC/MSC Mode Switching

USB starts in CDC/COM mode. The `e` command stops SD logging, unmounts FatFs, then calls `USB_Device_SwitchToMSC()` in `Core/Src/usb_mode.c` so the SD card is exposed as USB mass storage.

Important files:

| Path | Purpose |
|------|---------|
| `Core/Src/usb_mode.c` | Runtime class selection, CDC/MSC switching, MSC descriptor set |
| `USB_Device/App/usbd_storage_if.c` | MSC block device bridge to FatFs disk I/O |
| `USB_Device/Target/usbd_conf.c` | USB low-level callbacks, including disconnect notification |
| `Middlewares/ST/STM32_USB_Device_Library/Class/MSC/` | ST MSC class middleware |

After an MSC session, CDC restoration is scheduled by two paths inside `USB_Device_Service()` (called from the main loop):

1. **SCSI eject (primary):** When the host sends a SCSI START STOP UNIT command with LOEJ=1 START=0, the ST MSC middleware calls `USB_Device_NotifyMSCEjected()`, which sets `usb_msc_ejected = 1`. The next service pass converts that to `usb_switch_to_cdc_pending = 1` and switches USB to CDC immediately (no physical reconnect required). The CDC message printed is `"USB mass storage ejected; COM port mode restored"`.

2. **Suspend timeout (fallback):** `HAL_PCD_DisconnectCallback` is **never called** by the STM32WB USB FS HAL ISR — the ISR has no disconnect interrupt. Physical cable disconnect is instead detected by monitoring `hUsbDeviceFS.dev_state == USBD_STATE_SUSPENDED` for 5 continuous seconds after MSC has been fully enumerated at least once (`msc_was_configured` guard). CDC restoration is then scheduled. The CDC message printed is `"USB disconnect detected; COM port mode restored"`.

`USB_Device_NotifyDisconnected()` and the `HAL_PCD_DisconnectCallback` hook in `usbd_conf.c` are retained as dead stubs in case a future HAL version calls them, but they are not the active restore mechanism on STM32WB.

`USB_Device_TakeCDCRestoredMessage()` returns `0` (no message ready), `1` (SCSI eject restore), or `2` (disconnect timeout restore). The main loop prints different strings for each reason.

In MSC mode the device enumerates as `"FRIENDS SD Mass Storage"` with PID `22337`; in CDC mode as `"STM32 Virtual ComPort"` with PID `22336`. Both share VID `1155`. If the MSC product string ever appears as the CDC one, `MSC_Desc` is not being reached.

## Code Structure

| Path | Purpose |
|------|---------|
| `Core/Src/main.c` | Application loop, LIS2MDL driver, CDC command handling, SD logging, CLK48 claim |
| `Core/Inc/main.h` | LIS2MDL register map, GPIO aliases, driver prototypes |
| `Core/Src/usb_mode.c` | **User-owned.** CDC/MSC switching, MSC descriptors, USB static allocator |
| `Core/Inc/usb_mode.h` | **User-owned.** USB mode types and API |
| `Core/Src/sd_spi_diskio.c` | SD-card SPI block I/O |
| `Core/Src/diskio.c` | FatFs disk I/O glue |
| `Core/Src/app_entry.c` | STM32_WPAN entry: CPU2 boot, transport layer, timer server |
| `STM32_WPAN/App/app_ble.c` | BLE GAP/GATT setup and advertising |
| `STM32_WPAN/App/p2p_server_app.c` | P2P Server service — replace with the magnetometer service |
| `USB_Device/App/usbd_cdc_if.c` | USB CDC interface and command receive buffer |
| `USB_Device/App/usb_device.c` | CubeMX-generated USB class init (CDC only) |
| `USB_Device/App/usbd_storage_if.c` | USB MSC storage callbacks |
| `Drivers/STM32WBxx_HAL_Driver/` | STM32 HAL library; avoid casual edits |
| `cube.ioc` | STM32CubeMX configuration; regenerates HAL init code |

Two functions in `main.c` exist solely for USB/BLE coexistence — see [USB and BLE share CLK48](#usb-and-ble-share-clk48):

| Function | Role |
|----------|------|
| `USB_ClockConfig_ClaimCLK48()` | Takes HSEM 5 and parks CLK48 on PLLSAI1. Called from `USER CODE BEGIN SysInit`. **Required.** |
| `USB_ClockGuard()` | Restores `CLK48SEL` if cleared. Called each main-loop pass. Insurance only — verified never to fire. |

## Peripheral Map

| Peripheral | Function | Key pins |
|------------|----------|----------|
| SPI1 | LIS2MDL magnetometers, CPOL=1, CPHA=2, 8-bit | PB5/PB4/PA5, MOSI/MISO/SCK |
| SPI2 | SD card | PC1/PC2/PD1 |
| ADC1 | Thermistors | PA0 ch5, PC3 ch4 |
| TIM2 | Input capture, remapped to USB SOF | PA15 CH1 |
| USB FS | CDC COM port or MSC mass storage | PA11/PA12 |
| RTC | LSI-clocked | n/a |
| IPCC / HSEM / RF | CPU1↔CPU2 mailbox, semaphores, radio | n/a |

CS pins: `MAG_CS1 = PA8`, `MAG_CS2 = PA4`, and SD card CS is `SD_CS`. LEDs are `RED = PB13`, `GREEN = PB14`, and `BLUE = PC6`.

Clock tree: MSI range 6 (4 MHz) → PLL (M=1, N=32, R=2) → SYSCLK 64 MHz, `FLASH_LATENCY_3`. HCLK2 (CPU2) is SYSCLK/2 = 32 MHz. USB and ADC are both clocked from PLLSAI1 (N=24) at 48 MHz. HSE 32 MHz is **on** — the BLE radio requires it, and `RFWakeUpClockSelection` is `RCC_RFWKPCLKSOURCE_HSE_DIV1024` because `CFG_BLE_LS_SOURCE` uses `SHCI_C2_BLE_INIT_CFG_BLE_LS_CLK_HSE_1024`.

LSE is deliberately **off**. Nothing needs it: the RTC runs on LSI and the BLE sleep clock is HSE/1024. CubeMX enables it during regeneration if you let it; that also makes `HAL_RCCEx_EnableMSIPLLMode()` live, which is otherwise inert. Leaving LSE off matches both the pre-BLE build and the `WB5MM_BLE_Sandbox` reference.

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

## USB and BLE share CLK48

**This is the one interaction between the USB and BLE stacks, and it presents as a USB bug.** If USB ever stops enumerating, check this before touching descriptors.

`CLK48` is a single 48 MHz domain feeding **both the USB peripheral and the RNG**. CPU1 owns PLLSAI1; CPU2 owns HSI48 and needs the RNG for BLE crypto and random addresses. Once the BLE stack is up, CPU2 asserts ownership: it resets `CCIPR.CLK48SEL` to its default (`00` = HSI48) and powers HSI48 down.

### Symptom

- Windows shows **"Unknown USB Device (Device Descriptor Request Failed)"**. No COM port, no mass storage volume.
- BLE works perfectly.
- Every USB source file is byte-identical to a build that worked.
- The 48 MHz config in `PeriphCommonClock_Config()` still reads correctly in source.

The D+ pull-up is asserted by `USBD_Start()` and does not depend on CLK48, so the host keeps seeing an attached device. But the serial interface engine needs 48 MHz to clock bits onto the wire, so the device physically cannot answer `GET_DESCRIPTOR`.

### The fix

In `main.c`, `USER CODE BEGIN SysInit` — after `PeriphCommonClock_Config()`, before `MX_USB_Device_Init()`:

```c
(void)HAL_HSEM_FastTake(CFG_HW_CLK48_CONFIG_SEMID);   /* claim CLK48 from CPU2 */
__HAL_RCC_USB_CONFIG(RCC_USBCLKSOURCE_PLLSAI1);        /* park it on CPU1's PLL */
```

`hw_conf.h` documents the mechanism, though nothing in the CubeMX flow prompts you to use it:

> *Index of the semaphore used to manage the CLK48 clock configuration. When the USB is required, this semaphore shall be taken before configuring the CLK48 for USB.*

### Measured evidence

Registers latched into globals at three points, stock CubeMX config (USB on PLLSAI1):

| Captured at | `CCIPR` | `CLK48SEL` | `CRRCR` | HSI48 |
|---|---|---|---|---|
| after `MX_USB_Device_Init()` | `0x14000000` | PLLSAI1 | `0x8500` | off |
| after `MX_APPE_Init()` | `0x14000000` | PLLSAI1 | `0x8500` | off |
| +3 s, BLE running | `0x10000000` | **HSI48** | `0x8500` | **off** |

`HSI48ON`/`HSI48RDY` are clear throughout, so USB gets **no clock at all**, not an inaccurate one. `dev_state` went `1` (DEFAULT) → `4` (SUSPENDED) and never reached `3` (CONFIGURED).

Bit fields: `CCIPR[27:26]` = `CLK48SEL` (`00` HSI48, `01` PLLSAI1_Q, `10` PLL_Q, `11` MSI). `CRRCR[0]` = `HSI48ON`, `[1]` = `HSI48RDY`, `[15:7]` = read-only factory trim.

### Why PLLSAI1 and not HSI48 + CRS

The intuitive fix — select HSI48, enable it, add CRS to trim against USB SOF — **does not work here**, because it makes USB depend on the one oscillator CPU2 power-manages. Measured with that config in place, `CRRCR` went `0x8503` → `0x8503` → `0x8500`: CPU2 switched the oscillator off at the 3 s mark. PLLSAI1 is the right target precisely because CPU2 has no interest in it; it is already running for the ADC.

### Notes

- **MSC inherits this identically.** Same peripheral, same dependency. Dropping CDC in favour of BLE streaming does not avoid it — plugging in to read the SD card still needs CLK48.
- **The semaphore is sufficient on its own.** `USB_ClockGuard()` was instrumented with a counter that stayed at zero across long runs with BLE connected. It is kept as cheap insurance because CPU2 is a closed binary ST updates, not because it is load-bearing.
- **Diagnosing this needs latched registers, not breakpoints.** Halting the CPU stops USB responding and the host drops the device, so a breakpoint near `MX_APPE_Init()` manufactures the same failure. Capture into `volatile` globals, free-run, then suspend and read via the plain Expressions view (Live Expressions can tear on values written continuously).
- **Red herring:** LSE being switched on by CubeMX. Harmless and unrelated.

## Remaining BLE Work

1. **RTC prescaler conflict — decision still open.** `MX_RTC_Init()` now uses `CFG_RTC_ASYNCH_PRESCALER` (`0x0F`) / `CFG_RTC_SYNCH_PRESCALER` (`0x7FFF`) with `CFG_RTCCLK_DIVIDER_CONF 0`, which explicitly does not support a 1 Hz calendar. `getTimestamp()` still reads `HAL_RTC_GetTime`/`GetDate` and now produces nonsense. Note the `Check_RTC_BKUP` fence is empty, so the RTC is re-initialised to `2000-01-01 00:00:00` on every boot — the "wall clock" was already uptime in disguise, so switching `getTimestamp()` to a `HAL_GetTick()` stamp loses nothing. The alternative is `CFG_RTCCLK_DIVIDER_CONF 16`, which also needs that branch corrected from `LSE_VALUE` (32768) to `LSI_VALUE` (32000).

2. **`RTC_WKUP_IRQHandler` is unwired.** Nothing defines it; the startup file leaves it weak-aliased to `Default_Handler` and `stm32wbxx_it.c` has no handler. `HW_TS_RTC_Wakeup_Handler()` therefore never runs and **every timer-server timer silently never fires**. Currently the only user is the fast→low-power advertising switch, so advertising just stays in fast mode and it goes unnoticed. Fix by enabling `RTC_WKUP_IRQn` in the `.ioc` NVIC tab — CubeMX then generates a handler calling `HAL_RTCEx_WakeUpTimerIRQHandler(&hrtc)`, which `app_conf.h` macro-redirects to `HW_TS_RTC_Wakeup_Handler()`. This matters as soon as anything drives BLE notifications off a `HW_TS` timer.

3. **Replace the P2P Server service** in `STM32_WPAN/App/p2p_server_app.c` with the magnetometer characteristic.

Keep `CFG_LPM_SUPPORTED` at `0`. Low-power mode would interfere with USB enumeration and SPI/SD timing.

### BLE integration reference

`../WB5MM_BLE_Sandbox` is the ST P2P Server template, verified working standalone. `STM32WB5MMGHX_FLASH.ld` is byte-identical to it and already reserves `RAM_SHARED` at `0x20030000` (10K) plus `MAPPING_TABLE` / `MB_MEM1` / `MB_MEM2`, with FLASH capped at 512K for the CPU2 wireless stack. Merged footprint is roughly 135 KB of 512 KB flash and 23 KB of 192 KB RAM.

## CubeIDE Code Generation Rules

The `.ioc` file controls HAL peripheral init. Regenerating from CubeMX overwrites everything outside `/* USER CODE BEGIN ... */` and `/* USER CODE END ... */` fences.

Order of preference for hand-written code:

1. **A user-owned file** CubeMX has never generated (for example `Core/Src/usb_mode.c`). Strongly preferred for new functions, data, and types.
2. **A user-code fence**, but only for code that must run *inside* a generated function body.
3. If neither is possible, restructure so it is. Several generated functions — notably the descriptor callbacks in `usbd_desc.c` — have no fences inside them at all.

Note that CubeMX has no knowledge of the FatFs or MSC middleware: `.mxproject` contains zero references to MSC, FatFs, `diskio`, or `Storage`, and the `.ioc` declares USB as CDC-only. Those were added by hand.

**After every CubeMX regeneration:**

- Delete the regenerated `USBD_static_malloc()` from `usbd_conf.c`; keep the one in `usb_mode.c`. The duplicate-definition link error is the reminder.
- Confirm `USB_ClockConfig_ClaimCLK48()` still runs from `USER CODE BEGIN SysInit` (it should — it is fenced). Without it USB dies silently once the BLE stack starts; see [USB and BLE share CLK48](#usb-and-ble-share-clk48).
- Check whether CubeMX re-enabled **LSE**. It is deliberately off; nothing needs it.
- Re-add the two hand-added include paths: `Middlewares/ST/STM32_USB_Device_Library/Class/MSC/Inc` and `Middlewares/Third_Party/FatFs/src`. CubeMX rewrites the include list and drops paths it does not manage. (Source files survive — `.cproject` uses whole-folder `sourceEntries`.)
- Confirm the fenced `#include "usb_mode.h"` survived in `usb_device.h` (it should — it is inside `USER CODE BEGIN INCLUDE`).
- Re-check user-code blocks that set chip selects high, enforce mutually exclusive LIS2MDL chip selects, configure LIS2MDL 4-wire SPI, restore SPI1 mode/prescaler, and preserve USB CDC command reception.
- Clean/build in CubeIDE so `Debug/**/subdir.mk` is regenerated before any CLI make.
- Verify the full MSC round trip, not just CDC: `e` → enumerates as "FRIENDS SD Mass Storage" → host eject → CDC restored.
