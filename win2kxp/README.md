# DaynaPORT SCSI/Link — Windows 2000 / XP driver (NDIS 5.1)

Single-module legacy build mirroring the `linux-2.4` driver: one NDIS 5.1
miniport that owns its own SCSI I/O (no companion split — that is a modern
NDIS 6/10-11 constraint).  Reuses the shared protocol core
`..\win10-11\shared\daynaport.h`.

## Layout

| File | Purpose |
|------|---------|
| `scsilink.c` | the driver: NDIS 5.1 miniport + SCSI transport + poll worker |
| `scsilink.inf` | Class=Net install, root-enumerated `ROOT\SCSILINK` |
| `sources` | `build.exe` project intended for XP DDK 3790 and WDK 7/7.1 |

## How it differs from the Win 10/11 build

* One driver, not two.  `scsilink.sys` sends SCSI itself instead of calling a
  KMDF companion — NDIS 4/5 miniports are not under the "must not block in the
  send path" rule the NDIS 6/10-11 design was built around (and there is no
  KMDF in-box on XP).
* SCSI target discovery is a runtime **INQUIRY scan of `\Device\ScsiPortN`**
  (ports 0..15, targets 0..15, LUNs 0..7), matching device type 0x03 +
  vendor `"Dayna"` + product `"SCSI/Link"`.  Commands go out as
  `IOCTL_SCSI_PASS_THROUGH_DIRECT` to the port device.  This is the classic
  storage-stack pass-through that works without a class driver for the
  Processor device.
* `UsbBridge` is a **registry parameter**, not auto-detected (no bus tree to
  walk on this stack).  USB storage on Win2K/XP is `USBSTOR`, not
  `\Device\ScsiPortN`, so a BlueSCSI-V2-over-USB test target is **not** found
  by this scan — that needs a `USBSTOR` enumeration extension (TODO).
* `RawBridge` is also a registry parameter: BlueSCSI's DaynaPORT raw bridge
  over native SCSI caps both READ and WRITE at 512 bytes, so set it to 1 (and
  `UsbBridge` stays 0) to switch READ requests and WRITE chunks to 512.

## Build

* **XP DDK 3790:** launch the checked/free build environment, then `build -cZ`.
* **WDK 7 / 7.1:** run the `Win7 x86/x64 Free Build Environment` from the
  Start menu, then `build -cZ`.
* Output: `objfre\...\scsilink.sys` / `objchk\...\scsilink.sys`.

## Install

1. Copy `scsilink.sys` + `scsilink.inf` to the target.
2. XP: Network Connections → right-click → Properties → Install → Adapter →
   Have Disk.  Or: `devcon install scsilink.inf ROOT\SCSILINK`.
3. Test signing (XP x64): `bcdedit /set testsigning on` + reboot.
4. The adapter appears in Network Connections; set an IP and ping across the
   Wi-Fi bridge.

## Registry tunables

`HKLM\SYSTEM\CurrentControlSet\Services\scsilink\Parameters` (REG_DWORD,
mirroring the linux-2.4 module parameters):

| Name | Default | Meaning |
|------|---------|---------|
| `PollMs`    | 80  | idle interval between empty READs (ms) |
| `Poll0Ms`   | 20  | fast interval during activity (ms) |
| `FastHold`  | 16  | empty polls to stay fast after a burst |
| `TxBurst`   | 16  | max frames to send before one RX poll |
| `RxReqLen`  | 4096 | bytes requested per READ (2048–16384) |
| `UsbBridge` | 0   | USB MSC chunked mode (0=off) |
| `RawBridge` | 0   | BlueSCSI DaynaPORT raw bridge: 512-byte READ/WRITE (0=off) |
| `Debug`     | 0   | DbgPrint tracing on/off |

## Notes / known gaps

* The miniport uses the classic NDIS 5 `InitializeHandler` contract
  (`OpenErrorStatus`, selected medium, medium array, adapter handle and
  wrapper configuration context).  It must not be confused with the NDIS 6
  `PNDIS_MINIPORT_INIT_PARAMETERS` callback used by the Windows 10/11 port.
* SPTD needs NT 4.0 SP5 or later if you ever back-port this to NT4 — see
  `..\winnt4`.
* SCSI errors: after 10 consecutive failed READs the driver drops the link,
  releases the port object, and rescans (re-ENABLE + re-read MAC).
* `CheckForHang` resets the adapter if the poll loop stalls ~4 s.
* OID stats are the generic 802.3 set; the DaynaPORT's three hardware counters
  are only used for the MAC (first 6 bytes of RETRIEVE STATS), like the Linux
  driver.
* TX packets remain owned by the miniport until the worker completes the
  corresponding SCSI `SEND`; queued packets are failed during halt.
* `ResetHandler` is intentionally conservative: it does not issue SCSI I/O
  from the callback.  A production reset path still needs NDIS-version-specific
  synchronous/asynchronous reset validation.
* The INF contains both the undecorated model section for x86-era systems and
  the `NTamd64` section for x64 installation; verify with the target setup API.
