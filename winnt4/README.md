# DaynaPORT SCSI/Link — Windows NT 4.0 driver (NDIS 4.0)

Single-module legacy build mirroring the `linux-2.0` driver: one NDIS 4.0
miniport that owns its own SCSI I/O.  Reuses the shared protocol core
`..\win10-11\shared\daynaport.h`.

## Layout

| File | Purpose |
|------|---------|
| `scsilink.c` | the driver: NDIS 4.0 miniport + SCSI transport + poll worker |
| `scsilink.inf` | NT4 Network-applet install (`[scsilink.ndi]` section) |
| `sources` | `build.exe` project (NT 4.0 DDK) |

## How it differs from the Win 2K/XP build

Mechanically the same single-module design (see `..\win2kxp\README.md`), with
the era deltas:

* NDIS 4.0 characteristics (`NDIS40_MINIPORT_CHARACTERISTICS`, no
  PnPEventHandler), and no OID_PNP_* support — those are NDIS 5.x additions.
* No PnP: the medium is negotiated via `OID_GEN_MEDIA_SUPPORTED` / `IN_USE`
  rather than the NDIS 5 init-parameters, and the driver installs from the
  Network Control Panel applet, not `devcon`.
* SCSI is the same: INQUIRY scan of `\Device\ScsiPortN` + synchronous
  `IOCTL_SCSI_PASS_THROUGH_DIRECT` (available since NT 3.51 / SP5 era).

## Build

Launch the NT 4.0 DDK free/checked build environment and run `build -cZ`.
Output: `objfre\...\scsilink.sys` / `objchk\...\scsilink.sys`.

## Install

1. Copy `scsilink.sys` + `scsilink.inf` to a floppy/dir on the NT4 box.
2. Control Panel → Network → Adapters → Add → "Have Disk".
3. The adapter binds to the installed transports; set an IP and ping across
   the Wi-Fi bridge.

## Registry tunables

Same `PollMs`, `Poll0Ms`, `FastHold`, `TxBurst`, `RxReqLen`, `UsbBridge`,
`RawBridge`, `Debug` DWORDs as Win2K/XP, under
`HKLM\SYSTEM\CurrentControlSet\Services\scsilink\Parameters`.

## Notes / known gaps

* The miniport uses the classic NDIS 4 `InitializeHandler` contract rather
  than the NDIS 5/6 initialization structures used by newer Windows ports.
* Adapter registration uses the classic `NdisMSetAttributes` call; do not
  substitute the NDIS 5 `NdisMSetAttributesEx` form when building with the
  NT4 DDK.
* The NT4 OID list intentionally omits the later `OID_GEN_STATISTICS` /
  `NDIS_STATISTICS` interface; legacy counters remain available through the
  individual NDIS 4 OIDs.
* NT4-era SCSI HBAs (e.g. AHA-1542) are slow; keep `RxReqLen` at 4096.
* USB bridge (BlueSCSI over USB) is out of scope on NT4 (no USB); `UsbBridge`
  is only relevant if some USB-SCSI bridge exposes itself as a SCSI port.
* The `Ndi\Interfaces` binding uses `UpperRange "ndis3"` (the binding range
  NDIS 4 miniports and NT4 transports actually use on this era).
* The implementation follows the `linux-2.0` behavior model; no NT4 build or
  real-hardware validation record is committed in this repository.
* TX packets remain owned by the miniport until the worker completes the
  corresponding SCSI `SEND`; queued packets are failed during halt.
* `ResetHandler` is intentionally conservative: it does not issue SCSI I/O
  from the callback.  A production reset path still needs NDIS-version-specific
  synchronous/asynchronous reset validation.
