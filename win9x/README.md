# DaynaPORT SCSI/Link — Windows 95/98/ME driver (NDIS 4.0 + SCSI VxD)

Single-module legacy build mirroring the `linux-2.0` driver, adapted to the
9x architecture: an NDIS 4.0 miniport plus a companion **dynamic SCSI VxD**,
because Windows 9x has no NT-style SCSI pass-through IOCTL and no
`\Device\ScsiPortN` device objects for a .sys driver to open.

## Layout

| File | Purpose |
|------|---------|
| `scsilink.c` | the NDIS 4.0 miniport; forwards every SCSI command to the VxD |
| `daynasc.h`  | shared command block between the .sys and the VxD |
| `scsilink.inf` | 9x (`$CHICAGO$`) install: Net service + VxD registration |
| `sources` | `build.exe` project for `scsilink.sys` (Win9x DDK) |
| `daynasc/daynasc.vxd.c` | the SCSI VxD (ASPI SRBs, FIND + command) |
| `daynasc/daynasc.def` | VxD module definition (DDB export) |
| `daynasc/sources` | `build.exe` project for `daynasc.vxd` |

## How the SCSI side works

The .sys opens `\\.\DAYNASC` and issues one `DAYNASC_SCSI_CMD` per command.
The VxD owns the bus through the ASPI manager (SRB `SC_EXEC_SCSI_CMD`), keeps
the adapter's single-command-slot discipline, and answers `FIND` (INQUIRY scan
for type 0x03 + vendor `"Dayna"` + product `"SCSI/Link"`).  All SCSI I/O stays
in the miniport's worker thread; NDIS never blocks in its own send path.

### ⚠ Verification points (Win9x DDK needed to finalize)

This target is the **least-validated** of the legacy suite and cannot be
brought up without the Win9x DDK and real hardware:

1. **ASPI ring-0 dispatch** — `DaynascAspiSend()` in `daynasc.vxd.c` is a
   buildable stub.  Confirm the ASPI32 VxD service name/convention and swap in
   the real call (ASPI command service or the IOS path).  The surrounding VxD
   code (W32 device-I/O entry, global-event post, FIND, serialization) remains
   unvalidated until that call is wired and built.
2. **.sys → VxD channel** — the .sys calls `CreateFileW`/`DeviceIoControl`/
   `CreateThread`/`WaitForSingleObject` from ring 0 through ntkern.  Verify
   these exports against the 9x DDK's ntkern thunk (the declarations at the
   top of `scsilink.c` are intentionally self-contained).
3. **INF VxD loading** — the `[daynasc.AddReg]` VMM32Files entry assumes the
   classic static-VxD registration; confirm the 9x signature/DestDir values.

## Build

Launch the Windows 9x DDK build environment and run `build -cZ` in both
`win9x\` (produces `scsilink.sys`) and `win9x\daynasc\` (produces
`daynasc.vxd`).

## Install

1. Copy `scsilink.sys`, `daynasc.vxd`, `scsilink.inf` to a dir on the 9x box.
2. Control Panel → Network → Add → Adapter → "Have Disk"; the VxD is
   registered from the same INF.
3. Bind TCP/IP, set an address, ping across the Wi-Fi bridge.

## Registry tunables

Same `PollMs`, `Poll0Ms`, `FastHold`, `TxBurst`, `RxReqLen`, `UsbBridge`,
`RawBridge`, `Debug` DWORDs under `HKLM\SYSTEM\CurrentControlSet\Services\scsilink\Parameters`.

## Notes

* Mirrors the `linux-2.0` behavior model (poll loop, single command slot,
  ENABLE-once + ~0.5 s settle, MAC from RETRIEVE STATS).
* USB bridge: 9x has no USB stack worth targeting here; leave `UsbBridge` = 0.
* First priority for hardware bring-up is win2kxp (NT pass-through is the
  simplest transport); apply the same poll/arbitration fixes to this port.
* `CheckForHang` converts the 4-second threshold through
  `KeQueryTimeIncrement`; it is not a fixed system-tick count.
* The NDIS 4 miniport now uses the classic initialization, attributes and pool
  APIs. TX packets remain owned by the miniport until the worker completes the
  corresponding SCSI `SEND`; queued packets are failed during halt.
* The main adapter install now references the VxD copy/registry sections, but
  the exact VMM32Files registration still requires a real Win9x setup test.
