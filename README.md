# DaynaPORT SCSI/Link — Windows drivers

Windows driver suite for the **DaynaPORT SCSI/Link** SCSI-to-Ethernet adapter
(1990s real hardware; emulated by BlueSCSI V2, ZuluSCSI, PiSCSI).  One
directory per Windows era, mirroring the sibling Linux repo
(`daynaport-scsilink-linux-driver/`, the source of truth for the protocol).

| Directory | Target OS | Shape | Tracks |
|-----------|-----------|-------|--------|
| `win10-11/` | Windows 10/11 | two-driver split: KMDF companion (`daynaportfn.sys`, owns SCSI) + NDIS 6 miniport (`daynaportnd.sys`) | `linux-7.0` |
| `win2kxp/`  | Windows 2000 / XP | single NDIS 5.1 miniport, owns SCSI via `IOCTL_SCSI_PASS_THROUGH_DIRECT` | `linux-2.4` |
| `winnt4/`   | Windows NT 4.0 | single NDIS 4.0 miniport, owns SCSI via SPTD | `linux-2.0` |
| `win9x/`    | Windows 95/98/ME | NDIS 4.0 miniport + companion SCSI VxD (`daynasc.vxd`) | `linux-2.0` |

Shared protocol core: `win10-11/shared/daynaport.h` (C89-clean, vendored from
`lib/daynaport.h`; reached from the legacy dirs as
`..\win10-11\shared\daynaport.h`).

## Build toolchains

| Era | Toolchain |
|-----|-----------|
| Win 10/11 | Visual Studio + WDK (KMDF 1.31, NDIS 6.40); `DaynaPort.sln` |
| Win 2K/XP | XP DDK 3790 or WDK 7/7.1 build environment (`build -cZ`) |
| NT 4.0 | NT 4.0 DDK (`build -cZ`) |
| Win 9x | Windows 9x DDK (`build -cZ` in `win9x\` and `win9x\daynasc\`) |

## Protocol facts (see `../daynaport-scsilink-linux-driver/reference/`)

* Processor device (type 0x03), discovered by INQUIRY — never assume a target.
* No receive interrupt — RX is polling-only via READ(6); one SCSI command slot
  means TX/RX are arbitrated.
* RX records: `[2-byte BE len][4-byte flags][frame]`, walk by length, stop on
  zero-length; FCS unreliable.
* MAC from RETRIEVE STATS (0x09) at init — never assume it.
* After ENABLE, wait ~0.5 s before further commands.
* BlueSCSI V2 is the primary target (Wi-Fi bridge joined first).

## Legacy tunables

Registry DWORDs under
`HKLM\SYSTEM\CurrentControlSet\Services\scsilink\Parameters`:
`PollMs` (80), `Poll0Ms` (20), `FastHold` (16), `TxBurst` (16), `RxReqLen`
(4096), `UsbBridge` (0), `RawBridge` (0), `Debug` (0).

The two bridge tunables select the 512-byte-phase chunked protocol.  `UsbBridge`
is for a USB MSC bridge (WRITE chunks 506, READ requests stay at `RxReqLen`);
`RawBridge` is for BlueSCSI's DaynaPORT raw bridge over native SCSI, which caps
**both** READ and WRITE at 512 bytes (READ requests and WRITE chunks 512).

## Status

All four era directories contain source-level driver implementations, but the
legacy ports have different validation status.  Win2K/XP and NT4 have direct
SCSI pass-through implementations; Win9x has the NDIS miniport and VxD
transport skeleton, but its ASPI dispatch is still a stub.  This repository does not include
reproducible Windows driver build or installation evidence: there are no
committed driver binaries, catalogs, build logs, or hardware-test records.
This does not prove that the drivers were never built or installed outside the
repository.  A CI workflow now runs the host-side protocol-core tests; it does
not build or install the Windows drivers.  See each directory's README for the
build steps and per-era verification points.

The current evidence boundary is summarized in
[`docs/validation-matrix.md`](docs/validation-matrix.md).

The Win 10/11 code now fails RX and statistics requests when the underlying
SCSI command fails, joins an unreferenced worker thread before error cleanup,
and uses forward declarations required by modern MSVC C builds.  These are
source-level fixes only; they do not replace a real WDK build or BlueSCSI test.

Some earlier development may have used MinGW-based DDK headers or tools.  API
names and declarations available there are not evidence that the same source
builds with Microsoft's WDK.  WDK compatibility must be confirmed with the
target WDK version, especially for NDIS, KMDF, SCSI pass-through, VxD, and
legacy kernel APIs.

The legacy sources now use era-appropriate NDIS initialization, adapter
registration, packet/buffer pool, and TX completion patterns.  These are
source-level corrections, not build or hardware-test evidence.

The portable protocol-core tests cover CDB assembly, classic RX parsing, USB
chunk reassembly, malformed-record handling, and adaptive polling.  Passing
these tests does not validate NDIS, KMDF, WDK, INF installation, signing, or
hardware behavior.

For the emulation-side setup and DaynaPORT Processor-device assumptions, see
the [PiSCSI Dayna Port SCSI Link guide](https://github.com/PiSCSI/piscsi/wiki/Dayna-Port-SCSI-Link).

## Copyright / Trademarks

Copyright (C) 2026 Jeff Flitton <jeff@flitton.dev> — the original Linux
drivers (`linux-7.0` / `linux-2.4` / `linux-2.0`) from which this Windows suite
is ported.
Copyright (C) 2026 Andrei Kazialetski <andrei.kazialetski@gmail.com> — the
Windows ports, USB-bridge (chunked) support, and all subsequent improvements.

This project is a reimplementation of a driver for the DaynaPORT SCSI/Link
adapter (Dayna Communications, Inc.).  DaynaPORT and Dayna are trademarks of
Dayna Communications, Inc.  This project is not affiliated with Dayna
Communications, Inc.

All source files are licensed under GPL-2.0 (see `LICENSE`); each carries an
`SPDX-License-Identifier: GPL-2.0` marker.
