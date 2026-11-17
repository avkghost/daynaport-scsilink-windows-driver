# DaynaPORT SCSI/Link — Windows 10/11 driver

Windows driver for the DaynaPORT SCSI/Link (a 1990s SCSI-to-Ethernet adapter,
emulated today by BlueSCSI V2, ZuluSCSI, and PiSCSI).  This tree mirrors the
`linux-7.0` driver in the sibling repo
`../daynaport-scsilink-linux-driver/`, which is the source of truth for the
device protocol (`reference/daynaport.md`, `reference/SLINKCMD.TXT`) and reuses
its C89-clean core `lib/daynaport.h` (vendored here as `shared/daynaport.h`).

## Layout

| Path | Contents |
|------|----------|
| `shared/daynaport.h` | Vendored protocol core (CDB build, RX parse, chunk reassembly, poll policy). No kernel/NDIS dependencies. |
| `shared/daynafnapi.h` | Inter-driver IOCTL interface between the two drivers. |
| `daynaportfn/` | Companion KMDF **function driver** (`daynaportfn.sys`): owns the SCSI bus + protocol (enable, stats, read, write) via `IOCTL_SCSI_PASS_THROUGH_DIRECT`. |
| `daynaportnd/` | NDIS 6 **miniport** (`daynaportnd.sys`): owns NDIS glue, TX/RX arbitration, and the adaptive poll thread. |
| `DaynaPort.sln` | Visual Studio solution (Debug/Release, x64) building both projects. |

### Why two drivers

The Linux driver does protocol work inline in a kernel thread and binds a
netdev on top.  Windows has no `netdev`; the network-facing side must be an
NDIS miniport (`Class = Net`, managed from `ncpa.cpl`).  NDIS miniports are
NOT allowed to block on a SCSI pass-through synchronous wait during
`MiniportSendNetBufferLists` / `MiniportDevicePnPEvent` — SCSI I/O over the
Windows storage stack can require other driver's work and deadlocks.  So:

* **`daynaportfn.sys`** is a plain KMDF function driver bound to the DaynaPORT
  device node (SCSI Processor device, type 0x03).  It runs all READ(6) /
  WRITE(6) / ENABLE / RETRIEVE STATS traffic through the storage stack.
* **`daynaportnd.sys`** is an NDIS 6 miniport that queues TX NBLs, runs a
  worker thread at adaptive cadence calling the IOCTL interface, and reports
  RX frames up to NDIS.  One NDIS command slot = one SCSI command at a time
  (the adapter has a single command slot).

## Building

Requires Windows 10/11 + Visual Studio with the Windows Driver Kit (WDK,
2004/20H1 or newer — KMDF 1.31 / NDIS 6.40).

1. Open `DaynaPort.sln` in Visual Studio.
2. Build `Release | x64`.  Output lands in
   `daynaportfn\x64\Release\` and `daynaportnd\x64\Release\`.

3. Create and sign the driver-package catalogs before installation.  The INF
   files reference `daynaportfn.cat` and `daynaportnd.cat`, but catalogs are
   intentionally not committed.  Use the WDK `Inf2Cat`/`SignTool` workflow
   appropriate for the target Windows version.  Test signing permits local
   development; it is not a production-signing solution.  The package should
   still have a catalog: enabling test mode alone does not make every
   catalog-less INF package installable.

No Linux toolchain can build this tree; do it on a Windows box.  The project
files describe the intended Visual Studio/WDK configuration.  For the overall
evidence status, including possible builds performed outside this repository,
see the root README.  A previous build may have used MinGW-based DDK headers
or tools; that does not establish compatibility with Microsoft's WDK.  Verify
every NDIS/KMDF and SCSI pass-through symbol against the exact WDK version used
for the build.

## Installing

### 1. Build a test-signed package

```bat
bcdedit /set testsigning on
:: reboot

:: Run from the directory containing each INF and matching SYS
inf2cat /driver:C:\drivers\daynaportfn /os:10_X64
inf2cat /driver:C:\drivers\daynaportnd /os:10_X64

:: Create a development certificate once, then trust it on the test VM
powershell -c "$c = New-SelfSignedCertificate -Type CodeSigningCert -Subject 'CN=DaynaPORT Dev Test' -CertStoreLocation Cert:\CurrentUser\My; Export-Certificate -Cert $c -FilePath C:\drivers\daynaport-test.cer"
certutil -addstore Root C:\drivers\daynaport-test.cer
certutil -addstore TrustedPublisher C:\drivers\daynaport-test.cer

signtool sign /fd sha256 /n "DaynaPORT Dev Test" C:\drivers\daynaportfn\daynaportfn.sys
signtool sign /fd sha256 /n "DaynaPORT Dev Test" C:\drivers\daynaportfn\daynaportfn.cat
signtool sign /fd sha256 /n "DaynaPORT Dev Test" C:\drivers\daynaportnd\daynaportnd.sys
signtool sign /fd sha256 /n "DaynaPORT Dev Test" C:\drivers\daynaportnd\daynaportnd.cat
```

`inf2cat` and `signtool` are supplied with the WDK/Windows SDK.  Use the
exact OS target supported by the installed WDK; the command above is an x64
Windows 10/11 example.  If the driver package was previously staged, remove
the old package or bump `DriverVer` before retesting so Driver Store caching
does not hide the new binary.

For a one-boot experiment, the **Disable driver signature enforcement** boot
option can be used instead of persistent test mode.  It does not replace a
catalog and does not prove that normal installation will work.

### 2. Companion function driver

The DaynaPORT appears as a SCSI Processor device.  Its hardware IDs are
derived by the storage port from the INQUIRY fields and are NOT known
ahead of time across BlueSCSI/ZuluSCSI/PiSCSI.  Find the real IDs first:

* Device Manager -> device with "SCSI" / "Dayna" / "Processor" in it ->
  *Details* -> *Hardware Ids*.

`daynaportfn.inf` lists several candidate IDs (`SCSI\Processor&Ven_Dayna...`
plus the generic `SCSI\Processor`, which some PiSCSI/BlueSCSI configurations
expose).  Because the generic match can also match unrelated SCSI Processor
devices, confirm the node's INQUIRY vendor/product before installing.  If the
real ID is not listed, append it to `[DaynaPortDevices.NTamd64]` and rebuild/
restore.  Then:

```bat
pnputil /add-driver daynaportfn.inf /install
```

When the device node appears, `daynaportfn.sys` attaches and runs ENABLE once
(with the required ~0.5 s settle), then reads the MAC via RETRIEVE STATS.

### 3. NDIS miniport (root-enumerated)

```bat
pnputil /add-driver daynaportnd.inf /install
devcon install daynaportnd.inf ROOT\DAYNAPORTND
```

A new NIC ("DaynaPORT SCSI/Link Ethernet Adapter") appears in `ncpa.cpl`.
Set an IP on it and ping across the Wi-Fi bridge.  The miniport discovers
`\Device\DaynaPortFn` at init; if the companion device is not attached it
logs and stays down.

If installation fails, inspect `C:\Windows\INF\setupapi.dev.log` from the
bottom of the file for the latest device-install block.  Check the catalog
signature, matching hardware ID, service name, and whether Driver Store is
serving an older staged package before interpreting a runtime driver error.

The NDIS INF lets NetSetup create the adapter instance and its
`NetCfgInstanceId`; it does not hard-code a class-key instance name.

## Registry tunables

`HKLM\SYSTEM\CurrentControlSet\Services\daynaportnd\Parameters` (REG_DWORD,
mirroring the Linux `scsilink` module parameters):

| Name | Default | Meaning |
|------|---------|---------|
| `PollMs`   | 80  | Idle interval (ms) between empty READs |
| `Poll0Ms`  | 20  | Fast interval (ms) during activity |
| `FastHold` | 16  | Empty polls to stay fast after a burst |
| `TxBurst`  | 16  | Max frames to send before one RX poll (clamped to 1–16) |
| `Debug`    | 0   | Debug bitmask (see Diagnostics) |

Companion tunables under
`HKLM\SYSTEM\CurrentControlSet\Services\daynaportfn\Parameters`:

| Name | Default | Meaning |
|------|---------|---------|
| `RawBridge` | 0 | BlueSCSI DaynaPORT raw bridge: 512-byte READ/WRITE |
| `RxReqLen`  | 4096 | Bytes requested per READ(6), clamped to 2048–16384 |
| `Debug`     | 0   | Debug bitmask (see Diagnostics) |

## Testing against real hardware

* **BlueSCSI V2 is the primary target.**  It must already be joined to a Wi-Fi
  network (its HTTP config page), then the DaynaPORT "boot" via that bridge.
  Firmware 2.0f.
* **PiSCSI:** attach the `scdp` device and select the host interface according
  to the PiSCSI guide, for example `scsictl -i 6 -c attach -t scdp
  interface=eth0`.  Confirm that the Windows-side SCSI node reports the
  expected DaynaPORT Processor identity before installing the generic INF
  match.
* **USB bridge:** when the BlueSCSI is reached over USB, transfers are chunked
  (flag `0x20`, ≤506-byte TX chunks, one record per READ).  `daynaport.h`
  handles this; expect lower throughput than native SCSI.
* **Raw bridge:** BlueSCSI's DaynaPORT raw bridge over native SCSI caps both
  READ and WRITE at 512 bytes.  Set
  `HKLM\SYSTEM\CurrentControlSet\Services\daynaportfn\Parameters\RawBridge` to
  1 (`reg add ... /v RawBridge /t REG_DWORD /d 1`) to switch READ requests and
  WRITE chunks to 512; USB bridge detection is automatic, `RawBridge` is not.
* **FCS is unreliable** (BlueSCSI pads runts to 60 bytes + valid FCS; PiSCSI
  to 128 + broken FCS) — the RX parser walks records by length and never
  validates FCS.
* Cross-check against the Linux driver's `reference/benchmark.md` runbook.

## Diagnostics

* `dbgview` (DebugView) for `daynaportfn:` / `daynaportnd:` trace output.
* The `Debug` bitmask (companion or miniport Parameters key):
  - `1` — per-READ RX stats every 256 reads
  - `2` — Dayna trace (probe CDB/result) plus one-shot fault breadcrumbs
    (first transport error / RX poll / xmit / parse error / multi-chunk frame
    after a failed ENABLE), mirroring linux-7.0 `debug`
  - `4` — full per-command CDB/result trace
* Watch the adapter in `ncpa.cpl` for link state (set from RETRIEVE STATS
  counters: frames/collisions indicate traffic, not link).
* If RX shows nothing, check the DaynaPORT ENABLE state and the inbound ring
  (BlueSCSI holds 20 packets).
* The NDIS packet filter is applied in software by the miniport. Directed,
  broadcast, configured multicast, all-multicast, promiscuous, and all-local
  modes are accepted according to `OID_GEN_CURRENT_PACKET_FILTER`; frames
  rejected by that filter are counted as receive discards.

## Known gaps / TODO

* Hardware IDs in `daynaportfn.inf` are candidates; verify on the real box
  (see step 2 above).
* `DaynaFnOnUsb()` marker detection is heuristic — confirm on a real USB
  BlueSCSI capture.
* No crashdump/ETW instrumentation yet.
* RX takes a spin-locked snapshot of packet-filter, current-address and
  multicast state before applying the software filter.  Validate the complete
  OID/RX interaction under the WDK/NDIS verifier.
* The source fixes in this repository still require a Windows WDK build and
  an installation test before the driver can be called validated.
* Validation should use a PiSCSI/BlueSCSI configuration that exposes a
  DaynaPORT Processor device; see the [PiSCSI Dayna Port SCSI Link guide](https://github.com/PiSCSI/piscsi/wiki/Dayna-Port-SCSI-Link).
* Legacy Windows ports (9x/NT) are present as separate experimental targets;
  they are not covered by this Win10/11 build and still require era-specific
  DDK builds and hardware validation.  Win9x additionally has an unwired ASPI
  dispatch stub, documented in `../win9x/README.md`.
