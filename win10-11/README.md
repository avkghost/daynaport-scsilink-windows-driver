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

No Linux toolchain can build this tree; do it on a Windows box.

## Installing

### 1. Test signing (if drivers are not signed)

```bat
bcdedit /set testsigning on
:: reboot
```

### 2. Companion function driver

The DaynaPORT appears as a SCSI Processor device.  Its hardware IDs are
derived by the storage port from the INQUIRY fields and are NOT known
ahead of time across BlueSCSI/ZuluSCSI/PiSCSI.  Find the real IDs first:

* Device Manager -> device with "SCSI" / "Dayna" / "Processor" in it ->
  *Details* -> *Hardware Ids*.

`daynaportfn.inf` lists several candidate IDs (`SCSI\Processor&Ven_Dayna...`
through the generic `SCSI\Processor`).  If the real ID is not listed, append
it to `[DaynaPortDevices.NTamd64]` and rebuild/restore.  Then:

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

## Known gaps / TODO

* Hardware IDs in `daynaportfn.inf` are candidates; verify on the real box
  (see step 2 above).
* `DaynaFnOnUsb()` marker detection is heuristic — confirm on a real USB
  BlueSCSI capture.
* No crashdump/ETW instrumentation yet.
* Legacy Windows (9x/NT) would mirror `linux-2.0`/`linux-2.4` — not planned.
