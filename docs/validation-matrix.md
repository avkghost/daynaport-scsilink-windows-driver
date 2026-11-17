# Validation matrix

This document separates checks that have actually been performed from checks
that still require an era-specific Windows environment or DaynaPORT hardware.
Source inspection is not recorded as a successful driver build or installation.

| Area | Evidence in this repository | Status |
|---|---|---|
| Shared C89 protocol core | `make -C tests test` passes with strict C89 warnings enabled | Verified locally |
| Protocol-core CI | `.github/workflows/protocol-core.yml` runs the host-side test target | Configured; hosted run depends on GitHub Actions |
| Win10/11 source review | KMDF companion, NDIS miniport, pass-through and bridge paths are present | Reviewed; not a build result |
| Win10/11 WDK build | Requires Visual Studio, a compatible WDK and Windows host | Not verified here |
| Win10/11 package installation | Requires test certificate/catalog generation and `pnputil` on Windows | Not verified here |
| Win10/11 BlueSCSI operation | Requires a `SCSI\Processor` DaynaPORT device and Windows test system | Not verified here |
| Win2K/XP build and install | Requires the XP DDK or WDK 7-era environment | Not verified here |
| NT4 build and install | Requires the NT4 DDK and an NT4 test system | Not verified here |
| Win9x build and install | Requires the Win9x DDK; ASPI dispatch is still an explicit stub | Not ready for hardware validation |
| Linux parity | Linux driver is the protocol reference; its hardware results are not Windows-driver evidence | Reference only |

## Evidence policy

Only a reproducible command, build log, installation record, or hardware test
record should move an item from “not verified” to “verified”. A successful
host-side protocol test does not establish NDIS/KMDF correctness, INF
installation, driver signing, or BlueSCSI interoperability.

For hardware testing, record the Windows version and architecture, WDK/DDK
version, signing mode, INF/catalog result, detected SCSI hardware ID, BlueSCSI
firmware or branch, bridge mode, and traffic exercised. Keep failed build or
installation logs as evidence rather than replacing them with an unqualified
success statement.
