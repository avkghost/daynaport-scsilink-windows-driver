# Protocol-core tests

These are host-side tests for `win10-11/shared/daynaport.h`. They do not build
or validate a Windows driver; they exercise the shared RX parser, chunk
reassembly and adaptive polling policy without NDIS, KMDF or SCSI APIs.

On a POSIX host with a C compiler:

```sh
make -C tests test
```

The generated `tests/daynaport_core_test` binary is local build output and is
not part of the repository.
