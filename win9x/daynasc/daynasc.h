/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2026 Jeff Flitton <jeff@flitton.dev>
 *   Original linux-2.0 driver, of which this is a port.
 * Copyright (C) 2026 Andrei Kazialetski <andrei.kazialetski@gmail.com>
 *   Windows port, USB-bridge (chunked) support, and improvements.
 *
 * DaynaPORT and Dayna are trademarks of Dayna Communications, Inc.
 */
/*
 * daynasc.h - shared interface between scsilink.sys (NDIS 4.0 miniport) and
 *             daynasc.vxd (the SCSI VxD) on Windows 95/98/ME.
 *
 * Windows 9x has no NT-style SCSI pass-through IOCTL and no \Device\ScsiPortN
 * device objects for a .sys driver to open; SCSI lives in the VxD/IOS world.
 * So on 9x the SCSI work is done by a companion dynamic VxD (daynasc.vxd)
 * which owns the bus, and the miniport passes SCSI commands to it across a
 * simple device-I/O channel.  Both sides run ring 0, so the Data pointer in
 * the command block is a plain kernel VA into the miniport's nonpaged pool.
 */

#ifndef DAYNASC_H
#define DAYNASC_H

#define DAYNASC_DEVNAME        L"\\\\.\\DAYNASC"

/* command block opcodes */
#define DAYNASC_IOCTL_FIND     0x01    /* scan the bus for the DaynaPORT */
#define DAYNASC_IOCTL_SCSI     0x02    /* issue one 6-byte-CDB command */

/* data-phase selectors (kept small so they fit the byte CDB[5] usage) */
#define DAYNASC_DATA_NONE      0
#define DAYNASC_DATA_IN        1
#define DAYNASC_DATA_OUT       2

typedef struct _DAYNASC_SCSI_CMD {
    ULONG   IoCode;         /* in:  DAYNASC_IOCTL_* */
    ULONG   Dir;            /* in:  DAYNASC_DATA_* */
    ULONG   Length;         /* in:  transfer length (0 for NONE) */
    UCHAR   Cdb[6];         /* in:  6-byte DaynaPORT CDB */
    PUCHAR  Data;           /* in:  ring-0 VA of the data buffer */
    ULONG   TargetId;       /* in:  per-command target; out: FIND result */
    ULONG   Lun;            /* in:  per-command LUN;    out: FIND result */
    ULONG   Status;         /* out: NTSTATUS-style result */
    ULONG   ScsiStatus;     /* out: SCSI status (0 = good) */
    UCHAR   Sense[18];      /* out: request-sense data */
} DAYNASC_SCSI_CMD;

#endif /* DAYNASC_H */
