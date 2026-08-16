/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2026 Jeff Flitton <jeff@flitton.dev>
 *   Original linux-7.0 driver, of which this is a port.
 * Copyright (C) 2026 Andrei Kazialetski <andrei.kazialetski@gmail.com>
 *   Windows port, USB-bridge (chunked) support, and improvements.
 *
 * DaynaPORT and Dayna are trademarks of Dayna Communications, Inc.
 */
/*
 * daynafnapi.h - interface between the DaynaPORT companion function driver
 * (daynaportfn.sys) and the NDIS miniport (daynaportnd.sys).
 *
 * The companion owns all SCSI I/O and the DaynaPORT protocol (mirroring
 * linux-7.0/scsilink.c's probe / rx_poll / tx_one); the miniport owns NDIS glue
 * and the TX/RX arbitration + poll cadence (mirroring its poll kthread).  Both
 * include this header so the IOCTL codes and packet layouts cannot drift.
 *
 * All IOCTLs are METHOD_BUFFERED, kernel-to-kernel.  The companion device is
 * named \Device\DaynaPortFn (created with a symbolic link so a user-mode test
 * tool can exercise it too).  Only one instance is supported.
 */

#ifndef DAYNAFNAPI_H
#define DAYNAFNAPI_H

#include <ntddk.h>

#define DAYNAFN_DEVICE_NAME	L"\\Device\\DaynaPortFn"
#define DAYNAFN_DOS_NAME	L"\\DosDevices\\DaynaPortFn"

#define DAYNAFN_RBUF_LEN	16384	/* RX poll buffer, must fit IOCTL system buffer */
#define DAYNAFN_TBUF_LEN	1536	/* one max frame (1514) + slack */
#define DAYNAFN_MAXFRAME	1514	/* == SCSILINK_MAXFRAME */

#define DAYNAFN_IOCTL_BASE	0x800

#define IOCTL_DAYNAFN_GETINFO \
	CTL_CODE(FILE_DEVICE_UNKNOWN, DAYNAFN_IOCTL_BASE + 0, METHOD_BUFFERED, FILE_READ_DATA)
#define IOCTL_DAYNAFN_ENABLE \
	CTL_CODE(FILE_DEVICE_UNKNOWN, DAYNAFN_IOCTL_BASE + 1, METHOD_BUFFERED, FILE_READ_DATA | FILE_WRITE_DATA)
#define IOCTL_DAYNAFN_READ \
	CTL_CODE(FILE_DEVICE_UNKNOWN, DAYNAFN_IOCTL_BASE + 2, METHOD_BUFFERED, FILE_READ_DATA)
#define IOCTL_DAYNAFN_WRITE \
	CTL_CODE(FILE_DEVICE_UNKNOWN, DAYNAFN_IOCTL_BASE + 3, METHOD_BUFFERED, FILE_WRITE_DATA)
#define IOCTL_DAYNAFN_STATS \
	CTL_CODE(FILE_DEVICE_UNKNOWN, DAYNAFN_IOCTL_BASE + 4, METHOD_BUFFERED, FILE_READ_DATA)

/* IOCTL_DAYNAFN_GETINFO output. */
typedef struct _DAYNAFN_INFO {
	UCHAR	MacAddress[6];		/* from RETRIEVE STATS at probe */
	BOOLEAN	UsbBridge;		/* reached through a USB-SCSI bridge: chunk mode */
	BOOLEAN	RawBridge;		/* BlueSCSI DaynaPORT raw bridge: 512-byte READ/WRITE */
	BOOLEAN	Ready;			/* probe completed and MAC read */
	UCHAR	FwRevision[8];		/* INQUIRY revision string, NUL-padded */
} DAYNAFN_INFO, *PDAYNAFN_INFO;

/* IOCTL_DAYNAFN_ENABLE input: nonzero = enable, zero = disable. */
typedef ULONG DAYNAFN_ENABLE_ARG, *PDAYNAFN_ENABLE_ARG;

/* IOCTL_DAYNAFN_READ output: DAYNAFN_READ_HDR followed by Count records of
 * [ULONG len][len bytes of frame].  Frames are FCS-stripped, runts padded. */
typedef struct _DAYNAFN_READ_HDR {
	ULONG	Count;			/* frames in this poll */
	ULONG	Unicast;		/* frames addressed to us (drives fast-poll) */
	ULONG	Errors;			/* RX parse / reassembly errors this poll */
	ULONG	Dropped;		/* frames dropped (output buffer too small) */
} DAYNAFN_READ_HDR, *PDAYNAFN_READ_HDR;

/* IOCTL_DAYNAFN_WRITE input: Length followed by the frame bytes.  The companion
 * pads runts and splits USB-bridge chunks internally. */
typedef struct _DAYNAFN_WRITE {
	ULONG	Length;
	UCHAR	Frame[DAYNAFN_MAXFRAME];
} DAYNAFN_WRITE, *PDAYNAFN_WRITE;

/* IOCTL_DAYNAFN_STATS output: RETRIEVE STATS counters + host-side RX errors. */
typedef struct _DAYNAFN_STATS {
	ULONG	Alignment;		/* counter #1: frame alignment errors */
	ULONG	Crc;			/* counter #2: CRC errors */
	ULONG	Lost;			/* counter #3: frames lost */
	ULONG	RxErrors;		/* host-side: parse errors + dropped frames */
} DAYNAFN_STATS, *PDAYNAFN_STATS;

#endif /* DAYNAFNAPI_H */
