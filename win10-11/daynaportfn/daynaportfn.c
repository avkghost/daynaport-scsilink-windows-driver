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
 * daynaportfn.c - DaynaPORT SCSI/Link companion function driver (Windows).
 *
 * Owns everything that touches the SCSI bus: device binding (PnP match on the
 * DaynaPORT's INQUIRY-derived hardware IDs), the probe sequence (ENABLE + 0.5 s
 * settle + RETRIEVE STATS for the MAC), and every READ(6)/WRITE(6)/STATS/ENABLE
 * command.  It exposes a flat packet interface (see shared/daynafnapi.h) that
 * the NDIS miniport (daynaportnd.sys) drives; the miniport owns NDIS glue and
 * the TX/RX arbitration + poll cadence.
 *
 * This mirrors linux-7.0/scsilink.c: the protocol opcodes, RX record parser,
 * and adaptive-poll policy come from the shared, kernel-API-free
 * shared/daynaport.h; this file supplies only the KMDF + SCSI-pass-through
 * glue, the same way scsilink.c supplies only the 7.x glue.
 *
 * SCSI I/O model: the DaynaPORT enumerates as a SCSI Processor device (type
 * 0x03).  We bind as its function driver, so our default I/O target forwards
 * to the storage port's target device object below.  Every command is a single
 * IOCTL_SCSI_PASS_THROUGH_DIRECT sent synchronously to that target -- one
 * command at a time, matching the adapter's single command slot.
 */

#include <ntddk.h>
#include <wdf.h>
#include <ntddscsi.h>
#include "daynaport.h"		/* shared DaynaPORT protocol defs + RX parser */
#include "daynafnapi.h"		/* inter-driver IOCTL interface */

#define DAYNAFN_RX_REQ	4096	/* default READ(6) allocation length (see linux SCSILINK_RX_REQ) */
#define DAYNAFN_RX_REQ_MIN 2048	/* clamp floor (mirror linux scsilink_set_rx_req_len) */
#define DAYNAFN_TIMEOUT	10	/* SCSI pass-through timeout, seconds */

/* debug bitmask (mirror the linux-7.0 `debug` module parameter) */
#define DAYNAFN_DBG_RXSTATS 0x0001	/* per-READ RX stats every 256 reads */
#define DAYNAFN_DBG_TRACE   0x0002	/* Dayna trace + one-shot fault breadcrumbs */
#define DAYNAFN_DBG_CMD     0x0004	/* per-command CDB/result trace */

/* raw-bridge (BlueSCSI DaynaPORT over native SCSI) transfer caps */
#define SCSILINK_RAW_REQ	512	/* READ(6) request cap for the raw bridge */
#define SCSILINK_RAW_CHUNK	512	/* WRITE(6) payload cap for the raw bridge */

typedef struct _DEVICE_CONTEXT {
	WDFDEVICE	Device;
	WDFIOTARGET	Target;		/* default target -> storage port below */
	UCHAR		MacAddress[6];
	UCHAR		FwRevision[8];
	BOOLEAN		UsbBridge;	/* behind a USB-SCSI bridge: chunk RX/TX */
	BOOLEAN		RawBridge;	/* BlueSCSI DaynaPORT raw bridge: 512-byte READ/WRITE */
	BOOLEAN		Ready;		/* probe succeeded (MAC read) */
	ULONG		RxReqLen;	/* READ(6) request length (clamped, see linux rx_req_len) */
	ULONG		Debug;		/* debug bitmask (DAYNAFN_DBG_*) */
	BOOLEAN		DiagEnableFailed;	/* one-shot breadcrumbs (trace bit 2) */
	BOOLEAN		DiagFirstErrorLogged;
	BOOLEAN		DiagFirstRxPollLogged;
	BOOLEAN		DiagFirstXmitLogged;
	BOOLEAN		DiagFirstChunkedLogged;
	BOOLEAN		DiagFirstParseErrLogged;
	ULONG		DiagReads;	/* total READ(6)s issued (stats bit 1) */
	LONG		ReasmLen;	/* USB/raw-bridge frame reassembly state */
	ULONG		RxErrors;	/* host-side parse/reassembly errors */
	UCHAR		Rbuf[DAYNAFN_RBUF_LEN];
	UCHAR		Tbuf[DAYNAFN_TBUF_LEN];
	UCHAR		Reasm[SCSILINK_RX_MAXREC];
} DEVICE_CONTEXT, *PDEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DEVICE_CONTEXT, DaynaFnGetContext)

static void DaynaFnWaitMs(ULONG ms)
{
	LARGE_INTEGER due;

	due.QuadPart = -(LONGLONG)ms * 10000;
	KeDelayExecutionThread(KernelMode, FALSE, &due);
}

static BOOLEAN DaynaFnTrace(PDEVICE_CONTEXT dc, ULONG bits)
{
	return (dc->Debug & bits) != 0;
}

/* ----------------------------------------------------------------------- *
 *  SCSI transport: one synchronous pass-through command
 * ----------------------------------------------------------------------- */

/*
 * Issue one 6-byte-CDB SCSI command synchronously on the storage port target
 * below us.  buf/len are the DATA phase buffer (may be NULL for no data); dir
 * is SCSI_IOCTL_DATA_IN / DATA_OUT / DATA_UNSPECIFIED.  Returns STATUS_SUCCESS
 * only when the command completed GOOD.  PASSIVE_LEVEL context only.
 */
static NTSTATUS DaynaFnScsi(PDEVICE_CONTEXT dc, const UCHAR *cdb, UCHAR dir,
			    PVOID buf, ULONG len)
{
	SCSI_PASS_THROUGH_DIRECT sptd;
	WDF_MEMORY_DESCRIPTOR mem;
	IO_STATUS_BLOCK iosb;
	NTSTATUS status;

	RtlZeroMemory(&sptd, sizeof(sptd));
	RtlZeroMemory(&iosb, sizeof(iosb));
	sptd.Length = sizeof(sptd);
	/* 0xFF = "unknown"; the port resolves our own target from the device */
	sptd.PathId = 0xFF;
	sptd.TargetId = 0xFF;
	sptd.Lun = 0xFF;
	sptd.CdbLength = 6;
	sptd.DataIn = dir;
	sptd.DataTransferLength = len;
	sptd.TimeOutValue = DAYNAFN_TIMEOUT;
	sptd.DataBuffer = buf;
	RtlCopyMemory(sptd.Cdb, cdb, 6);

	/* METHOD_BUFFERED: pass the SPTD as both input and output so the port's
	 * ScsiStatus/byte-count writes come back to us. */
	WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&mem, &sptd, sizeof(sptd));
	status = WdfIoTargetSendDeviceControlRequestSynchronously(
			dc->Target, WDF_NO_SEND_OPTIONS, NULL,
			IOCTL_SCSI_PASS_THROUGH_DIRECT, &mem, &mem, NULL, &iosb);
	if (NT_SUCCESS(status)) {
		if (sptd.ScsiStatus != 0)	/* SCSISTAT_GOOD */
			status = STATUS_IO_DEVICE_ERROR;
		else
			status = iosb.Status;
	}

	if (DaynaFnTrace(dc, DAYNAFN_DBG_CMD)) {
		DbgPrint("daynaportfn: cmd %02x%02x%02x%02x%02x%02x dir=%u "
			 "len=%lu -> 0x%08lx (scsi 0x%x, info %lu)\n",
			 cdb[0], cdb[1], cdb[2], cdb[3], cdb[4], cdb[5],
			 (unsigned)dir, len, status, sptd.ScsiStatus,
			 (unsigned long)iosb.Information);
	}
	/* One-shot "first transport error after a failed ENABLE" breadcrumb,
	 * mirroring linux scsilink_log_result's diag_first_err_logged. */
	if (!NT_SUCCESS(status) && DaynaFnTrace(dc, DAYNAFN_DBG_TRACE) &&
	    dc->DiagEnableFailed && !dc->DiagFirstErrorLogged) {
		dc->DiagFirstErrorLogged = TRUE;
		DbgPrint("daynaportfn: first transport error after failed "
			 "ENABLE: cmd %02x%02x%02x%02x%02x%02x -> 0x%08lx\n",
			 cdb[0], cdb[1], cdb[2], cdb[3], cdb[4], cdb[5], status);
	}
	return status;
}

/* ----------------------------------------------------------------------- *
 *  Transfer-size policy.  Two chunked modes share the same 0x20-flagged
 *  WRITE(6)/READ(6) machinery:
 *    UsbBridge  -- USB MSC bridge caps every SCSI phase at 512 bytes;
 *                  READ requests stay at DAYNAFN_RX_REQ (the bridge caps the
 *                  reply), WRITE chunks are SCSILINK_TX_CHUNK (506).
 *    RawBridge  -- BlueSCSI DaynaPORT raw bridge over native SCSI also
 *                  serves exactly 512 bytes per READ/WRITE; READ requests
 *                  and WRITE chunks are capped at 512.
 *  Chunked mode is on when either flag is set.
 * ----------------------------------------------------------------------- */

static BOOLEAN DaynaFnChunked(PDEVICE_CONTEXT dc)
{
	return dc->UsbBridge || dc->RawBridge;
}

static ULONG DaynaFnRxReq(PDEVICE_CONTEXT dc)
{
	return dc->RawBridge ? SCSILINK_RAW_REQ : dc->RxReqLen;
}

static ULONG DaynaFnChunkSize(PDEVICE_CONTEXT dc)
{
	return dc->RawBridge ? SCSILINK_RAW_CHUNK : SCSILINK_TX_CHUNK;
}

/*
 * Read a DWORD tunable from
 * HKLM\SYSTEM\CurrentControlSet\Services\daynaportfn\Parameters (set up by the
 * INF).  Returns the default when the value is absent, clamped to [min, max].
 */
static ULONG DaynaFnReadParam(WDFDRIVER Driver, PCWSTR name,
			      ULONG dflt, ULONG min, ULONG max)
{
	WDFKEY key;
	ULONG value;
	NTSTATUS status;

	status = WdfDriverOpenParametersRegistryKey(Driver, KEY_READ,
						    WDF_NO_OBJECT_ATTRIBUTES,
						    &key);
	if (!NT_SUCCESS(status))
		return dflt;
	status = WdfRegistryQueryULong(key, name, &value);
	WdfRegistryCloseKey(key);
	if (!NT_SUCCESS(status))
		value = dflt;
	if (value < min)
		return min;
	if (value > max)
		return max;
	return value;
}

static BOOLEAN DaynaFnReadRawBridge(WDFDRIVER Driver)
{
	return DaynaFnReadParam(Driver, L"RawBridge", 0, 0, 1) != 0;
}

/* ----------------------------------------------------------------------- *
 *  Protocol commands (mirror scsilink_probe / rx_poll / tx_one)
 * ----------------------------------------------------------------------- */

static NTSTATUS DaynaFnEnable(PDEVICE_CONTEXT dc, BOOLEAN on)
{
	UCHAR cdb[6];
	NTSTATUS status;

	daynaport_cdb6(cdb, SCSILINK_CMD_ENABLE, 0,
		       on ? SCSILINK_ENABLE_FLAG : 0);
	status = DaynaFnScsi(dc, cdb, SCSI_IOCTL_DATA_UNSPECIFIED, NULL, 0);
	if (!NT_SUCCESS(status))
		return status;
	/* CRITICAL: no command to the device for ~0.5 s after ENABLE. */
	DaynaFnWaitMs(500);
	return STATUS_SUCCESS;
}

static NTSTATUS DaynaFnReadStats(PDEVICE_CONTEXT dc)
{
	UCHAR cdb[6];
	NTSTATUS status;

	RtlZeroMemory(dc->Rbuf, SCSILINK_STATS_LEN);
	daynaport_cdb6(cdb, SCSILINK_CMD_STATS, SCSILINK_STATS_LEN, 0);
	status = DaynaFnScsi(dc, cdb, SCSI_IOCTL_DATA_IN, dc->Rbuf,
			     SCSILINK_STATS_LEN);
	if (!NT_SUCCESS(status))
		return status;
	RtlCopyMemory(dc->MacAddress, dc->Rbuf, 6);
	return STATUS_SUCCESS;
}

/*
 * One READ(6) poll.  Pre-zeroes the whole RX buffer (the parsers terminate on
 * a zero-length header, so the cleared tail is the record terminator), issues
 * the READ, and appends every delivered frame to res->dst as
 * [ULONG len][frame bytes] records.  The unicast (to-us) count comes back via
 * res->Unicast for the miniport's fast/idle backoff.  Returns frame count.
 */
typedef struct _RX_RESULT {
	PUCHAR	dst;		/* append cursor */
	ULONG	cap;		/* bytes left in dst */
	ULONG	used;		/* bytes written to dst */
	ULONG	unicast;	/* to-us frames */
	ULONG	dropped;	/* frames lost to a full dst */
	ULONG	errors;		/* parse/reassembly errors this poll */
} RX_RESULT;

static void DaynaFnAppendFrame(void *ctx, const unsigned char *frame, int len)
{
	RX_RESULT *r = (RX_RESULT *)ctx;

	if (r->used + sizeof(ULONG) + (ULONG)len > r->cap) {
		r->dropped++;
		return;
	}
	*(PULONG)(r->dst + r->used) = (ULONG)len;
	r->used += sizeof(ULONG);
	RtlCopyMemory(r->dst + r->used, frame, (ULONG)len);
	r->used += (ULONG)len;
	if (!(frame[0] & 0x01))		/* group bit clear -> unicast (for us) */
		r->unicast++;
}

static ULONG DaynaFnRxPoll(PDEVICE_CONTEXT dc, RX_RESULT *res)
{
	UCHAR cdb[6];
	ULONG got = 0;
	int errors = 0;
	int unicast = 0;
	ULONG reads = 0;

	RtlZeroMemory(dc->Rbuf, DAYNAFN_RBUF_LEN);

	if (DaynaFnChunked(dc)) {
		ULONG req = DaynaFnRxReq(dc);

		/* USB MSC / raw bridge: one frame record per READ; a frame
		 * larger than the endpoint buffer spans several READs.  Issue
		 * back-to-back READs until the reassembler finishes a frame or
		 * the device returns empty (see scsilink_rx_poll). */
		for (;;) {
			enum daynaport_chunk_rc rc;

			daynaport_cdb6(cdb, SCSILINK_CMD_RECV, (int)req,
				       SCSILINK_RECV_FLAG);
			reads++;
			/* The backing buffer is larger so the parser can use a zeroed tail,
			 * but the SPTD transfer length must match the READ(6) allocation
			 * length.  RawBridge therefore uses 512 here, while the normal and
			 * USB-bridge paths use the configured request length. */
			if (!NT_SUCCESS(DaynaFnScsi(dc, cdb, SCSI_IOCTL_DATA_IN,
					    dc->Rbuf, req))) {
				/* Do not interpret a failed READ as an empty poll, and do
				 * not carry a partial frame into the next poll. */
				errors++;
				dc->ReasmLen = 0;
				break;
			}
			rc = daynaport_rx_chunk(dc->Rbuf, DAYNAFN_RBUF_LEN,
						dc->Reasm, SCSILINK_RX_MAXREC,
						&dc->ReasmLen,
						DaynaFnAppendFrame, res,
						&errors, &unicast);
			if (rc == DAYNAPORT_CHUNK_MORE) {
				if (DaynaFnTrace(dc, DAYNAFN_DBG_TRACE) &&
				    !dc->DiagFirstChunkedLogged) {
					dc->DiagFirstChunkedLogged = TRUE;
					DbgPrint("daynaportfn: first multi-chunk "
						 "frame (USB/raw bridge)\n");
				}
				continue;	/* next chunk of the same frame */
			}
			if (rc == DAYNAPORT_CHUNK_DONE)
				got++;
			break;			/* DONE, EMPTY, or ERROR */
		}
	} else {
		daynaport_cdb6(cdb, SCSILINK_CMD_RECV, (int)dc->RxReqLen,
			       SCSILINK_RECV_FLAG);
		reads = 1;
		if (NT_SUCCESS(DaynaFnScsi(dc, cdb, SCSI_IOCTL_DATA_IN,
					   dc->Rbuf, dc->RxReqLen))) {
			got = daynaport_rx_parse(dc->Rbuf, DAYNAFN_RBUF_LEN,
						 DaynaFnAppendFrame, res,
						 &errors, &unicast, NULL);
		} else {
			errors++;
		}
	}

	/* One-shot "first RX poll after a failed ENABLE" breadcrumb (linux
	 * scsilink_rx_poll's diag_first_rxpoll_logged). */
	if (DaynaFnTrace(dc, DAYNAFN_DBG_TRACE) && dc->DiagEnableFailed &&
	    !dc->DiagFirstRxPollLogged) {
		dc->DiagFirstRxPollLogged = TRUE;
		DbgPrint("daynaportfn: first RX poll after failed ENABLE\n");
	}
	if (errors > 0 && DaynaFnTrace(dc, DAYNAFN_DBG_TRACE) &&
	    !dc->DiagFirstParseErrLogged) {
		dc->DiagFirstParseErrLogged = TRUE;
		DbgPrint("daynaportfn: first RX parse/reassembly error "
			 "(%d errors)\n", errors);
	}

	dc->DiagReads += reads;
	if (DaynaFnTrace(dc, DAYNAFN_DBG_RXSTATS) &&
	    (dc->DiagReads % 256) < reads) {
		DbgPrint("daynaportfn: reads=%lu got=%lu unicast=%d "
			 "errors=%d reasm=%ld\n",
			 dc->DiagReads, got, unicast, errors,
			 (long)dc->ReasmLen);
	}

	res->errors = (ULONG)errors;
	res->unicast = (ULONG)unicast;
	dc->RxErrors += res->errors;
	return got;
}

/*
 * Transmit one frame (already in dc->Tbuf).  Pads runts to the 60-byte minimum
 * and, behind a USB bridge, splits the frame into <=506-byte WRITE(6) chunks
 * (see scsilink_tx_one).
 */
static NTSTATUS DaynaFnTxOne(PDEVICE_CONTEXT dc, ULONG len)
{
	UCHAR cdb[6];
	ULONG orig = len;
	ULONG off = 0;

	/* One-shot "first xmit after a failed ENABLE" breadcrumb (linux
	 * scsilink_tx_one's diag_first_xmit_logged). */
	if (DaynaFnTrace(dc, DAYNAFN_DBG_TRACE) && dc->DiagEnableFailed &&
	    !dc->DiagFirstXmitLogged) {
		dc->DiagFirstXmitLogged = TRUE;
		DbgPrint("daynaportfn: first xmit after failed ENABLE\n");
	}

	if (len > SCSILINK_MAXFRAME)
		len = SCSILINK_MAXFRAME;
	if (len < SCSILINK_MINFRAME) {
		RtlZeroMemory(dc->Tbuf + len, SCSILINK_MINFRAME - len);
		len = SCSILINK_MINFRAME;
	}

	if (!DaynaFnChunked(dc)) {
		daynaport_cdb6(cdb, SCSILINK_CMD_SEND, (int)len,
			       SCSILINK_SEND_FLAG);
		return DaynaFnScsi(dc, cdb, SCSI_IOCTL_DATA_OUT, dc->Tbuf, len);
	}

	{
		ULONG chunkCap = DaynaFnChunkSize(dc);

		while (len > 0) {
			ULONG chunk = len;
			UCHAR flag;

			if (chunk > chunkCap)
				chunk = chunkCap;
			flag = (chunk < len) ? SCSILINK_TX_CHUNK_FLAG
					     : SCSILINK_SEND_FLAG;

			daynaport_cdb6(cdb, SCSILINK_CMD_SEND, (int)chunk, flag);
			if (!NT_SUCCESS(DaynaFnScsi(dc, cdb, SCSI_IOCTL_DATA_OUT,
						    dc->Tbuf + off, chunk))) {
				if (flag == SCSILINK_TX_CHUNK_FLAG) {
					/* abort the partial chain with a zero-length WRITE */
					daynaport_cdb6(cdb, SCSILINK_CMD_SEND, 0,
						       SCSILINK_SEND_FLAG);
					DaynaFnScsi(dc, cdb,
						    SCSI_IOCTL_DATA_UNSPECIFIED, NULL, 0);
				}
				return STATUS_IO_DEVICE_ERROR;
			}
			off += chunk;
			len -= chunk;
		}
	}
	return STATUS_SUCCESS;
}

/* ----------------------------------------------------------------------- *
 *  USB-bridge detection
 * ----------------------------------------------------------------------- */

/* Keep the kernel driver independent of the user-mode CRT. */
static BOOLEAN DaynaFnContainsWide(const WCHAR *text, const WCHAR *needle)
{
	const WCHAR *p;
	const WCHAR *q;

	if (*needle == L'\0')
		return TRUE;
	for (p = text; *p != L'\0'; p++) {
		q = needle;
		while (*p != L'\0' && *q != L'\0' && *p == *q) {
			p++;
			q++;
		}
		if (*q == L'\0')
			return TRUE;
		/* The inner loop advances p; restart at the next character after
		 * the original candidate rather than skipping possible matches. */
		p -= (q - needle);
	}
	return FALSE;
}

/*
 * Best-effort: walk down our device stack and look for a USB storage marker
 * (the DaynaPORT reached through a USB SCSI bridge, e.g. BlueSCSI's MSC target,
 * caps every transfer at 512 bytes and needs chunked RX/TX).  TODO(verify):
 * confirm the exact device IDs seen below a USBSTOR-backed DaynaPORT and adjust
 * the markers; a false negative only means the classic (non-chunked) protocol
 * is used, which fails on >506-byte frames over USB.
 */
static BOOLEAN DaynaFnOnUsb(WDFDEVICE device)
{
	PDEVICE_OBJECT obj = WdfDeviceWdmGetDeviceObject(device);
	PDEVICE_OBJECT held = NULL;
	ULONG i;

	for (i = 0; i < 8; i++) {
		PDEVICE_OBJECT lower;
		PDEVICE_OBJECT pdo;
		WCHAR id[256];
		ULONG len = 0;
		NTSTATUS status;

		lower = IoGetLowerDeviceObject(obj);
		if (lower == NULL) {
			if (held != NULL)
				ObDereferenceObject(held);
			break;
		}
		if (held != NULL) {
			ObDereferenceObject(held);
			held = NULL;
		}
		pdo = IoGetAttachedDevice(lower);	/* bottom of that stack */
		if (pdo != NULL) {
			RtlZeroMemory(id, sizeof(id));
			status = IoGetDeviceProperty(pdo, DevicePropertyHardwareID,
						     sizeof(id) - sizeof(id[0]), id, &len);
			id[(sizeof(id) / sizeof(id[0])) - 1] = L'\0';
			if (NT_SUCCESS(status) &&
			    (DaynaFnContainsWide(id, L"USBSTOR") ||
			     DaynaFnContainsWide(id, L"USB\\") ||
			     DaynaFnContainsWide(id, L"usb"))) {
				ObDereferenceObject(lower);
				return TRUE;
			}
		}
		held = lower;
		obj = lower;
	}
	if (held != NULL)
		ObDereferenceObject(held);
	return FALSE;
}

/* ----------------------------------------------------------------------- *
 *  Probe / lifecycle
 * ----------------------------------------------------------------------- */

static NTSTATUS DaynaFnProbe(PDEVICE_CONTEXT dc)
{
	NTSTATUS status;

	/* Reset the one-shot fault breadcrumbs for this probe cycle. */
	dc->DiagEnableFailed = FALSE;
	dc->DiagFirstErrorLogged = FALSE;
	dc->DiagFirstRxPollLogged = FALSE;
	dc->DiagFirstXmitLogged = FALSE;
	dc->DiagFirstChunkedLogged = FALSE;
	dc->DiagFirstParseErrLogged = FALSE;

	/* ENABLE once, then the ~0.5 s settle, then read the MAC + stats.  The
	 * 0.5 s wait lives inside DaynaFnEnable. */
	status = DaynaFnEnable(dc, TRUE);
	if (DaynaFnTrace(dc, DAYNAFN_DBG_TRACE))
		DbgPrint("daynaportfn: probe: ENABLE -> 0x%08lx\n", status);
	if (!NT_SUCCESS(status)) {
		dc->DiagEnableFailed = TRUE;
		DaynaFnWaitMs(500);		/* retry after the settle window */
		status = DaynaFnEnable(dc, TRUE);
		if (DaynaFnTrace(dc, DAYNAFN_DBG_TRACE))
			DbgPrint("daynaportfn: probe: ENABLE (retry) -> 0x%08lx\n",
				 status);
	}
	if (!NT_SUCCESS(status)) {
		DbgPrint("daynaportfn: enable failed 0x%08lx; not ready\n", status);
		dc->Ready = FALSE;
		return status;
	}

	status = DaynaFnReadStats(dc);
	if (DaynaFnTrace(dc, DAYNAFN_DBG_TRACE))
		DbgPrint("daynaportfn: probe: RETRIEVE STATS -> 0x%08lx\n", status);
	if (!NT_SUCCESS(status)) {
		DbgPrint("daynaportfn: MAC read failed 0x%08lx; not ready\n", status);
		dc->Ready = FALSE;
		return status;
	}

	dc->Ready = TRUE;
	DbgPrint("daynaportfn: DaynaPORT SCSI/Link, MAC %02x:%02x:%02x:%02x:%02x:%02x%s\n",
		 dc->MacAddress[0], dc->MacAddress[1], dc->MacAddress[2],
		 dc->MacAddress[3], dc->MacAddress[4], dc->MacAddress[5],
		 DaynaFnChunked(dc)
		     ? (dc->RawBridge ? ", raw bridge (512-byte READ/WRITE)"
				     : ", USB bridge (chunked RX/TX)")
		     : "");
	return STATUS_SUCCESS;
}

static VOID DaynaFnIoControl(WDFQUEUE Queue, WDFREQUEST Request,
			     size_t OutputBufferLength, size_t InputBufferLength,
			     ULONG IoControlCode)
{
	PDEVICE_CONTEXT dc = DaynaFnGetContext(WdfIoQueueGetDevice(Queue));
	NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;

	switch (IoControlCode) {
	case IOCTL_DAYNAFN_GETINFO: {
		PDAYNAFN_INFO info;
		PVOID out = NULL;
		size_t olen = 0;

		status = WdfRequestRetrieveOutputBuffer(Request,
				sizeof(DAYNAFN_INFO), &out, &olen);
		if (!NT_SUCCESS(status))
			break;
		info = (PDAYNAFN_INFO)out;
		RtlZeroMemory(info, sizeof(DAYNAFN_INFO));
		RtlCopyMemory(info->MacAddress, dc->MacAddress, 6);
		RtlCopyMemory(info->FwRevision, dc->FwRevision, 8);
		info->UsbBridge = dc->UsbBridge;
		info->RawBridge = dc->RawBridge;
		info->Ready = dc->Ready;
		WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS,
						  sizeof(DAYNAFN_INFO));
		return;
	}
	case IOCTL_DAYNAFN_ENABLE: {
		PDAYNAFN_ENABLE_ARG arg;
		PVOID in = NULL;
		size_t ilen = 0;

		status = WdfRequestRetrieveInputBuffer(Request,
				sizeof(DAYNAFN_ENABLE_ARG), &in, &ilen);
		if (!NT_SUCCESS(status))
			break;
		arg = (PDAYNAFN_ENABLE_ARG)in;
		status = DaynaFnEnable(dc, (*arg != 0));
		WdfRequestCompleteWithInformation(Request, status, 0);
		return;
	}
	case IOCTL_DAYNAFN_READ: {
		PDAYNAFN_READ_HDR hdr;
		PVOID out = NULL;
		size_t olen = 0;
		RX_RESULT res;
		ULONG got;

		status = WdfRequestRetrieveOutputBuffer(Request,
				sizeof(DAYNAFN_READ_HDR), &out, &olen);
		if (!NT_SUCCESS(status))
			break;
		hdr = (PDAYNAFN_READ_HDR)out;
		res.dst = (PUCHAR)out + sizeof(DAYNAFN_READ_HDR);
		res.cap = (olen > sizeof(DAYNAFN_READ_HDR))
				? (ULONG)(olen - sizeof(DAYNAFN_READ_HDR)) : 0;
		res.used = 0;
		res.unicast = 0;
		res.dropped = 0;
		res.errors = 0;

		got = DaynaFnRxPoll(dc, &res);
		hdr->Count = got;
		hdr->Unicast = res.unicast;
		hdr->Errors = res.errors;
		hdr->Dropped = res.dropped;
		WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS,
				sizeof(DAYNAFN_READ_HDR) + res.used);
		return;
	}
	case IOCTL_DAYNAFN_WRITE: {
		PDAYNAFN_WRITE wr;
		PVOID in = NULL;
		size_t ilen = 0;

		status = WdfRequestRetrieveInputBuffer(Request,
				sizeof(DAYNAFN_WRITE), &in, &ilen);
		if (!NT_SUCCESS(status))
			break;
		wr = (PDAYNAFN_WRITE)in;
		if (wr->Length > DAYNAFN_MAXFRAME) {
			status = STATUS_INVALID_PARAMETER;
			break;
		}
		RtlCopyMemory(dc->Tbuf, wr->Frame, wr->Length);
		status = DaynaFnTxOne(dc, wr->Length);
		WdfRequestCompleteWithInformation(Request, status, 0);
		return;
	}
	case IOCTL_DAYNAFN_STATS: {
		PDAYNAFN_STATS st;
		PVOID out = NULL;
		size_t olen = 0;

		status = WdfRequestRetrieveOutputBuffer(Request,
				sizeof(DAYNAFN_STATS), &out, &olen);
		if (!NT_SUCCESS(status))
			break;
		status = DaynaFnReadStats(dc);
		if (!NT_SUCCESS(status))
			break;
		st = (PDAYNAFN_STATS)out;
		/* counters are little-endian at Rbuf[6..17] */
		st->Alignment = *(PULONG)(dc->Rbuf + 6);
		st->Crc = *(PULONG)(dc->Rbuf + 10);
		st->Lost = *(PULONG)(dc->Rbuf + 14);
		st->RxErrors = dc->RxErrors;
		WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS,
						  sizeof(DAYNAFN_STATS));
		return;
	}
	default:
		break;
	}

	WdfRequestCompleteWithInformation(Request, status, 0);
}

static NTSTATUS DaynaFnDeviceAdd(WDFDRIVER Driver, PWDFDEVICE_INIT DeviceInit)
{
	UNICODE_STRING devName;
	UNICODE_STRING dosName;
	WDF_OBJECT_ATTRIBUTES attrs;
	WDF_IO_QUEUE_CONFIG qcfg;
	WDFDEVICE device;
	WDFQUEUE queue;
	PDEVICE_CONTEXT dc;
	NTSTATUS status;

	RtlInitUnicodeString(&devName, DAYNAFN_DEVICE_NAME);
	status = WdfDeviceInitAssignName(DeviceInit, &devName);
	if (!NT_SUCCESS(status))
		return status;

	WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
	WDF_OBJECT_ATTRIBUTES_SET_CONTEXT_TYPE(&attrs, DEVICE_CONTEXT);
	status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
	if (!NT_SUCCESS(status))
		return status;

	dc = DaynaFnGetContext(device);
	dc->Device = device;
	dc->Target = WdfDeviceGetIoTarget(device);
	dc->UsbBridge = DaynaFnOnUsb(device);
	dc->RawBridge = DaynaFnReadRawBridge(Driver);
	dc->RxReqLen = DaynaFnReadParam(Driver, L"RxReqLen", DAYNAFN_RX_REQ,
					DAYNAFN_RX_REQ_MIN, DAYNAFN_RBUF_LEN);
	dc->Debug = DaynaFnReadParam(Driver, L"Debug", 0, 0, 0xFFFFFFFFUL);
	dc->Ready = FALSE;

	RtlInitUnicodeString(&dosName, DAYNAFN_DOS_NAME);
	WdfDeviceCreateSymbolicLink(device, &dosName);

	WDF_IO_QUEUE_CONFIG_INIT(&qcfg, WdfIoQueueDispatchSequential);
	qcfg.EvtIoDeviceControl = DaynaFnIoControl;
	status = WdfIoQueueCreate(device, &qcfg, WDF_NO_OBJECT_ATTRIBUTES,
				  &queue);
	if (!NT_SUCCESS(status))
		return status;

	/* Bind happens; leave the device functional even if the link is not
	 * ready (the miniport checks DAYNAFN_INFO.Ready before starting). */
	DaynaFnProbe(dc);
	return STATUS_SUCCESS;
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject,
		     PUNICODE_STRING RegistryPath)
{
	WDF_DRIVER_CONFIG config;
	WDF_OBJECT_ATTRIBUTES attrs;
	WDFDRIVER driver;
	NTSTATUS status;

	WDF_DRIVER_CONFIG_INIT(&config, DaynaFnDeviceAdd);
	WDF_OBJECT_ATTRIBUTES_INIT(&attrs);

	status = WdfDriverCreate(DriverObject, RegistryPath, &attrs, &config,
				 &driver);
	return status;
}
