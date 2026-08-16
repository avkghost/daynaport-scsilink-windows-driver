/* SPDX-License-Identifier: GPL-2.0 */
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
#include <string.h>

#include "daynaport.h"		/* shared DaynaPORT protocol defs + RX parser */
#include "daynafnapi.h"		/* inter-driver IOCTL interface */

#define DAYNAFN_RX_REQ	4096	/* READ(6) allocation length hint (see linux SCSILINK_RX_REQ) */
#define DAYNAFN_TIMEOUT	10	/* SCSI pass-through timeout, seconds */

typedef struct _DEVICE_CONTEXT {
	WDFDEVICE	Device;
	WDFIOTARGET	Target;		/* default target -> storage port below */
	UCHAR		MacAddress[6];
	UCHAR		FwRevision[8];
	BOOLEAN		UsbBridge;	/* behind a USB-SCSI bridge: chunk RX/TX */
	BOOLEAN		Ready;		/* probe succeeded (MAC read) */
	LONG		ReasmLen;	/* USB-bridge frame reassembly state */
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
	memcpy(sptd.Cdb, cdb, 6);

	/* METHOD_BUFFERED: pass the SPTD as both input and output so the port's
	 * ScsiStatus/byte-count writes come back to us. */
	WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&mem, &sptd, sizeof(sptd));
	status = WdfIoTargetSendDeviceControlRequestSynchronously(
			dc->Target, WDF_NO_SEND_OPTIONS, NULL,
			IOCTL_SCSI_PASS_THROUGH_DIRECT, &mem, &mem, NULL, &iosb);
	if (!NT_SUCCESS(status))
		return status;
	if (sptd.ScsiStatus != 0)	/* SCSISTAT_GOOD */
		return STATUS_IO_DEVICE_ERROR;
	return iosb.Status;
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
	memcpy(dc->MacAddress, dc->Rbuf, 6);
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
	memcpy(r->dst + r->used, frame, (ULONG)len);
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

	memset(dc->Rbuf, 0, DAYNAFN_RBUF_LEN);

	if (dc->UsbBridge) {
		/* USB MSC bridge: one frame record per READ; a frame larger than
		 * the endpoint buffer spans several READs.  Issue back-to-back
		 * READs until the reassembler finishes a frame or the device
		 * returns empty (see scsilink_rx_poll). */
		for (;;) {
			enum daynaport_chunk_rc rc;

			daynaport_cdb6(cdb, SCSILINK_CMD_RECV, DAYNAFN_RX_REQ,
				       SCSILINK_RECV_FLAG);
			DaynaFnScsi(dc, cdb, SCSI_IOCTL_DATA_IN, dc->Rbuf,
				    DAYNAFN_RBUF_LEN);
			rc = daynaport_rx_chunk(dc->Rbuf, DAYNAFN_RBUF_LEN,
						dc->Reasm, SCSILINK_RX_MAXREC,
						&dc->ReasmLen,
						DaynaFnAppendFrame, res,
						&errors, &unicast);
			if (rc == DAYNAPORT_CHUNK_MORE)
				continue;	/* next chunk of the same frame */
			if (rc == DAYNAPORT_CHUNK_DONE)
				got++;
			break;			/* DONE, EMPTY, or ERROR */
		}
	} else {
		daynaport_cdb6(cdb, SCSILINK_CMD_RECV, DAYNAFN_RX_REQ,
			       SCSILINK_RECV_FLAG);
		DaynaFnScsi(dc, cdb, SCSI_IOCTL_DATA_IN, dc->Rbuf,
			    DAYNAFN_RBUF_LEN);
		got = daynaport_rx_parse(dc->Rbuf, DAYNAFN_RBUF_LEN,
					 DaynaFnAppendFrame, res,
					 &errors, &unicast, NULL);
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

	if (len > SCSILINK_MAXFRAME)
		len = SCSILINK_MAXFRAME;
	if (len < SCSILINK_MINFRAME) {
		memset(dc->Tbuf + len, 0, SCSILINK_MINFRAME - len);
		len = SCSILINK_MINFRAME;
	}

	if (!dc->UsbBridge) {
		daynaport_cdb6(cdb, SCSILINK_CMD_SEND, (int)len,
			       SCSILINK_SEND_FLAG);
		return DaynaFnScsi(dc, cdb, SCSI_IOCTL_DATA_OUT, dc->Tbuf, len);
	}

	while (len > 0) {
		ULONG chunk = len;
		UCHAR flag;

		if (chunk > SCSILINK_TX_CHUNK)
			chunk = SCSILINK_TX_CHUNK;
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
	return STATUS_SUCCESS;
}

/* ----------------------------------------------------------------------- *
 *  USB-bridge detection
 * ----------------------------------------------------------------------- */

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
	ULONG i;

	for (i = 0; i < 8; i++) {
		PDEVICE_OBJECT lower;
		PDEVICE_OBJECT pdo;
		WCHAR id[256];
		ULONG len = 0;
		NTSTATUS status;

		lower = IoGetLowerDeviceObject(obj);
		if (lower == NULL)
			break;
		pdo = IoGetAttachedDevice(lower);	/* bottom of that stack */
		if (pdo != NULL) {
			status = IoGetDeviceProperty(pdo, DevicePropertyHardwareID,
						     sizeof(id), id, &len);
			if (NT_SUCCESS(status) &&
			    (wcsstr(id, L"USBSTOR") != NULL ||
			     wcsstr(id, L"USB\\") != NULL ||
			     wcsstr(id, L"usb") != NULL)) {
				ObDereferenceObject(lower);
				return TRUE;
			}
		}
		obj = lower;
	}
	return FALSE;
}

/* ----------------------------------------------------------------------- *
 *  Probe / lifecycle
 * ----------------------------------------------------------------------- */

static NTSTATUS DaynaFnProbe(PDEVICE_CONTEXT dc)
{
	NTSTATUS status;

	/* ENABLE once, then the ~0.5 s settle, then read the MAC + stats.  The
	 * 0.5 s wait lives inside DaynaFnEnable. */
	status = DaynaFnEnable(dc, TRUE);
	if (!NT_SUCCESS(status)) {
		DaynaFnWaitMs(500);		/* retry after the settle window */
		status = DaynaFnEnable(dc, TRUE);
	}
	if (!NT_SUCCESS(status)) {
		DbgPrint("daynaportfn: enable failed 0x%08lx; not ready\n", status);
		dc->Ready = FALSE;
		return status;
	}

	status = DaynaFnReadStats(dc);
	if (!NT_SUCCESS(status)) {
		DbgPrint("daynaportfn: MAC read failed 0x%08lx; not ready\n", status);
		dc->Ready = FALSE;
		return status;
	}

	dc->Ready = TRUE;
	DbgPrint("daynaportfn: DaynaPORT SCSI/Link, MAC %02x:%02x:%02x:%02x:%02x:%02x%s\n",
		 dc->MacAddress[0], dc->MacAddress[1], dc->MacAddress[2],
		 dc->MacAddress[3], dc->MacAddress[4], dc->MacAddress[5],
		 dc->UsbBridge ? ", USB bridge (chunked RX/TX)" : "");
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
		memcpy(info->MacAddress, dc->MacAddress, 6);
		memcpy(info->FwRevision, dc->FwRevision, 8);
		info->UsbBridge = dc->UsbBridge;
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
		memcpy(dc->Tbuf, wr->Frame, wr->Length);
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
		DaynaFnReadStats(dc);	/* refresh device counters (may fail; keep old) */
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
