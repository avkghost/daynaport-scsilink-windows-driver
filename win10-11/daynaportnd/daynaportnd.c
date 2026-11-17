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
 * daynaportnd.c - DaynaPORT SCSI/Link NDIS 6 miniport (Windows 10/11).
 *
 * Presents the DaynaPORT SCSI/Link adapter to Windows as an 802.3 NIC.  It does
 * not touch the SCSI bus itself: all protocol work happens in the companion
 * function driver (daynaportfn.sys), which this driver drives through the
 * kernel IOCTL interface in shared/daynafnapi.h.  Everything here is NDIS glue
 * plus the TX/RX arbitration and poll cadence that linux-7.0/scsilink.c keeps
 * in its poll kthread.
 *
 * Mirrored behavior from linux-7.0/scsilink.c:
 *   - worker thread         == scsilink_poll_thread: drain up to tx_burst queued
 *                             frames, then one READ, with the adaptive fast/idle
 *                             cadence (daynaport_poll_fast) and the no-sleep
 *                             fast window behind a USB bridge.
 *   - MpSendNetBufferLists  == scsilink_xmit (queue + wake, stop at depth).
 *   - MpInitializeEx        == scsilink_open after probe (link up).
 *   - OID_GEN_* / OID_802_3_* == dev->stats + RETRIEVE STATS mapping.
 *
 * Tunables live under HKLM\SYSTEM\CurrentControlSet\Services\daynaportnd\Parameters
 * as REG_DWORDs (PollMs, Poll0Ms, FastHold, TxBurst), mirroring the Linux
 * module parameters.
 */

#include <ntddk.h>
#include <ndis.h>
#include <ntddndis.h>
#include <string.h>

#include "daynaport.h"		/* shared DaynaPORT protocol defs + poll policy */
#include "daynafnapi.h"		/* companion IOCTL interface */

#define DAYNA_MAX_MCAST	16
#define DAYNA_FRAME_BUF	2048		/* per-frame RX buffer size */
#define DAYNA_POOL_TAG	0x4E61444E	/* 'NDaN' */

#define DAYNA_DEFAULT_POLL_MS	80	/* idle interval between empty READs */
#define DAYNA_DEFAULT_POLL0_MS	20	/* fast interval during activity */
#define DAYNA_DEFAULT_FAST_HOLD	16	/* empty polls to stay fast after a burst */
#define DAYNA_DEFAULT_TX_BURST	16	/* max frames before one RX poll */

typedef struct _DAYNA_ADAPTER {
	NDIS_HANDLE	NdisHandle;
	PDEVICE_OBJECT	CompDev;	/* companion device object */
	PFILE_OBJECT	CompFile;	/* its file object (ref'd) */
	NDIS_SPIN_LOCK	TxLock;		/* guards the TX queue */
	PNET_BUFFER_LIST	TxHead;
	PNET_BUFFER_LIST	TxTail;
	ULONG		TxQueued;
	HANDLE		Thread;		/* worker thread */
	PETHREAD	ThreadObj;	/* dereferenced worker (for wait) */
	KEVENT		WakeEvent;
	BOOLEAN		Terminate;
	BOOLEAN		LinkUp;
	ULONG		PacketFilter;
	LONG		FastLeft;
	LONG		LastUcast;
	ULONG		PollMs, Poll0Ms, FastHold, TxBurst;
	ULONG		Debug;		/* debug bitmask (daynaportnd\Parameters) */
	UCHAR		*IoctlBuf;	/* 16 KB READ result buffer */
	UCHAR		*TxBuf;		/* write-request assembly buffer */
	UCHAR		*StatsBuf;	/* OID statistics request buffer */
	NDIS_HANDLE	NblPool;	/* RX NET_BUFFER_LIST pool */
	DAYNAFN_INFO	Info;		/* MAC, usb_bridge, ready */
	UCHAR		CurrentAddress[6];	/* set-MAC override (OID_802_3_CURRENT_ADDRESS) */
	BOOLEAN		AddressOverride;
	ULONG		RxOk, RxErr, RxBytes, RxNoBuffer, RxDiscard;
	ULONG		TxOk, TxErr, TxBytes;
	ULONG		StatsAlignment, StatsCrc, StatsLost;
	UCHAR		Multicast[DAYNA_MAX_MCAST][6];
	ULONG		MulticastCount;
} DAYNA_ADAPTER, *PDAYNA_ADAPTER;

static NDIS_HANDLE DaynaDriverHandle = NULL;

/* Forward declarations keep the source valid for modern MSVC C builds. */
static VOID DaynaIndicateFrame(PDAYNA_ADAPTER a, PUCHAR frame, ULONG len);
static BOOLEAN DaynaAcceptFrame(PDAYNA_ADAPTER a, PUCHAR frame, ULONG len);
static VOID DaynaSetLink(PDAYNA_ADAPTER a, BOOLEAN up);
static VOID DaynaReadTunables(PDAYNA_ADAPTER a);
static VOID DaynaCleanup(PDAYNA_ADAPTER a, BOOLEAN freeAdapter);

/* ----------------------------------------------------------------------- *
 *  Companion transport
 * ----------------------------------------------------------------------- */

static NDIS_STATUS DaynaOpenCompanion(PDAYNA_ADAPTER a)
{
	UNICODE_STRING name;
	NTSTATUS status;

	RtlInitUnicodeString(&name, DAYNAFN_DEVICE_NAME);
	status = IoGetDeviceObjectPointer(&name,
			FILE_READ_ATTRIBUTES | FILE_WRITE_ATTRIBUTES,
			&a->CompFile, &a->CompDev);
	return status;
}

static NTSTATUS DaynaSendIoctl(PDAYNA_ADAPTER a, ULONG code,
			       PVOID in, ULONG inLen,
			       PVOID out, ULONG outLen, PULONG bytesOut)
{
	KEVENT ev;
	IO_STATUS_BLOCK iosb;
	PIRP irp;
	NTSTATUS status;

	RtlZeroMemory(&iosb, sizeof(iosb));
	KeInitializeEvent(&ev, NotificationEvent, FALSE);
	irp = IoBuildDeviceIoControlRequest(code, a->CompDev, in, inLen,
					    out, outLen, FALSE, &ev, &iosb);
	if (irp == NULL)
		return STATUS_INSUFFICIENT_RESOURCES;
	status = IoCallDriver(a->CompDev, irp);
	if (status == STATUS_PENDING) {
		status = KeWaitForSingleObject(&ev, Executive, KernelMode,
					       FALSE, NULL);
		if (NT_SUCCESS(status))
			status = iosb.Status;
	}
	if (bytesOut != NULL)
		*bytesOut = (ULONG)iosb.Information;
	return status;
}

/* ----------------------------------------------------------------------- *
 *  Transmit
 * ----------------------------------------------------------------------- */

static VOID DaynaQueueNbl(PDAYNA_ADAPTER a, PNET_BUFFER_LIST nbl)
{
	NdisAcquireSpinLock(&a->TxLock);
	if (a->TxTail != NULL)
		NET_BUFFER_LIST_NEXT_NBL(a->TxTail) = nbl;
	else
		a->TxHead = nbl;
	a->TxTail = nbl;
	a->TxQueued++;
	NdisReleaseSpinLock(&a->TxLock);
}

static PNET_BUFFER_LIST DaynaDequeueNbl(PDAYNA_ADAPTER a)
{
	PNET_BUFFER_LIST nbl;

	NdisAcquireSpinLock(&a->TxLock);
	nbl = a->TxHead;
	if (nbl != NULL) {
		a->TxHead = NET_BUFFER_LIST_NEXT_NBL(nbl);
		NET_BUFFER_LIST_NEXT_NBL(nbl) = NULL;
		if (a->TxHead == NULL)
			a->TxTail = NULL;
		a->TxQueued--;
	}
	NdisReleaseSpinLock(&a->TxLock);
	return nbl;
}

/* Copy one NET_BUFFER's data across its MDL chain into dst (<= cap bytes). */
static ULONG DaynaCopyNetBuffer(PNET_BUFFER nb, PUCHAR dst, ULONG cap)
{
	PMDL mdl = NET_BUFFER_CURRENT_MDL(nb);
	ULONG offset = NET_BUFFER_CURRENT_MDL_OFFSET(nb);
	ULONG total = NET_BUFFER_DATA_LENGTH(nb);
	ULONG copied = 0;

	if (total > cap)
		return 0;
	while (mdl != NULL && copied < total) {
		ULONG mdlBytes = MmGetMdlByteCount(mdl);
		ULONG len;
		PUCHAR src;

		/* A stale or malformed current offset must not underflow the length. */
		if (offset > mdlBytes)
			return 0;
		len = mdlBytes - offset;

		if (len > total - copied)
			len = total - copied;
		src = (PUCHAR)MmGetSystemAddressForMdlSafe(mdl, NormalPagePriority);
		if (src == NULL)
			return 0;
		RtlCopyMemory(dst + copied, src + offset, len);
		copied += len;
		offset = 0;
		mdl = mdl->Next;
	}
	return copied;
}

/* Send one NBL (all its NBs) as one or more WRITE(6) frames. */
static BOOLEAN DaynaSendNbl(PDAYNA_ADAPTER a, PNET_BUFFER_LIST nbl)
{
	PNET_BUFFER nb;
	BOOLEAN ok = TRUE;

	for (nb = NET_BUFFER_LIST_FIRST_NB(nbl); nb != NULL;
	     nb = NET_BUFFER_NEXT_NB(nb)) {
		PDAYNAFN_WRITE wr = (PDAYNAFN_WRITE)a->TxBuf;
		ULONG len = NET_BUFFER_DATA_LENGTH(nb);
		NTSTATUS status;

		if (len == 0 || len > DAYNAFN_MAXFRAME) {
			a->TxErr++;
			ok = FALSE;
			continue;
		}
		wr->Length = len;
		if (DaynaCopyNetBuffer(nb, wr->Frame, len) != len) {
			a->TxErr++;
			ok = FALSE;
			continue;
		}
		status = DaynaSendIoctl(a, IOCTL_DAYNAFN_WRITE, wr,
					sizeof(ULONG) + len, NULL, 0, NULL);
		if (!NT_SUCCESS(status)) {
			a->TxErr++;
			ok = FALSE;
		} else {
			a->TxOk++;
			a->TxBytes += len;
		}
	}
	return ok;
}

static VOID DaynaSendPending(PDAYNA_ADAPTER a)
{
	ULONG sent = 0;
	PNET_BUFFER_LIST nbl;

	while (sent < a->TxBurst && (nbl = DaynaDequeueNbl(a)) != NULL) {
		NET_BUFFER_LIST_STATUS(nbl) = DaynaSendNbl(a, nbl)
			? NDIS_STATUS_SUCCESS : NDIS_STATUS_FAILURE;
		NdisMSendNetBufferListsComplete(a->NdisHandle, nbl, 0);
		sent++;
	}
}

/* ----------------------------------------------------------------------- *
 *  Receive
 * ----------------------------------------------------------------------- */

/* One poll: READ from the companion, then indicate each returned frame. */
static BOOLEAN DaynaRxPoll(PDAYNA_ADAPTER a)
{
	PDAYNAFN_READ_HDR hdr;
	PUCHAR p;
	ULONG bytesOut = 0;
	ULONG i;
	BOOLEAN got = FALSE;
	NTSTATUS status;

	status = DaynaSendIoctl(a, IOCTL_DAYNAFN_READ, NULL, 0,
				a->IoctlBuf, DAYNAFN_RBUF_LEN, &bytesOut);
	if (!NT_SUCCESS(status) || bytesOut < sizeof(DAYNAFN_READ_HDR)) {
		a->RxErr++;
		a->LastUcast = 0;
		return FALSE;
	}

	hdr = (PDAYNAFN_READ_HDR)a->IoctlBuf;
	p = (PUCHAR)a->IoctlBuf + sizeof(DAYNAFN_READ_HDR);
	for (i = 0; i < hdr->Count; i++) {
		ULONG len;

		if ((ULONG)(p - (PUCHAR)a->IoctlBuf) + sizeof(ULONG) > bytesOut)
			break;
		len = *(PULONG)p;
		p += sizeof(ULONG);
		if ((ULONG)(p - (PUCHAR)a->IoctlBuf) + len > bytesOut)
			break;
		if (len > DAYNAFN_MAXFRAME) {
			a->RxErr++;
			p += len;
			continue;
		}
		if (!DaynaAcceptFrame(a, p, len)) {
			a->RxDiscard++;
			p += len;
			continue;
		}
		DaynaIndicateFrame(a, p, len);
		got = TRUE;
		p += len;
	}

	a->RxErr += hdr->Errors;
	a->RxDiscard += hdr->Dropped;
	a->LastUcast = (LONG)hdr->Unicast;
	return got;
}

/* Apply the NDIS receive filter in software.  The DaynaPORT protocol returns
 * frames to the host without a programmable Ethernet filter, so advertising
 * packet-filter capabilities without enforcing them would leak unrelated
 * traffic to the Windows stack. */
static BOOLEAN DaynaAcceptFrame(PDAYNA_ADAPTER a, PUCHAR frame, ULONG len)
{
	PUCHAR dst;
	UCHAR address[6];
	UCHAR multicast[DAYNA_MAX_MCAST][6];
	ULONG filter;
	ULONG multicastCount;
	ULONG i;

	if (len < 6)
		return FALSE;
	NdisAcquireSpinLock(&a->TxLock);
	filter = a->PacketFilter;
	RtlCopyMemory(address, a->AddressOverride ? a->CurrentAddress
								: a->Info.MacAddress, 6);
	multicastCount = a->MulticastCount;
	if (multicastCount > DAYNA_MAX_MCAST)
		multicastCount = DAYNA_MAX_MCAST;
	if (multicastCount != 0)
		RtlCopyMemory(multicast, a->Multicast, multicastCount * 6);
	NdisReleaseSpinLock(&a->TxLock);
	if (filter == 0)
		return FALSE;
	dst = frame;
	if (filter & NDIS_PACKET_TYPE_PROMISCUOUS)
		return TRUE;
	if (filter & NDIS_PACKET_TYPE_ALL_LOCAL)
		return TRUE;
	if (RtlCompareMemory(dst, address, 6) == 6)
		return (filter & NDIS_PACKET_TYPE_DIRECTED) != 0;
	if (dst[0] == 0xff && dst[1] == 0xff && dst[2] == 0xff &&
	    dst[3] == 0xff && dst[4] == 0xff && dst[5] == 0xff)
		return (filter & NDIS_PACKET_TYPE_BROADCAST) != 0;
	if ((dst[0] & 1) == 0)
		return FALSE;
	if (filter & NDIS_PACKET_TYPE_ALL_MULTICAST)
		return TRUE;
	if ((filter & NDIS_PACKET_TYPE_MULTICAST) == 0)
		return FALSE;
	for (i = 0; i < multicastCount; i++) {
		if (RtlCompareMemory(multicast[i], dst, 6) == 6)
			return TRUE;
	}
	return FALSE;
}

static VOID DaynaIndicateFrame(PDAYNA_ADAPTER a, PUCHAR frame, ULONG len)
{
	PVOID buf;
	PMDL mdl;
	PNET_BUFFER_LIST nbl;
	PNET_BUFFER nb;
	PVOID *ctx;

	buf = NdisAllocateMemoryWithTagPriority(a->NdisHandle, DAYNA_FRAME_BUF,
						DAYNA_POOL_TAG, NonPagedPoolNx);
	if (buf == NULL) {
		a->RxNoBuffer++;
		a->RxErr++;
		return;
	}
	nbl = NdisAllocateNetBufferAndNetBufferList(a->NblPool, 0, 0, NULL, 0);
	if (nbl == NULL) {
		NdisFreeMemory(buf, DAYNA_FRAME_BUF, 0);
		a->RxNoBuffer++;
		a->RxErr++;
		return;
	}
	mdl = IoAllocateMdl(buf, DAYNA_FRAME_BUF, FALSE, FALSE, NULL);
	if (mdl == NULL) {
		NdisFreeNetBufferList(nbl);
		NdisFreeMemory(buf, DAYNA_FRAME_BUF, 0);
		a->RxNoBuffer++;
		a->RxErr++;
		return;
	}
	MmBuildMdlForNonPagedPool(mdl);

	nb = NET_BUFFER_LIST_FIRST_NB(nbl);
	NET_BUFFER_FIRST_MDL(nb) = mdl;
	NET_BUFFER_DATA_OFFSET(nb) = 0;
	NET_BUFFER_DATA_LENGTH(nb) = len;
	RtlCopyMemory(buf, frame, len);

	ctx = NET_BUFFER_LIST_CONTEXT_DATA_START(nbl);
	ctx[0] = buf;
	ctx[1] = mdl;

	a->RxOk++;
	a->RxBytes += len;
	NdisMIndicateReceiveNetBufferLists(a->NdisHandle, nbl, 1, 0);
}

/* ----------------------------------------------------------------------- *
 *  Worker thread - the single thread that drives the adapter
 * ----------------------------------------------------------------------- */

static VOID DaynaWorkerThread(PVOID Context)
{
	PDAYNA_ADAPTER a = (PDAYNA_ADAPTER)Context;
	BOOLEAN fast = FALSE;
	BOOLEAN rxHot = FALSE;

	for (;;) {
		LARGE_INTEGER due;
		ULONG ms;

		if (a->Terminate)
			break;

		/* Wait for TX work or the cadence interval -- UNLESS the last
		 * READ returned data, in which case poll back-to-back; behind a
		 * USB / raw bridge also skip the sleep while the fast hold is
		 * active (see scsilink_poll_thread). */
		if (rxHot || ((a->Info.UsbBridge || a->Info.RawBridge) && fast)) {
			due.QuadPart = 0;		/* immediate */
		} else {
			ms = fast ? a->Poll0Ms : a->PollMs;
			if (ms == 0)
				ms = 1;
			due.QuadPart = -(LONGLONG)ms * 10000;
		}
		KeWaitForSingleObject(&a->WakeEvent, Executive, KernelMode,
				      FALSE, &due);
		if (a->Terminate)
			break;

		DaynaSendPending(a);			/* <= tx_burst frames */
		rxHot = DaynaRxPoll(a);			/* then one READ */
		fast = daynaport_poll_fast((int)a->LastUcast,
					   (int *)&a->FastLeft,
					   (int)a->FastHold) != 0;
	}
	PsTerminateSystemThread(STATUS_SUCCESS);
}

/* ----------------------------------------------------------------------- *
 *  NDIS handlers
 * ----------------------------------------------------------------------- */

static NDIS_STATUS MpInitialize(NDIS_HANDLE MiniportAdapterHandle,
				NDIS_HANDLE MiniportDriverContext,
				PNDIS_MINIPORT_INIT_PARAMETERS InitParams)
{
	PDAYNA_ADAPTER a;
	NDIS_STATUS status;
	ULONG bytesOut = 0;

	a = NdisAllocateMemoryWithTagPriority(MiniportAdapterHandle,
					      sizeof(DAYNA_ADAPTER),
					      DAYNA_POOL_TAG, NonPagedPoolNx);
	if (a == NULL)
		return NDIS_STATUS_RESOURCES;
	RtlZeroMemory(a, sizeof(DAYNA_ADAPTER));
	a->NdisHandle = MiniportAdapterHandle;
	a->LinkUp = FALSE;
	a->PacketFilter = NDIS_PACKET_TYPE_DIRECTED | NDIS_PACKET_TYPE_BROADCAST;
	NdisAllocateSpinLock(&a->TxLock);

	a->IoctlBuf = NdisAllocateMemoryWithTagPriority(MiniportAdapterHandle,
						DAYNAFN_RBUF_LEN, DAYNA_POOL_TAG,
						NonPagedPoolNx);
	a->TxBuf = NdisAllocateMemoryWithTagPriority(MiniportAdapterHandle,
						sizeof(DAYNAFN_WRITE),
						DAYNA_POOL_TAG, NonPagedPoolNx);
	a->StatsBuf = NdisAllocateMemoryWithTagPriority(MiniportAdapterHandle,
						sizeof(DAYNAFN_STATS),
						DAYNA_POOL_TAG, NonPagedPoolNx);
	if (a->IoctlBuf == NULL || a->TxBuf == NULL || a->StatsBuf == NULL) {
		status = NDIS_STATUS_RESOURCES;
		goto fail;
	}

	status = DaynaOpenCompanion(a);
	if (!NT_SUCCESS(status)) {
		DbgPrint("daynaportnd: companion device not found (0x%08lx)\n",
			 status);
		status = NDIS_STATUS_ADAPTER_NOT_FOUND;
		goto fail;
	}
	status = DaynaSendIoctl(a, IOCTL_DAYNAFN_GETINFO, NULL, 0,
				&a->Info, sizeof(a->Info), &bytesOut);
	if (!NT_SUCCESS(status) || !a->Info.Ready) {
		DbgPrint("daynaportnd: DaynaPORT not ready (0x%08lx)\n", status);
		status = NDIS_STATUS_ADAPTER_NOT_FOUND;
		goto fail;
	}

	DaynaReadTunables(a);

	/* Registration attributes must be set first. */
	{
		NDIS_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES regAttrs;

		RtlZeroMemory(&regAttrs, sizeof(regAttrs));
		regAttrs.Header.Type =
			NDIS_OBJECT_TYPE_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES;
		regAttrs.Header.Revision =
			NDIS_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES_REVISION_1;
		regAttrs.Header.Size =
			NDIS_SIZEOF_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES_REVISION_1;
		regAttrs.MiniportAdapterContext = a;
		status = NdisMSetMiniportAttributes(MiniportAdapterHandle,
						    &regAttrs);
		if (status != NDIS_STATUS_SUCCESS)
			goto fail;
	}
	{
		NDIS_MINIPORT_ADAPTER_GENERAL_ATTRIBUTES genAttrs;

		RtlZeroMemory(&genAttrs, sizeof(genAttrs));
		genAttrs.Header.Type =
			NDIS_OBJECT_TYPE_MINIPORT_ADAPTER_GENERAL_ATTRIBUTES;
		genAttrs.Header.Revision =
			NDIS_MINIPORT_ADAPTER_GENERAL_ATTRIBUTES_REVISION_2;
		genAttrs.Header.Size =
			NDIS_SIZEOF_MINIPORT_ADAPTER_GENERAL_ATTRIBUTES_REVISION_2;
		genAttrs.MediaType = NdisMedium802_3;
		genAttrs.PhysicalMediumType = NdisPhysicalMedium802_3;
		genAttrs.MtuSize = 1514;
		genAttrs.MaxXmitLinkSpeed = 10000000;
		genAttrs.XmitLinkSpeed = 10000000;
		genAttrs.MaxRcvLinkSpeed = 10000000;
		genAttrs.RcvLinkSpeed = 10000000;
		genAttrs.MediaConnectState = MediaConnectStateConnected;
		genAttrs.MediaDuplexState = MediaDuplexStateFull;
		genAttrs.LookaheadSize = 1514;
		genAttrs.MaxLookaheadSize = 1514;
		genAttrs.MacOptions = 0;
		genAttrs.SupportedPacketFilters =
			NDIS_PACKET_TYPE_DIRECTED | NDIS_PACKET_TYPE_BROADCAST |
			NDIS_PACKET_TYPE_MULTICAST |
			NDIS_PACKET_TYPE_ALL_MULTICAST |
			NDIS_PACKET_TYPE_PROMISCUOUS | NDIS_PACKET_TYPE_ALL_LOCAL;
		genAttrs.MaxMulticastListSize = DAYNA_MAX_MCAST;
		genAttrs.MacAddressLength = 6;
		status = NdisMSetMiniportAttributes(MiniportAdapterHandle,
						    &genAttrs);
		if (status != NDIS_STATUS_SUCCESS)
			goto fail;
	}
	{
		NDIS_NET_BUFFER_LIST_POOL_PARAMETERS nblParams;

		RtlZeroMemory(&nblParams, sizeof(nblParams));
		nblParams.Header.Type = NDIS_OBJECT_TYPE_DEFAULT;
		nblParams.Header.Revision =
			NDIS_NET_BUFFER_LIST_POOL_PARAMETERS_REVISION_1;
		nblParams.Header.Size =
			NDIS_SIZEOF_NET_BUFFER_LIST_POOL_PARAMETERS_REVISION_1;
		nblParams.ProtocolId = NDIS_PROTOCOL_ID_802_3;
		nblParams.fAllocateNetBuffer = TRUE;
		nblParams.ContextSize = 2 * sizeof(PVOID);
		nblParams.ContextOffset = 0;
		nblParams.PoolTag = DAYNA_POOL_TAG;
		a->NblPool = NdisAllocateNetBufferListPool(MiniportAdapterHandle,
							   &nblParams);
		if (a->NblPool == NULL) {
			status = NDIS_STATUS_RESOURCES;
			goto fail;
		}
	}

	KeInitializeEvent(&a->WakeEvent, SynchronizationEvent, FALSE);
	status = PsCreateSystemThread(&a->Thread, THREAD_ALL_ACCESS, NULL, 0,
				      NULL, DaynaWorkerThread, a);
	if (!NT_SUCCESS(status)) {
		a->Thread = NULL;
		goto fail;
	}
	status = ObReferenceObjectByHandle(a->Thread, THREAD_ALL_ACCESS,
					   *PsThreadType, KernelMode,
					   (PVOID *)&a->ThreadObj, NULL);
	if (!NT_SUCCESS(status)) {
		a->ThreadObj = NULL;
		/* The handle is still valid, but there is no referenced thread object
		 * for the normal halt path to wait on.  Stop and join the worker before
		 * the failure cleanup releases its context. */
		a->Terminate = TRUE;
		KeSetEvent(&a->WakeEvent, 0, FALSE);
		ZwWaitForSingleObject(a->Thread, FALSE, NULL);
		ZwClose(a->Thread);
		a->Thread = NULL;
		goto fail;
	}

	DaynaSetLink(a, TRUE);
	DbgPrint("daynaportnd: DaynaPORT SCSI/Link, MAC "
		 "%02x:%02x:%02x:%02x:%02x:%02x%s\n",
		 a->Info.MacAddress[0], a->Info.MacAddress[1],
		 a->Info.MacAddress[2], a->Info.MacAddress[3],
		 a->Info.MacAddress[4], a->Info.MacAddress[5],
		 a->Info.RawBridge
		     ? ", raw bridge (512-byte READ/WRITE)"
		     : a->Info.UsbBridge ? ", USB bridge (chunked RX/TX)" : "");
	return NDIS_STATUS_SUCCESS;

fail:
	DaynaCleanup(a, TRUE);
	return status;
}

static VOID MpHalt(NDIS_HANDLE MiniportAdapterContext,
		   NDIS_HALT_ACTION HaltAction)
{
	PDAYNA_ADAPTER a = (PDAYNA_ADAPTER)MiniportAdapterContext;
	PNET_BUFFER_LIST nbl;

	a->Terminate = TRUE;
	KeSetEvent(&a->WakeEvent, 0, FALSE);
	if (a->ThreadObj != NULL) {
		KeWaitForSingleObject(a->ThreadObj, Executive, KernelMode,
				      FALSE, NULL);
		ObDereferenceObject(a->ThreadObj);
		a->ThreadObj = NULL;
	}
	if (a->Thread != NULL) {
		ZwClose(a->Thread);
		a->Thread = NULL;
	}
	while ((nbl = DaynaDequeueNbl(a)) != NULL) {
		NET_BUFFER_LIST_STATUS(nbl) = NDIS_STATUS_FAILURE;
		NdisMSendNetBufferListsComplete(a->NdisHandle, nbl, 0);
	}
	DaynaCleanup(a, TRUE);
}

static NDIS_STATUS MpReset(NDIS_HANDLE MiniportAdapterContext,
			   PBOOLEAN AddressingReset)
{
	PDAYNA_ADAPTER a = (PDAYNA_ADAPTER)MiniportAdapterContext;

	*AddressingReset = FALSE;
	a->FastLeft = 0;
	NdisMResetComplete(a->NdisHandle, NDIS_STATUS_SUCCESS, FALSE);
	return NDIS_STATUS_SUCCESS;
}

static BOOLEAN MpCheckForHang(NDIS_HANDLE MiniportAdapterContext)
{
	/* SCSI command timeouts are bounded by the companion's 10 s pass-through
	 * timeout, so a hung worker is not expected. */
	return FALSE;
}

static VOID MpShutdown(NDIS_HANDLE MiniportAdapterContext,
		       NDIS_SHUTDOWN_ACTION ShutdownAction)
{
	PDAYNA_ADAPTER a = (PDAYNA_ADAPTER)MiniportAdapterContext;

	a->Terminate = TRUE;
	KeSetEvent(&a->WakeEvent, 0, FALSE);
}

static VOID MpSendNetBufferLists(NDIS_HANDLE MiniportAdapterContext,
				 PNET_BUFFER_LIST NetBufferLists,
				 ULONG PortNumber, ULONG SendFlags)
{
	PDAYNA_ADAPTER a = (PDAYNA_ADAPTER)MiniportAdapterContext;
	PNET_BUFFER_LIST nbl = NetBufferLists;

	while (nbl != NULL) {
		PNET_BUFFER_LIST next = NET_BUFFER_LIST_NEXT_NBL(nbl);

		NET_BUFFER_LIST_NEXT_NBL(nbl) = NULL;
		if (a->Terminate || !a->LinkUp) {
			NET_BUFFER_LIST_STATUS(nbl) = NDIS_STATUS_FAILURE;
			NdisMSendNetBufferListsComplete(a->NdisHandle, nbl, 0);
		} else {
			DaynaQueueNbl(a, nbl);
			KeSetEvent(&a->WakeEvent, 0, FALSE);
		}
		nbl = next;
	}
}

static VOID MpReturnNetBufferLists(NDIS_HANDLE MiniportAdapterContext,
				   PNET_BUFFER_LIST NetBufferLists,
				   ULONG ReceiveReturnFlags)
{
	PDAYNA_ADAPTER a = (PDAYNA_ADAPTER)MiniportAdapterContext;
	PNET_BUFFER_LIST nbl = NetBufferLists;

	while (nbl != NULL) {
		PNET_BUFFER_LIST next = NET_BUFFER_LIST_NEXT_NBL(nbl);
		PVOID *ctx = NET_BUFFER_LIST_CONTEXT_DATA_START(nbl);
		PMDL mdl = (PMDL)ctx[1];
		PVOID buf = ctx[0];

		if (mdl != NULL)
			IoFreeMdl(mdl);
		if (buf != NULL)
			NdisFreeMemory(buf, DAYNA_FRAME_BUF, 0);
		NdisFreeNetBufferList(nbl);
		nbl = next;
	}
}

/* ----------------------------------------------------------------------- *
 *  OID handling
 * ----------------------------------------------------------------------- */

static const NDIS_OID DaynaSupportedOids[] = {
	OID_GEN_SUPPORTED_LIST,
	OID_GEN_HARDWARE_STATUS,
	OID_GEN_MEDIA_SUPPORTED,
	OID_GEN_MEDIA_IN_USE,
	OID_GEN_MAXIMUM_LOOKAHEAD,
	OID_GEN_MAXIMUM_FRAME_SIZE,
	OID_GEN_LINK_SPEED,
	OID_GEN_TRANSMIT_BLOCK_SIZE,
	OID_GEN_RECEIVE_BLOCK_SIZE,
	OID_GEN_VENDOR_ID,
	OID_GEN_VENDOR_DESCRIPTION,
	OID_GEN_DRIVER_VERSION,
	OID_GEN_CURRENT_PACKET_FILTER,
	OID_GEN_MEDIA_CONNECT_STATUS,
	OID_GEN_PHYSICAL_MEDIUM,
	OID_GEN_LINK_STATE,
	OID_GEN_XMIT_LINK_SPEED,
	OID_GEN_RCV_LINK_SPEED,
	OID_GEN_RCV_OK,
	OID_GEN_RCV_ERROR,
	OID_GEN_RCV_BYTES,
	OID_GEN_RCV_NO_BUFFER,
	OID_GEN_RCV_DISCARDS,
	OID_GEN_RCV_PDU_ERRORS,
	OID_GEN_XMIT_OK,
	OID_GEN_XMIT_ERROR,
	OID_GEN_XMIT_BYTES,
	OID_GEN_XMIT_DISCARDS,
	OID_GEN_XMIT_PDU_ERRORS,
	OID_GEN_MAXIMUM_SEND_PACKETS,
	OID_GEN_TRANSMIT_QUEUE_LENGTH,
	OID_802_3_PERMANENT_ADDRESS,
	OID_802_3_CURRENT_ADDRESS,
	OID_802_3_MULTICAST_LIST,
	OID_802_3_MAXIMUM_LIST_SIZE,
	OID_802_3_MAC_OPTIONS,
	OID_802_3_RCV_ERROR_ALIGNMENT,
	OID_802_3_RCV_ERROR_CRC,
	OID_802_3_RCV_ERROR_OVERRUN,
	OID_802_3_RCV_ERROR_RUNTS,
	OID_802_3_RCV_ERROR_RUNTS_GREATER_THAN_MAXIMUM,
	OID_802_3_RCV_ERROR_FRAMES_TOO_LONG,
	OID_802_3_RCV_ERROR_NO_BUFFER,
	OID_802_3_RCV_ERROR_BAD_FCS,
	OID_802_3_XMIT_DEFERRED,
	OID_802_3_XMIT_ONE_COLLISION,
	OID_802_3_XMIT_MORE_COLLISIONS,
	OID_802_3_XMIT_TIMES_CRS_LOST,
	OID_802_3_XMIT_ABORTED_EXCESSIVE_COLLISIONS,
	OID_802_3_XMIT_ABORTED_LATE_COLLISIONS,
	OID_802_3_XMIT_HEARTBEAT_FAILURE,
	OID_802_3_XMIT_WIND_ERRORS,
	OID_PNP_CAPABILITIES,
	OID_PNP_QUERY_POWER,
	OID_PNP_SET_POWER,
};

#define DAYNA_QUERY_RETURN(T, val)					\
	do {								\
		if (len < sizeof(T)) {					\
			status = NDIS_STATUS_BUFFER_TOO_SHORT;		\
		} else {						\
			*(PT)(buf) = (T)(val);				\
			req->DATA.QUERY_INFORMATION.BytesWritten = sizeof(T); \
			status = NDIS_STATUS_SUCCESS;			\
		}							\
	} while (0)

/* Refresh the device counters from RETRIEVE STATS for the 802.3 error OIDs. */
static VOID DaynaRefreshStats(PDAYNA_ADAPTER a)
{
	PDAYNAFN_STATS st;
	ULONG bytesOut = 0;
	NTSTATUS status;

	st = (PDAYNAFN_STATS)a->StatsBuf;
	status = DaynaSendIoctl(a, IOCTL_DAYNAFN_STATS, NULL, 0,
				st, sizeof(DAYNAFN_STATS), &bytesOut);
	if (NT_SUCCESS(status) && bytesOut == sizeof(DAYNAFN_STATS)) {
		a->StatsAlignment = st->Alignment;
		a->StatsCrc = st->Crc;
		a->StatsLost = st->Lost;
	}
}

static NDIS_STATUS MpQueryOid(PDAYNA_ADAPTER a, PNDIS_OID_REQUEST req)
{
	NDIS_OID oid = req->DATA.QUERY_INFORMATION.Oid;
	PVOID buf = req->DATA.QUERY_INFORMATION.InformationBuffer;
	ULONG len = req->DATA.QUERY_INFORMATION.OutputBufferLength;
	ULONG nOids = (ULONG)ARRAYSIZE(DaynaSupportedOids);
	ULONG i;
	NDIS_STATUS status = NDIS_STATUS_SUCCESS;

	switch (oid) {
	case OID_GEN_SUPPORTED_LIST: {
		ULONG total = nOids * sizeof(NDIS_OID);

		if (len < total) {
			req->DATA.QUERY_INFORMATION.BytesWritten = total;
			return NDIS_STATUS_BUFFER_TOO_SHORT;
		}
		for (i = 0; i < nOids; i++)
			((PNDIS_OID)buf)[i] = DaynaSupportedOids[i];
		req->DATA.QUERY_INFORMATION.BytesWritten = total;
		return NDIS_STATUS_SUCCESS;
	}
	case OID_GEN_HARDWARE_STATUS:
		DAYNA_QUERY_RETURN(NDIS_HARDWARE_STATUS, NdisHardwareStatusReady);
		break;
	case OID_GEN_MEDIA_SUPPORTED:
	case OID_GEN_MEDIA_IN_USE:
		DAYNA_QUERY_RETURN(NDIS_MEDIUM, NdisMedium802_3);
		break;
	case OID_GEN_MAXIMUM_LOOKAHEAD:
	case OID_GEN_MAXIMUM_FRAME_SIZE:
	case OID_GEN_TRANSMIT_BLOCK_SIZE:
	case OID_GEN_RECEIVE_BLOCK_SIZE:
		DAYNA_QUERY_RETURN(ULONG, 1514);
		break;
	case OID_GEN_LINK_SPEED:
	case OID_GEN_XMIT_LINK_SPEED:
	case OID_GEN_RCV_LINK_SPEED:
		DAYNA_QUERY_RETURN(ULONG64, 10000000);
		break;
	case OID_GEN_VENDOR_ID:
		DAYNA_QUERY_RETURN(ULONG, 0x001980);	/* Dayna OUI 00:80:19 */
		break;
	case OID_GEN_VENDOR_DESCRIPTION: {
		ANSI_STRING desc = RTL_CONSTANT_STRING("DaynaPORT SCSI/Link");

		if (len < desc.Length + 1) {
			status = NDIS_STATUS_BUFFER_TOO_SHORT;
		} else {
			RtlCopyMemory(buf, desc.Buffer, desc.Length);
			((PUCHAR)buf)[desc.Length] = '\0';
			req->DATA.QUERY_INFORMATION.BytesWritten =
				desc.Length + 1;
			status = NDIS_STATUS_SUCCESS;
		}
		break;
	}
	case OID_GEN_DRIVER_VERSION:
		DAYNA_QUERY_RETURN(ULONG, 0x00010000);
		break;
	case OID_GEN_CURRENT_PACKET_FILTER:
		DAYNA_QUERY_RETURN(ULONG, a->PacketFilter);
		break;
	case OID_GEN_MEDIA_CONNECT_STATUS:
		DAYNA_QUERY_RETURN(NDIS_MEDIA_CONNECT_STATE,
				   a->LinkUp ? NdisMediaStateConnected
					     : NdisMediaStateDisconnected);
		break;
	case OID_GEN_PHYSICAL_MEDIUM:
		DAYNA_QUERY_RETURN(NDIS_PHYSICAL_MEDIUM, NdisPhysicalMedium802_3);
		break;
	case OID_GEN_LINK_STATE: {
		NDIS_LINK_STATE ls;

		RtlZeroMemory(&ls, sizeof(ls));
		ls.Header.Type = NDIS_OBJECT_TYPE_LINK_STATE;
		ls.Header.Revision = NDIS_LINK_STATE_REVISION_2;
		ls.Header.Size = NDIS_SIZEOF_LINK_STATE_REVISION_2;
		ls.MediaConnectState = a->LinkUp ? MediaConnectStateConnected
						 : MediaConnectStateDisconnected;
		ls.MediaDuplexState = MediaDuplexStateFull;
		ls.RcvLinkSpeed = 10000000;
		ls.XmitLinkSpeed = 10000000;
		if (len < sizeof(ls)) {
			status = NDIS_STATUS_BUFFER_TOO_SHORT;
		} else {
			RtlCopyMemory(buf, &ls, sizeof(ls));
			req->DATA.QUERY_INFORMATION.BytesWritten = sizeof(ls);
			status = NDIS_STATUS_SUCCESS;
		}
		break;
	}
	case OID_GEN_RCV_OK:
		DAYNA_QUERY_RETURN(ULONG, a->RxOk);
		break;
	case OID_GEN_RCV_ERROR:
		DAYNA_QUERY_RETURN(ULONG, a->RxErr);
		break;
	case OID_GEN_RCV_BYTES:
		DAYNA_QUERY_RETURN(ULONG, a->RxBytes);
		break;
	case OID_GEN_RCV_NO_BUFFER:
		DAYNA_QUERY_RETURN(ULONG, a->RxNoBuffer);
		break;
	case OID_GEN_RCV_DISCARDS:
	case OID_GEN_RCV_PDU_ERRORS:
		DAYNA_QUERY_RETURN(ULONG, a->RxDiscard);
		break;
	case OID_GEN_XMIT_OK:
		DAYNA_QUERY_RETURN(ULONG, a->TxOk);
		break;
	case OID_GEN_XMIT_ERROR:
		DAYNA_QUERY_RETURN(ULONG, a->TxErr);
		break;
	case OID_GEN_XMIT_BYTES:
		DAYNA_QUERY_RETURN(ULONG, a->TxBytes);
		break;
	case OID_GEN_XMIT_DISCARDS:
	case OID_GEN_XMIT_PDU_ERRORS:
		DAYNA_QUERY_RETURN(ULONG, 0);
		break;
	case OID_GEN_MAXIMUM_SEND_PACKETS:
	case OID_GEN_TRANSMIT_QUEUE_LENGTH:
		DAYNA_QUERY_RETURN(ULONG, DAYNA_DEFAULT_TX_BURST);
		break;
	case OID_802_3_PERMANENT_ADDRESS:
	case OID_802_3_CURRENT_ADDRESS:
		if (len < 6) {
			status = NDIS_STATUS_BUFFER_TOO_SHORT;
		} else {
			RtlCopyMemory(buf,
				      (oid == OID_802_3_CURRENT_ADDRESS &&
				       a->AddressOverride)
					  ? a->CurrentAddress
					  : a->Info.MacAddress, 6);
			req->DATA.QUERY_INFORMATION.BytesWritten = 6;
			status = NDIS_STATUS_SUCCESS;
		}
		break;
	case OID_802_3_MULTICAST_LIST:
		if (len < a->MulticastCount * 6) {
			status = NDIS_STATUS_BUFFER_TOO_SHORT;
		} else {
			RtlCopyMemory(buf, a->Multicast,
				      a->MulticastCount * 6);
			req->DATA.QUERY_INFORMATION.BytesWritten =
				a->MulticastCount * 6;
			status = NDIS_STATUS_SUCCESS;
		}
		break;
	case OID_802_3_MAXIMUM_LIST_SIZE:
		DAYNA_QUERY_RETURN(ULONG, DAYNA_MAX_MCAST);
		break;
	case OID_802_3_MAC_OPTIONS:
		DAYNA_QUERY_RETURN(ULONG, 0);
		break;
	case OID_802_3_RCV_ERROR_ALIGNMENT:
		DaynaRefreshStats(a);
		DAYNA_QUERY_RETURN(ULONG, a->StatsAlignment);
		break;
	case OID_802_3_RCV_ERROR_CRC:
		DaynaRefreshStats(a);
		DAYNA_QUERY_RETURN(ULONG, a->StatsCrc);
		break;
	case OID_802_3_RCV_ERROR_OVERRUN:
	case OID_802_3_RCV_ERROR_RUNTS:
	case OID_802_3_RCV_ERROR_RUNTS_GREATER_THAN_MAXIMUM:
	case OID_802_3_RCV_ERROR_FRAMES_TOO_LONG:
	case OID_802_3_RCV_ERROR_NO_BUFFER:
		DAYNA_QUERY_RETURN(ULONG, a->RxNoBuffer);
		break;
	case OID_802_3_RCV_ERROR_BAD_FCS:
		DAYNA_QUERY_RETURN(ULONG, 0);
		break;
	case OID_802_3_XMIT_DEFERRED:
	case OID_802_3_XMIT_ONE_COLLISION:
	case OID_802_3_XMIT_MORE_COLLISIONS:
	case OID_802_3_XMIT_TIMES_CRS_LOST:
	case OID_802_3_XMIT_ABORTED_EXCESSIVE_COLLISIONS:
	case OID_802_3_XMIT_ABORTED_LATE_COLLISIONS:
	case OID_802_3_XMIT_HEARTBEAT_FAILURE:
	case OID_802_3_XMIT_WIND_ERRORS:
		DAYNA_QUERY_RETURN(ULONG, 0);
		break;
	case OID_PNP_CAPABILITIES: {
		NDIS_PNP_CAPABILITIES caps;

		RtlZeroMemory(&caps, sizeof(caps));
		caps.Header.Type = NDIS_OBJECT_TYPE_DEFAULT;
		caps.Header.Revision = NDIS_PNP_CAPABILITIES_REVISION_1;
		caps.Header.Size = NDIS_SIZEOF_PNP_CAPABILITIES_REVISION_1;
		caps.Flags = 0;
		if (len < sizeof(caps)) {
			status = NDIS_STATUS_BUFFER_TOO_SHORT;
		} else {
			RtlCopyMemory(buf, &caps, sizeof(caps));
			req->DATA.QUERY_INFORMATION.BytesWritten = sizeof(caps);
			status = NDIS_STATUS_SUCCESS;
		}
		break;
	}
	case OID_PNP_QUERY_POWER:
		req->DATA.QUERY_INFORMATION.BytesWritten = 0;
		status = NDIS_STATUS_SUCCESS;
		break;
	default:
		status = NDIS_STATUS_NOT_SUPPORTED;
		break;
	}

	if (status == NDIS_STATUS_BUFFER_TOO_SHORT)
		req->DATA.QUERY_INFORMATION.BytesWritten = 0;
	return status;
}

static NDIS_STATUS MpSetOid(PDAYNA_ADAPTER a, PNDIS_OID_REQUEST req)
{
	NDIS_OID oid = req->DATA.SET_INFORMATION.Oid;
	PVOID buf = req->DATA.SET_INFORMATION.InformationBuffer;
	ULONG len = req->DATA.SET_INFORMATION.InputBufferLength;
	ULONG i;

	switch (oid) {
	case OID_GEN_CURRENT_PACKET_FILTER:
		if (len < sizeof(ULONG))
			return NDIS_STATUS_INVALID_LENGTH;
		if (*(PULONG)buf & ~(NDIS_PACKET_TYPE_DIRECTED |
				NDIS_PACKET_TYPE_BROADCAST | NDIS_PACKET_TYPE_MULTICAST |
				NDIS_PACKET_TYPE_ALL_MULTICAST | NDIS_PACKET_TYPE_PROMISCUOUS |
				NDIS_PACKET_TYPE_ALL_LOCAL))
			return NDIS_STATUS_NOT_SUPPORTED;
		NdisAcquireSpinLock(&a->TxLock);
		a->PacketFilter = *(PULONG)buf;
		NdisReleaseSpinLock(&a->TxLock);
		return NDIS_STATUS_SUCCESS;
	case OID_802_3_CURRENT_ADDRESS:
		/* Host-side MAC override (linux ndo_set_mac_address /
		 * eth_mac_addr): keep the device MAC in Info.MacAddress for
		 * OID_802_3_PERMANENT_ADDRESS. */
		if (len < 6)
			return NDIS_STATUS_INVALID_LENGTH;
		NdisAcquireSpinLock(&a->TxLock);
		RtlCopyMemory(a->CurrentAddress, buf, 6);
		a->AddressOverride = TRUE;
		NdisReleaseSpinLock(&a->TxLock);
		return NDIS_STATUS_SUCCESS;
	case OID_802_3_MULTICAST_LIST: {
		ULONG n = len / 6;

		if (n > DAYNA_MAX_MCAST)
			return NDIS_STATUS_INVALID_LENGTH;
		NdisAcquireSpinLock(&a->TxLock);
		if (n > 0)
			RtlCopyMemory(a->Multicast, buf, n * 6);
		a->MulticastCount = n;
		NdisReleaseSpinLock(&a->TxLock);
		return NDIS_STATUS_SUCCESS;
	}
	case OID_802_3_ADD_MULTICAST_ADDRESS:
		if (len < 6)
			return NDIS_STATUS_INVALID_LENGTH;
		NdisAcquireSpinLock(&a->TxLock);
		if (a->MulticastCount < DAYNA_MAX_MCAST) {
			RtlCopyMemory(a->Multicast[a->MulticastCount], buf, 6);
			a->MulticastCount++;
		}
		NdisReleaseSpinLock(&a->TxLock);
		return NDIS_STATUS_SUCCESS;
	case OID_802_3_DELETE_MULTICAST_ADDRESS:
		if (len < 6)
			return NDIS_STATUS_INVALID_LENGTH;
		NdisAcquireSpinLock(&a->TxLock);
		for (i = 0; i < a->MulticastCount; i++) {
			if (RtlCompareMemory(a->Multicast[i], buf, 6) == 6) {
				if (i + 1 < a->MulticastCount)
					RtlCopyMemory(a->Multicast[i],
						      a->Multicast[i + 1],
						      (a->MulticastCount - i - 1) * 6);
				a->MulticastCount--;
				break;
			}
		}
		NdisReleaseSpinLock(&a->TxLock);
		return NDIS_STATUS_SUCCESS;
	case OID_PNP_SET_POWER: {
		NDIS_DEVICE_POWER_STATE state;

		if (len < sizeof(NDIS_DEVICE_POWER_STATE))
			return NDIS_STATUS_INVALID_LENGTH;
		state = *(PNDIS_DEVICE_POWER_STATE)buf;
		DaynaSetLink(a, (state == NdisDeviceStateD0));
		return NDIS_STATUS_SUCCESS;
	}
	default:
		return NDIS_STATUS_NOT_SUPPORTED;
	}
}

static NDIS_STATUS MpOidRequest(NDIS_HANDLE MiniportAdapterContext,
				PNDIS_OID_REQUEST Request)
{
	PDAYNA_ADAPTER a = (PDAYNA_ADAPTER)MiniportAdapterContext;
	NDIS_STATUS status;

	switch (Request->RequestType) {
	case NdisRequestQueryInformation:
	case NdisRequestQueryStatistics:
		status = MpQueryOid(a, Request);
		break;
	case NdisRequestSetInformation:
		status = MpSetOid(a, Request);
		break;
	default:
		status = NDIS_STATUS_NOT_SUPPORTED;
		break;
	}
	NdisMOidRequestComplete(a->NdisHandle, Request, status);
	return status;
}

/* ----------------------------------------------------------------------- *
 *  Link state / tunables / cleanup
 * ----------------------------------------------------------------------- */

static VOID DaynaSetLink(PDAYNA_ADAPTER a, BOOLEAN up)
{
	NDIS_STATUS_INDICATION ind;
	NDIS_LINK_STATE ls;

	if (a->LinkUp == up)
		return;
	a->LinkUp = up;
	if (up)
		KeSetEvent(&a->WakeEvent, 0, FALSE);

	RtlZeroMemory(&ls, sizeof(ls));
	ls.Header.Type = NDIS_OBJECT_TYPE_LINK_STATE;
	ls.Header.Revision = NDIS_LINK_STATE_REVISION_2;
	ls.Header.Size = NDIS_SIZEOF_LINK_STATE_REVISION_2;
	ls.MediaConnectState = up ? MediaConnectStateConnected
				  : MediaConnectStateDisconnected;
	ls.MediaDuplexState = MediaDuplexStateFull;
	ls.RcvLinkSpeed = 10000000;
	ls.XmitLinkSpeed = 10000000;

	RtlZeroMemory(&ind, sizeof(ind));
	ind.Header.Type = NDIS_OBJECT_TYPE_STATUS_INDICATION;
	ind.Header.Revision = NDIS_STATUS_INDICATION_REVISION_1;
	ind.Header.Size = NDIS_SIZEOF_STATUS_INDICATION_REVISION_1;
	ind.SourceHandle = a->NdisHandle;
	ind.StatusCode = NDIS_STATUS_LINK_STATE;
	ind.StatusBuffer = &ls;
	ind.StatusBufferSize = sizeof(ls);
	NdisMIndicateStatusEx(a->NdisHandle, &ind);
}

static VOID DaynaReadTunables(PDAYNA_ADAPTER a)
{
	UNICODE_STRING serviceKey;
	RTL_QUERY_REGISTRY_TABLE table[6];
	ULONG def;

	a->PollMs = DAYNA_DEFAULT_POLL_MS;
	a->Poll0Ms = DAYNA_DEFAULT_POLL0_MS;
	a->FastHold = DAYNA_DEFAULT_FAST_HOLD;
	a->TxBurst = DAYNA_DEFAULT_TX_BURST;
	a->Debug = 0;

	RtlInitUnicodeString(&serviceKey, L"daynaportnd");
	RtlZeroMemory(table, sizeof(table));

	table[0].Flags = RTL_QUERY_REGISTRY_SUBKEY;
	table[0].Name = L"Parameters";
	table[1].Flags = RTL_QUERY_REGISTRY_DIRECT;
	table[1].Name = L"PollMs";
	table[1].EntryContext = &a->PollMs;
	table[2].Flags = RTL_QUERY_REGISTRY_DIRECT;
	table[2].Name = L"Poll0Ms";
	table[2].EntryContext = &a->Poll0Ms;
	table[3].Flags = RTL_QUERY_REGISTRY_DIRECT;
	table[3].Name = L"FastHold";
	table[3].EntryContext = &a->FastHold;
	table[4].Flags = RTL_QUERY_REGISTRY_DIRECT;
	table[4].Name = L"TxBurst";
	table[4].EntryContext = &a->TxBurst;
	table[5].Flags = RTL_QUERY_REGISTRY_DIRECT;
	table[5].Name = L"Debug";
	table[5].EntryContext = &a->Debug;

	RtlQueryRegistryValues(RTL_REGISTRY_SERVICES | RTL_REGISTRY_OPTIONAL,
			       serviceKey.Buffer, table, NULL, NULL);

	/* Clamp TxBurst to [1, 16] like linux scsilink_set_tx_burst; a 0 or a
	 * huge value would stall the worker's fairness loop. */
	if (a->TxBurst < 1)
		a->TxBurst = 1;
	else if (a->TxBurst > DAYNA_DEFAULT_TX_BURST)
		a->TxBurst = DAYNA_DEFAULT_TX_BURST;
}

static VOID DaynaCleanup(PDAYNA_ADAPTER a, BOOLEAN freeAdapter)
{
	if (a->NblPool != NULL) {
		NdisFreeNetBufferListPool(a->NblPool);
		a->NblPool = NULL;
	}
	if (a->CompFile != NULL) {
		ObDereferenceObject(a->CompFile);
		a->CompFile = NULL;
		a->CompDev = NULL;
	}
	if (a->IoctlBuf != NULL) {
		NdisFreeMemory(a->IoctlBuf, DAYNAFN_RBUF_LEN, 0);
		a->IoctlBuf = NULL;
	}
	if (a->TxBuf != NULL) {
		NdisFreeMemory(a->TxBuf, sizeof(DAYNAFN_WRITE), 0);
		a->TxBuf = NULL;
	}
	if (a->StatsBuf != NULL) {
		NdisFreeMemory(a->StatsBuf, sizeof(DAYNAFN_STATS), 0);
		a->StatsBuf = NULL;
	}
	NdisFreeSpinLock(&a->TxLock);
	if (freeAdapter)
		NdisFreeMemory(a, sizeof(DAYNA_ADAPTER), 0);
}

/* ----------------------------------------------------------------------- *
 *  Driver entry
 * ----------------------------------------------------------------------- */

static VOID MpUnload(PDRIVER_OBJECT DriverObject)
{
	if (DaynaDriverHandle != NULL) {
		NdisMDeregisterMiniportDriver(DaynaDriverHandle);
		DaynaDriverHandle = NULL;
	}
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject,
		     PUNICODE_STRING RegistryPath)
{
	NDIS_MINIPORT_DRIVER_CHARACTERISTICS ch;
	NDIS_STATUS status;

	RtlZeroMemory(&ch, sizeof(ch));
	ch.Header.Type = NDIS_OBJECT_TYPE_MINIPORT_DRIVER;
	ch.Header.Revision = NDIS_MINIPORT_DRIVER_CHARACTERISTICS_REVISION_3;
	ch.Header.Size = NDIS_SIZEOF_MINIPORT_DRIVER_CHARACTERISTICS_REVISION_3;
	ch.MajorNdisVersion = 6;
	ch.MinorNdisVersion = 40;
	RtlInitUnicodeString(&ch.DriverName, L"daynaportnd");
	ch.InitializeHandler = MpInitialize;
	ch.HaltHandler = MpHalt;
	ch.ResetHandler = MpReset;
	ch.CheckForHangHandler = MpCheckForHang;
	ch.OidRequestHandler = MpOidRequest;
	ch.SendNetBufferListsHandler = MpSendNetBufferLists;
	ch.ReturnNetBufferListsHandler = MpReturnNetBufferLists;
	ch.UnloadHandler = MpUnload;
	ch.ShutdownHandler = MpShutdown;

	status = NdisMRegisterMiniportDriver(DriverObject, RegistryPath,
					     &DaynaDriverHandle, &ch);
	return status;
}
