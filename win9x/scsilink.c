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
 * scsilink.c - DaynaPORT SCSI/Link NDIS 4.0 miniport (Windows 95/98/ME)
 *
 * Legacy-era single-module build, mirroring the linux-2.0 driver.  Windows 9x
 * has no NT SCSI pass-through IOCTL and no SCSI port device objects, so the
 * SCSI side is delegated to a companion dynamic VxD, daynasc.vxd, which owns
 * the SCSI bus through the 9x SCSI/IOS stack.  This .sys is an NDIS 4.0
 * miniport that forwards every command to the VxD over a device-I/O channel
 * and runs the same single-slot poll loop as the other legacy builds.
 *
 * The protocol core (..\win10-11\shared\daynaport.h) is reused verbatim; this
 * file supplies only the 9x glue: NDIS 4.0 characteristics, the VxD shim and
 * the serialized poll worker.  The adapter has one SCSI command slot, so all
 * TX/RX/control I/O runs in one worker thread; NDIS is never blocked in its
 * own send path.
 *
 * Tunables (HKLM\SYSTEM\CurrentControlSet\Services\scsilink\Parameters, DWORD):
 *   PollMs, Poll0Ms, FastHold, TxBurst, RxReqLen, UsbBridge, RawBridge, Debug
 */

#include <ntddk.h>
#include <ndis.h>
#include <string.h>
#include "daynasc.h"
#include "..\win10-11\shared\daynaport.h"

/* Windows 9x .sys drivers link against ntkern (the 9x NT-kernel thunk VxD)
 * and may call a handful of kernel32 entry points (CreateFileW /
 * DeviceIoControl / CreateThread / WaitForSingleObject / CloseHandle) from
 * ring 0.  The 9x DDK ntddk.h already provides the scalar types; only the
 * calling-convention macro needs defining. */

#ifndef WINAPI
#define WINAPI __stdcall
#endif
#ifndef INVALID_HANDLE_VALUE
#define INVALID_HANDLE_VALUE ((HANDLE)-1)
#endif
#ifndef GENERIC_READ
#define GENERIC_READ 0x80000000L
#define GENERIC_WRITE 0x40000000L
#define OPEN_EXISTING 3
#define INFINITE 0xFFFFFFFF
#endif

HANDLE WINAPI CreateFileW(const unsigned short *name, DWORD desired,
                          DWORD share, void *sa, DWORD disp,
                          DWORD flags, HANDLE tmpl);
int    WINAPI DeviceIoControl(HANDLE h, DWORD code, void *in, DWORD inLen,
                              void *out, DWORD outLen, DWORD *ret, void *ovl);
HANDLE WINAPI CreateThread(void *sa, DWORD stack, void *(*proc)(void *),
                           void *arg, DWORD flags, DWORD *tid);
DWORD  WINAPI WaitForSingleObject(HANDLE h, DWORD ms);
int    WINAPI CloseHandle(HANDLE h);

/* ---- tunables (defaults mirror linux-2.4) ---- */
#define SCSILINK_DEFAULT_POLL_MS    80
#define SCSILINK_DEFAULT_POLL0_MS   20
#define SCSILINK_DEFAULT_FAST_HOLD  16
#define SCSILINK_DEFAULT_TX_BURST   16
#define SCSILINK_DEFAULT_RX_REQ     4096
#define SCSILINK_RX_REQ_MIN         2048   /* clamp floor (linux rx_req_len) */
#define SCSILINK_RX_REQ_MAX         16384  /* clamp ceiling (linux RX_BUF_LEN) */
#define SCSILINK_MAX_TX_BURST       16     /* clamp ceiling (linux TXQ_MAX) */
#define SCSILINK_DEFAULT_USB_BRIDGE 0
#define SCSILINK_DEFAULT_RAW_BRIDGE 0
#define SCSILINK_DEFAULT_DEBUG      0

/* ---- raw-bridge (BlueSCSI DaynaPORT over native SCSI) transfer caps ---- */
#define SCSILINK_RAW_REQ    512    /* READ(6) request cap for the raw bridge */
#define SCSILINK_RAW_CHUNK  512    /* WRITE(6) payload cap for the raw bridge */

/* ---- limits ---- */
#define SCSILINK_MAX_PORTS      16
#define SCSILINK_MAX_TARGETS    16
#define SCSILINK_MAX_LUNS       8
#define SCSILINK_RX_BUFFERS     32
#define SCSILINK_RX_BUF_LEN     (SCSILINK_MAXFRAME + 32)
#define SCSILINK_TX_SLOTS       32
#define SCSILINK_MAX_MCAST      32
#define SCSILINK_SENSE_LEN      18
#define SCSILINK_SCAN_RETRY_MS  5000
#define SCSILINK_ERR_THRESHOLD  10
#define SCSILINK_MEM_TAG        'KSDN'   /* 'NDSK' */

#define DAYNA_LOG(a, fmt, ...) \
    do { if ((a)->Debug) DbgPrint("[scsilink] " fmt "\n", __VA_ARGS__); } while (0)

typedef struct _TXSLOT {
    UCHAR  Data[SCSILINK_MAXFRAME];
    USHORT Len;
    PNDIS_PACKET Packet;
} TXSLOT;

typedef struct _SCSILINK_ADAPTER {
    NDIS_HANDLE NdisHandle;

    /* polling / control */
    KEVENT      TxEvent;        /* woken by a queued TX slot */
    NDIS_SPIN_LOCK TxLock;      /* serializes TX ring + RX free list */
    LARGE_INTEGER LastPollTick;

    /* NDIS pools */
    NDIS_HANDLE RecvPacketPool;
    NDIS_HANDLE RecvBufferPool;

    /* SCSI transport (delegated to daynasc.vxd on 9x) */
    HANDLE      VxdHandle;
    UCHAR       TargetId, Lun;

    /* RX */
    PUCHAR      Rbuf;           /* pre-zeroed READ(6) buffer, RxReqLen bytes */
    PUCHAR      Reasm;          /* chunk reassembly (USB bridge only) */
    int         ReasmLen;
    PUCHAR      RxData;         /* 32 fixed receive buffers */
    ULONG       RxFreeCount;
    ULONG       RxFreeStack[SCSILINK_RX_BUFFERS];

    /* TX ring */
    TXSLOT     *TxSlots;
    ULONG       TxRing[SCSILINK_TX_SLOTS];
    ULONG       TxFreeCount;
    ULONG       TxFreeStack[SCSILINK_TX_SLOTS];
    ULONG       TxRingHead, TxRingTail;

    /* tunables */
    ULONG       PollMs, Poll0Ms, FastHold, TxBurst, RxReqLen;
    ULONG       UsbBridge;      /* DWORD from the registry; used as boolean */
    ULONG       RawBridge;      /* BlueSCSI raw bridge: chunk at 512, native SCSI */
    ULONG       Debug;
    LONG        FastLeft;

    /* state */
    BOOLEAN     Enabled;
    BOOLEAN     Halted;
    ULONG       ScsiErr;
    PKTHREAD    WorkerThread;
    HANDLE      WorkerHandle;

    /* MAC + link */
    UCHAR       MAC[6];         /* permanent (device) MAC */
    UCHAR       CurAddr[6];     /* current MAC (set-MAC override) */
    ULONG       PacketFilter;
    NDIS_MEDIA_STATE MediaState;

    /* statistics (NDIS 5 style, ULONG counters) */
    ULONG       RcvOk, RcvErr, RcvNoBuf, RcvCrc, RcvBad, RcvUnicast,
                RcvMulticast, RcvBroadcast;
    ULONG       XmitOk, XmitErr, XmitBytes, RcvBytes;
    UCHAR       McastList[SCSILINK_MAX_MCAST][6];
    ULONG       McastCount;
} SCSILINK_ADAPTER;

static VOID SCSLinkHalt(NDIS_HANDLE MiniportAdapterContext);
static VOID SCSLinkReadTunables(SCSILINK_ADAPTER *a);
static VOID SCSLinkSendPackets(NDIS_HANDLE MiniportAdapterContext,
                               PPNDIS_PACKET PacketArray, UINT NumberOfPackets);

/* ------------------------------------------------------------------ *
 *  SCSI transport: synchronous commands forwarded to daynasc.vxd over
 *  its device-I/O channel.  Worker thread only.
 * ------------------------------------------------------------------ */

static VOID SCSLinkReleaseScsi(SCSILINK_ADAPTER *a)
{
    if (a->VxdHandle) {
        CloseHandle(a->VxdHandle);
        a->VxdHandle = NULL;
    }
    a->TargetId = 0xFF;
    a->Lun = 0xFF;
}

/* One round trip to the VxD.  in/out buffer is the command block itself;
 * Data points at the miniport's nonpaged pool, which is valid ring-0 VA on
 * the other side. */
static NTSTATUS SCSLinkVxdIo(SCSILINK_ADAPTER *a, DAYNASC_SCSI_CMD *cmd)
{
    DWORD ret = 0;

    if (!a->VxdHandle)
        return STATUS_NO_SUCH_DEVICE;
    if (!DeviceIoControl(a->VxdHandle, 0, cmd, sizeof(*cmd),
                         NULL, 0, &ret, NULL))
        return STATUS_IO_DEVICE_ERROR;
    return (NTSTATUS)cmd->Status;
}

/* Issue one 6-byte-CDB SCSI command synchronously on the discovered target. */
static NTSTATUS SCSLinkScsiCmd(SCSILINK_ADAPTER *a, const UCHAR *cdb,
                               ULONG dir, PVOID data, ULONG len)
{
    DAYNASC_SCSI_CMD cmd;

    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.IoCode = DAYNASC_IOCTL_SCSI;
    cmd.Dir = dir;
    cmd.Length = len;
    cmd.Data = (PUCHAR)data;
    cmd.TargetId = a->TargetId;
    cmd.Lun = a->Lun;
    RtlCopyMemory(cmd.Cdb, cdb, 6);

    if (SCSLinkVxdIo(a, &cmd) != STATUS_SUCCESS)
        return STATUS_IO_DEVICE_ERROR;
    if (cmd.ScsiStatus != 0)               /* CHECK CONDITION etc. */
        return STATUS_IO_DEVICE_ERROR;
    return STATUS_SUCCESS;
}

/* Ask the VxD to scan the bus for the DaynaPORT (type 0x03 + INQUIRY
 * vendor/product match); it returns the target/LUN it found. */
static BOOLEAN SCSLinkScsiDiscover(SCSILINK_ADAPTER *a)
{
    DAYNASC_SCSI_CMD cmd;

    if (!a->VxdHandle) {
        /* Open the VxD device lazily.  On 9x this is a kernel32 call made
         * from ring 0, routed by the W32 thunk to the dynamic VxD. */
        a->VxdHandle = CreateFileW(DAYNASC_DEVNAME,
                                   GENERIC_READ | GENERIC_WRITE, 0,
                                   NULL, OPEN_EXISTING, 0, NULL);
        if (a->VxdHandle == INVALID_HANDLE_VALUE ||
            a->VxdHandle == NULL) {
            a->VxdHandle = NULL;
            return FALSE;
        }
    }

    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.IoCode = DAYNASC_IOCTL_FIND;
    if (SCSLinkVxdIo(a, &cmd) != STATUS_SUCCESS ||
        cmd.Status != STATUS_SUCCESS)
        return FALSE;
    a->TargetId = (UCHAR)cmd.TargetId;
    a->Lun = (UCHAR)cmd.Lun;
    DAYNA_LOG(a, "found DaynaPORT at id %lu lun %lu",
              a->TargetId, a->Lun);
    return TRUE;
}

/* ENABLE once, settle ~0.5 s, read MAC via RETRIEVE STATS. */
static BOOLEAN SCSLinkStartDevice(SCSILINK_ADAPTER *a)
{
    UCHAR cdb[6];
    UCHAR stats[SCSILINK_STATS_LEN];

    if (!SCSLinkScsiDiscover(a))
        return FALSE;

    daynaport_cdb6(cdb, SCSILINK_CMD_ENABLE, 0, SCSILINK_ENABLE_FLAG);
    if (!NT_SUCCESS(SCSLinkScsiCmd(a, cdb, DAYNASC_DATA_NONE, NULL, 0))) {
        SCSLinkReleaseScsi(a);
        return FALSE;
    }
    NdisMSleep(500);                        /* device settle time */

    RtlZeroMemory(stats, sizeof(stats));
    daynaport_cdb6(cdb, SCSILINK_CMD_STATS, SCSILINK_STATS_LEN, 0);
    if (!NT_SUCCESS(SCSLinkScsiCmd(a, cdb, DAYNASC_DATA_IN,
                                   stats, sizeof(stats)))) {
        SCSLinkReleaseScsi(a);
        return FALSE;
    }
    RtlCopyMemory(a->MAC, stats, 6);
    RtlCopyMemory(a->CurAddr, a->MAC, 6);
    return TRUE;
}

static VOID SCSLinkScsiError(SCSILINK_ADAPTER *a)
{
    a->Enabled = FALSE;
    SCSLinkReleaseScsi(a);
    if (a->MediaState != NdisMediaStateDisconnected) {
        a->MediaState = NdisMediaStateDisconnected;
        NdisMIndicateStatus(a->NdisHandle, NDIS_STATUS_MEDIA_DISCONNECT,
                            NULL, 0);
        NdisMIndicateStatusComplete(a->NdisHandle);
    }
}

/* ------------------------------------------------------------------ *
 *  Transfer-size policy.  Two chunked modes share the same 0x20-flagged
 *  WRITE(6)/READ(6) machinery:
 *    UsbBridge  -- USB MSC bridge caps every SCSI phase at 512 bytes;
 *                  READ requests stay at RxReqLen (the bridge caps the
 *                  reply), WRITE chunks are SCSILINK_TX_CHUNK (506).
 *    RawBridge  -- BlueSCSI DaynaPORT raw bridge over native SCSI also
 *                  serves exactly 512 bytes per READ/WRITE; READ requests
 *                  and WRITE chunks are capped at 512.
 *  Chunked mode is on when either flag is set.
 * ------------------------------------------------------------------ */

static BOOLEAN SCSLinkChunked(SCSILINK_ADAPTER *a)
{
    return a->UsbBridge || a->RawBridge;
}

static ULONG SCSLinkRxReq(SCSILINK_ADAPTER *a)
{
    return a->RawBridge ? SCSILINK_RAW_REQ : a->RxReqLen;
}

static ULONG SCSLinkChunkSize(SCSILINK_ADAPTER *a)
{
    return a->RawBridge ? SCSILINK_RAW_CHUNK : SCSILINK_TX_CHUNK;
}

/* ------------------------------------------------------------------ *
 *  RX: NDIS_PACKET + fixed nonpaged receive buffers.
 * ------------------------------------------------------------------ */

static ULONG SCSLinkRxPopFree(SCSILINK_ADAPTER *a)
{
    if (a->RxFreeCount == 0)
        return (ULONG)-1;
    return a->RxFreeStack[--a->RxFreeCount];
}

static VOID SCSLinkRxPushFree(SCSILINK_ADAPTER *a, ULONG idx)
{
    if (a->RxFreeCount < SCSILINK_RX_BUFFERS)
        a->RxFreeStack[a->RxFreeCount++] = idx;
}

static BOOLEAN SCSLinkAcceptFrame(SCSILINK_ADAPTER *a,
                                  const unsigned char *frame, int len)
{
    UCHAR address[6];
    UCHAR multicast[SCSILINK_MAX_MCAST][6];
    ULONG filter;
    ULONG multicastCount;
    ULONG i;

    if (len < 6)
        return FALSE;
    NdisAcquireSpinLock(&a->TxLock);
    filter = a->PacketFilter;
    RtlCopyMemory(address, a->CurAddr, 6);
    multicastCount = a->McastCount;
    if (multicastCount > SCSILINK_MAX_MCAST)
        multicastCount = SCSILINK_MAX_MCAST;
    if (multicastCount != 0)
        RtlCopyMemory(multicast, a->McastList, multicastCount * 6);
    NdisReleaseSpinLock(&a->TxLock);
    if (filter == 0)
        return FALSE;
    if (filter & NDIS_PACKET_TYPE_PROMISCUOUS)
        return TRUE;
    if (filter & NDIS_PACKET_TYPE_ALL_LOCAL)
        return TRUE;
    if (RtlEqualMemory(frame, address, 6))
        return (filter & NDIS_PACKET_TYPE_DIRECTED) != 0;
    if (frame[0] == 0xFF && frame[1] == 0xFF && frame[2] == 0xFF &&
        frame[3] == 0xFF && frame[4] == 0xFF && frame[5] == 0xFF)
        return (filter & NDIS_PACKET_TYPE_BROADCAST) != 0;
    if ((frame[0] & 1) == 0)
        return FALSE;
    if (filter & NDIS_PACKET_TYPE_ALL_MULTICAST)
        return TRUE;
    if ((filter & NDIS_PACKET_TYPE_MULTICAST) == 0)
        return FALSE;
    for (i = 0; i < multicastCount; i++) {
        if (RtlEqualMemory(multicast[i], frame, 6))
            return TRUE;
    }
    return FALSE;
}

static VOID SCSLinkDeliver(void *ctx, const unsigned char *frame, int len)
{
    SCSILINK_ADAPTER *a = (SCSILINK_ADAPTER *)ctx;
    PNDIS_PACKET pkt = NULL;
    PNDIS_BUFFER buf = NULL;
    ULONG idx;
    PUCHAR dst;

    if (!SCSLinkAcceptFrame(a, frame, len))
        return;
    if (frame[0] & 0x01) {
        if (frame[0] == 0xFF)
            a->RcvBroadcast++;
        else
            a->RcvMulticast++;
    } else {
        a->RcvUnicast++;
    }
    a->RcvOk++;
    a->RcvBytes += (ULONG)len;

    NdisAcquireSpinLock(&a->TxLock);
    idx = SCSLinkRxPopFree(a);
    NdisReleaseSpinLock(&a->TxLock);
    if (idx == (ULONG)-1) {
        a->RcvNoBuf++;
        return;
    }

    dst = a->RxData + idx * SCSILINK_RX_BUF_LEN;
    NdisMoveMemory(dst, frame, (UINT)len);
    if ((UINT)len < SCSILINK_RX_BUF_LEN)
        RtlZeroMemory(dst + len, SCSILINK_RX_BUF_LEN - (UINT)len);

    NdisAllocatePacket(&pkt, a->RecvPacketPool);
    if (!pkt)
        goto drop;
    NdisAllocateBuffer(&buf, a->RecvBufferPool, dst, (UINT)len);
    if (!buf) {
        NdisFreePacket(pkt);
        pkt = NULL;
        goto drop;
    }
    NdisChainBufferAtBack(pkt, buf);
    *(PULONG)pkt->ProtocolReserved = idx;
    NdisSetPacketStatus(pkt, NDIS_STATUS_SUCCESS);
    NdisMIndicateReceivePacket(a->NdisHandle, &pkt, 1);
    return;

drop:
    NdisAcquireSpinLock(&a->TxLock);
    SCSLinkRxPushFree(a, idx);
    NdisReleaseSpinLock(&a->TxLock);
    a->RcvNoBuf++;
}

static VOID SCSLinkReturnPacket(NDIS_HANDLE MiniportAdapterContext,
                                PNDIS_PACKET pkt)
{
    SCSILINK_ADAPTER *a = (SCSILINK_ADAPTER *)MiniportAdapterContext;
    PNDIS_BUFFER buf = NULL;
    ULONG idx;

    idx = *(PULONG)pkt->ProtocolReserved;
    NdisUnchainBufferAtFront(pkt, &buf);
    if (buf)
        NdisFreeBuffer(buf);
    NdisFreePacket(pkt);
    if (idx < SCSILINK_RX_BUFFERS) {
        NdisAcquireSpinLock(&a->TxLock);
        SCSLinkRxPushFree(a, idx);
        NdisReleaseSpinLock(&a->TxLock);
    }
}

/* ------------------------------------------------------------------ *
 *  RX polling (worker thread).
 * ------------------------------------------------------------------ */

static int SCSLinkRxNative(SCSILINK_ADAPTER *a, int *errors, int *unicast)
{
    UCHAR cdb[6];
    NTSTATUS st;
    int e = 0, u = 0;

    RtlZeroMemory(a->Rbuf, a->RxReqLen);
    daynaport_cdb6(cdb, SCSILINK_CMD_RECV, (int)a->RxReqLen,
                   SCSILINK_RECV_FLAG);
    st = SCSLinkScsiCmd(a, cdb, DAYNASC_DATA_IN, a->Rbuf, a->RxReqLen);
    if (!NT_SUCCESS(st)) {
        if (++a->ScsiErr >= SCSILINK_ERR_THRESHOLD)
            SCSLinkScsiError(a);
        return 0;
    }
    a->ScsiErr = 0;
    daynaport_rx_parse(a->Rbuf, (int)a->RxReqLen, SCSLinkDeliver, a, &e, &u);
    if (errors) *errors += e;
    if (unicast) *unicast += u;
    if (e) a->RcvErr += (ULONG)e;
    return (u > 0) ? 1 : 0;
}

static int SCSLinkRxChunked(SCSILINK_ADAPTER *a, int *errors, int *unicast)
{
    UCHAR cdb[6];
    NTSTATUS st;
    ULONG req = SCSLinkRxReq(a);
    int rounds = 0;
    int got = 0;

    for (;;) {
        int e = 0, u = 0;
        enum daynaport_chunk_rc rc;

        RtlZeroMemory(a->Rbuf, req);
        daynaport_cdb6(cdb, SCSILINK_CMD_RECV, (int)req, SCSILINK_RECV_FLAG);
        st = SCSLinkScsiCmd(a, cdb, DAYNASC_DATA_IN, a->Rbuf, req);
        if (!NT_SUCCESS(st)) {
            if (++a->ScsiErr >= SCSILINK_ERR_THRESHOLD)
                SCSLinkScsiError(a);
            return got;
        }
        a->ScsiErr = 0;

        rc = daynaport_rx_chunk(a->Rbuf, (int)req, a->Reasm,
                                SCSILINK_RX_MAXREC, &a->ReasmLen,
                                SCSLinkDeliver, a, &e, &u);
        if (errors) *errors += e;
        if (unicast) *unicast += u;
        if (e) a->RcvErr += (ULONG)e;
        if (rc == DAYNAPORT_CHUNK_EMPTY || rc == DAYNAPORT_CHUNK_ERROR)
            return got;
        got += (rc == DAYNAPORT_CHUNK_DONE) ? 1 : 0;
        if (++rounds >= 64)                 /* cap drain per poll cycle */
            return got;
    }
}

/* ------------------------------------------------------------------ *
 *  TX: copy into fixed slots in SendPackets, write them from the worker.
 * ------------------------------------------------------------------ */

static PSCSILINK_TXSLOT SCSLinkTxGetFree(SCSILINK_ADAPTER *a)
{
    if (a->TxFreeCount == 0)
        return NULL;
    return &a->TxSlots[a->TxFreeStack[--a->TxFreeCount]];
}

static VOID SCSLinkTxRelease(SCSILINK_ADAPTER *a, PSCSILINK_TXSLOT slot)
{
    if (a->TxFreeCount < SCSILINK_TX_SLOTS)
        a->TxFreeStack[a->TxFreeCount++] = (ULONG)(slot - a->TxSlots);
}

static VOID SCSLinkTxEnqueue(SCSILINK_ADAPTER *a, PSCSILINK_TXSLOT slot)
{
    a->TxRing[a->TxRingHead] = (ULONG)(slot - a->TxSlots);
    a->TxRingHead = (a->TxRingHead + 1) % SCSILINK_TX_SLOTS;
}

static PSCSILINK_TXSLOT SCSLinkTxDequeue(SCSILINK_ADAPTER *a)
{
    ULONG idx;
    if (a->TxRingHead == a->TxRingTail)
        return NULL;
    idx = a->TxRing[a->TxRingTail];
    a->TxRingTail = (a->TxRingTail + 1) % SCSILINK_TX_SLOTS;
    return &a->TxSlots[idx];
}

static BOOLEAN SCSLinkCopyPacket(SCSILINK_ADAPTER *a, PNDIS_PACKET pkt,
                                 PUCHAR dst, PULONG outLen)
{
    PNDIS_BUFFER buf = NULL;
    ULONG total = 0;

    NdisQueryPacket(pkt, NULL, NULL, &buf, &total);
    if (total == 0 || total > SCSILINK_MAXFRAME)
        return FALSE;
    *outLen = 0;
    while (buf) {
        PVOID va = NULL;
        UINT len = 0;
        NdisQueryBuffer(buf, &va, &len);
        if (len) {
            if (!va)
                return FALSE;
            if (*outLen + len > SCSILINK_MAXFRAME)
                len = SCSILINK_MAXFRAME - *outLen;
            NdisMoveMemory(dst + *outLen, va, len);
            *outLen += len;
        }
        NdisGetNextBuffer(buf, &buf);
    }
    return *outLen > 0;
}

static BOOLEAN SCSLinkTxOne(SCSILINK_ADAPTER *a, PSCSILINK_TXSLOT slot)
{
    UCHAR cdb[6];
    int len = slot->Len;

    if (len < SCSILINK_MINFRAME) {          /* pad runt to the 60-byte floor */
        RtlZeroMemory(slot->Data + len, SCSILINK_MINFRAME - len);
        len = SCSILINK_MINFRAME;
    }

    if (!SCSLinkChunked(a)) {
        daynaport_cdb6(cdb, SCSILINK_CMD_SEND, len, SCSILINK_SEND_FLAG);
        return NT_SUCCESS(SCSLinkScsiCmd(a, cdb, DAYNASC_DATA_OUT,
                                         slot->Data, (ULONG)len));
    }

    /* USB / raw bridge: split into <=512-byte WRITE(6) chunks. */
    {
        ULONG chunkCap = SCSLinkChunkSize(a);
        int off = 0;
        while (off < len) {
            int chunk = len - off;
            UCHAR flag;
            if ((ULONG)chunk > chunkCap)
                chunk = (int)chunkCap;
            flag = (off + chunk < len) ? SCSILINK_TX_CHUNK_FLAG
                                       : SCSILINK_SEND_FLAG;
            daynaport_cdb6(cdb, SCSILINK_CMD_SEND, chunk, flag);
            if (!NT_SUCCESS(SCSLinkScsiCmd(a, cdb, DAYNASC_DATA_OUT,
                                           slot->Data + off, (ULONG)chunk))) {
                daynaport_cdb6(cdb, SCSILINK_CMD_SEND, 0, SCSILINK_SEND_FLAG);
                SCSLinkScsiCmd(a, cdb, DAYNASC_DATA_OUT, NULL, 0);
                return FALSE;
            }
            off += chunk;
        }
    }
    return TRUE;
}

/* NDIS send path: copy into a TX slot and complete immediately.  The worker
 * writes the slot out over SCSI, so we never block here. */
static VOID SCSLinkSendPackets(NDIS_HANDLE MiniportAdapterContext,
                               PPNDIS_PACKET PacketArray, UINT NumberOfPackets)
{
    SCSILINK_ADAPTER *a = (SCSILINK_ADAPTER *)MiniportAdapterContext;
    UINT i;

    for (i = 0; i < NumberOfPackets; i++) {
        PNDIS_PACKET pkt = PacketArray[i];
        PSCSILINK_TXSLOT slot;
        ULONG len = 0;
        BOOLEAN ok;

        NdisAcquireSpinLock(&a->TxLock);
        slot = SCSLinkTxGetFree(a);
        NdisReleaseSpinLock(&a->TxLock);
        if (!slot) {
            NdisMSendComplete(a->NdisHandle, pkt, NDIS_STATUS_FAILURE);
            continue;
        }

        ok = SCSLinkCopyPacket(a, pkt, slot->Data, &len);
        if (!ok || len == 0 || len > SCSILINK_MAXFRAME) {
            NdisAcquireSpinLock(&a->TxLock);
            SCSLinkTxRelease(a, slot);
            NdisReleaseSpinLock(&a->TxLock);
            NdisMSendComplete(a->NdisHandle, pkt, NDIS_STATUS_FAILURE);
            continue;
        }
        slot->Len = (USHORT)len;
        slot->Packet = pkt;

        NdisAcquireSpinLock(&a->TxLock);
        SCSLinkTxEnqueue(a, slot);
        NdisReleaseSpinLock(&a->TxLock);

        KeSetEvent(&a->TxEvent, 0, FALSE);
    }
}

/* ------------------------------------------------------------------ *
 *  Worker thread: the only place SCSI I/O happens.
 * ------------------------------------------------------------------ */

static DWORD WINAPI SCSLinkWorker(void *arg)
{
    SCSILINK_ADAPTER *a = (SCSILINK_ADAPTER *)arg;

    DAYNA_LOG(a, "%s", "worker started");

    while (!a->Halted) {
        if (!a->Enabled) {
            if (SCSLinkStartDevice(a)) {
                a->Enabled = TRUE;
                a->ScsiErr = 0;
                a->MediaState = NdisMediaStateConnected;
                a->LastPollTick = KeQueryTickCount();
                NdisMIndicateStatus(a->NdisHandle, NDIS_STATUS_MEDIA_CONNECT,
                                    NULL, 0);
                NdisMIndicateStatusComplete(a->NdisHandle);
                DAYNA_LOG(a, "DaynaPORT SCSI/Link up, MAC %02x:%02x:%02x:"
                          "%02x:%02x:%02x%s",
                          a->MAC[0], a->MAC[1], a->MAC[2],
                          a->MAC[3], a->MAC[4], a->MAC[5],
                          a->UsbBridge ? " (USB bridge)"
                                       : a->RawBridge ? " (raw bridge)"
                                                      : "");
            } else {
                NdisMSleep(SCSILINK_SCAN_RETRY_MS);
                continue;
            }
        }

        /* TX first: TxBurst frames, then one RX poll (single command slot). */
        {
            int sent = 0;
            while (sent < (int)a->TxBurst) {
                PSCSILINK_TXSLOT slot;
                PNDIS_PACKET pkt;
                BOOLEAN ok;
                NdisAcquireSpinLock(&a->TxLock);
                slot = SCSLinkTxDequeue(a);
                NdisReleaseSpinLock(&a->TxLock);
                if (!slot)
                    break;
                ok = SCSLinkTxOne(a, slot);
                pkt = slot->Packet;
                slot->Packet = NULL;
                if (ok) {
                    a->XmitOk++;
                    a->XmitBytes += slot->Len;
                } else {
                    a->XmitErr++;
                }
                if (pkt)
                    NdisMSendComplete(a->NdisHandle, pkt,
                                      ok ? NDIS_STATUS_SUCCESS
                                         : NDIS_STATUS_FAILURE);
                NdisAcquireSpinLock(&a->TxLock);
                SCSLinkTxRelease(a, slot);
                NdisReleaseSpinLock(&a->TxLock);
                sent++;
            }
        }

        {
            int errors = 0, unicast = 0;
            int fast;

            if (SCSLinkChunked(a))
                SCSLinkRxChunked(a, &errors, &unicast);
            else
                SCSLinkRxNative(a, &errors, &unicast);

            fast = daynaport_poll_fast(unicast, &a->FastLeft,
                                       (int)a->FastHold);
            a->LastPollTick = KeQueryTickCount();

            if (a->Enabled && !a->Halted) {
                LARGE_INTEGER due;
                ULONG ms = fast ? a->Poll0Ms : a->PollMs;
                due.QuadPart = -(LONGLONG)(ms * 10000LL);   /* 100 ns units */
                KeWaitForSingleObject(&a->TxEvent, Executive, KernelMode,
                                      FALSE, &due);
                KeClearEvent(&a->TxEvent);
            }
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ *
 *  NDIS miniport callbacks.
 * ------------------------------------------------------------------ */

static NDIS_STATUS SCSLinkInit(PNDIS_STATUS OpenErrorStatus,
                               PUINT SelectedMediumIndex,
                               PNDIS_MEDIUM MediumArray,
                               UINT MediumArraySize,
                               NDIS_HANDLE MiniportAdapterHandle,
                               NDIS_HANDLE WrapperConfigurationContext)
{
    SCSILINK_ADAPTER *a;
    NDIS_STATUS status = NDIS_STATUS_FAILURE;
    NDIS_STATUS poolStatus;
    ULONG i;

    (void)WrapperConfigurationContext;
    if (OpenErrorStatus)
        *OpenErrorStatus = NDIS_STATUS_SUCCESS;
    if (!SelectedMediumIndex || !MediumArray || MediumArraySize == 0)
        return NDIS_STATUS_FAILURE;
    for (i = 0; i < MediumArraySize; i++) {
        if (MediumArray[i] == NdisMedium802_3)
            break;
    }
    if (i == MediumArraySize) {
        if (OpenErrorStatus)
            *OpenErrorStatus = NDIS_STATUS_UNSUPPORTED_MEDIA;
        return NDIS_STATUS_UNSUPPORTED_MEDIA;
    }
    *SelectedMediumIndex = i;

    a = (SCSILINK_ADAPTER *)ExAllocatePoolWithTag(
            NonPagedPool, sizeof(SCSILINK_ADAPTER), SCSILINK_MEM_TAG);
    if (!a)
        return NDIS_STATUS_RESOURCES;
    RtlZeroMemory(a, sizeof(*a));
    a->NdisHandle = MiniportAdapterHandle;
    a->TargetId = a->Lun = 0xFF;
    a->PollMs = SCSILINK_DEFAULT_POLL_MS;
    a->Poll0Ms = SCSILINK_DEFAULT_POLL0_MS;
    a->FastHold = SCSILINK_DEFAULT_FAST_HOLD;
    a->TxBurst = SCSILINK_DEFAULT_TX_BURST;
    a->RxReqLen = SCSILINK_DEFAULT_RX_REQ;
    a->UsbBridge = SCSILINK_DEFAULT_USB_BRIDGE;
    a->RawBridge = SCSILINK_DEFAULT_RAW_BRIDGE;
    a->Debug = SCSILINK_DEFAULT_DEBUG;
    a->MediaState = NdisMediaStateDisconnected;
    a->ReasmLen = 0;

    SCSLinkReadTunables(a);

    NdisInitSpinLock(&a->TxLock);
    KeInitializeEvent(&a->TxEvent, SynchronizationEvent, FALSE);

    for (i = 0; i < SCSILINK_RX_BUFFERS; i++)
        a->RxFreeStack[i] = i;
    a->RxFreeCount = SCSILINK_RX_BUFFERS;
    for (i = 0; i < SCSILINK_TX_SLOTS; i++)
        a->TxFreeStack[i] = i;
    a->TxFreeCount = SCSILINK_TX_SLOTS;

    a->RxData = (PUCHAR)ExAllocatePoolWithTag(
            NonPagedPool, SCSILINK_RX_BUFFERS * SCSILINK_RX_BUF_LEN,
            SCSILINK_MEM_TAG);
    if (!a->RxData)
        goto err;
    a->Rbuf = (PUCHAR)ExAllocatePoolWithTag(NonPagedPool, a->RxReqLen,
                                            SCSILINK_MEM_TAG);
    if (!a->Rbuf)
        goto err;
    a->TxSlots = (TXSLOT *)ExAllocatePoolWithTag(
            NonPagedPool, SCSILINK_TX_SLOTS * sizeof(TXSLOT),
            SCSILINK_MEM_TAG);
    if (!a->TxSlots)
        goto err;
    if (SCSLinkChunked(a)) {
        a->Reasm = (PUCHAR)ExAllocatePoolWithTag(
                NonPagedPool, SCSILINK_RX_MAXREC, SCSILINK_MEM_TAG);
        if (!a->Reasm)
            goto err;
    }

    NdisAllocatePacketPool(&poolStatus, &a->RecvPacketPool,
                           SCSILINK_RX_BUFFERS, sizeof(ULONG));
    if (poolStatus != NDIS_STATUS_SUCCESS || !a->RecvPacketPool)
        goto err;
    NdisAllocateBufferPool(&poolStatus, &a->RecvBufferPool,
                           SCSILINK_RX_BUFFERS);
    if (poolStatus != NDIS_STATUS_SUCCESS || !a->RecvBufferPool)
        goto err;

    NdisMSetAttributes(MiniportAdapterHandle, (NDIS_HANDLE)a, TRUE);

    /* One worker thread (kernel32 CreateThread from ring 0 on 9x) owns all
     * SCSI I/O; NDIS send path never blocks. */
    a->WorkerHandle = CreateThread(NULL, 0, SCSLinkWorker, a, 0, NULL);
    if (!a->WorkerHandle)
        goto err;

    DAYNA_LOG(a, "initialized (PollMs=%lu Poll0Ms=%lu FastHold=%lu "
              "TxBurst=%lu RxReqLen=%lu UsbBridge=%lu RawBridge=%lu)",
              a->PollMs, a->Poll0Ms, a->FastHold, a->TxBurst, a->RxReqLen,
              (ULONG)a->UsbBridge, (ULONG)a->RawBridge);
    return NDIS_STATUS_SUCCESS;

err:
    SCSLinkHalt(a);
    return status;
}

static VOID SCSLinkHalt(NDIS_HANDLE MiniportAdapterContext)
{
    SCSILINK_ADAPTER *a = (SCSILINK_ADAPTER *)MiniportAdapterContext;
    PSCSILINK_TXSLOT slot;
    PNDIS_PACKET pkt;

    if (!a)
        return;
    if (!a->Halted) {
        a->Halted = TRUE;
        if (a->WorkerHandle) {
            KeSetEvent(&a->TxEvent, 0, FALSE);
            WaitForSingleObject(a->WorkerHandle, INFINITE);
            CloseHandle(a->WorkerHandle);
            a->WorkerHandle = NULL;
        }
    }
    for (;;) {
        NdisAcquireSpinLock(&a->TxLock);
        slot = SCSLinkTxDequeue(a);
        NdisReleaseSpinLock(&a->TxLock);
        if (!slot)
            break;
        pkt = slot->Packet;
        slot->Packet = NULL;
        if (pkt)
            NdisMSendComplete(a->NdisHandle, pkt, NDIS_STATUS_FAILURE);
        NdisAcquireSpinLock(&a->TxLock);
        SCSLinkTxRelease(a, slot);
        NdisReleaseSpinLock(&a->TxLock);
    }
    SCSLinkReleaseScsi(a);
    if (a->RecvBufferPool) {
        NdisFreeBufferPool(a->RecvBufferPool);
        a->RecvBufferPool = NULL;
    }
    if (a->RecvPacketPool) {
        NdisFreePacketPool(a->RecvPacketPool);
        a->RecvPacketPool = NULL;
    }
    if (a->RxData) { ExFreePool(a->RxData); a->RxData = NULL; }
    if (a->Rbuf)    { ExFreePool(a->Rbuf); a->Rbuf = NULL; }
    if (a->Reasm)   { ExFreePool(a->Reasm); a->Reasm = NULL; }
    if (a->TxSlots) { ExFreePool(a->TxSlots); a->TxSlots = NULL; }
    NdisFreeSpinLock(&a->TxLock);
    ExFreePool(a);
}

static VOID SCSLinkShutdown(NDIS_HANDLE MiniportAdapterContext)
{
    SCSILINK_ADAPTER *a = (SCSILINK_ADAPTER *)MiniportAdapterContext;
    if (a) {
        a->Halted = TRUE;
        if (a->WorkerHandle)
            KeSetEvent(&a->TxEvent, 0, FALSE);
    }
}

static BOOLEAN SCSLinkCheckForHang(NDIS_HANDLE MiniportAdapterContext)
{
    SCSILINK_ADAPTER *a = (SCSILINK_ADAPTER *)MiniportAdapterContext;
    LARGE_INTEGER now = KeQueryTickCount();
    LONGLONG ticks = now.QuadPart - a->LastPollTick.QuadPart;
    ULONGLONG limit = ((ULONGLONG)4000 * 10000 +
                       KeQueryTimeIncrement() - 1) /
                      KeQueryTimeIncrement();

    if (a->Enabled && ticks > (LONGLONG)limit)
        return TRUE;
    return FALSE;
}

static NDIS_STATUS SCSLinkReset(NDIS_HANDLE MiniportAdapterContext,
                                PBOOLEAN AddressingReset)
{
    *AddressingReset = FALSE;
    return NDIS_STATUS_SUCCESS;
}

static NDIS_STATUS SCSLinkTransferData(NDIS_HANDLE MiniportAdapterContext,
                                       NDIS_HANDLE MiniportReceiveContext,
                                       ULONG ByteOffset, ULONG BytesToRead,
                                       PNDIS_PACKET Packet,
                                       PUINT BytesTransferred)
{
    *BytesTransferred = 0;      /* we always indicate full frames */
    return NDIS_STATUS_FAILURE;
}

/* ------------------------------------------------------------------ *
 *  OID handlers.
 * ------------------------------------------------------------------ */

static const ULONG SCSLinkSupportedOids[] = {
    OID_GEN_SUPPORTED_LIST,
    OID_GEN_HARDWARE_STATUS,
    OID_GEN_MEDIA_SUPPORTED,
    OID_GEN_MEDIA_IN_USE,
    OID_GEN_MAXIMUM_LOOKAHEAD,
    OID_GEN_MAXIMUM_FRAME_SIZE,
    OID_GEN_LINK_SPEED,
    OID_GEN_TRANSMIT_BUFFER_SPACE,
    OID_GEN_RECEIVE_BUFFER_SPACE,
    OID_GEN_TRANSMIT_BLOCK_SIZE,
    OID_GEN_RECEIVE_BLOCK_SIZE,
    OID_GEN_VENDOR_ID,
    OID_GEN_VENDOR_DESCRIPTION,
    OID_GEN_DRIVER_VERSION,
    OID_GEN_MAC_OPTIONS,
    OID_GEN_MEDIA_CONNECT_STATUS,
    OID_GEN_MAXIMUM_SEND_PACKETS,
    OID_GEN_CURRENT_PACKET_FILTER,
    OID_GEN_RCV_OK,
    OID_GEN_RCV_ERROR,
    OID_GEN_RCV_NO_BUFFER,
    OID_GEN_RCV_CRC_ERROR,
    OID_GEN_RCV_BAD_FRAME,
    OID_GEN_XMIT_OK,
    OID_GEN_XMIT_ERROR,
    OID_GEN_XMIT_UNDERRUN,
    OID_GEN_XMIT_ABORTED,
    OID_GEN_STATISTICS,
    OID_802_3_PERMANENT_ADDRESS,
    OID_802_3_CURRENT_ADDRESS,
    OID_802_3_MULTICAST_LIST,
    OID_802_3_MAXIMUM_LIST_SIZE,
    OID_802_3_RCV_ERROR_ALIGNMENT,
    OID_802_3_XMIT_ONE_COLLISION,
    OID_802_3_XMIT_MORE_COLLISIONS,
    OID_802_3_XMIT_DEFERRED,
    OID_802_3_XMIT_MAX_COLLISIONS,
    OID_802_3_RCV_OVERRUN,
    OID_802_3_XMIT_LATE_COLLISIONS,
    OID_802_3_XMIT_TIMES_CRS_LOST,
};

#define SCSLINK_OID_SIMPLE(oid, type, value)                                \
    case (oid):                                                             \
        if (InfoBufferLength < sizeof(type)) {                              \
            *BytesNeeded = sizeof(type);                                    \
            status = NDIS_STATUS_BUFFER_TOO_SHORT;                          \
        } else {                                                            \
            *((type *)InfoBuffer) = (type)(value);                          \
            *BytesWritten = sizeof(type);                                   \
        }                                                                   \
        break;

static NDIS_STATUS SCSLinkQueryInfo(NDIS_HANDLE MiniportAdapterContext,
                                    NDIS_OID Oid, PVOID InfoBuffer,
                                    ULONG InfoBufferLength,
                                    PULONG BytesWritten, PULONG BytesNeeded)
{
    SCSILINK_ADAPTER *a = (SCSILINK_ADAPTER *)MiniportAdapterContext;
    NDIS_STATUS status = NDIS_STATUS_SUCCESS;

    *BytesWritten = 0;
    *BytesNeeded = 0;

    switch (Oid) {
    SCSLINK_OID_SIMPLE(OID_GEN_HARDWARE_STATUS, ULONG,
                        NDIS_HARDWARE_STATUS_READY)
    SCSLINK_OID_SIMPLE(OID_GEN_MEDIA_SUPPORTED, ULONG, NdisMedium802_3)
    SCSLINK_OID_SIMPLE(OID_GEN_MEDIA_IN_USE, ULONG, NdisMedium802_3)
    SCSLINK_OID_SIMPLE(OID_GEN_MAXIMUM_LOOKAHEAD, ULONG, SCSILINK_MAXFRAME)
    SCSLINK_OID_SIMPLE(OID_GEN_MAXIMUM_FRAME_SIZE, ULONG, SCSILINK_MAXFRAME)
    SCSLINK_OID_SIMPLE(OID_GEN_LINK_SPEED, ULONG, 100000)   /* 10 Mbps, 100bps units */
    SCSLINK_OID_SIMPLE(OID_GEN_TRANSMIT_BUFFER_SPACE, ULONG,
                        SCSILINK_TX_SLOTS * SCSILINK_MAXFRAME)
    SCSLINK_OID_SIMPLE(OID_GEN_RECEIVE_BUFFER_SPACE, ULONG,
                        SCSILINK_RX_BUFFERS * SCSILINK_RX_BUF_LEN)
    SCSLINK_OID_SIMPLE(OID_GEN_TRANSMIT_BLOCK_SIZE, ULONG, SCSILINK_MAXFRAME)
    SCSLINK_OID_SIMPLE(OID_GEN_RECEIVE_BLOCK_SIZE, ULONG, SCSILINK_RX_BUF_LEN)
    SCSLINK_OID_SIMPLE(OID_GEN_VENDOR_ID, ULONG, 0x001980) /* Dayna OUI 00-80-19 */
    SCSLINK_OID_SIMPLE(OID_GEN_DRIVER_VERSION, ULONG, 0x0100)
    SCSLINK_OID_SIMPLE(OID_GEN_MAC_OPTIONS, ULONG,
                        NDIS_MAC_OPTION_COPY_LOOKAHEAD_DATA |
                        NDIS_MAC_OPTION_RECEIVE_SERIALIZED)
    SCSLINK_OID_SIMPLE(OID_GEN_MAXIMUM_SEND_PACKETS, ULONG, SCSILINK_TX_SLOTS)
    SCSLINK_OID_SIMPLE(OID_GEN_MEDIA_CONNECT_STATUS, ULONG,
                        a->MediaState)
    SCSLINK_OID_SIMPLE(OID_GEN_CURRENT_PACKET_FILTER, ULONG, a->PacketFilter)
    SCSLINK_OID_SIMPLE(OID_802_3_MAXIMUM_LIST_SIZE, ULONG, SCSILINK_MAX_MCAST)
    SCSLINK_OID_SIMPLE(OID_GEN_RCV_OK, ULONG, a->RcvOk)
    SCSLINK_OID_SIMPLE(OID_GEN_RCV_ERROR, ULONG, a->RcvErr)
    SCSLINK_OID_SIMPLE(OID_GEN_RCV_NO_BUFFER, ULONG, a->RcvNoBuf)
    SCSLINK_OID_SIMPLE(OID_GEN_RCV_CRC_ERROR, ULONG, a->RcvCrc)
    SCSLINK_OID_SIMPLE(OID_GEN_RCV_BAD_FRAME, ULONG, a->RcvBad)
    SCSLINK_OID_SIMPLE(OID_GEN_XMIT_OK, ULONG, a->XmitOk)
    SCSLINK_OID_SIMPLE(OID_GEN_XMIT_ERROR, ULONG, a->XmitErr)
    SCSLINK_OID_SIMPLE(OID_GEN_XMIT_UNDERRUN, ULONG, 0)
    SCSLINK_OID_SIMPLE(OID_GEN_XMIT_ABORTED, ULONG, a->XmitErr)
    SCSLINK_OID_SIMPLE(OID_802_3_RCV_ERROR_ALIGNMENT, ULONG, 0)
    SCSLINK_OID_SIMPLE(OID_802_3_XMIT_ONE_COLLISION, ULONG, 0)
    SCSLINK_OID_SIMPLE(OID_802_3_XMIT_MORE_COLLISIONS, ULONG, 0)
    SCSLINK_OID_SIMPLE(OID_802_3_XMIT_DEFERRED, ULONG, 0)
    SCSLINK_OID_SIMPLE(OID_802_3_XMIT_MAX_COLLISIONS, ULONG, 0)
    SCSLINK_OID_SIMPLE(OID_802_3_RCV_OVERRUN, ULONG, 0)
    SCSLINK_OID_SIMPLE(OID_802_3_XMIT_LATE_COLLISIONS, ULONG, 0)
    SCSLINK_OID_SIMPLE(OID_802_3_XMIT_TIMES_CRS_LOST, ULONG, 0)

    case OID_GEN_SUPPORTED_LIST: {
        ULONG bytes = sizeof(SCSLinkSupportedOids);
        if (InfoBufferLength >= bytes) {
            RtlCopyMemory(InfoBuffer, SCSLinkSupportedOids, bytes);
            *BytesWritten = bytes;
        } else {
            *BytesNeeded = bytes;
            status = NDIS_STATUS_BUFFER_TOO_SHORT;
        }
        break;
    }

    case OID_GEN_VENDOR_DESCRIPTION:
        if (InfoBufferLength >= sizeof("DaynaPORT SCSI/Link")) {
            RtlCopyMemory(InfoBuffer, "DaynaPORT SCSI/Link",
                          sizeof("DaynaPORT SCSI/Link"));
            *BytesWritten = sizeof("DaynaPORT SCSI/Link");
        } else {
            *BytesNeeded = sizeof("DaynaPORT SCSI/Link");
            status = NDIS_STATUS_BUFFER_TOO_SHORT;
        }
        break;

    case OID_GEN_STATISTICS: {
        NDIS_STATISTICS stats;
        RtlZeroMemory(&stats, sizeof(stats));
        stats.IfHCInOctets = a->RcvBytes;
        stats.IfHCInUcastPkts = a->RcvUnicast;
        stats.IfHCInMulticastPkts = a->RcvMulticast;
        stats.IfHCInBroadcastPkts = a->RcvBroadcast;
        stats.IfHCOutOctets = a->XmitBytes;
        stats.IfHCOutUcastPkts = a->XmitOk;
        stats.IfInErrors = a->RcvErr;
        stats.IfOutErrors = a->XmitErr;
        if (InfoBufferLength >= sizeof(stats)) {
            RtlCopyMemory(InfoBuffer, &stats, sizeof(stats));
            *BytesWritten = sizeof(stats);
        } else {
            *BytesNeeded = sizeof(stats);
            status = NDIS_STATUS_BUFFER_TOO_SHORT;
        }
        break;
    }

    case OID_802_3_PERMANENT_ADDRESS:
    case OID_802_3_CURRENT_ADDRESS:
        if (InfoBufferLength >= 6) {
            RtlCopyMemory(InfoBuffer,
                          (Oid == OID_802_3_CURRENT_ADDRESS)
                              ? a->CurAddr : a->MAC, 6);
            *BytesWritten = 6;
        } else {
            *BytesNeeded = 6;
            status = NDIS_STATUS_BUFFER_TOO_SHORT;
        }
        break;

    case OID_802_3_MULTICAST_LIST: {
        ULONG bytes = a->McastCount * 6;
        if (InfoBufferLength >= bytes) {
            RtlCopyMemory(InfoBuffer, a->McastList, bytes);
            *BytesWritten = bytes;
        } else {
            *BytesNeeded = bytes;
            status = NDIS_STATUS_BUFFER_TOO_SHORT;
        }
        break;
    }

    default:
        status = NDIS_STATUS_INVALID_OID;
        break;
    }
    return status;
}

static NDIS_STATUS SCSLinkSetInfo(NDIS_HANDLE MiniportAdapterContext,
                                  NDIS_OID Oid, PVOID InfoBuffer,
                                  ULONG InfoBufferLength,
                                  PULONG BytesRead, PULONG BytesNeeded)
{
    SCSILINK_ADAPTER *a = (SCSILINK_ADAPTER *)MiniportAdapterContext;
    NDIS_STATUS status = NDIS_STATUS_SUCCESS;

    *BytesRead = 0;
    *BytesNeeded = 0;

    switch (Oid) {
    case OID_802_3_CURRENT_ADDRESS:
        /* Host-side MAC override; the device MAC stays in a->MAC for
         * OID_802_3_PERMANENT_ADDRESS. */
        if (InfoBufferLength < 6) {
            *BytesNeeded = 6;
            status = NDIS_STATUS_BUFFER_TOO_SHORT;
        } else {
            NdisAcquireSpinLock(&a->TxLock);
            RtlCopyMemory(a->CurAddr, InfoBuffer, 6);
            NdisReleaseSpinLock(&a->TxLock);
            *BytesRead = 6;
        }
        break;

    case OID_GEN_CURRENT_PACKET_FILTER:
        if (InfoBufferLength < sizeof(ULONG)) {
            *BytesNeeded = sizeof(ULONG);
            status = NDIS_STATUS_BUFFER_TOO_SHORT;
        } else if (*((PULONG)InfoBuffer) &
                   ~(NDIS_PACKET_TYPE_DIRECTED |
                     NDIS_PACKET_TYPE_BROADCAST | NDIS_PACKET_TYPE_MULTICAST |
                     NDIS_PACKET_TYPE_ALL_MULTICAST |
                     NDIS_PACKET_TYPE_PROMISCUOUS | NDIS_PACKET_TYPE_ALL_LOCAL)) {
            status = NDIS_STATUS_NOT_SUPPORTED;
        } else {
            NdisAcquireSpinLock(&a->TxLock);
            a->PacketFilter = *((PULONG)InfoBuffer);
            NdisReleaseSpinLock(&a->TxLock);
            *BytesRead = sizeof(ULONG);
        }
        break;

    case OID_802_3_MULTICAST_LIST:
        if (InfoBufferLength % 6) {
            status = NDIS_STATUS_INVALID_LENGTH;
        } else if (InfoBufferLength > SCSILINK_MAX_MCAST * 6) {
            *BytesNeeded = SCSILINK_MAX_MCAST * 6;
            status = NDIS_STATUS_BUFFER_TOO_SHORT;
        } else {
            NdisAcquireSpinLock(&a->TxLock);
            RtlCopyMemory(a->McastList, InfoBuffer, InfoBufferLength);
            a->McastCount = InfoBufferLength / 6;
            NdisReleaseSpinLock(&a->TxLock);
            *BytesRead = InfoBufferLength;
        }
        break;

    case OID_802_3_ADD_MULTICAST_ADDRESS:
        if (InfoBufferLength < 6) {
            *BytesNeeded = 6;
            status = NDIS_STATUS_BUFFER_TOO_SHORT;
        } else if (a->McastCount < SCSILINK_MAX_MCAST) {
            NdisAcquireSpinLock(&a->TxLock);
            RtlCopyMemory(a->McastList[a->McastCount], InfoBuffer, 6);
            a->McastCount++;
            NdisReleaseSpinLock(&a->TxLock);
            *BytesRead = 6;
        } else {
            status = NDIS_STATUS_FAILURE;
        }
        break;

    case OID_802_3_DELETE_MULTICAST_ADDRESS: {
        ULONG i;
        if (InfoBufferLength < 6) {
            *BytesNeeded = 6;
            status = NDIS_STATUS_BUFFER_TOO_SHORT;
        } else {
            NdisAcquireSpinLock(&a->TxLock);
            for (i = 0; i < a->McastCount; i++) {
                if (RtlEqualMemory(a->McastList[i], InfoBuffer, 6)) {
                    if (i + 1 < a->McastCount)
                        RtlCopyMemory(a->McastList[i], a->McastList[i + 1],
                                      (a->McastCount - i - 1) * 6);
                    a->McastCount--;
                    break;
                }
            }
            NdisReleaseSpinLock(&a->TxLock);
            *BytesRead = 6;
        }
        break;
    }

    default:
        status = NDIS_STATUS_INVALID_OID;
        break;
    }
    return status;
}

/* ------------------------------------------------------------------ *
 *  Tunables from the registry (mirror the linux-2.4 module parameters).
 * ------------------------------------------------------------------ */

static VOID SCSLinkReadTunables(SCSILINK_ADAPTER *a)
{
    RTL_QUERY_REGISTRY_TABLE table[9];
    ULONG defPoll = SCSILINK_DEFAULT_POLL_MS;
    ULONG defPoll0 = SCSILINK_DEFAULT_POLL0_MS;
    ULONG defHold = SCSILINK_DEFAULT_FAST_HOLD;
    ULONG defBurst = SCSILINK_DEFAULT_TX_BURST;
    ULONG defReq = SCSILINK_DEFAULT_RX_REQ;
    ULONG defUsb = SCSILINK_DEFAULT_USB_BRIDGE;
    ULONG defRaw = SCSILINK_DEFAULT_RAW_BRIDGE;
    ULONG defDbg = SCSILINK_DEFAULT_DEBUG;

    RtlZeroMemory(table, sizeof(table));
    table[0].Flags = RTL_QUERY_REGISTRY_DIRECT;
    table[0].Name = L"PollMs";
    table[0].EntryContext = &a->PollMs;
    table[0].DefaultType = REG_DWORD;
    table[0].DefaultData = &defPoll;
    table[0].DefaultLength = sizeof(ULONG);

    table[1].Flags = RTL_QUERY_REGISTRY_DIRECT;
    table[1].Name = L"Poll0Ms";
    table[1].EntryContext = &a->Poll0Ms;
    table[1].DefaultType = REG_DWORD;
    table[1].DefaultData = &defPoll0;
    table[1].DefaultLength = sizeof(ULONG);

    table[2].Flags = RTL_QUERY_REGISTRY_DIRECT;
    table[2].Name = L"FastHold";
    table[2].EntryContext = &a->FastHold;
    table[2].DefaultType = REG_DWORD;
    table[2].DefaultData = &defHold;
    table[2].DefaultLength = sizeof(ULONG);

    table[3].Flags = RTL_QUERY_REGISTRY_DIRECT;
    table[3].Name = L"TxBurst";
    table[3].EntryContext = &a->TxBurst;
    table[3].DefaultType = REG_DWORD;
    table[3].DefaultData = &defBurst;
    table[3].DefaultLength = sizeof(ULONG);

    table[4].Flags = RTL_QUERY_REGISTRY_DIRECT;
    table[4].Name = L"RxReqLen";
    table[4].EntryContext = &a->RxReqLen;
    table[4].DefaultType = REG_DWORD;
    table[4].DefaultData = &defReq;
    table[4].DefaultLength = sizeof(ULONG);

    table[5].Flags = RTL_QUERY_REGISTRY_DIRECT;
    table[5].Name = L"UsbBridge";
    table[5].EntryContext = &a->UsbBridge;
    table[5].DefaultType = REG_DWORD;
    table[5].DefaultData = &defUsb;
    table[5].DefaultLength = sizeof(ULONG);

    table[6].Flags = RTL_QUERY_REGISTRY_DIRECT;
    table[6].Name = L"RawBridge";
    table[6].EntryContext = &a->RawBridge;
    table[6].DefaultType = REG_DWORD;
    table[6].DefaultData = &defRaw;
    table[6].DefaultLength = sizeof(ULONG);

    table[7].Flags = RTL_QUERY_REGISTRY_DIRECT;
    table[7].Name = L"Debug";
    table[7].EntryContext = &a->Debug;
    table[7].DefaultType = REG_DWORD;
    table[7].DefaultData = &defDbg;
    table[7].DefaultLength = sizeof(ULONG);

    RtlQueryRegistryValues(RTL_REGISTRY_SERVICES, L"scsilink\\Parameters",
                           table, NULL, NULL);

    /* Clamp like linux scsilink_set_tx_burst / scsilink_set_rx_req_len; a 0
     * TxBurst stalls the fairness loop, an over-long RxReqLen overruns Rbuf. */
    if (a->TxBurst < 1) {
        DAYNA_LOG(a, "%s", "TxBurst clamped to 1");
        a->TxBurst = 1;
    } else if (a->TxBurst > SCSILINK_MAX_TX_BURST) {
        DAYNA_LOG(a, "TxBurst clamped to %lu", (ULONG)SCSILINK_MAX_TX_BURST);
        a->TxBurst = SCSILINK_MAX_TX_BURST;
    }
    if (a->RxReqLen < SCSILINK_RX_REQ_MIN) {
        DAYNA_LOG(a, "RxReqLen clamped to %lu", (ULONG)SCSILINK_RX_REQ_MIN);
        a->RxReqLen = SCSILINK_RX_REQ_MIN;
    } else if (a->RxReqLen > SCSILINK_RX_REQ_MAX) {
        DAYNA_LOG(a, "RxReqLen clamped to %lu", (ULONG)SCSILINK_RX_REQ_MAX);
        a->RxReqLen = SCSILINK_RX_REQ_MAX;
    }
}

/* ------------------------------------------------------------------ *
 *  Driver entry.
 * ------------------------------------------------------------------ */

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject,
                     PUNICODE_STRING RegistryPath)
{
    NDIS_STATUS status;
    NDIS_HANDLE wrapper = NULL;
    NDIS40_MINIPORT_CHARACTERISTICS chars;

    NdisMInitializeWrapper(&wrapper, DriverObject, RegistryPath, NULL);
    if (!wrapper)
        return STATUS_UNSUCCESSFUL;

    NdisZeroMemory(&chars, sizeof(chars));
    chars.MajorNdisVersion = 4;
    chars.MinorNdisVersion = 0;
    chars.InitializeHandler = SCSLinkInit;
    chars.QueryInformationHandler = SCSLinkQueryInfo;
    chars.SetInformationHandler = SCSLinkSetInfo;
    chars.ResetHandler = SCSLinkReset;
    chars.TransferDataHandler = SCSLinkTransferData;
    chars.HaltHandler = SCSLinkHalt;
    chars.ShutdownHandler = SCSLinkShutdown;
    chars.CheckForHangHandler = SCSLinkCheckForHang;
    chars.SendPacketsHandler = SCSLinkSendPackets;
    chars.ReturnPacketHandler = SCSLinkReturnPacket;

    status = NdisMRegisterMiniport(wrapper, &chars, sizeof(chars));
    if (status != NDIS_STATUS_SUCCESS)
        NdisTerminateWrapper(wrapper, NULL);
    return status;
}
