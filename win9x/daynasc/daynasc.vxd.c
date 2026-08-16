/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2026 Andrei Kazialetski <andrei.kazialetski@gmail.com>
 *   Windows 9x SCSI VxD support.
 *
 * DaynaPORT and Dayna are trademarks of Dayna Communications, Inc.
 */
/*
 * daynasc.vxd.c - dynamic SCSI VxD for the DaynaPORT SCSI/Link on Windows 9x.
 *
 * Windows 9x has no NT SCSI pass-through for .sys drivers, so SCSI lives here,
 * in the VxD/IOS world.  scsilink.sys (the NDIS 4.0 miniport) forwards every
 * command to us through our device name (\\.\DAYNASC); we turn each command
 * into one ASPI SRB against the ASPI manager and return the result.
 *
 * The adapter has a single SCSI command slot, so we serialize all SRBs on a
 * global event and run each one to completion before returning.
 *
 * NOTE / verification point: this is the least-validated piece of the legacy
 * suite.  The ASPI manager VxD service name (ASPI_Command) and the ring-0 SRB
 * post convention must be confirmed against the ASPI32 VxD / Win9x DDK before
 * hardware bring-up.  Everything else is a straightforward dynamic-VxD
 * skeleton with a W32 device-I/O entry point.
 */

#include <vtoolscp.h>

#include "daynasc.h"

/* ---- ASPI SRB (packed, from the ASPI 32-bit API) --------------------- */

#define SC_EXEC_SCSI_CMD        0x02

#define SRB_DIR_IN              0x08
#define SRB_DIR_OUT             0x10

#define SS_COMP                 0x01    /* SRB_Status: completed */
#define SS_PEND                 0x00
#define SS_ERR                  0x04

#define HASTAT_OK               0x00
#define TARGSTAT_GOOD           0x00

typedef struct {
    BYTE    SRB_Command;        /* 0  ASPI function (SC_*) */
    BYTE    SRB_Status;         /* 1 */
    BYTE    SRB_HaId;           /* 2 */
    BYTE    SRB_Flags;          /* 3 */
    DWORD   SRB_Status2;        /* 4  reserved */
    BYTE    SRB_Target;         /* 8 */
    BYTE    SRB_Lun;            /* 9 */
    BYTE    SRB_CDBLen;         /* 10 */
    BYTE    SRB_Device;         /* 11 */
    DWORD   SRB_BufPointer;     /* 12 */
    DWORD   SRB_BufLen;         /* 16 */
    BYTE    SRB_CDB[16];        /* 20 */
    DWORD   SRB_PostProc;       /* 36 */
    DWORD   SRB_SenseArea;      /* 40 */
    DWORD   SRB_Resid;          /* 44 */
    BYTE    SRB_HaStatus;       /* 48 */
    BYTE    SRB_TargStatus;     /* 49 */
    BYTE    SRB_HostStatus;     /* 50 */
    BYTE    SRB_DriverStatus;   /* 51 */
} SRB;

/* ---- state ------------------------------------------------------------ */

static DWORD   g_HaId = 0;      /* host adapter found by FIND */
static BYTE    g_Target = 0;
static BYTE    g_Lun = 0;
static THANDLE g_Event = NULL;  /* global event, signaled by the SRB post */

/* ------------------------------------------------------------------ *
 *  ASPI plumbing.
 * ------------------------------------------------------------------ */

/* The ASPI manager VxD service.  VERIFY the service name against the
 * ASPI32 VxD docs before hardware bring-up, then replace the stub below
 * with the real ring-0 ASPI dispatch (e.g. a VxDcall on the ASPI32
 * module's command service, or a W32/IOS path) and return 1 on accept. */
static int DaynascAspiSend(SRB *srb)
{
    (void)srb;
    return 0;       /* ASPI dispatch not wired yet -- see README */
}

/* SRB post routine: signal the global event.  Runs in the ASPI manager's
 * completion context. */
static void __cdecl DaynascPost(void)
{
    Signal_Global_Event(g_Event, 0, 0);
}

/* Submit one SRB and wait for its post (or a 30 s timeout).  Returns the
 * SRB status.  Serialized here: the adapter has a single command slot. */
static BYTE DaynascSubmit(SRB *srb)
{
    srb->SRB_PostProc = (DWORD)DaynascPost;
    srb->SRB_Status = SS_PEND;
    if (DaynascAspiSend(srb) != 1)      /* ASPI send returns 1 on accept */
        return SS_ERR;
    if (!Wait_for_Global_Event(g_Event, 30000, 0))
        return SS_ERR;
    return srb->SRB_Status;
}

/* Build + run one DaynaPORT 6-byte-CDB command. */
static BYTE DaynascDoScsi(BYTE ha, BYTE tgt, BYTE lun, BYTE dir,
                          const BYTE *cdb, PUCHAR data, ULONG len,
                          BYTE *sense)
{
    SRB srb;
    ULONG i;

    for (i = 0; i < sizeof(srb); i++)
        ((BYTE *)&srb)[i] = 0;

    srb.SRB_Command = SC_EXEC_SCSI_CMD;
    srb.SRB_HaId = ha;
    srb.SRB_Target = tgt;
    srb.SRB_Lun = lun;
    srb.SRB_CDBLen = 6;
    srb.SRB_Flags = (dir == DAYNASC_DATA_IN) ? SRB_DIR_IN :
                    (dir == DAYNASC_DATA_OUT) ? SRB_DIR_OUT : 0;
    srb.SRB_BufPointer = (DWORD)data;
    srb.SRB_BufLen = (dir == DAYNASC_DATA_NONE) ? 0 : len;
    srb.SRB_SenseArea = (DWORD)sense;
    for (i = 0; i < 6; i++)
        srb.SRB_CDB[i] = cdb[i];

    if (DaynascSubmit(&srb) != SS_COMP)
        return SS_ERR;
    if (srb.SRB_HaStatus != HASTAT_OK ||
        srb.SRB_TargStatus != TARGSTAT_GOOD)
        return SS_ERR;
    return SS_COMP;
}

/* Run an INQUIRY against one target/lun. */
static BOOL DaynascInquiry(BYTE ha, BYTE tgt, BYTE lun, BYTE *inq, int len)
{
    BYTE cdb[6] = { 0x12, 0, 0, 0, 0, 0 };
    BYTE sense[18];
    int i;

    cdb[4] = (BYTE)len;
    for (i = 0; i < len; i++)
        inq[i] = 0;
    for (i = 0; i < sizeof(sense); i++)
        sense[i] = 0;
    return DaynascDoScsi(ha, tgt, lun, DAYNASC_DATA_IN,
                         cdb, inq, len, sense) == SS_COMP;
}

/* Scan all host adapters for the DaynaPORT: processor type 0x03, vendor
 * "Dayna", product "SCSI/Link".  Keeps the first match. */
static BOOL DaynascFind(void)
{
    BYTE inq[96];
    int ha, tgt, lun;

    for (ha = 0; ha < 4; ha++) {
        for (tgt = 0; tgt < 16; tgt++) {
            for (lun = 0; lun < 8; lun++) {
                if (!DaynascInquiry((BYTE)ha, (BYTE)tgt, (BYTE)lun,
                                    inq, sizeof(inq)))
                    continue;
                if ((inq[0] & 0x1F) == 0x03 &&
                    inq[8] == 'D' && inq[9] == 'a' && inq[10] == 'y' &&
                    inq[11] == 'n' && inq[12] == 'a' &&
                    inq[16] == 'S' && inq[17] == 'C' && inq[18] == 'S' &&
                    inq[19] == 'I' && inq[20] == '/' && inq[21] == 'L' &&
                    inq[22] == 'i' && inq[23] == 'n' && inq[24] == 'k') {
                    g_HaId = ha;
                    g_Target = (BYTE)tgt;
                    g_Lun = (BYTE)lun;
                    return TRUE;
                }
            }
        }
    }
    return FALSE;
}

/* ------------------------------------------------------------------ *
 *  W32 device-I/O entry point.
 * ------------------------------------------------------------------ */

static DWORD DaynascW32DeviceIoControl(DWORD dwService, DWORD dwDDB,
                                       DWORD hDevice, DWORD dwIoControlCode,
                                       PVOID lpvInBuffer, DWORD cbInBuffer,
                                       PVOID lpvOutBuffer, DWORD cbOutBuffer,
                                       PDWORD lpcbBytesReturned,
                                       LPOVERLAPPED lpOverlapped)
{
    DAYNASC_SCSI_CMD *cmd = (DAYNASC_SCSI_CMD *)lpvInBuffer;

    (void)dwService; (void)dwDDB; (void)hDevice; (void)dwIoControlCode;
    (void)lpvOutBuffer; (void)cbOutBuffer; (void)lpOverlapped;

    if (cbInBuffer < sizeof(DAYNASC_SCSI_CMD) || !cmd)
        return 0;                       /* fail */

    switch (cmd->IoCode) {
    case DAYNASC_IOCTL_FIND:
        cmd->Status = DaynascFind() ? 0 : 0xC0000093;   /* STATUS_DEVICE_NOT_FOUND */
        if (cmd->Status == 0) {
            cmd->TargetId = g_Target;
            cmd->Lun = g_Lun;
        }
        break;

    case DAYNASC_IOCTL_SCSI:
        cmd->Status = (DaynascDoScsi((BYTE)g_HaId, (BYTE)cmd->TargetId,
                                     (BYTE)cmd->Lun, cmd->Dir,
                                     cmd->Cdb, cmd->Data, cmd->Length,
                                     cmd->Sense) == SS_COMP)
                      ? 0 : 0xC0000093;
        break;

    default:
        cmd->Status = 0xC000000D;       /* STATUS_INVALID_PARAMETER */
        break;
    }

    if (lpcbBytesReturned)
        *lpcbBytesReturned = sizeof(DAYNASC_SCSI_CMD);
    return 1;                           /* success */
}

/* ------------------------------------------------------------------ *
 *  Control dispatcher.
 * ------------------------------------------------------------------ */

static DWORD DaynascInit(void)
{
    g_Event = Create_Global_Event(0, 0, 0);
    return g_Event ? 1 : 0;             /* 1 = success */
}

static VOID DaynascExit(void)
{
    if (g_Event)
        Destroy_Global_Event(g_Event);
    g_Event = NULL;
}

/* ------------------------------------------------------------------ *
 *  DDB (device name DAYNASC) + control dispatch table.
 * ------------------------------------------------------------------ */

#undef VxD_Pageable_Code_Seg
#define VxD_Pageable_Code_Seg
#undef VxD_Pageable_Data_Seg
#define VxD_Pageable_Data_Seg

declare_virtual_device(DAYNASC)
define_virtual_device(DAYNASC)

define_control_dispatch(DAYNASC, SysDynamicDeviceInit, DaynascInit, 0)
define_control_dispatch(DAYNASC, SysDynamicDeviceExit, DaynascExit, 0)
define_control_dispatch(DAYNASC, W32_DeviceIoControl,
                        DaynascW32DeviceIoControl, 0)

Begin_control_dispatch(DAYNASC)
Control_Dispatch(DAYNASC, SysDynamicDeviceInit, DaynascInit, 0)
Control_Dispatch(DAYNASC, SysDynamicDeviceExit, DaynascExit, 0)
Control_Dispatch(DAYNASC, W32_DeviceIoControl, DaynascW32DeviceIoControl, 0)
End_control_dispatch(DAYNASC)
