/*
 * QcProbe - Windows 10 WDI Wi-Fi miniport for the Qualcomm WCN785x / NCM865 (PCI\VEN_17CB&DEV_1107).
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 *
 * This file: hardware side - PCI/MHI bring-up, firmware download (C:\QcProbe\fw), QMI, WMI, HAL rings,
 * TX/RX data path, join (auth/assoc, HT/VHT/HE peer setup), block-ack, power/suspend.
 * QcWdi.cpp: the WDI (Windows Wi-Fi framework) side. Log: C:\QcProbe\probe.log.
 *
 * Hardware programming follows the Linux ath12k driver (drivers/net/wireless/ath/ath12k).
 * The file is named after its first phase (a read-only probe of the chip's version register).
 */

#define NDIS650_MINIPORT 1
#define QC_WDI 1             /* 1 = Windows Wi-Fi (WDI) adapter, 0 = Ethernet-style miniport */
#define NDIS_MINIPORT_DRIVER 1
#include <ntddk.h>
#include <ndis.h>
#include <wdf.h>
#include <wdfminiport.h>
#include <ntstrsafe.h>
#include <initguid.h>
#include <wdmguid.h>
#include "QcShared.h"

#define QC_WINDOW_REG_ADDRESS       0x310C
#define QC_WINDOW_ENABLE_BIT        0x40000000
#define QC_WINDOW_START             0x80000
#define QC_WINDOW_RANGE_MASK        0x7FFFF          /* GENMASK(18,0)  */
#define QC_WINDOW_VALUE_SHIFT       19               /* GENMASK(24,19) */
#define QC_WINDOW_VALUE_MASK        0x3F
#define QC_TCSR_SOC_HW_VERSION      0x1B00000
#define QC_HWVER_MAJOR(v)           (((v) >> 8) & 0xF)   /* GENMASK(11,8) */
#define QC_HWVER_MINOR(v)           (((v) >> 4) & 0xF)   /* GENMASK(7,4)  */

/* MHI register block sits at BAR0 offset 0 (ath12k: mhi_ctrl->regs = ab->mem).
 * Offsets from Linux drivers/bus/mhi/common.h. */
#define MHI_MHIREGLEN   0x00
#define MHI_MHIVER      0x08
#define MHI_MHICFG      0x10
#define MHI_CHDBOFF     0x18
#define MHI_ERDBOFF     0x20
#define MHI_BHIOFF      0x28
#define MHI_BHIEOFF     0x2C
#define MHI_DEBUGOFF    0x30
#define MHI_MHICTRL     0x38
#define MHI_MHISTATUS   0x48
/* BHI registers, relative to the BHI base read from BHIOFF */
#define BHI_VER_MINOR   0x00
#define BHI_VER_MAJOR   0x04
#define BHI_EXECENV     0x28
#define BHI_STATUS      0x2C
#define BHI_ERRCODE     0x30
#define BHI_SERIALNU    0x40
#define BHI_NUMSEG      0x48
#define BHI_MSMHWID(n)  (0x4C + 4 * (n))

#define BHI_IMGADDR_LOW   0x08
#define BHI_IMGADDR_HIGH  0x0C
#define BHI_IMGSIZE       0x10
#define BHI_IMGTXDB       0x18
#define BHI_ERRDBG1       0x34
#define BHI_ERRDBG2       0x38
#define BHI_ERRDBG3       0x3C
#define QC_SBL_SIZE       (512 * 1024)     /* ath12k: mhi_ctrl->sbl_size = SZ_512K */
#define QC_SEG_LEN        (512 * 1024)     /* ath12k: mhi_ctrl->seg_len  = SZ_512K */
#define QC_MAX_SEGS       16

/* MHI MMIO (drivers/bus/mhi/common.h) */
#define MHI_CCABAP_LOWER        0x58
#define MHI_CCABAP_HIGHER       0x5C
#define MHI_ECABAP_LOWER        0x60
#define MHI_ECABAP_HIGHER       0x64
#define MHI_CRCBAP_LOWER        0x68
#define MHI_CRCBAP_HIGHER       0x6C
#define MHI_CRDB_LOWER          0x70
#define MHI_CTRLBASE_LOWER      0x80
#define MHI_CTRLBASE_HIGHER     0x84
#define MHI_CTRLLIMIT_LOWER     0x88
#define MHI_CTRLLIMIT_HIGHER    0x8C
#define MHI_DATABASE_LOWER      0x98
#define MHI_DATABASE_HIGHER     0x9C
#define MHI_DATALIMIT_LOWER     0xA0
#define MHI_DATALIMIT_HIGHER    0xA4
#define MHI_DEV_WAKE_DB         127
/* BHIe (relative to BHIEOFF) */
#define BHIE_TXVECADDR_LOW      0x2C
#define BHIE_TXVECADDR_HIGH     0x30
#define BHIE_TXVECSIZE          0x34
#define BHIE_TXVECDB            0x3C
#define BHIE_TXVECSTATUS        0x44

/* ath12k wifi7/mhi.c, WCN7850 config */
#define QC_MAX_CHAN       128
#define QC_NUM_EV_RINGS   2
#define QC_EV0_ELEMENTS   32     /* control event ring, irq 1, intmod 0 */
#define QC_EV1_ELEMENTS   256    /* data event ring,    irq 2, intmod 1 ms */
#define QC_CMD_ELEMENTS   128    /* CMD_EL_PER_RING */
#define QC_EL_SIZE        16     /* struct mhi_ring_element */

#pragma pack(push, 4)
typedef struct _MHI_CTXT {           /* mhi_event_ctxt / mhi_chan_ctxt / mhi_cmd_ctxt: 44 bytes */
    ULONG    Dw0;                    /* intmod | chcfg   | reserved */
    ULONG    Dw1;                    /* ertype | chtype  | reserved */
    ULONG    Dw2;                    /* msivec | erindex | reserved */
    ULONG64  RBase;
    ULONG64  RLen;
    ULONG64  Rp;
    ULONG64  Wp;
} MHI_CTXT, *PMHI_CTXT;
#pragma pack(pop)
C_ASSERT(sizeof(MHI_CTXT) == 44);

typedef struct _MHI_EL { ULONG64 Ptr; ULONG Dw0; ULONG Dw1; } MHI_EL, *PMHI_EL;

/* Layout of the single 32 KB control buffer */
#define CB_CHAN_CTXT   0x0000                 /* 128 * 44 = 5632 */
#define CB_ER_CTXT     0x1800                 /* 2 * 44 */
#define CB_CMD_CTXT    0x1900                 /* 1 * 44 */
#define CB_EV0_RING    0x2000                 /* 32 * 16  = 512,  aligned 512  */
#define CB_EV1_RING    0x3000                 /* 256 * 16 = 4096, aligned 4096 */
#define CB_CMD_RING    0x4000                 /* 128 * 16 = 2048, aligned 2048 */
#define CB_CH20_RING   0x5000                 /* 64 * 16 = 1024, aligned 1024 (IPCR uplink)   */
#define CB_CH21_RING   0x5400                 /* 64 * 16 = 1024, aligned 1024 (IPCR downlink) */
#define CB_TX_BUF      0x6000                 /* 256-byte uplink packet buffer */
#define CB_SIZE        0x8000

#define QC_CH_ELEMENTS 64                     /* ath12k WCN7850: IPCR num_elements = 64 */
#define QC_RX_BUFS     8
#define QC_MAX_MEM_SEG 52                     /* ATH12K_QMI_WLANFW_MAX_NUM_MEM_SEG_V01 */
#define QC_RX_BUF_LEN  8192                   /* ath12k WCN7850: buf_len = 8192 */
#define QRTR_PORT_CTRL 0xFFFFFFFE

typedef struct _QC_SRNG {
    PUCHAR  Va;
    ULONG64 La;
    ULONG   RingId, EntryDw, Nent, R0, R2, Shadow;
    ULONG   Hp, Tp, Sw;            /* Hp/Tp in dwords, as the hardware expects; Sw = slot index */
} QC_SRNG, *PQC_SRNG;

#define CE_OFF_RDP   0x0000
#define CE_OFF_CE0S  0x1000
#define CE_OFF_CE3S  0x1400
#define CE_OFF_CE2D  0x1800
#define CE_OFF_CE2S  0x1C00
#define CE_OFF_CE1D  0x2000
#define CE_OFF_CE1S  0x3000
#define CE_OFF_CE4S  0x5000
#define CE_BUF_SIZE  0xD000

typedef struct _QC_LRING {
    PCSTR   Name;
    PUCHAR  Va;
    ULONG64 La;
    ULONG   RingId, EntryDw, Nent, WrpIdx, Hp, Tp;
    BOOLEAN Dst;
} QC_LRING, *PQC_LRING;

typedef struct _DEVICE_CONTEXT {
    PUCHAR  Bar0;
    SIZE_T  Bar0Length;
    PHYSICAL_ADDRESS Bar0Phys;
    WDFDMAENABLER DmaEnabler;
    WDFCOMMONBUFFER SblBuffer;
    WDFCOMMONBUFFER CtrlBuffer;
    WDFCOMMONBUFFER Seg[QC_MAX_SEGS];
    WDFCOMMONBUFFER VecTable;
    PUCHAR  CtrlVa;
    ULONG64 CtrlLa;
    ULONG   EvLocalRp[QC_NUM_EV_RINGS];     /* host read index per event ring */
    WDFCOMMONBUFFER RxBuffer;
    PUCHAR  RxVa;
    ULONG64 RxLa;
    ULONG   CmdWp;                          /* command ring write index */
    ULONG   Ch20Wp;                         /* uplink TRE write index */
    ULONG   Ch21Wp;                         /* downlink TRE write index */
    ULONG   CmdDone;                        /* count of command completions */
    ULONG   RxPackets;
    BUS_INTERFACE_STANDARD BusIf;
    BOOLEAN BusIfValid;
    /* Phase 2e */
    WDFCOMMONBUFFER TxBuffer;
    PUCHAR  TxVa;
    ULONG64 TxLa;
    ULONG   Ch20Queued, Ch20Done, CtrlSlot;
    BOOLEAN WlfwFound;
    ULONG   WlfwNode, WlfwPort;
    USHORT  QmiTxnId, QmiRespTxn, QmiRespMsg;
    BOOLEAN QmiRespReady;
    ULONG   QmiRespLen, QmiLastError;
    UCHAR   QmiResp[4096];
    UCHAR   QmiTx[7200];
    ULONG   IndFlags;
    UCHAR   MemReqInd[1500];
    ULONG   MemReqLen;
    ULONG   MemCount;
    WDFCOMMONBUFFER MemBuf[QC_MAX_MEM_SEG];
    ULONG64 MemLa[QC_MAX_MEM_SEG];
    ULONG   MemSize[QC_MAX_MEM_SEG], MemType[QC_MAX_MEM_SEG], MemAllocSize[QC_MAX_MEM_SEG];
    WDFCOMMONBUFFER M3Buf;
    ULONG   M3Size;
    ULONG   ChipId, BoardId;
    UCHAR   DynDdr, NumPhy, SingleChipMlo;
    /* Phase 3a */
    WDFCOMMONBUFFER CeBuf, CeRxBuf, CeTxBuf;
    PUCHAR  CeVa, CeRxVa, CeTxVa;
    ULONG64 CeLa, CeRxLa, CeTxLa;
    QC_SRNG Ring[7];
    USHORT  SlotBuf[2][512];
    ULONG   TxSlot;
    UCHAR   HtcCtl[256];
    ULONG   HtcCtlLen;
    BOOLEAN HtcCtlReady;
    ULONG   HtcCredits, WmiEp, WmiCredits, WmiEvents, HtcOther;
    BOOLEAN WmiSvcReady;
    UCHAR   HtcSeq[8];
    /* Phase 3b */
    ULONG   SvcBm[32], SvcExtBm[4], SvcExt2Bm[16];
    ULONG   NumRfChains, TargetCapFlags;
    BOOLEAN Ext2Ready, WmiReady, MhiSysErr;      /* MhiSysErr: firmware reported SYS_ERR (crashed) */
    UCHAR   MacAddr[6];
    /* Phase 3c */
    QC_SRNG Dp[24];
    WDFCOMMONBUFFER DpBuf[24], LinkBank[3], SptBuf;
    ULONG   DpCount, CmemBase;
    /* RDDM crash dump */
    WDFCOMMONBUFFER RddmSeg[16], RddmVec;
    ULONG   RddmSegs;
    /* Phase 3d */
    ULONG   PdevId, ScanEvents, MgmtRx, NumBss;
    BOOLEAN ScanDone, HwModeResp;
    UCHAR   Bss[64][6];
    /* Phase 3d.1 rx datapath */
    WDFCOMMONBUFFER RxRingBuf, RxDataBuf, MonDataBuf;
    PUCHAR  RxRingVa;
    ULONG64 RxRingLa;
    QC_LRING LRing[6];
    ULONG   HttEp, HttVerMajor, HttVerMinor, HttRx, MonStatusUsed, RxdmaErr;
    BOOLEAN RxSetupDone;
    /* Phase 4a join */
    BOOLEAN TgtFound, PeerMapped, VdevStartResp, AuthRx, AssocRx, Deauth;
    UCHAR   TgtBssid[6], TgtRsn[64];
    ULONG   TgtFreq, TgtBcnInt, TgtCap, TgtRsnLen, PeerId, VdevStartStatus;
    LONG    TgtRssi;
    ULONG   AuthAlg, AuthSeq, AuthStatus, AssocStatus, Aid, TxSeq, MgmtDesc, MgmtComplStatus, MgmtAckRssi;
    WDFCOMMONBUFFER MgmtBuf;
    /* Phase 4b */
    WDFCOMMONBUFFER QDescBuf, QDescOld[16];
    ULONG   QDescGen;
    PUCHAR  RxDataVa;
    ULONG64 RxDataLa;
    ULONG   RxFrames, RxExc, RxBadVa, RxWbmRel, EapolRx, EapolLen;
    ULONG   Kickouts, DropFrag, DropLen, DropDecap, DropOwn, DropNdis, DropFilt, WbmSrc[8], WbmRet, TxRel[16];
    UCHAR   Eapol[256];
    BOOLEAN PeerAssocConf;
    /* Phase 4c */
    WDFCOMMONBUFFER TxBuf;
    ULONG   TxDesc, TxCompl, TxLastStatus, HwPeerId, AstHash, KeyStatus;
    BOOLEAN BankDone, KeyDone, DhcpOffer;
    BOOLEAN RouterIpKnown, ArpReply;
    UCHAR   RouterMac[6], RouterIp[4], MyIpGuess[4];
    ULONG   ArpRx, UniIpRx;
    BOOLEAN HostIpKnown, McastPeerMode, RouterBoxKnown;
    /* Phase 5 NDIS + connection manager */
    NDIS_HANDLE NdisHandle;
    WDFDEVICE WdfDev;
    NDIS_HANDLE NblPool;
    PNET_BUFFER_LIST RxNbl;
    PMDL    RxMdl;
    PUCHAR  RxNdisBuf;
    UCHAR   TxScratch[2048];
    KSPIN_LOCK TxQLock;
    PNET_BUFFER_LIST TxQHead, TxQTail;
    KEVENT  WorkEvent, PauseEvent;
    PKTHREAD WorkerThread;
    volatile BOOLEAN StopReq, Paused, PauseAcked, NdisRunning;
    BOOLEAN LinkUp, Joined, KeysInstalled, HaveM1, SnonceValid, RadioOk, FwDead, InRxPoll, PeerDeleted, VdevStopped;
    ULONG   PacketFilter, McastCount, JoinT0, EapolQn, EapolQLen[4], DhcpLogged, DhcpShimCount, RxDropped, TxStall, TxRingFull, TxNotAcked;
    UCHAR   McastList[32][6], EapolQ[4][256], OurRsn[32], Pmk[32], Snonce[32], Anonce[32], Ptk[48], PtkNew[48];
    ULONG   OurRsnLen, TgtDtim, LastBeaconMs, BeaconsSeen, BmissT;
    /* Phase 6: HT/VHT */
    ULONG   HtOn, VhtOn, FwHtCap, FwVhtCap, TgtHtCapLen, TgtVhtCapLen, TgtHtOpLen, TgtVhtOpLen, ChanCenter, ChanBw, PhyMode, AssocCap, AddbaQn;
    BOOLEAN TgtWmm;
    UCHAR   TgtHtCap[26], TgtVhtCap[12], TgtHtOp[22], TgtVhtOp[5], AddbaQ[4][3];
    /* 802.11ax (HE): firmware 5 GHz caps from SERVICE_READY_EXT MAC_PHY_CAPABILITIES, the AP's HE cap/op elements */
    ULONG   HeOn, FwHeOk, FwHeMac[2], FwHePhy[3], FwHeMcs, FwHePpet[10], TgtHeCapLen, TgtHeOpLen;
    ULONG   HeTried, HeKeysOk, HeDisable;          /* HE fallback: a failed HE connect disables HE until the driver reloads */
    UCHAR   TgtHeCap[64], TgtHeOp[16], OurHeCap[64];
    ULONG   OurHeCapLen;
    UCHAR   AddbaReq[8][8];
    ULONG   AddbaReqN, BaSessions, BaTidMask, DelbaN, DelbaTid[8], ReoCmds, ReoStatus;
    LONG    LastRssi;
    ULONG64 XmitOk, XmitErr, XmitBytes, XmitUcast, XmitMcast, RcvOk, RcvBytes, RcvUcast, RcvMcast;
    UCHAR   RouterBoxMac[6];
    UCHAR   HostMac[6], HostIp[4];
    /* WDI */
    BOOLEAN WdiMode; PVOID Wdi; volatile LONG WdiScanReq; PQC_BSS_ENTRY BssTab; KSPIN_LOCK BssLock;
    CHAR    TgtSsid[33]; ULONG TgtSsidLen; UCHAR WantBssid[6]; BOOLEAN WantBssidSet; ULONG JoinWdiStatus;
    UCHAR   AssocReqBody[512], AssocRespBody[512]; ULONG AssocReqLen, AssocRespLen;
    QC_CONNECT_REQ ConnReq; volatile LONG WdiConnReq, WdiDiscReq, WdiKeyReq; USHORT WdiDiscReason;
    ULONG   LastApRxMs, BmissProbes, ApProbeRespMs;
    BOOLEAN Suspended;                         /* SET_POWER_STATE Dx: worker stopped, chip reset */
    BOOLEAN KeyReqGroup, KeyReqOk; ULONG KeyReqIdx, KeyReqLen, KeyReqMark; UCHAR KeyReqKey[32]; KEVENT KeyReqEvent; FAST_MUTEX KeyReqMutex;
} DEVICE_CONTEXT, *PDEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DEVICE_CONTEXT, QcGetContext)
static VOID QcCfgRead(_In_ PDEVICE_CONTEXT Ctx, PVOID buf, ULONG off, ULONG len);
static VOID QcCfgWrite(_In_ PDEVICE_CONTEXT Ctx, PVOID buf, ULONG off, ULONG len);

DRIVER_INITIALIZE DriverEntry;
static VOID QcLog(_In_z_ _Printf_format_string_ PCSTR Format, ...);
static KMUTEX g_QcLogMutex;
static LONG g_QcLogInit;
static LONG g_QcLogDropped;
static ULONG g_QcLogLines;                    /* under g_QcLogMutex */
/* FILE_RENAME_INFORMATION lives in ntifs.h; same layout */
typedef struct _QC_RENAME_INFO { BOOLEAN ReplaceIfExists; HANDLE RootDirectory; ULONG FileNameLength; WCHAR FileName[1]; } QC_RENAME_INFO, *PQC_RENAME_INFO;
#define QC_LOG_MAX (8LL * 1024 * 1024)       /* probe.log rolls to probe.old.log past 8 MB: at most ~16 MB on disk */
#if DBG
#define QC_STAT_MS 5000                      /* periodic link/data-path summary while connected */
#define QC_IDLE_MS 10000                     /* "alive, not connected" */
#else
#define QC_STAT_MS 60000
#define QC_IDLE_MS 60000
#endif

VOID QcLogX(_In_z_ _Printf_format_string_ PCSTR Format, ...)
{
    CHAR line[480];
    va_list args;
    va_start(args, Format);
    RtlStringCbVPrintfA(line, sizeof(line), Format, args);
    va_end(args);
    QcLog("%s", line);
}

/* ---------- logging to C:\QcProbe\probe.log ---------- */

static VOID QcLog(_In_z_ _Printf_format_string_ PCSTR Format, ...)
{
    CHAR line[768];
    va_list args;
    NTSTATUS status;
    size_t len = 0;
    UNICODE_STRING dirName, fileName;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    HANDLE h;

    {
        LARGE_INTEGER st, lt;
        TIME_FIELDS tf;
        size_t pre = 0;
        KeQuerySystemTime(&st);
        ExSystemTimeToLocalTime(&st, &lt);
        RtlTimeToTimeFields(&lt, &tf);
        RtlStringCbPrintfA(line, sizeof(line), "%02u:%02u:%02u.%03u [%04X] ", tf.Hour, tf.Minute, tf.Second, tf.Milliseconds,
                           (ULONG)(ULONG_PTR)PsGetCurrentThreadId() & 0xFFFF);
        RtlStringCbLengthA(line, sizeof(line), &pre);
        va_start(args, Format);
        status = RtlStringCbVPrintfA(line + pre, sizeof(line) - pre - 2, Format, args);
        va_end(args);
    }
    if (!NT_SUCCESS(status) && status != STATUS_BUFFER_OVERFLOW) {
        return;
    }
    RtlStringCbCatA(line, sizeof(line), "\r\n");
    RtlStringCbLengthA(line, sizeof(line), &len);

    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL, "QcProbe: %s", line);

    /* file I/O only at PASSIVE_LEVEL with APCs enabled: synchronous Zw* I/O completes through an APC, and a caller
       inside a guarded region (or holding a lock that disables APCs) would wait forever */
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || KeAreAllApcsDisabled()) {
        return;
    }

    /* Make sure the folder exists. */
    RtlInitUnicodeString(&dirName, L"\\??\\C:\\QcProbe");
    InitializeObjectAttributes(&oa, &dirName, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    status = ZwCreateFile(&h, FILE_LIST_DIRECTORY | SYNCHRONIZE, &oa, &iosb, NULL,
                          FILE_ATTRIBUTE_DIRECTORY, FILE_SHARE_READ | FILE_SHARE_WRITE,
                          FILE_OPEN_IF, FILE_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0);
    if (NT_SUCCESS(status)) {
        ZwClose(h);
    }

    RtlInitUnicodeString(&fileName, L"\\??\\C:\\QcProbe\\probe.log");
    InitializeObjectAttributes(&oa, &fileName, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    /* serialize writers (worker thread, NDIS/WDI callbacks): concurrent opens used to drop lines */
    if (InterlockedCompareExchange(&g_QcLogInit, 1, 0) == 0) { KeInitializeMutex(&g_QcLogMutex, 0); InterlockedExchange(&g_QcLogInit, 2); }
    while (g_QcLogInit != 2) { LARGE_INTEGER d; d.QuadPart = -10000; KeDelayExecutionThread(KernelMode, FALSE, &d); }
    {
        LARGE_INTEGER to;
        to.QuadPart = -10000LL * 300;                         /* never let logging stall a driver thread */
        if (KeWaitForSingleObject(&g_QcLogMutex, Executive, KernelMode, FALSE, &to) != STATUS_SUCCESS) {
            InterlockedIncrement(&g_QcLogDropped);            /* reported by the next writer that gets the mutex */
            return;
        }
    }
    {
        int attempt;
        for (attempt = 0; attempt < 5; attempt++) {
            status = ZwCreateFile(&h, FILE_APPEND_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                                  FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN_IF,
                                  FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
            if (status != STATUS_SHARING_VIOLATION) break;
            { LARGE_INTEGER d; d.QuadPart = -20000; KeDelayExecutionThread(KernelMode, FALSE, &d); }
        }
    }
    if (NT_SUCCESS(status)) {
        LONG dropped = InterlockedExchange(&g_QcLogDropped, 0);
        if (dropped) {
            CHAR note[96];
            size_t nl = 0;
            RtlStringCbPrintfA(note, sizeof(note), "[log: %ld line(s) dropped - log mutex held > 300 ms]\r\n", dropped);
            RtlStringCbLengthA(note, sizeof(note), &nl);
            ZwWriteFile(h, NULL, NULL, NULL, &iosb, note, (ULONG)nl, NULL, NULL);
        }
        ZwWriteFile(h, NULL, NULL, NULL, &iosb, line, (ULONG)len, NULL, NULL);
        /* size cap: every 128 lines, a log past QC_LOG_MAX becomes probe.old.log (replacing the previous one) */
        if ((++g_QcLogLines & 127) == 0) {
            FILE_STANDARD_INFORMATION si;
            if (NT_SUCCESS(ZwQueryInformationFile(h, &iosb, &si, sizeof(si), FileStandardInformation)) &&
                si.EndOfFile.QuadPart > QC_LOG_MAX) {
                HANDLE hd;
                ZwClose(h); h = NULL;
                if (NT_SUCCESS(ZwCreateFile(&hd, DELETE | SYNCHRONIZE, &oa, &iosb, NULL, FILE_ATTRIBUTE_NORMAL,
                                            FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, FILE_OPEN,
                                            FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0))) {
                    static const WCHAR oldName[] = L"\\??\\C:\\QcProbe\\probe.old.log";
                    UCHAR rb[sizeof(QC_RENAME_INFO) + sizeof(oldName)];
                    PQC_RENAME_INFO ri = (PQC_RENAME_INFO)rb;
                    RtlZeroMemory(rb, sizeof(rb));
                    ri->ReplaceIfExists = TRUE;
                    ri->RootDirectory = NULL;
                    ri->FileNameLength = sizeof(oldName) - sizeof(WCHAR);
                    RtlCopyMemory(ri->FileName, oldName, ri->FileNameLength);
                    ZwSetInformationFile(hd, &iosb, ri, sizeof(rb), FileRenameInformation);
                    ZwClose(hd);
                }
            }
        }
        if (h) ZwClose(h);
    }
    KeReleaseMutex(&g_QcLogMutex, FALSE);
}

/* ---------- register access (mirrors ath12k_pci_read32 without MHI wakeup) ---------- */

static ULONG QcRead32(_In_ PDEVICE_CONTEXT Ctx, _In_ ULONG Offset)
{
    if (Offset < QC_WINDOW_START) {
        return READ_REGISTER_ULONG((PULONG)(Ctx->Bar0 + Offset));
    }

    {
        ULONG window = (Offset >> QC_WINDOW_VALUE_SHIFT) & QC_WINDOW_VALUE_MASK;
        WRITE_REGISTER_ULONG((PULONG)(Ctx->Bar0 + QC_WINDOW_REG_ADDRESS), QC_WINDOW_ENABLE_BIT | window);
        (VOID)READ_REGISTER_ULONG((PULONG)(Ctx->Bar0 + QC_WINDOW_REG_ADDRESS));   /* flush */
        return READ_REGISTER_ULONG((PULONG)(Ctx->Bar0 + QC_WINDOW_START + (Offset & QC_WINDOW_RANGE_MASK)));
    }
}

static const char *QcMhiStateStr(ULONG st)
{
    switch (st) {
    case 0: return "RESET";
    case 1: return "READY";
    case 2: return "M0";
    case 3: return "M1";
    case 4: return "M2";
    case 5: return "M3";
    case 6: return "M3_FAST";
    case 7: return "BHI";
    case 0xFF: return "SYS_ERR";
    default: return "?";
    }
}

static const char *QcEeStr(ULONG ee)
{
    static const char *names[] = { "PBL", "SBL", "AMSS", "RDDM", "WFW", "PTHRU", "EDL", "FP" };
    return (ee < 8) ? names[ee] : "?";
}

/* Phase 2a: read-only dump of the MHI/BHI state before any power-up or firmware load. */
static VOID QcDumpMhi(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG v, bhiOff, st, i;

    QcLog("--- MHI registers (BAR0 offset 0) ---");
    QcLog("MHIREGLEN = 0x%08X", QcRead32(Ctx, MHI_MHIREGLEN));
    QcLog("MHIVER    = 0x%08X", QcRead32(Ctx, MHI_MHIVER));
    v = QcRead32(Ctx, MHI_MHICFG);
    QcLog("MHICFG    = 0x%08X  (HW event rings=%lu event rings=%lu HW channels=%lu channels=%lu)",
          v, (v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF);
    QcLog("CHDBOFF   = 0x%08X", QcRead32(Ctx, MHI_CHDBOFF));
    QcLog("ERDBOFF   = 0x%08X", QcRead32(Ctx, MHI_ERDBOFF));
    bhiOff = QcRead32(Ctx, MHI_BHIOFF);
    QcLog("BHIOFF    = 0x%08X", bhiOff);
    QcLog("BHIEOFF   = 0x%08X", QcRead32(Ctx, MHI_BHIEOFF));
    QcLog("DEBUGOFF  = 0x%08X", QcRead32(Ctx, MHI_DEBUGOFF));
    v = QcRead32(Ctx, MHI_MHICTRL);
    QcLog("MHICTRL   = 0x%08X  (requested state=%s reset=%lu)", v, QcMhiStateStr((v >> 8) & 0xFF), (v >> 1) & 1);
    v = QcRead32(Ctx, MHI_MHISTATUS);
    st = (v >> 8) & 0xFF;
    QcLog("MHISTATUS = 0x%08X  (state=%s ready=%lu syserr=%lu)", v, QcMhiStateStr(st), v & 1, (v >> 2) & 1);

    if (bhiOff == 0 || bhiOff == 0xFFFFFFFF || bhiOff + 0x100 > Ctx->Bar0Length || bhiOff >= QC_WINDOW_START) {
        QcLog("BHI base not usable (0x%08X) - skipping BHI dump", bhiOff);
        return;
    }

    QcLog("--- BHI registers (BAR0 + 0x%X) ---", bhiOff);
    QcLog("BHI version = %lu.%lu", QcRead32(Ctx, bhiOff + BHI_VER_MAJOR), QcRead32(Ctx, bhiOff + BHI_VER_MINOR));
    v = QcRead32(Ctx, bhiOff + BHI_EXECENV);
    QcLog("EXECENV   = 0x%08X  (EE=%s)", v, QcEeStr(v));
    v = QcRead32(Ctx, bhiOff + BHI_STATUS);
    QcLog("STATUS    = 0x%08X  (status bits 31:30 = %lu: 0=reset 2=success 3=error)", v, (v >> 30) & 3);
    QcLog("ERRCODE   = 0x%08X", QcRead32(Ctx, bhiOff + BHI_ERRCODE));
    QcLog("SERIALNU  = 0x%08X", QcRead32(Ctx, bhiOff + BHI_SERIALNU));
    QcLog("NUMSEG    = 0x%08X", QcRead32(Ctx, bhiOff + BHI_NUMSEG));
    for (i = 0; i < 6; i++) {
        QcLog("MSMHWID[%lu] = 0x%08X", i, QcRead32(Ctx, bhiOff + BHI_MSMHWID(i)));
    }
}

static VOID QcWrite32(_In_ PDEVICE_CONTEXT Ctx, _In_ ULONG Offset, _In_ ULONG Value)
{
    if (Offset < QC_WINDOW_START) {
        WRITE_REGISTER_ULONG((PULONG)(Ctx->Bar0 + Offset), Value);
        return;
    }
    {   /* ath12k_pci_write32(): select window, then write within the 512 KB aperture */
        ULONG window = (Offset >> QC_WINDOW_VALUE_SHIFT) & QC_WINDOW_VALUE_MASK;
        WRITE_REGISTER_ULONG((PULONG)(Ctx->Bar0 + QC_WINDOW_REG_ADDRESS), QC_WINDOW_ENABLE_BIT | window);
        (VOID)READ_REGISTER_ULONG((PULONG)(Ctx->Bar0 + QC_WINDOW_REG_ADDRESS));
        WRITE_REGISTER_ULONG((PULONG)(Ctx->Bar0 + QC_WINDOW_START + (Offset & QC_WINDOW_RANGE_MASK)), Value);
    }
}

static VOID QcSleepMs(ULONG ms)
{
    LARGE_INTEGER t;
    t.QuadPart = -10000LL * ms;
    KeDelayExecutionThread(KernelMode, FALSE, &t);
}

static ULONG QcNowMs(VOID)
{
    LARGE_INTEGER freq, now = KeQueryPerformanceCounter(&freq);
    return (ULONG)((now.QuadPart * 1000) / freq.QuadPart);
}

/* Read up to MaxBytes of C:\QcProbe\fw\<name> into Dest. Returns bytes read, 0 on failure. */
static ULONG QcReadFirmware(_In_ PCWSTR Path, _Out_writes_bytes_(MaxBytes) PVOID Dest, _In_ ULONG MaxBytes,
                            _Out_ PULONGLONG FileSize)
{
    UNICODE_STRING name;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    FILE_STANDARD_INFORMATION fsi;
    HANDLE h;
    NTSTATUS status;
    ULONG toRead;

    *FileSize = 0;
    RtlInitUnicodeString(&name, Path);
    InitializeObjectAttributes(&oa, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    status = ZwCreateFile(&h, GENERIC_READ | SYNCHRONIZE, &oa, &iosb, NULL, FILE_ATTRIBUTE_NORMAL,
                          FILE_SHARE_READ, FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE,
                          NULL, 0);
    if (!NT_SUCCESS(status)) {
        QcLog("Firmware open failed 0x%08X", status);
        return 0;
    }
    status = ZwQueryInformationFile(h, &iosb, &fsi, sizeof(fsi), FileStandardInformation);
    if (NT_SUCCESS(status)) {
        *FileSize = (ULONGLONG)fsi.EndOfFile.QuadPart;
    }
    toRead = (*FileSize < MaxBytes) ? (ULONG)*FileSize : MaxBytes;
    status = ZwReadFile(h, NULL, NULL, NULL, &iosb, Dest, toRead, NULL, NULL);
    ZwClose(h);
    if (!NT_SUCCESS(status)) {
        QcLog("Firmware read failed 0x%08X", status);
        return 0;
    }
    return (ULONG)iosb.Information;
}

/*
 * Phase 2b: hand the first 512 KB of amss.bin (the SBL) to the chip's PBL over BHI,
 * exactly as Linux mhi_fw_load_bhi() does (fbc_download path), then watch what the chip does.
 * No host MHI context is set up yet, so the chip is expected to stop at SBL / READY.
 */
/* ---------- RDDM crash dump: mhi_rddm_prepare() / mhi_download_rddm_image() ---------- */

#define QC_RDDM_SIZE   0x780000            /* ath12k WCN7850 hw_params.rddm_size */

static VOID QcRddmPrepare(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG bhie = QcRead32(Ctx, MHI_BHIEOFF), i, nseg = QC_RDDM_SIZE / QC_SEG_LEN, seq;
    PULONG64 vec;
    ULONG64 vecLa;
    NTSTATUS st;
    for (i = 0x60; i <= 0x78; i += 4) QcWrite32(Ctx, bhie + i, 0);   /* clear BHIE RX registers */
    for (i = 0; i < nseg; i++) {
        if (Ctx->RddmSeg[i] == NULL) {
            st = WdfCommonBufferCreate(Ctx->DmaEnabler, QC_SEG_LEN, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->RddmSeg[i]);
            if (!NT_SUCCESS(st)) { Ctx->RddmSeg[i] = NULL; QcLog("RDDM segment %lu alloc failed 0x%08X - no crash dump", i, st); Ctx->RddmSegs = 0; return; }
        }
    }
    if (Ctx->RddmVec == NULL) {
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, 4096, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->RddmVec);
        if (!NT_SUCCESS(st)) { Ctx->RddmVec = NULL; Ctx->RddmSegs = 0; return; }
    }
    vec = (PULONG64)WdfCommonBufferGetAlignedVirtualAddress(Ctx->RddmVec);
    vecLa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->RddmVec).QuadPart;
    for (i = 0; i < nseg; i++) {
        RtlZeroMemory(WdfCommonBufferGetAlignedVirtualAddress(Ctx->RddmSeg[i]), QC_SEG_LEN);
        vec[2 * i] = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->RddmSeg[i]).QuadPart;
        vec[2 * i + 1] = QC_SEG_LEN;
    }
    KeMemoryBarrier();
    QcWrite32(Ctx, bhie + 0x64, (ULONG)(vecLa >> 32));
    QcWrite32(Ctx, bhie + 0x60, (ULONG)vecLa);
    QcWrite32(Ctx, bhie + 0x68, nseg * 16);
    seq = (QcNowMs() * 2654435761u) & 0x3FFFFFFF; if (seq == 0) seq = 1;
    QcWrite32(Ctx, bhie + 0x70, (QcRead32(Ctx, bhie + 0x70) & ~0x3FFFFFFFu) | seq);
    Ctx->RddmSegs = nseg;
    QcLog("RDDM armed: %lu x 512 KB segments, vector table 0x%llX", nseg, vecLa);
}

static VOID QcRddmCollect(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG bhie = QcRead32(Ctx, MHI_BHIEOFF), t0 = QcNowMs(), stv = 0, i;
    UNICODE_STRING name;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    HANDLE h;
    NTSTATUS st;
    if (Ctx->RddmSegs == 0) { QcLog("RDDM not armed"); return; }
    while (QcNowMs() - t0 < 8000) {
        stv = QcRead32(Ctx, bhie + 0x78);
        if ((stv >> 30) != 0) break;
        QcSleepMs(20);
    }
    QcLog("RDDM RXVECSTATUS 0x%08X after %lu ms (2 = transfer complete)", stv, QcNowMs() - t0);
    RtlInitUnicodeString(&name, L"\\??\\C:\\QcProbe\\rddm.bin");
    InitializeObjectAttributes(&oa, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    st = ZwCreateFile(&h, GENERIC_WRITE | SYNCHRONIZE, &oa, &iosb, NULL, FILE_ATTRIBUTE_NORMAL, 0, FILE_OVERWRITE_IF,
                      FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(st)) { QcLog("rddm.bin create failed 0x%08X", st); return; }
    for (i = 0; i < Ctx->RddmSegs; i++) {
        ZwWriteFile(h, NULL, NULL, NULL, &iosb, WdfCommonBufferGetAlignedVirtualAddress(Ctx->RddmSeg[i]), QC_SEG_LEN, NULL, NULL);
    }
    ZwClose(h);
    QcLog("RDDM dump written to C:\\QcProbe\\rddm.bin (%lu bytes)", Ctx->RddmSegs * QC_SEG_LEN);
}

/* ---------- ath12k_pci_sw_reset(ab, power_on=true), WCN7850 register values ---------- */
#define PCIE_SOC_GLOBAL_RESET        0x3008
#define WLAON_WARM_SW_ENTRY          0x01F80504
#define WLAON_SOC_RESET_CAUSE_REG    0x01F8060C
#define PCIE_Q6_COOKIE_ADDR          0x01F80500
#define PCIE_PCIE_PARF_LTSSM         0x01E081B0
#define PARM_LTSSM_VALUE             0x111
#define GCC_GCC_PCIE_HOT_RST         0x01E40304   /* hal_wcn7850.c */
#define GCC_GCC_PCIE_HOT_RST_VAL     0x10
#define PCIE_PCIE_INT_ALL_CLEAR      0x01E08228
#define WLAON_QFPROM_PWR_CTRL_REG    0x01F8031C
#define QFPROM_PWR_CTRL_VDD4BLOW     0x4
#define PCIE_TXVECDB                 0x360
#define PCIE_TXVECSTATUS             0x368
#define PCIE_RXVECDB                 0x394
#define PCIE_RXVECSTATUS             0x39C
#define BHI_INTVEC                   0x20

static BOOLEAN QcSwReset(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG v, i, t0, bhiOff;
    QcLog("--- SW reset (ath12k_pci_sw_reset, power_on) ---");

    /* ath12k_pci_enable_ltssm() */
    v = QcRead32(Ctx, PCIE_PCIE_PARF_LTSSM);
    for (i = 0; v != PARM_LTSSM_VALUE && i < 5; i++) {
        if (v == 0xFFFFFFFF) QcSleepMs(5);
        QcWrite32(Ctx, PCIE_PCIE_PARF_LTSSM, PARM_LTSSM_VALUE);
        v = QcRead32(Ctx, PCIE_PCIE_PARF_LTSSM);
    }
    QcLog("LTSSM = 0x%X", v);
    v = QcRead32(Ctx, GCC_GCC_PCIE_HOT_RST) | GCC_GCC_PCIE_HOT_RST_VAL;
    QcWrite32(Ctx, GCC_GCC_PCIE_HOT_RST, v);
    QcLog("PCIE_HOT_RST = 0x%X", QcRead32(Ctx, GCC_GCC_PCIE_HOT_RST));
    QcSleepMs(5);

    /* ath12k_pci_clear_all_intrs() */
    QcWrite32(Ctx, PCIE_PCIE_INT_ALL_CLEAR, 0xFFFFFFFF);

    /* ath12k_pci_set_wlaon_pwr_ctrl() */
    v = QcRead32(Ctx, WLAON_QFPROM_PWR_CTRL_REG) & ~QFPROM_PWR_CTRL_VDD4BLOW;
    QcWrite32(Ctx, WLAON_QFPROM_PWR_CTRL_REG, v);

    /* ath12k_mhi_clear_vector() */
    QcWrite32(Ctx, PCIE_TXVECDB, 0);
    QcWrite32(Ctx, PCIE_TXVECSTATUS, 0);
    QcWrite32(Ctx, PCIE_RXVECDB, 0);
    QcWrite32(Ctx, PCIE_RXVECSTATUS, 0);

    /* ath12k_pci_clear_dbg_registers() */
    QcLog("Q6 cookie = 0x%08X, WLAON_WARM_SW_ENTRY = 0x%08X", QcRead32(Ctx, PCIE_Q6_COOKIE_ADDR),
          QcRead32(Ctx, WLAON_WARM_SW_ENTRY));
    QcSleepMs(10);
    QcWrite32(Ctx, WLAON_WARM_SW_ENTRY, 0);
    QcSleepMs(10);
    QcLog("WLAON_WARM_SW_ENTRY after clear = 0x%08X, SOC reset cause = 0x%08X (read-clear)",
          QcRead32(Ctx, WLAON_WARM_SW_ENTRY), QcRead32(Ctx, WLAON_SOC_RESET_CAUSE_REG));

    /* ath12k_pci_soc_global_reset() */
    v = QcRead32(Ctx, PCIE_SOC_GLOBAL_RESET);
    QcWrite32(Ctx, PCIE_SOC_GLOBAL_RESET, v | 1);
    (VOID)QcRead32(Ctx, PCIE_SOC_GLOBAL_RESET);
    QcSleepMs(10);
    QcWrite32(Ctx, PCIE_SOC_GLOBAL_RESET, v & ~1u);
    (VOID)QcRead32(Ctx, PCIE_SOC_GLOBAL_RESET);
    QcSleepMs(10);
    v = QcRead32(Ctx, PCIE_SOC_GLOBAL_RESET);
    QcLog("SOC_GLOBAL_RESET done, reg = 0x%08X", v);
    if (v == 0xFFFFFFFF) { QcLog("Link down after global reset - aborting"); return FALSE; }

    /* ath12k_mhi_set_mhictrl_reset() */
    QcLog("MHISTATUS after global reset = 0x%08X", QcRead32(Ctx, MHI_MHISTATUS));
    QcWrite32(Ctx, MHI_MHICTRL, 0x2);
    QcSleepMs(10);

    /* mhi_async_power_up(): BHI_INTVEC = 0, then wait for EE PBL */
    bhiOff = QcRead32(Ctx, MHI_BHIOFF);
    QcWrite32(Ctx, bhiOff + BHI_INTVEC, 0);
    t0 = QcNowMs();
    while (QcNowMs() - t0 < 2000 && QcRead32(Ctx, bhiOff + BHI_EXECENV) != 0) QcSleepMs(10);
    QcLog("After reset: EE=%s MHICTRL=0x%08X MHISTATUS=0x%08X (%lu ms)",
          QcEeStr(QcRead32(Ctx, bhiOff + BHI_EXECENV)), QcRead32(Ctx, MHI_MHICTRL),
          QcRead32(Ctx, MHI_MHISTATUS), QcNowMs() - t0);
    return TRUE;
}

static BOOLEAN QcBhiLoadSbl(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG bhiOff = QcRead32(Ctx, MHI_BHIOFF);
    ULONG ee = QcRead32(Ctx, bhiOff + BHI_EXECENV);
    ULONG mhist = QcRead32(Ctx, MHI_MHISTATUS);
    PHYSICAL_ADDRESS la;
    PVOID va;
    ULONG got, session, st, t0;
    ULONGLONG fileSize;

    QcLog("--- Phase 2b: BHI SBL load ---");
    if (ee != 0) {
        QcLog("EE is %s, not PBL - chip already past PBL, skipping BHI load (power-cycle the PC to retry)", QcEeStr(ee));
        return FALSE;
    }
    if (Ctx->SblBuffer == NULL) {
        QcLog("No DMA buffer - skipping");
        return FALSE;
    }

    va = WdfCommonBufferGetAlignedVirtualAddress(Ctx->SblBuffer);
    la = WdfCommonBufferGetAlignedLogicalAddress(Ctx->SblBuffer);
    RtlZeroMemory(va, QC_SBL_SIZE);

    got = QcReadFirmware(L"\\??\\C:\\QcProbe\\fw\\amss.bin", va, QC_SBL_SIZE, &fileSize);
    QcLog("amss.bin size=%llu, loaded %lu bytes into DMA buffer at logical 0x%llX", fileSize, got,
          (ULONGLONG)la.QuadPart);
    if (got == 0 || ((PUCHAR)va)[0] != 0x7F || ((PUCHAR)va)[1] != 'E') {
        if (got == 0) QcLog("RESULT: C:\\QcProbe\\fw\\amss.bin missing - run Get-Firmware.ps1");
        else QcLog("RESULT: C:\\QcProbe\\fw\\amss.bin (%llu bytes) is not firmware (expected a ~6 MB ELF file; a ~7 KB file is a web page"
                   " saved by mistake) - run Get-Firmware.ps1 again", fileSize);
        return FALSE;
    }

    session = ((ULONG)KeQueryPerformanceCounter(NULL).LowPart & 0x3FFFFFFF) | 1;
    QcLog("Writing BHI: status=0 addr=0x%llX size=%lu txdb(session)=0x%08X", (ULONGLONG)la.QuadPart, got, session);
    QcWrite32(Ctx, bhiOff + BHI_STATUS, 0);
    QcWrite32(Ctx, bhiOff + BHI_IMGADDR_HIGH, (ULONG)(la.QuadPart >> 32));
    QcWrite32(Ctx, bhiOff + BHI_IMGADDR_LOW, (ULONG)(la.QuadPart & 0xFFFFFFFF));
    QcWrite32(Ctx, bhiOff + BHI_IMGSIZE, got);
    QcWrite32(Ctx, bhiOff + BHI_IMGTXDB, session);

    t0 = QcNowMs();
    st = 0;
    while (QcNowMs() - t0 < 10000) {
        st = (QcRead32(Ctx, bhiOff + BHI_STATUS) >> 30) & 3;
        if (st != 0) {
            break;
        }
        QcSleepMs(10);
    }
    QcLog("BHI transfer status after %lu ms: %lu (%s)", QcNowMs() - t0, st,
          st == 2 ? "SUCCESS" : st == 3 ? "ERROR" : "TIMEOUT");
    if (st != 2) {
        QcLog("ERRCODE=0x%08X ERRDBG1=0x%08X ERRDBG2=0x%08X ERRDBG3=0x%08X",
              QcRead32(Ctx, bhiOff + BHI_ERRCODE), QcRead32(Ctx, bhiOff + BHI_ERRDBG1),
              QcRead32(Ctx, bhiOff + BHI_ERRDBG2), QcRead32(Ctx, bhiOff + BHI_ERRDBG3));
    }

    if (st != 2) {
        return FALSE;
    }
    /* Brief settle: wait up to 2 s for SBL + READY */
    t0 = QcNowMs();
    while (QcNowMs() - t0 < 2000) {
        ee = QcRead32(Ctx, bhiOff + BHI_EXECENV);
        mhist = QcRead32(Ctx, MHI_MHISTATUS);
        if (ee == 1 && (mhist & 1)) break;
        QcSleepMs(20);
    }
    QcLog("After BHI: EE=%s MHISTATUS=0x%08X (%s)", QcEeStr(ee), mhist, QcMhiStateStr((mhist >> 8) & 0xFF));
    return (ee == 1);
}

static VOID QcWriteDb(_In_ PDEVICE_CONTEXT Ctx, _In_ ULONG Off, _In_ ULONG64 Val)
{
    /* mhi_write_db(): upper dword at +4 first, then lower dword at +0 */
    QcWrite32(Ctx, Off + 4, (ULONG)(Val >> 32));
    QcWrite32(Ctx, Off, (ULONG)(Val & 0xFFFFFFFF));
}

static const char *QcEvTypeStr(ULONG t)
{
    switch (t) {
    case 0x20: return "STATE_CHANGE";
    case 0x21: return "CMD_COMPLETION";
    case 0x22: return "TX";
    case 0x40: return "EE";
    case 0x48: return "TSYNC";
    case 0x50: return "BW_REQ";
    default:   return "?";
    }
}

static VOID QcHandleTxEvent(_In_ PDEVICE_CONTEXT Ctx, _In_ PMHI_EL e, _In_ ULONG tMs);
static VOID QcQrtrRx(_In_ PDEVICE_CONTEXT Ctx, _In_reads_bytes_(len) PUCHAR buf, _In_ ULONG len, _In_ ULONG tMs);
static VOID QcQmiBringup(_In_ PDEVICE_CONTEXT Ctx);
static VOID QcPhase3(_In_ PDEVICE_CONTEXT Ctx);

static ULONG QcEvRingElements(ULONG ring) { return ring == 0 ? QC_EV0_ELEMENTS : QC_EV1_ELEMENTS; }
static ULONG QcEvRingOff(ULONG ring)      { return ring == 0 ? CB_EV0_RING : CB_EV1_RING; }

/* Drain new events from one event ring (polled; no interrupt connected yet), log them, recycle the slots. */
static ULONG QcProcessEvRing(_In_ PDEVICE_CONTEXT Ctx, _In_ ULONG ring, _In_ ULONG tMs)
{
    PMHI_CTXT er = (PMHI_CTXT)(Ctx->CtrlVa + CB_ER_CTXT) + ring;
    ULONG n = QcEvRingElements(ring);
    ULONG64 base = Ctx->CtrlLa + QcEvRingOff(ring);
    PMHI_EL els = (PMHI_EL)(Ctx->CtrlVa + QcEvRingOff(ring));
    ULONG64 devRp;
    ULONG devIdx, count = 0;

    KeMemoryBarrier();
    devRp = er->Rp;
    if (devRp < base || devRp >= base + (ULONG64)n * QC_EL_SIZE) {
        QcLog("t+%5lu ms: ev ring %lu: device rp 0x%llX out of range", tMs, ring, devRp);
        return 0;
    }
    devIdx = (ULONG)((devRp - base) / QC_EL_SIZE);

    while (Ctx->EvLocalRp[ring] != devIdx && count < n) {
        PMHI_EL e = &els[Ctx->EvLocalRp[ring]];
        ULONG type = (e->Dw1 >> 16) & 0xFF;
        ULONG hi = (e->Dw0 >> 24) & 0xFF;
        if (type == 0x20) {
            QcLog("t+%5lu ms: ev%lu[%lu] STATE_CHANGE -> %s", tMs, ring, Ctx->EvLocalRp[ring], QcMhiStateStr(hi));
            if (hi == 0xFF) Ctx->MhiSysErr = TRUE;
        } else if (type == 0x40) {
            QcLog("t+%5lu ms: ev%lu[%lu] EE -> %s", tMs, ring, Ctx->EvLocalRp[ring], QcEeStr(hi));
        } else if (type == 0x21) {
            QcLog("t+%5lu ms: ev%lu[%lu] CMD_COMPLETION code=%lu (1=success) cmd_tre=0x%llX", tMs, ring,
                  Ctx->EvLocalRp[ring], hi, e->Ptr);
            Ctx->CmdDone++;
        } else if (type == 0x22) {
            QcHandleTxEvent(Ctx, e, tMs);
        } else {
            QcLog("t+%5lu ms: ev%lu[%lu] type=0x%02X (%s) ptr=0x%llX dw0=0x%08X dw1=0x%08X", tMs, ring,
                  Ctx->EvLocalRp[ring], type, QcEvTypeStr(type), e->Ptr, e->Dw0, e->Dw1);
        }
        Ctx->EvLocalRp[ring] = (Ctx->EvLocalRp[ring] + 1) % n;
        count++;
    }

    if (count) {
        /* Give the consumed slots back: advance wp by count elements and ring the event doorbell. */
        ULONG64 wpIdx = (er->Wp - base) / QC_EL_SIZE;
        wpIdx = (wpIdx + count) % n;
        er->Wp = base + wpIdx * QC_EL_SIZE;
        KeMemoryBarrier();
        QcWriteDb(Ctx, QcRead32(Ctx, MHI_ERDBOFF) + 8 * ring, er->Wp);
    }
    return count;
}

static VOID QcPollEvents(_In_ PDEVICE_CONTEXT Ctx, _In_ ULONG t0)
{
    ULONG r;
    for (r = 0; r < QC_NUM_EV_RINGS; r++) {
        QcProcessEvRing(Ctx, r, QcNowMs() - t0);
    }
}

/* mhi_init_dev_ctxt() + mhi_init_mmio() + the event-ring part of mhi_ready_state_transition(), then M0. */
static BOOLEAN QcMhiReadyToM0(_In_ PDEVICE_CONTEXT Ctx)
{
    PMHI_CTXT chan, er, cmd;
    ULONG i, v, t0, erdb, chdb;

    QcLog("--- Phase 2c: MHI context setup, READY -> M0 ---");
    if (Ctx->CtrlBuffer == NULL) {
        QcLog("No control buffer - aborting");
        return FALSE;
    }
    Ctx->CtrlVa = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->CtrlBuffer);
    Ctx->CtrlLa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->CtrlBuffer).QuadPart;
    if (Ctx->CtrlLa & 0xFFF) {
        QcLog("Control buffer not page aligned (0x%llX) - aborting", Ctx->CtrlLa);
        return FALSE;
    }
    RtlZeroMemory(Ctx->CtrlVa, CB_SIZE);
    Ctx->CmdWp = 0; Ctx->CmdDone = 0; Ctx->RxPackets = 0; Ctx->Ch20Wp = 0; Ctx->Ch21Wp = 0;
    QcLog("Control buffer at logical 0x%llX", Ctx->CtrlLa);

    /* Channel contexts: all DISABLED (0). Only 20/21 (IPCR) carry real config. */
    chan = (PMHI_CTXT)(Ctx->CtrlVa + CB_CHAN_CTXT);
    for (i = 0; i < QC_MAX_CHAN; i++) {
        ULONG brst = 0, type = 0, eri = 0;
        if (i == 20) { brst = 2; type = 1; eri = 1; }      /* DMA_TO_DEVICE,   MHI_DB_BRST_DISABLE */
        if (i == 21) { brst = 2; type = 2; eri = 1; }      /* DMA_FROM_DEVICE */
        chan[i].Dw0 = (brst << 8);                         /* chstate=DISABLED(0) | brstmode | pollcfg=0 */
        chan[i].Dw1 = type;
        chan[i].Dw2 = eri;
    }

    /* Event ring contexts */
    er = (PMHI_CTXT)(Ctx->CtrlVa + CB_ER_CTXT);
    for (i = 0; i < QC_NUM_EV_RINGS; i++) {
        ULONG64 base = Ctx->CtrlLa + QcEvRingOff(i);
        ULONG64 len = (ULONG64)QcEvRingElements(i) * QC_EL_SIZE;
        er[i].Dw0 = (i == 0 ? 0 : 1) << 16;                 /* INTMODT = irq_moderation_ms */
        er[i].Dw1 = 1;                                      /* MHI_ER_TYPE_VALID */
        er[i].Dw2 = (i == 0 ? 1 : 2);                       /* msivec = .irq */
        er[i].RBase = base;
        er[i].RLen = len;
        er[i].Rp = base;
        er[i].Wp = base;
        Ctx->EvLocalRp[i] = 0;
    }

    /* Command ring context */
    cmd = (PMHI_CTXT)(Ctx->CtrlVa + CB_CMD_CTXT);
    cmd->RBase = Ctx->CtrlLa + CB_CMD_RING;
    cmd->RLen = (ULONG64)QC_CMD_ELEMENTS * QC_EL_SIZE;
    cmd->Rp = cmd->RBase;
    cmd->Wp = cmd->RBase;
    KeMemoryBarrier();

    /* Wait for RESET bit clear and READY set (already observed READY after BHI) */
    t0 = QcNowMs();
    while (QcNowMs() - t0 < 2000) {
        if (!(QcRead32(Ctx, MHI_MHICTRL) & 2) && (QcRead32(Ctx, MHI_MHISTATUS) & 1)) break;
        QcSleepMs(25);
    }
    v = QcRead32(Ctx, MHI_MHISTATUS);
    QcLog("Before MMIO init: MHICTRL=0x%08X MHISTATUS=0x%08X (%s)", QcRead32(Ctx, MHI_MHICTRL), v, QcMhiStateStr((v >> 8) & 0xFF));
    if (!(v & 1)) {
        QcLog("Device not READY - aborting");
        return FALSE;
    }

    chdb = QcRead32(Ctx, MHI_CHDBOFF);
    erdb = QcRead32(Ctx, MHI_ERDBOFF);

    /* mhi_init_mmio() register table */
    QcWrite32(Ctx, MHI_CCABAP_HIGHER, (ULONG)((Ctx->CtrlLa + CB_CHAN_CTXT) >> 32));
    QcWrite32(Ctx, MHI_CCABAP_LOWER,  (ULONG)(Ctx->CtrlLa + CB_CHAN_CTXT));
    QcWrite32(Ctx, MHI_ECABAP_HIGHER, (ULONG)((Ctx->CtrlLa + CB_ER_CTXT) >> 32));
    QcWrite32(Ctx, MHI_ECABAP_LOWER,  (ULONG)(Ctx->CtrlLa + CB_ER_CTXT));
    QcWrite32(Ctx, MHI_CRCBAP_HIGHER, (ULONG)((Ctx->CtrlLa + CB_CMD_CTXT) >> 32));
    QcWrite32(Ctx, MHI_CRCBAP_LOWER,  (ULONG)(Ctx->CtrlLa + CB_CMD_CTXT));
    QcWrite32(Ctx, MHI_CTRLBASE_HIGHER, 0);              /* iova_start = 0 */
    QcWrite32(Ctx, MHI_CTRLBASE_LOWER, 0);
    QcWrite32(Ctx, MHI_DATABASE_HIGHER, 0);
    QcWrite32(Ctx, MHI_DATABASE_LOWER, 0);
    QcWrite32(Ctx, MHI_CTRLLIMIT_HIGHER, 0);             /* iova_stop: all our buffers are below 4 GB */
    QcWrite32(Ctx, MHI_CTRLLIMIT_LOWER, 0xFFFFFFFF);
    QcWrite32(Ctx, MHI_DATALIMIT_HIGHER, 0);
    QcWrite32(Ctx, MHI_DATALIMIT_LOWER, 0xFFFFFFFF);
    v = QcRead32(Ctx, MHI_MHICFG);
    v = (v & ~0x00FF0000) | (QC_NUM_EV_RINGS << 16);     /* NER  = total_ev_rings */
    v = (v & ~0xFF000000);                               /* NHWER = 0 */
    QcWrite32(Ctx, MHI_MHICFG, v);
    QcLog("MMIO programmed: CCABAP=0x%llX ECABAP=0x%llX CRCBAP=0x%llX MHICFG=0x%08X CHDB=0x%X ERDB=0x%X",
          Ctx->CtrlLa + CB_CHAN_CTXT, Ctx->CtrlLa + CB_ER_CTXT, Ctx->CtrlLa + CB_CMD_CTXT,
          QcRead32(Ctx, MHI_MHICFG), chdb, erdb);

    /* Fill every event ring: wp = base + len - el_size, then ring its doorbell. */
    for (i = 0; i < QC_NUM_EV_RINGS; i++) {
        er[i].Wp = er[i].RBase + er[i].RLen - QC_EL_SIZE;
        KeMemoryBarrier();
        QcWriteDb(Ctx, erdb + 8 * i, er[i].Wp);
    }

    /* mhi_set_mhi_state(M0): MHICTRL[15:8] = 2 */
    v = QcRead32(Ctx, MHI_MHICTRL);
    v = (v & ~0x0000FF00) | (2 << 8);
    QcWrite32(Ctx, MHI_MHICTRL, v);
    QcLog("MHICTRL <- 0x%08X (request M0)", v);

    t0 = QcNowMs();
    while (QcNowMs() - t0 < 3000) {
        QcPollEvents(Ctx, t0);
        v = QcRead32(Ctx, MHI_MHISTATUS);
        if (((v >> 8) & 0xFF) == 2 || (v & 4)) break;
        QcSleepMs(10);
    }
    QcLog("After %lu ms: MHISTATUS=0x%08X state=%s syserr=%lu", QcNowMs() - t0, v, QcMhiStateStr((v >> 8) & 0xFF), (v >> 2) & 1);
    if (((v >> 8) & 0xFF) != 2) {
        QcLog("Device did not reach M0 - stopping here");
        return FALSE;
    }

    /* mhi_pm_m0_transition(): wake_get -> assert device wake doorbell (CHDB + 8*127) */
    QcWriteDb(Ctx, chdb + 8 * MHI_DEV_WAKE_DB, 1);
    QcLog("Device wake asserted");
    return TRUE;
}

/* ath12k_pci_aspm_disable(): "Disable ASPM during firmware download due to problems switching
 * to AMSS state." Clears PCI_EXP_LNKCTL_ASPMC (bits 1:0) in the endpoint's PCIe Link Control. */
static VOID QcAspmDisable(_In_ PDEVICE_CONTEXT Ctx)
{
    UCHAR capPtr = 0, id = 0, guard = 0;
    USHORT lnkctl = 0, after = 0;
    if (!Ctx->BusIfValid) { QcLog("ASPM: no bus interface, skipped"); return; }
    QcCfgRead(Ctx, &capPtr, 0x34, 1);
    while (capPtr >= 0x40 && guard++ < 48) {
        UCHAR next = 0;
        QcCfgRead(Ctx, &id, capPtr, 1);
        if (id == 0x10) break;                     /* PCI Express capability */
        QcCfgRead(Ctx, &next, capPtr + 1, 1);
        capPtr = next & 0xFC;
    }
    if (id != 0x10) { QcLog("ASPM: PCIe capability not found"); return; }
    QcCfgRead(Ctx, &lnkctl, capPtr + 0x10, 2);
    after = lnkctl & ~0x0003;
    QcCfgWrite(Ctx, &after, capPtr + 0x10, 2);
    QcCfgRead(Ctx, &after, capPtr + 0x10, 2);
    QcLog("ASPM: PCIe cap at 0x%02X, LNKCTL 0x%04X (L0s=%u L1=%u) -> 0x%04X", capPtr, lnkctl,
          lnkctl & 1, (lnkctl >> 1) & 1, after);
}

/* ---------- Phase 2d: IPCR channels + QRTR ---------- */

static const char *QrtrTypeStr(ULONG t)
{
    static const char *n[] = { "?", "DATA", "HELLO", "BYE", "NEW_SERVER", "DEL_SERVER", "DEL_CLIENT",
                               "RESUME_TX", "EXIT", "PING", "NEW_LOOKUP", "DEL_LOOKUP" };
    return (t < 12) ? n[t] : "?";
}

static VOID QcLogQrtr(_In_reads_bytes_(len) PUCHAR buf, _In_ ULONG len, _In_ ULONG tMs)
{
    PULONG h = (PULONG)buf;
    if (len < 32) {
        QcLog("t+%5lu ms: RX %lu bytes (too short for QRTR v1 header)", tMs, len);
        return;
    }
    QcLog("t+%5lu ms: RX QRTR ver=%lu type=%s src=%lu:0x%X dst=0x%X:0x%X size=%lu confirm_rx=%lu", tMs,
          h[0], QrtrTypeStr(h[1]), h[2], h[3], h[6], h[7], h[5], h[4]);
    if (h[1] != 1 && h[5] >= 4 && len >= 32 + 4) {
        PULONG c = (PULONG)(buf + 32);
        if (h[5] >= 20 && len >= 52) {
            QcLog("            ctrl cmd=%s service=0x%X instance=0x%X node=%lu port=0x%X",
                  QrtrTypeStr(c[0]), c[1], c[2], c[3], c[4]);
        } else {
            QcLog("            ctrl cmd=%s", QrtrTypeStr(c[0]));
        }
    } else if (h[1] == 1) {
        ULONG i, n = (h[5] < 32) ? h[5] : 32;
        CHAR hex[100];
        size_t pos = 0;
        hex[0] = 0;
        for (i = 0; i < n && 32 + i < len; i++) {
            RtlStringCbPrintfA(hex + pos, sizeof(hex) - pos, "%02X", buf[32 + i]);
            pos += 2;
        }
        QcLog("            data[0..%lu]=%s", n, hex);
    }
}

static VOID QcQueueRx(_In_ PDEVICE_CONTEXT Ctx)
{
    PMHI_EL tre = (PMHI_EL)(Ctx->CtrlVa + CB_CH21_RING) + Ctx->Ch21Wp;
    ULONG bufIdx = Ctx->Ch21Wp % QC_RX_BUFS;
    tre->Ptr = Ctx->RxLa + (ULONG64)bufIdx * QC_RX_BUF_LEN;
    tre->Dw0 = QC_RX_BUF_LEN;                     /* MHI_TRE_DATA_DWORD0(len) */
    tre->Dw1 = (2 << 16) | (1 << 9);              /* type TRANSFER, IEOT */
    Ctx->Ch21Wp = (Ctx->Ch21Wp + 1) % QC_CH_ELEMENTS;
}

static VOID QcRingChDb(_In_ PDEVICE_CONTEXT Ctx, _In_ ULONG ch, _In_ ULONG wpIdx, _In_ ULONG ringOff)
{
    PMHI_CTXT c = (PMHI_CTXT)(Ctx->CtrlVa + CB_CHAN_CTXT) + ch;
    c->Wp = Ctx->CtrlLa + ringOff + (ULONG64)wpIdx * QC_EL_SIZE;
    KeMemoryBarrier();
    QcWriteDb(Ctx, QcRead32(Ctx, MHI_CHDBOFF) + 8 * ch, c->Wp);
}

static VOID QcHandleTxEvent(_In_ PDEVICE_CONTEXT Ctx, _In_ PMHI_EL e, _In_ ULONG tMs)
{
    ULONG chid = (e->Dw1 >> 24) & 0xFF;
    ULONG code = (e->Dw0 >> 24) & 0xFF;
    ULONG len = e->Dw0 & 0xFFFF;
    if (chid == 21) {
        ULONG64 base = Ctx->CtrlLa + CB_CH21_RING;
        ULONG idx = (ULONG)((e->Ptr - base) / QC_EL_SIZE);
        if (e->Ptr >= base && idx < QC_CH_ELEMENTS) {
            QcQrtrRx(Ctx, Ctx->RxVa + (ULONG64)(idx % QC_RX_BUFS) * QC_RX_BUF_LEN, len, tMs);
            Ctx->RxPackets++;
            QcQueueRx(Ctx);                        /* recycle: one new TRE for each consumed one */
            QcRingChDb(Ctx, 21, Ctx->Ch21Wp, CB_CH21_RING);
        } else {
            QcLog("t+%5lu ms: ch21 event with bad TRE ptr 0x%llX", tMs, e->Ptr);
        }
    } else if (chid == 20) {
        Ctx->Ch20Done++;
        if (code != 2) QcLog("t+%5lu ms: uplink ch20 event code=%lu len=%lu", tMs, code, len);
    } else {
        QcLog("t+%5lu ms: TX event ch%lu code=%lu len=%lu tre=0x%llX", tMs, chid, code, len, e->Ptr);
    }
}

/* Send one command TRE on the primary command ring and wait for its completion event. */
static BOOLEAN QcSendCmd(_In_ PDEVICE_CONTEXT Ctx, _In_ ULONG Dw1, _In_ PCSTR what)
{
    PMHI_EL el = (PMHI_EL)(Ctx->CtrlVa + CB_CMD_RING) + Ctx->CmdWp;
    PMHI_CTXT cmd = (PMHI_CTXT)(Ctx->CtrlVa + CB_CMD_CTXT);
    ULONG before = Ctx->CmdDone, t0;

    el->Ptr = 0;
    el->Dw0 = 0;
    el->Dw1 = Dw1;
    Ctx->CmdWp = (Ctx->CmdWp + 1) % QC_CMD_ELEMENTS;
    cmd->Wp = Ctx->CtrlLa + CB_CMD_RING + (ULONG64)Ctx->CmdWp * QC_EL_SIZE;
    KeMemoryBarrier();
    QcWriteDb(Ctx, MHI_CRDB_LOWER, cmd->Wp);       /* mhi_ring_cmd_db() */

    t0 = QcNowMs();
    while (QcNowMs() - t0 < 2000 && Ctx->CmdDone == before) {
        QcPollEvents(Ctx, t0);
        QcSleepMs(5);
    }
    QcLog("%s: %s after %lu ms", what, Ctx->CmdDone != before ? "completed" : "NO completion", QcNowMs() - t0);
    return Ctx->CmdDone != before;
}

/* ---------- Phase 2e: QRTR data path + QMI WLFW (ath12k qmi.c) ---------- */

#define QC_QRTR_LOCAL_PORT   0x4000
#define TXB_DATA             0x0000          /* 8 KB data slot in TxBuffer */
#define TXB_CTRL             0x2000          /* 4 x 256-byte control slots */
#define TXB_SIZE             0x3000

#define QMI_IND_MEM_REQ      0x01
#define QMI_IND_MEM_READY    0x02
#define QMI_IND_FW_READY     0x04

static VOID QcPut8(PUCHAR *p, UCHAR v)   { *(*p)++ = v; }
static VOID QcPut16(PUCHAR *p, USHORT v) { (*p)[0] = (UCHAR)v; (*p)[1] = (UCHAR)(v >> 8); *p += 2; }
static VOID QcPut32(PUCHAR *p, ULONG v)  { QcPut16(p, (USHORT)v); QcPut16(p, (USHORT)(v >> 16)); }
static VOID QcPut64(PUCHAR *p, ULONG64 v){ QcPut32(p, (ULONG)v); QcPut32(p, (ULONG)(v >> 32)); }
static USHORT QcGet16(PUCHAR p) { return (USHORT)(p[0] | (p[1] << 8)); }
static ULONG  QcGet32(PUCHAR p) { return (ULONG)p[0] | ((ULONG)p[1] << 8) | ((ULONG)p[2] << 16) | ((ULONG)p[3] << 24); }
static ULONG64 QcGet64(PUCHAR p) { return (ULONG64)QcGet32(p) | ((ULONG64)QcGet32(p + 4) << 32); }

/* TLV helpers: type u8, len u16 */
static VOID QcTlv8(PUCHAR *p, UCHAR t, UCHAR v)   { QcPut8(p, t); QcPut16(p, 1); QcPut8(p, v); }
static VOID QcTlv32(PUCHAR *p, UCHAR t, ULONG v)  { QcPut8(p, t); QcPut16(p, 4); QcPut32(p, v); }
static VOID QcTlv64(PUCHAR *p, UCHAR t, ULONG64 v){ QcPut8(p, t); QcPut16(p, 8); QcPut64(p, v); }

/* Queue one uplink TRE on ch20 pointing into TxBuffer */
static VOID QcCh20Queue(_In_ PDEVICE_CONTEXT Ctx, _In_ ULONG txbOff, _In_ ULONG len)
{
    PMHI_EL tre = (PMHI_EL)(Ctx->CtrlVa + CB_CH20_RING) + Ctx->Ch20Wp;
    tre->Ptr = Ctx->TxLa + txbOff;
    tre->Dw0 = len;
    tre->Dw1 = (2 << 16) | (1 << 9);
    Ctx->Ch20Wp = (Ctx->Ch20Wp + 1) % QC_CH_ELEMENTS;
    Ctx->Ch20Queued++;
    QcRingChDb(Ctx, 20, Ctx->Ch20Wp, CB_CH20_RING);
}

static VOID QcQrtrHeader(PULONG h, ULONG type, ULONG srcPort, ULONG dstNode, ULONG dstPort, ULONG size)
{
    h[0] = 1; h[1] = type; h[2] = 1; h[3] = srcPort; h[4] = 0; h[5] = size; h[6] = dstNode; h[7] = dstPort;
}

/* qrtr_send_resume_tx(): reply to a packet that carried confirm_rx */
static VOID QcQrtrResumeTx(_In_ PDEVICE_CONTEXT Ctx, ULONG remNode, ULONG remPort, ULONG myPort)
{
    ULONG off = TXB_CTRL + 256 * (Ctx->CtrlSlot++ & 3);
    PULONG h = (PULONG)(Ctx->TxVa + off);
    RtlZeroMemory(h, 64);
    QcQrtrHeader(h, 7, myPort, remNode, remPort, 20);
    h[8] = 7;          /* cmd RESUME_TX */
    h[9] = 1;          /* client.node */
    h[10] = myPort;    /* client.port */
    QcCh20Queue(Ctx, off, 52);
}

/* Downlink dispatch: called for every ch21 completion before the buffer is re-posted */
static VOID QcQrtrRx(_In_ PDEVICE_CONTEXT Ctx, _In_reads_bytes_(len) PUCHAR buf, _In_ ULONG len, _In_ ULONG tMs)
{
    PULONG h = (PULONG)buf;
    if (len < 32) { QcLog("t+%5lu ms: RX short packet %lu bytes", tMs, len); return; }

    if (h[1] == 1 && h[5] >= 7 && len >= 32 + 7) {
        PUCHAR q = buf + 32;
        ULONG qsize = (h[5] < len - 32) ? h[5] : len - 32;
        UCHAR qtype = q[0];
        USHORT txn = QcGet16(q + 1), msg = QcGet16(q + 3), mlen = QcGet16(q + 5);
        if (qtype == 2) {
            ULONG n = (qsize < sizeof(Ctx->QmiResp)) ? qsize : sizeof(Ctx->QmiResp);
            RtlCopyMemory(Ctx->QmiResp, q, n);
            Ctx->QmiRespLen = n;
            Ctx->QmiRespTxn = txn;
            Ctx->QmiRespMsg = msg;
            Ctx->QmiRespReady = TRUE;
        } else if (qtype == 4) {
            QcLog("t+%5lu ms: QMI IND msg=0x%04X len=%u", tMs, msg, mlen);
            if (msg == 0x0035) {
                ULONG n = (qsize < sizeof(Ctx->MemReqInd)) ? qsize : sizeof(Ctx->MemReqInd);
                RtlCopyMemory(Ctx->MemReqInd, q, n);
                Ctx->MemReqLen = n;
                Ctx->IndFlags |= QMI_IND_MEM_REQ;
            } else if (msg == 0x0037) {
                Ctx->IndFlags |= QMI_IND_MEM_READY;
            } else if (msg == 0x0038) {
                Ctx->IndFlags |= QMI_IND_FW_READY;
            }
        } else {
            QcLog("t+%5lu ms: QMI type %u msg=0x%04X txn=%u len=%u", tMs, qtype, msg, txn, mlen);
        }
    } else {
        QcLogQrtr(buf, len, tMs);
        if (h[1] == 4 && h[5] >= 20 && len >= 52) {
            PULONG c = (PULONG)(buf + 32);
            if (c[1] == 0x45 && !Ctx->WlfwFound) {
                Ctx->WlfwNode = c[3];
                Ctx->WlfwPort = c[4];
                Ctx->WlfwFound = TRUE;
            }
        }
    }
    if (h[4] != 0) {
        QcQrtrResumeTx(Ctx, h[2], h[3], h[7]);
    }
}

/* Send one QMI request (payload already in Ctx->QmiTx[7..]) and wait for the matching response */
static BOOLEAN QcQmiTxn(_In_ PDEVICE_CONTEXT Ctx, _In_ USHORT msgId, _In_ ULONG tlvLen, _In_ ULONG timeoutMs,
                        _In_ PCSTR name, _In_ BOOLEAN quiet)
{
    PUCHAR p = Ctx->QmiTx;
    PULONG h = (PULONG)(Ctx->TxVa + TXB_DATA);
    ULONG qlen = 7 + tlvLen, total, t0, doneTarget;
    USHORT txn;
    ULONG i, result = 0xFFFF, error = 0xFFFF;

    if (qlen + 32 + 4 > 0x2000) { QcLog("%s: message too large (%lu)", name, qlen); return FALSE; }
    txn = ++Ctx->QmiTxnId;
    if (txn == 0) txn = ++Ctx->QmiTxnId;
    QcPut8(&p, 0);                 /* QMI_REQUEST */
    QcPut16(&p, txn);
    QcPut16(&p, msgId);
    QcPut16(&p, (USHORT)tlvLen);

    QcQrtrHeader(h, 1, QC_QRTR_LOCAL_PORT, Ctx->WlfwNode, Ctx->WlfwPort, qlen);
    RtlCopyMemory((PUCHAR)h + 32, Ctx->QmiTx, qlen);
    total = 32 + ((qlen + 3) & ~3u);
    for (i = 32 + qlen; i < total; i++) ((PUCHAR)h)[i] = 0;

    Ctx->QmiRespReady = FALSE;
    doneTarget = Ctx->Ch20Done + 1;
    QcCh20Queue(Ctx, TXB_DATA, total);

    t0 = QcNowMs();
    while (QcNowMs() - t0 < timeoutMs) {
        QcPollEvents(Ctx, t0);
        if (Ctx->QmiRespReady && Ctx->QmiRespTxn == txn && (LONG)(Ctx->Ch20Done - doneTarget) >= 0) break;
        if (Ctx->MhiSysErr) { QcLog("%s (msg 0x%04X txn %u): firmware crashed (SYS_ERR) - giving up", name, msgId, txn); return FALSE; }
        QcSleepMs(2);
    }
    if (!(Ctx->QmiRespReady && Ctx->QmiRespTxn == txn)) {
        QcLog("%s (msg 0x%04X txn %u): NO RESPONSE after %lu ms (uplink done %lu/%lu)", name, msgId, txn,
              QcNowMs() - t0, Ctx->Ch20Done, Ctx->Ch20Queued);
        return FALSE;
    }
    /* find TLV 0x02 (qmi_response_type_v01: u16 result, u16 error) */
    {
        ULONG off = 7, end = Ctx->QmiRespLen;
        while (off + 3 <= end) {
            UCHAR t = Ctx->QmiResp[off];
            USHORT l = QcGet16(Ctx->QmiResp + off + 1);
            if (off + 3 + l > end) break;
            if (t == 0x02 && l >= 4) {
                result = QcGet16(Ctx->QmiResp + off + 3);
                error = QcGet16(Ctx->QmiResp + off + 5);
            }
            off += 3 + l;
        }
    }
    if (!quiet || result != 0) {
        QcLog("%s (msg 0x%04X txn %u): result=%lu error=%lu, %lu ms, resp %lu bytes", name, msgId, txn,
              result, error, QcNowMs() - t0, Ctx->QmiRespLen);
    }
    Ctx->QmiLastError = error;
    return result == 0;
}

static PUCHAR QcQmiFindTlv(_In_ PDEVICE_CONTEXT Ctx, UCHAR type, PUSHORT outLen)
{
    ULONG off = 7, end = Ctx->QmiRespLen;
    while (off + 3 <= end) {
        UCHAR t = Ctx->QmiResp[off];
        USHORT l = QcGet16(Ctx->QmiResp + off + 1);
        if (off + 3 + l > end) break;
        if (t == type) { *outLen = l; return Ctx->QmiResp + off + 3; }
        off += 3 + l;
    }
    return NULL;
}

static BOOLEAN QcWaitInd(_In_ PDEVICE_CONTEXT Ctx, ULONG flag, ULONG timeoutMs, PCSTR name)
{
    ULONG t0 = QcNowMs();
    while (QcNowMs() - t0 < timeoutMs && !(Ctx->IndFlags & flag)) {
        QcPollEvents(Ctx, t0);
        QcSleepMs(5);
    }
    QcLog("%s: %s after %lu ms", name, (Ctx->IndFlags & flag) ? "received" : "NOT received", QcNowMs() - t0);
    return (Ctx->IndFlags & flag) != 0;
}

static VOID QcFreeMemChunks(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG i;
    for (i = 0; i < QC_MAX_MEM_SEG; i++) {
        if (Ctx->MemBuf[i] != NULL) { WdfObjectDelete(Ctx->MemBuf[i]); Ctx->MemBuf[i] = NULL; }
        Ctx->MemLa[i] = 0;
        Ctx->MemAllocSize[i] = 0;
    }
}

/* ath12k_qmi_msg_mem_request_cb() + ath12k_qmi_alloc_target_mem_chunk() + respond_fw_mem_request() */
static BOOLEAN QcHandleMemRequest(_In_ PDEVICE_CONTEXT Ctx)
{
    PUCHAR q = Ctx->MemReqInd, p;
    ULONG off = 7, end = Ctx->MemReqLen, i, cnt = 0;
    BOOLEAN delayed = FALSE;

    Ctx->MemCount = 0;
    while (off + 3 <= end) {
        UCHAR t = q[off];
        USHORT l = QcGet16(q + off + 1);
        if (off + 3 + l > end) break;
        if (t == 0x01 && l >= 1) {
            PUCHAR v = q + off + 3, ve = v + l;
            cnt = *v++;
            for (i = 0; i < cnt && i < QC_MAX_MEM_SEG && v + 9 <= ve; i++) {
                ULONG ncfg, k;
                Ctx->MemSize[i] = QcGet32(v);
                Ctx->MemType[i] = QcGet32(v + 4);
                ncfg = v[8];
                v += 9;
                for (k = 0; k < ncfg && v + 13 <= ve; k++) v += 13;
                QcLog("  mem seg[%lu]: type %lu size %lu (0x%X) cfg entries %lu", i, Ctx->MemType[i],
                      Ctx->MemSize[i], Ctx->MemSize[i], ncfg);
            }
            Ctx->MemCount = i;
        }
        off += 3 + l;
    }
    if (Ctx->MemCount == 0) { QcLog("REQUEST_MEM indication had no segments"); return FALSE; }

    for (i = 0; i < Ctx->MemCount; i++) {
        ULONG type = Ctx->MemType[i];
        BOOLEAN wanted = (type == 1 || type == 3 || type == 9 || type == 4 || type == 0xB || type == 8);
        if (!wanted) { QcLog("  seg[%lu] type %lu not supported - address 0", i, type); continue; }
        if (Ctx->MemBuf[i] != NULL && Ctx->MemAllocSize[i] == Ctx->MemSize[i]) {
            RtlZeroMemory(WdfCommonBufferGetAlignedVirtualAddress(Ctx->MemBuf[i]), Ctx->MemSize[i]);
            continue;
        }
        if (Ctx->MemBuf[i] != NULL) { WdfObjectDelete(Ctx->MemBuf[i]); Ctx->MemBuf[i] = NULL; }
        {
            WDF_COMMON_BUFFER_CONFIG cfg;
            NTSTATUS st;
            WDF_COMMON_BUFFER_CONFIG_INIT(&cfg, 0xFFFF);      /* 64 KB alignment, as ath12k_qmi_alloc_chunk() */
            st = WdfCommonBufferCreateWithConfig(Ctx->DmaEnabler, Ctx->MemSize[i], &cfg, WDF_NO_OBJECT_ATTRIBUTES,
                                                 &Ctx->MemBuf[i]);
            if (!NT_SUCCESS(st)) {
                Ctx->MemBuf[i] = NULL;
                QcLog("  seg[%lu] alloc of %lu bytes failed 0x%08X", i, Ctx->MemSize[i], st);
                if (Ctx->MemSize[i] > 512 * 1024) { delayed = TRUE; break; }
                return FALSE;
            }
            Ctx->MemAllocSize[i] = Ctx->MemSize[i];
            Ctx->MemLa[i] = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->MemBuf[i]).QuadPart;
            RtlZeroMemory(WdfCommonBufferGetAlignedVirtualAddress(Ctx->MemBuf[i]), Ctx->MemSize[i]);
            QcLog("  seg[%lu] type %lu: %lu bytes at 0x%llX", i, type, Ctx->MemSize[i], Ctx->MemLa[i]);
        }
    }
    if (delayed) {
        QcFreeMemChunks(Ctx);
        QcLog("  large chunk allocation failed: answering with 0 segments so firmware asks for smaller ones");
    }

    p = Ctx->QmiTx + 7;
    {
        PUCHAR tlv = p;
        ULONG n = delayed ? 0 : Ctx->MemCount;
        QcPut8(&p, 0x01);
        QcPut16(&p, (USHORT)(1 + 17 * n));
        QcPut8(&p, (UCHAR)n);
        for (i = 0; i < n; i++) {
            QcPut64(&p, Ctx->MemBuf[i] ? Ctx->MemLa[i] : 0);
            QcPut32(&p, Ctx->MemSize[i]);
            QcPut32(&p, Ctx->MemType[i]);
            QcPut8(&p, 0);                               /* restore */
        }
        UNREFERENCED_PARAMETER(tlv);
    }
    Ctx->IndFlags &= ~QMI_IND_MEM_REQ;
    if (!QcQmiTxn(Ctx, 0x0036, (ULONG)(p - (Ctx->QmiTx + 7)), 10000, "RESPOND_MEM", FALSE)) {
        if (delayed && Ctx->QmiLastError == 0) return TRUE;   /* expected error for the delayed case */
        return FALSE;
    }
    return TRUE;
}

static PUCHAR QcLoadFile(_In_ PCWSTR path, _Out_ PULONG size)
{
    ULONGLONG fsz = 0;
    PUCHAR buf;
    UCHAR dummy;
    *size = 0;
    (VOID)QcReadFirmware(path, &dummy, 0, &fsz);
    if (fsz == 0 || fsz > 16 * 1024 * 1024) { QcLog("File size invalid (%llu)", fsz); return NULL; }
    buf = (PUCHAR)ExAllocatePool2(POOL_FLAG_PAGED, (SIZE_T)fsz, 'pQcQ');
    if (buf == NULL) { QcLog("Pool alloc %llu failed", fsz); return NULL; }
    *size = QcReadFirmware(path, buf, (ULONG)fsz, &fsz);
    if (*size == 0) { ExFreePoolWithTag(buf, 'pQcQ'); return NULL; }
    return buf;
}

/* ath12k_core_fetch_board_data_api_n(): find data sub-IE whose name sub-IE matches exactly */
static BOOLEAN QcBdFind(PUCHAR bd, ULONG bdLen, ULONG ieMatch, PCSTR name, PUCHAR *data, PULONG dataLen)
{
    ULONG magic = 20;   /* "QCA-ATH12K-BOARD\0" = 17, aligned to 4 */
    ULONG pos = magic, nlen = (ULONG)strlen(name);
    if (bdLen < magic || RtlCompareMemory(bd, "QCA-ATH12K-BOARD", 17) != 17) return FALSE;
    while (pos + 8 <= bdLen) {
        ULONG id = QcGet32(bd + pos), l = QcGet32(bd + pos + 4), sub = pos + 8, subEnd;
        if (sub + l > bdLen) return FALSE;
        subEnd = sub + l;
        if (id == ieMatch) {
            BOOLEAN match = FALSE;
            while (sub + 8 <= subEnd) {
                ULONG sid = QcGet32(bd + sub), sl = QcGet32(bd + sub + 4);
                PUCHAR sd = bd + sub + 8;
                if (sub + 8 + sl > subEnd) break;
                if (sid == 0) {
                    if (sl == nlen && RtlCompareMemory(sd, name, nlen) == nlen) match = TRUE;
                } else if (sid == 1 && match) {
                    *data = sd; *dataLen = sl; return TRUE;
                }
                sub += 8 + ((sl + 3) & ~3u);
            }
        }
        pos = pos + 8 + ((l + 3) & ~3u);
    }
    return FALSE;
}

/* ath12k_qmi_load_file_target_mem() */
static BOOLEAN QcBdfDownload(_In_ PDEVICE_CONTEXT Ctx, PUCHAR data, ULONG len, UCHAR bdfType, PCSTR what)
{
    ULONG remaining = len, seg = 0;
    while (remaining) {
        PUCHAR p = Ctx->QmiTx + 7;
        ULONG chunk = (remaining > 6144) ? 6144 : remaining;
        UCHAR end = (remaining > 6144) ? 0 : 1;
        QcTlv8(&p, 0x01, 1);                       /* valid */
        QcTlv32(&p, 0x10, Ctx->BoardId);           /* file_id = board_id */
        QcTlv32(&p, 0x11, remaining);              /* total_size = remaining */
        QcTlv32(&p, 0x12, seg);                    /* seg_id */
        QcPut8(&p, 0x13); QcPut16(&p, (USHORT)(2 + chunk)); QcPut16(&p, (USHORT)chunk);
        RtlCopyMemory(p, data + (len - remaining), chunk); p += chunk;
        QcTlv8(&p, 0x14, end);
        QcTlv8(&p, 0x15, bdfType);
        if (!QcQmiTxn(Ctx, 0x0025, (ULONG)(p - (Ctx->QmiTx + 7)), 10000, what, TRUE)) {
            QcLog("%s: segment %lu failed", what, seg);
            return FALSE;
        }
        remaining -= chunk;
        seg++;
    }
    QcLog("%s: %lu bytes sent in %lu segments (bdf_type %u)", what, len, seg, bdfType);
    return TRUE;
}

static VOID QcQmiBringup(_In_ PDEVICE_CONTEXT Ctx)
{
    PUCHAR p, v, bd = NULL, m3 = NULL, data;
    USHORT l;
    ULONG bdLen = 0, m3Len = 0, dataLen = 0, i;
    USHORT subVen = 0, subDev = 0;
    CHAR name[200];
    NTSTATUS st;

    QcLog("--- Phase 2e: QMI WLFW at node %lu port %lu ---", Ctx->WlfwNode, Ctx->WlfwPort);
    Ctx->IndFlags = 0;
    Ctx->NumPhy = 0; Ctx->SingleChipMlo = 0; Ctx->DynDdr = 0;

    /* ath12k_qmi_phy_cap_send() (optional) */
    if (QcQmiTxn(Ctx, 0x0057, 0, 10000, "PHY_CAP", FALSE)) {
        if ((v = QcQmiFindTlv(Ctx, 0x10, &l)) != NULL) { QcLog("  num_phy %u", v[0]); Ctx->NumPhy = v[0]; }
        if ((v = QcQmiFindTlv(Ctx, 0x11, &l)) != NULL && l >= 4) QcLog("  board_id %lu", QcGet32(v));
        if ((v = QcQmiFindTlv(Ctx, 0x13, &l)) != NULL) { QcLog("  single_chip_mlo %u", v[0]); Ctx->SingleChipMlo = v[0]; }
        if ((v = QcQmiFindTlv(Ctx, 0x17, &l)) != NULL) { QcLog("  dynamic_ddr %u", v[0]); Ctx->DynDdr = v[0]; }
    }

    /* ath12k_qmi_fw_ind_register_send() */
    p = Ctx->QmiTx + 7;
    QcTlv8(&p, 0x10, 1);                  /* fw_ready_enable */
    QcTlv32(&p, 0x15, 0x4b4e454c);        /* client_id */
    QcTlv8(&p, 0x16, 1);                  /* request_mem_enable */
    QcTlv8(&p, 0x17, 1);                  /* fw_mem_ready_enable */
    QcTlv8(&p, 0x18, 1);                  /* fw_init_done_enable */
    QcTlv8(&p, 0x1B, 1);                  /* cal_done_enable */
    if (!QcQmiTxn(Ctx, 0x0020, (ULONG)(p - (Ctx->QmiTx + 7)), 10000, "IND_REGISTER", FALSE)) goto out;

    /* ath12k_qmi_host_cap_send() with WCN7850 hw_params */
    p = Ctx->QmiTx + 7;
    QcTlv32(&p, 0x10, 1);                 /* num_clients */
    QcTlv8(&p, 0x13, 0x04 | 0x02 | 0x08); /* nm_modem: HOST_CSTATE | SLEEP_CLOCK_INTERNAL | PCIE_GLOBAL_RESET */
    QcTlv8(&p, 0x14, 1);                  /* bdf_support */
    QcTlv8(&p, 0x16, 1);                  /* m3_support */
    QcTlv8(&p, 0x17, 1);                  /* m3_cache_support */
    QcTlv8(&p, 0x1A, 0);                  /* cal_done */
    QcTlv8(&p, 0x1C, 0);                  /* mem_cfg_mode = ATH12K_QMI_MEMORY_MODE_DEFAULT */
    /* ath12k_host_cap_parse_mlo(): single-device group (no DT) -> device_id 0, group id 0xFF.
     * mlo_capable comes from the PHY_CAP single_chip_mlo_support bit on WCN7850. */
    if (Ctx->SingleChipMlo && Ctx->NumPhy && Ctx->NumPhy != 0xFF) {
        ULONG k, links = Ctx->NumPhy > 2 ? 2 : Ctx->NumPhy;
        QcTlv8(&p, 0x21, 1);                                /* mlo_capable */
        QcPut8(&p, 0x22); QcPut16(&p, 2); QcPut16(&p, 0);   /* mlo_chip_id = device_id */
        QcTlv8(&p, 0x23, 0xFF);                             /* mlo_group_id = ATH12K_INVALID_GROUP_ID */
        QcPut8(&p, 0x24); QcPut16(&p, 2); QcPut16(&p, 32);  /* max_mlo_peer (WCN7850 hw_params) */
        QcTlv8(&p, 0x25, 1);                                /* mlo_num_chips */
        QcPut8(&p, 0x26); QcPut16(&p, 18);                  /* mlo_chip_info[3] */
        QcPut8(&p, 0); QcPut8(&p, (UCHAR)links);
        for (k = 0; k < 2; k++) QcPut8(&p, (UCHAR)(k < links ? k : 0));
        for (k = 0; k < 2; k++) QcPut8(&p, (UCHAR)(k < links ? 1 : 0));
        for (k = 0; k < 12; k++) QcPut8(&p, 0);
        QcLog("HOST_CAP includes MLO capability (num_local_links %lu)", links);
    }
    QcTlv64(&p, 0x27, (1ull << 3) | (1ull << 4));   /* feature_list: QDSS_CFG_MISS | PCIE_PERST_NO_PULL */
    if (Ctx->DynDdr) QcTlv8(&p, 0x33, 1);
    if (!QcQmiTxn(Ctx, 0x0034, (ULONG)(p - (Ctx->QmiTx + 7)), 10000, "HOST_CAP", FALSE)) goto out;

    /* REQUEST_MEM indication(s) */
    for (i = 0; i < 3; i++) {
        if (!QcWaitInd(Ctx, QMI_IND_MEM_REQ | QMI_IND_MEM_READY, 10000, "REQUEST_MEM / FW_MEM_READY")) goto out;
        if (Ctx->IndFlags & QMI_IND_MEM_READY) break;
        if (!QcHandleMemRequest(Ctx)) goto out;
    }
    if (!(Ctx->IndFlags & QMI_IND_MEM_READY)) {
        if (!QcWaitInd(Ctx, QMI_IND_MEM_READY, 10000, "FW_MEM_READY")) goto out;
    }

    /* ath12k_qmi_request_target_cap() */
    if (!QcQmiTxn(Ctx, 0x0024, 0, 10000, "TARGET_CAP", FALSE)) goto out;
    Ctx->ChipId = 0; Ctx->BoardId = 0xFF;
    if ((v = QcQmiFindTlv(Ctx, 0x10, &l)) != NULL && l >= 8) {
        Ctx->ChipId = QcGet32(v);
        QcLog("  chip_id 0x%X chip_family 0x%X", QcGet32(v), QcGet32(v + 4));
    }
    if ((v = QcQmiFindTlv(Ctx, 0x11, &l)) != NULL && l >= 4) Ctx->BoardId = QcGet32(v);
    QcLog("  board_id 0x%X (%lu)", Ctx->BoardId, Ctx->BoardId);
    if ((v = QcQmiFindTlv(Ctx, 0x12, &l)) != NULL && l >= 4) QcLog("  soc_id 0x%X", QcGet32(v));
    if ((v = QcQmiFindTlv(Ctx, 0x13, &l)) != NULL && l >= 5) {
        CHAR ts[40] = { 0 };
        ULONG sl = v[4];
        if (sl > 32) sl = 32;
        if (5 + sl <= l) RtlCopyMemory(ts, v + 5, sl);
        QcLog("  fw_version 0x%X timestamp %s", QcGet32(v), ts);
    }
    if ((v = QcQmiFindTlv(Ctx, 0x14, &l)) != NULL) {
        CHAR id[130] = { 0 };
        RtlCopyMemory(id, v, l < 128 ? l : 128);
        QcLog("  fw_build_id %s", id);
    }
    if ((v = QcQmiFindTlv(Ctx, 0x1C, &l)) != NULL) {
        for (i = 0; i + 16 <= l && i < 64; i += 16)
            QcLog("  dev_mem[%lu] start 0x%llX size 0x%llX", i / 16, QcGet64(v + i), QcGet64(v + i + 8));
        if (l >= 16) Ctx->CmemBase = (ULONG)QcGet64(v);
    }

    /* Board name inputs: PCI subsystem IDs (config 0x2C/0x2E) */
    if (Ctx->BusIfValid) {
        QcCfgRead(Ctx, &subVen, 0x2C, 2);
        QcCfgRead(Ctx, &subDev, 0x2E, 2);
    }

    bd = QcLoadFile(L"\\??\\C:\\QcProbe\\fw\\board-2.bin", &bdLen);
    if (bd == NULL) { QcLog("board-2.bin not loaded"); goto out; }

    /* ath12k_core_fetch_regdb(): board name, then "bus=pci" */
    RtlStringCbPrintfA(name, sizeof(name),
        "bus=pci,vendor=17cb,device=1107,subsystem-vendor=%04x,subsystem-device=%04x,qmi-chip-id=%lu,qmi-board-id=%lu",
        subVen, subDev, Ctx->ChipId, Ctx->BoardId);
    QcLog("Board name: %s", name);
    if (QcBdFind(bd, bdLen, 1, name, &data, &dataLen) || QcBdFind(bd, bdLen, 1, "bus=pci", &data, &dataLen)) {
        QcLog("regdb found: %lu bytes", dataLen);
        if (!QcBdfDownload(Ctx, data, dataLen, 4, "REGDB download")) goto out;
    } else {
        QcLog("regdb not found in board-2.bin"); goto out;
    }

    /* ath12k_core_fetch_bdf() */
    if (QcBdFind(bd, bdLen, 0, name, &data, &dataLen)) {
        QcLog("Board data: exact match, %lu bytes", dataLen);
    } else {
        CHAR fb[200];
        QcLog("No exact board-data match (ath12k would fail here).");
        RtlStringCbPrintfA(fb, sizeof(fb),
            "bus=pci,vendor=17cb,device=1107,subsystem-vendor=17cb,subsystem-device=1107,qmi-chip-id=%lu,qmi-board-id=%lu",
            Ctx->ChipId, Ctx->BoardId);
        if (QcBdFind(bd, bdLen, 0, fb, &data, &dataLen)) {
            QcLog("NON-LINUX FALLBACK: using Qualcomm reference entry '%s' (%lu bytes)", fb, dataLen);
        } else {
            RtlStringCbPrintfA(fb, sizeof(fb),
                "bus=pci,vendor=17cb,device=1107,subsystem-vendor=17cb,subsystem-device=1107,qmi-chip-id=%lu,qmi-board-id=255",
                Ctx->ChipId);
            if (QcBdFind(bd, bdLen, 0, fb, &data, &dataLen)) {
                QcLog("NON-LINUX FALLBACK: using Qualcomm reference entry '%s' (%lu bytes)", fb, dataLen);
            } else {
                QcLog("No usable board data"); goto out;
            }
        }
    }
    if (dataLen > 256 * 1024) dataLen = 256 * 1024;          /* hw_params->fw.board_size */
    if (!QcBdfDownload(Ctx, data, dataLen,
                       (dataLen >= 4 && data[0] == 0x7F && data[1] == 'E' && data[2] == 'L' && data[3] == 'F') ? 1 : 0,
                       "BDF download")) goto out;

    /* ath12k_qmi_m3_load() + ath12k_qmi_wlanfw_m3_info_send() */
    m3 = QcLoadFile(L"\\??\\C:\\QcProbe\\fw\\m3.bin", &m3Len);
    if (m3 == NULL) { QcLog("m3.bin not loaded"); goto out; }
    if (Ctx->M3Buf == NULL || Ctx->M3Size < m3Len) {
        if (Ctx->M3Buf != NULL) { WdfObjectDelete(Ctx->M3Buf); Ctx->M3Buf = NULL; }
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, m3Len, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->M3Buf);
        if (!NT_SUCCESS(st)) { Ctx->M3Buf = NULL; QcLog("M3 buffer alloc failed 0x%08X", st); goto out; }
        Ctx->M3Size = m3Len;
    }
    RtlCopyMemory(WdfCommonBufferGetAlignedVirtualAddress(Ctx->M3Buf), m3, m3Len);
    p = Ctx->QmiTx + 7;
    QcTlv64(&p, 0x01, (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->M3Buf).QuadPart);
    QcTlv32(&p, 0x02, m3Len);
    QcLog("m3.bin %lu bytes at 0x%llX", m3Len, (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->M3Buf).QuadPart);
    if (!QcQmiTxn(Ctx, 0x003C, (ULONG)(p - (Ctx->QmiTx + 7)), 10000, "M3_INFO", FALSE)) goto out;

    /* FW_READY indication */
    if (QcWaitInd(Ctx, QMI_IND_FW_READY, 15000, "FW_READY")) {
        QcLog("RESULT: firmware reports READY (Phase 2e complete)");
        QcPhase3(Ctx);
    }
    {   /* keep servicing the link for a moment to log any further indications */
        ULONG t0 = QcNowMs();
        while (QcNowMs() - t0 < 2000) { QcPollEvents(Ctx, t0); QcSleepMs(10); }
    }
    QcLog("MHISTATUS=0x%08X EE=%s", QcRead32(Ctx, MHI_MHISTATUS),
          QcEeStr(QcRead32(Ctx, QcRead32(Ctx, MHI_BHIOFF) + BHI_EXECENV)));
out:
    if (bd) ExFreePoolWithTag(bd, 'pQcQ');
    if (m3) ExFreePoolWithTag(m3, 'pQcQ');
    QcLog("Phase 2e end");
}

/* ---------- Phase 3a: QMI firmware start + Copy Engines + HTC + WMI service ready ---------- */

#define QC_SHADOW_BASE      0x8FC                  /* HAL_SHADOW_BASE_ADDR */
#define QC_CE_SRC_BASE(n)   (0x01b80000u + (n) * 0x2000u)
#define QC_CE_DST_BASE(n)   (0x01b81000u + (n) * 0x2000u)
#define QC_RX_BUF_SZ        2048
#define QC_RX_POST          62
#define QC_TX_SLOTS         16

/* ring indices into Ctx->Ring[] */
enum { R_CE0_SRC, R_CE1_DST, R_CE1_STS, R_CE2_DST, R_CE2_STS, R_CE3_SRC, R_CE4_SRC, R_COUNT };

/* wlan_cfg shadow list, built exactly as ath12k_hal_srng_shadow_config() + ath12k_ce_shadow_config()
 * order it for WCN7850 (non-CE UMAC rings first, then CE rings). */
static ULONG QcBuildShadowList(PULONG out)
{
    ULONG n = 0, i;
    for (i = 0; i < 8; i++) out[n++] = 0xa38000 + 0x3048 + 8 * i + 4;   /* REO_DST (dst: TP)      */
    out[n++] = 0xa38000 + 0x3088 + 4;                                  /* REO_EXCEPTION          */
    out[n++] = 0xa38000 + 0x3028;                                      /* REO_REINJECT           */
    out[n++] = 0xa38000 + 0x3020;                                      /* REO_CMD                */
    out[n++] = 0xa38000 + 0x30a8 + 4;                                  /* REO_STATUS             */
    for (i = 0; i < 5; i++) out[n++] = 0xa44000 + 0x2000 + 8 * i;     /* TCL_DATA               */
    out[n++] = 0xa44000 + 0x2028;                                      /* TCL_CMD                */
    out[n++] = 0xa44000 + 0x2048 + 4;                                  /* TCL_STATUS             */
    out[n++] = 0xa34000 + 0x30b8;                                      /* WBM_IDLE_LINK          */
    out[n++] = 0xa34000 + 0x3010;                                      /* SW2WBM_RELEASE         */
    for (i = 0; i < 8; i++) out[n++] = 0xa34000 + 0x30c8 + 8 * i + 4; /* WBM2SW_RELEASE         */
    /* CE: ce0 src, ce1 dst+status, ce2 dst+status, ce3 src, ce4 src  (index 29..35) */
    out[n++] = QC_CE_SRC_BASE(0) + 0x400;
    out[n++] = QC_CE_DST_BASE(1) + 0x400;
    out[n++] = QC_CE_DST_BASE(1) + 0x408 + 4;
    out[n++] = QC_CE_DST_BASE(2) + 0x400;
    out[n++] = QC_CE_DST_BASE(2) + 0x408 + 4;
    out[n++] = QC_CE_SRC_BASE(3) + 0x400;
    out[n++] = QC_CE_SRC_BASE(4) + 0x400;
    return n;
}

static VOID QcShadowWrite(_In_ PDEVICE_CONTEXT Ctx, ULONG idx, ULONG val)
{
    WRITE_REGISTER_ULONG((PULONG)(Ctx->Bar0 + QC_SHADOW_BASE + 4 * idx), val);
}

static volatile ULONG *QcRdp(_In_ PDEVICE_CONTEXT Ctx, ULONG ringId)
{
    return (volatile ULONG *)(Ctx->CeVa + CE_OFF_RDP) + ringId;
}

/* ath12k_wifi7_hal_srng_src_hw_init() (CE SRC and CE DST rings are both SRC-direction) */
static VOID QcSrngSrcHwInit(_In_ PDEVICE_CONTEXT Ctx, PQC_SRNG r, ULONG ix0, ULONG ix1)
{
    ULONG64 tp = Ctx->CeLa + CE_OFF_RDP + 4ull * r->RingId;
    QcWrite32(Ctx, r->R0 + 0x00, (ULONG)r->La);
    QcWrite32(Ctx, r->R0 + 0x04, (ULONG)((r->La >> 32) & 0xFF) | ((r->EntryDw * r->Nent) << 8));
    QcWrite32(Ctx, r->R0 + 0x08, r->EntryDw);
    QcWrite32(Ctx, r->R0 + 0x30, ix0);
    QcWrite32(Ctx, r->R0 + 0x34, ix1);
    QcWrite32(Ctx, r->R0 + 0x1C, (ULONG)tp);
    QcWrite32(Ctx, r->R0 + 0x20, (ULONG)(tp >> 32));
    QcWrite32(Ctx, r->R2 + 0, 0);
    QcWrite32(Ctx, r->R2 + 4, 0);
    *QcRdp(Ctx, r->RingId) = 0;
    QcWrite32(Ctx, r->R0 + 0x10, (1u << 1) | (1u << 6));   /* MSI_LOOPCNT_DISABLE | SRNG_ENABLE */
    r->Hp = 0; r->Tp = 0;
}

/* ath12k_wifi7_hal_srng_dst_hw_init() for CE DST_STATUS rings */
static VOID QcSrngDstHwInit(_In_ PDEVICE_CONTEXT Ctx, PQC_SRNG r, ULONG prodInt)
{
    ULONG64 hp = Ctx->CeLa + CE_OFF_RDP + 4ull * r->RingId;
    QcWrite32(Ctx, r->R0 + 0x00, (ULONG)r->La);
    QcWrite32(Ctx, r->R0 + 0x04, (ULONG)((r->La >> 32) & 0xFF) | ((r->EntryDw * r->Nent) << 8));
    QcWrite32(Ctx, r->R0 + 0x08, (r->RingId << 8) | r->EntryDw);
    QcWrite32(Ctx, r->R0 + 0x24, prodInt);
    QcWrite32(Ctx, r->R0 + 0x14, (ULONG)hp);
    QcWrite32(Ctx, r->R0 + 0x18, (ULONG)(hp >> 32));
    QcWrite32(Ctx, r->R2 + 0, 0);
    QcWrite32(Ctx, r->R2 + 4, 0);
    *QcRdp(Ctx, r->RingId) = 0;
    QcWrite32(Ctx, r->R0 + 0x10, (1u << 6));               /* SRNG_ENABLE */
    r->Hp = 0; r->Tp = 0;
}

static VOID QcRingDef(_In_ PDEVICE_CONTEXT Ctx, ULONG idx, ULONG off, ULONG ringId, ULONG entryDw, ULONG nent,
                      ULONG r0, ULONG r2, ULONG shadow)
{
    PQC_SRNG r = &Ctx->Ring[idx];
    r->Va = Ctx->CeVa + off;
    r->La = Ctx->CeLa + off;
    r->RingId = ringId; r->EntryDw = entryDw; r->Nent = nent;
    r->R0 = r0; r->R2 = r2; r->Shadow = shadow;
    RtlZeroMemory(r->Va, entryDw * 4 * nent);
}

static BOOLEAN QcCePostRx(_In_ PDEVICE_CONTEXT Ctx, ULONG dstIdx, ULONG bufIdx)
{
    PQC_SRNG r = &Ctx->Ring[dstIdx];
    ULONG size = r->EntryDw * r->Nent, next = (r->Hp + r->EntryDw) % size;
    PULONG d;
    ULONG64 la = Ctx->CeRxLa + (ULONG64)bufIdx * QC_RX_BUF_SZ;
    r->Tp = *QcRdp(Ctx, r->RingId);
    if (next == r->Tp) return FALSE;                        /* ring full */
    d = (PULONG)r->Va + r->Hp;
    d[0] = (ULONG)la;
    d[1] = (ULONG)((la >> 32) & 0xFF);
    Ctx->SlotBuf[dstIdx == R_CE1_DST ? 0 : 1][r->Hp / r->EntryDw] = (USHORT)bufIdx;
    r->Hp = next;
    return TRUE;
}

static VOID QcHtcRx(_In_ PDEVICE_CONTEXT Ctx, ULONG pipe, PUCHAR buf, ULONG len);
static VOID QcWmiParseEvent(_In_ PDEVICE_CONTEXT Ctx, ULONG id, PUCHAR p, ULONG plen);
static VOID QcWmiEventPhase3d(_In_ PDEVICE_CONTEXT Ctx, ULONG id, PUCHAR p, ULONG plen);
static VOID QcNoteTarget(_In_ PDEVICE_CONTEXT Ctx, PUCHAR f, ULONG flen, ULONG freq, LONG rssi);
static ULONG QcIeFreq(PUCHAR f, ULONG flen, ULONG rxFreq);
static VOID QcJoinRx(_In_ PDEVICE_CONTEXT Ctx, PUCHAR f, ULONG flen);
static BOOLEAN QcJoin(_In_ PDEVICE_CONTEXT Ctx);

/* ath12k_ce_recv_process_cb(): drain one destination pipe */
static VOID QcCeServiceRx(_In_ PDEVICE_CONTEXT Ctx, ULONG dstIdx, ULONG stsIdx, ULONG pipe)
{
    PQC_SRNG d = &Ctx->Ring[dstIdx], s = &Ctx->Ring[stsIdx];
    ULONG ssize = s->EntryDw * s->Nent, hp, processed = 0;
    KeMemoryBarrier();
    hp = *QcRdp(Ctx, s->RingId);
    while (s->Tp != hp && hp < ssize) {
        PULONG sd = (PULONG)s->Va + s->Tp;
        ULONG len = sd[0] >> 16;
        ULONG slot = d->Sw;                                  /* dest_ring->sw_index */
        ULONG bufIdx = Ctx->SlotBuf[dstIdx == R_CE1_DST ? 0 : 1][slot];
        sd[0] &= 0xFFFF;
        QcHtcRx(Ctx, pipe, Ctx->CeRxVa + (ULONG64)bufIdx * QC_RX_BUF_SZ, len);
        d->Sw = (d->Sw + 1) % d->Nent;
        s->Tp = (s->Tp + s->EntryDw) % ssize;
        QcCePostRx(Ctx, dstIdx, bufIdx);                     /* recycle the same buffer */
        processed++;
    }
    if (processed) {
        KeMemoryBarrier();
        QcShadowWrite(Ctx, d->Shadow, d->Hp);
        QcShadowWrite(Ctx, s->Shadow, s->Tp);
    }
}

static VOID QcCePoll(_In_ PDEVICE_CONTEXT Ctx)
{
    QcCeServiceRx(Ctx, R_CE1_DST, R_CE1_STS, 1);
    QcCeServiceRx(Ctx, R_CE2_DST, R_CE2_STS, 2);
}

/* ath12k_ce_send(): one buffer on a source pipe; transfer_id = HTC endpoint */
static BOOLEAN QcCeSend(_In_ PDEVICE_CONTEXT Ctx, ULONG srcIdx, PVOID data, ULONG len, ULONG transferId)
{
    PQC_SRNG r = &Ctx->Ring[srcIdx];
    ULONG size = r->EntryDw * r->Nent, next = (r->Hp + r->EntryDw) % size;
    ULONG slot = Ctx->TxSlot++ % QC_TX_SLOTS;
    ULONG64 la = Ctx->CeTxLa + (ULONG64)slot * QC_RX_BUF_SZ;
    PULONG d;
    if (len > QC_RX_BUF_SZ) return FALSE;
    r->Tp = *QcRdp(Ctx, r->RingId);
    if (next == r->Tp) { QcLog("CE send: ring %lu full", srcIdx); return FALSE; }
    RtlCopyMemory(Ctx->CeTxVa + (ULONG64)slot * QC_RX_BUF_SZ, data, len);
    d = (PULONG)r->Va + r->Hp;
    d[0] = (ULONG)la;
    d[1] = (ULONG)((la >> 32) & 0xFF) | (len << 16);
    d[2] = transferId & 0xFFFF;
    d[3] = 0;
    r->Hp = next;
    KeMemoryBarrier();
    QcShadowWrite(Ctx, r->Shadow, r->Hp);
    return TRUE;
}

/* ---- HTC ---- */

static VOID QcHtcRx(_In_ PDEVICE_CONTEXT Ctx, ULONG pipe, PUCHAR buf, ULONG len)
{
    ULONG h0, h1, eid, flags, plen, trailer = 0;
    PUCHAR p;
    if (len < 8) { QcLog("HTC rx pipe %lu: short %lu", pipe, len); return; }
    h0 = QcGet32(buf); h1 = QcGet32(buf + 4);
    eid = h0 & 0xFF; flags = (h0 >> 8) & 0xFF; plen = h0 >> 16;
    if (plen + 8 > len) { QcLog("HTC rx pipe %lu: payload %lu > buffer %lu", pipe, plen, len); return; }
    if (flags & 0x02) trailer = h1 & 0xFF;
    p = buf + 8;
    if (trailer && trailer <= plen) {
        /* credit report records: {id, len, pad, pad} + {eid, credits, pad, pad}... */
        PUCHAR t = p + plen - trailer, te = p + plen;
        while (t + 4 <= te) {
            UCHAR rid = t[0], rlen = t[1];
            if (t + 4 + rlen > te) break;
            if (rid == 1) {
                ULONG k;
                for (k = 0; k + 4 <= rlen; k += 4) {
                    if (t[4 + k] == Ctx->WmiEp) Ctx->WmiCredits += t[4 + k + 1];
                }
            }
            t += 4 + rlen;
        }
        plen -= trailer;
    }
    if (plen == 0) return;
    if (eid == 0) {
        ULONG n = plen < sizeof(Ctx->HtcCtl) ? plen : sizeof(Ctx->HtcCtl);
        RtlCopyMemory(Ctx->HtcCtl, p, n);
        Ctx->HtcCtlLen = n;
        Ctx->HtcCtlReady = TRUE;
        QcLog("HTC ctrl msg id %u (%lu bytes) on pipe %lu", QcGet16(p), plen, pipe);
    } else if (eid == Ctx->WmiEp && Ctx->WmiEp != 0) {
        ULONG id = QcGet32(p) & 0xFFFFFF;
        Ctx->WmiEvents++;
        if (id != 0x7001 && id != 0x3001 && (Ctx->WmiEvents <= 60 || !Ctx->WmiReady))
            QcLog("WMI event 0x%05X, %lu bytes (pipe %lu)", id, plen, pipe);
        QcWmiParseEvent(Ctx, id, p, plen);
        QcWmiEventPhase3d(Ctx, id, p, plen);
        if (id == 0x1) Ctx->WmiSvcReady = TRUE;
    } else if (eid == Ctx->HttEp && Ctx->HttEp != 0) {
        ULONG w = QcGet32(p), type = w & 0xFF;
        Ctx->HttRx++;
        if (type == 0) {                                          /* HTT_T2H_MSG_TYPE_VERSION_CONF */
            Ctx->HttVerMinor = (w >> 8) & 0xFF;
            Ctx->HttVerMajor = (w >> 16) & 0xFF;
        } else if ((type == 0x3 || type == 0x1E || type == 0x2B) && plen >= 12) {   /* PEER_MAP / MAP2 / MAP3 */
            ULONG l32 = QcGet32(p + 4), h16 = QcGet32(p + 8) & 0xFFFF, vdev = (w >> 8) & 0xFF, pid = w >> 16;
            QcLog("HTT PEER_MAP(type 0x%lX): vdev %lu peer_id %lu mac %02X:%02X:%02X:%02X:%02X:%02X", type, vdev, pid,
                  l32 & 0xFF, (l32 >> 8) & 0xFF, (l32 >> 16) & 0xFF, l32 >> 24, h16 & 0xFF, h16 >> 8);
            if (Ctx->TgtFound && (l32 & 0xFF) == Ctx->TgtBssid[0] && ((l32 >> 8) & 0xFF) == Ctx->TgtBssid[1] &&
                ((l32 >> 16) & 0xFF) == Ctx->TgtBssid[2] && (l32 >> 24) == Ctx->TgtBssid[3] &&
                (h16 & 0xFF) == Ctx->TgtBssid[4] && (h16 >> 8) == Ctx->TgtBssid[5]) {
                Ctx->PeerId = pid;
                if (type == 0x2B && plen >= 16) { Ctx->HwPeerId = QcGet32(p + 12) & 0xFFFF; Ctx->AstHash = QcGet32(p + 12) >> 16; }
                else { Ctx->HwPeerId = QcGet32(p + 8) >> 16; Ctx->AstHash = plen >= 16 ? (QcGet32(p + 12) & 0xFFFF) : 0; }
                QcLog("  AP peer: hw_peer_id (ast idx) %lu, ast hash 0x%lX", Ctx->HwPeerId, Ctx->AstHash);
                Ctx->PeerMapped = TRUE;
            }
        } else if (Ctx->HttRx <= 40) {
            QcLog("HTT T2H msg type %lu, %lu bytes (dword0 0x%08X)", type, plen, w);
        }
    } else {
        Ctx->HtcOther++;
        if (Ctx->HtcOther <= 5) QcLog("HTC rx eid %lu, %lu bytes, pipe %lu (first dword 0x%08X)", eid, plen, pipe, QcGet32(p));
    }
}

static ULONG QcHtcSend(_In_ PDEVICE_CONTEXT Ctx, ULONG eid, ULONG pipeIdx, PUCHAR payload, ULONG plen, BOOLEAN creditFlow)
{
    UCHAR pkt[QC_RX_BUF_SZ];
    PUCHAR p = pkt;
    if (plen + 8 > sizeof(pkt)) return 0;
    QcPut32(&p, eid | ((creditFlow ? 1u : 0u) << 8) | (plen << 16));
    QcPut32(&p, (Ctx->HtcSeq[eid & 7]++ & 0xFF) << 8);
    RtlCopyMemory(p, payload, plen);
    return QcCeSend(Ctx, pipeIdx, pkt, plen + 8, eid) ? 1 : 0;
}

static BOOLEAN QcWaitHtcCtl(_In_ PDEVICE_CONTEXT Ctx, ULONG ms, PCSTR what)
{
    ULONG t0 = QcNowMs();
    while (QcNowMs() - t0 < ms && !Ctx->HtcCtlReady) {
        QcCePoll(Ctx);
        QcPollEvents(Ctx, t0);
        QcSleepMs(2);
    }
    QcLog("%s: %s after %lu ms", what, Ctx->HtcCtlReady ? "received" : "NOT received", QcNowMs() - t0);
    return Ctx->HtcCtlReady;
}

/* ath12k_htc_connect_service() */
static ULONG QcHtcConnect(_In_ PDEVICE_CONTEXT Ctx, ULONG svcId, ULONG txAlloc, BOOLEAN disableCredit, PCSTR name)
{
    UCHAR msg[8];
    PUCHAR p = msg;
    ULONG flags = (txAlloc & 0xFF) << 8, status, eid, maxlen;
    if (disableCredit) flags |= (1u << 3);
    QcPut32(&p, 2 | (svcId << 16));        /* CONNECT_SERVICE_ID | service id */
    QcPut32(&p, flags);
    Ctx->HtcCtlReady = FALSE;
    if (!QcHtcSend(Ctx, 0, R_CE0_SRC, msg, 8, FALSE)) { QcLog("%s: send failed", name); return 0xFF; }
    if (!QcWaitHtcCtl(Ctx, 3000, name)) return 0xFF;
    if (Ctx->HtcCtlLen < 12 || QcGet16(Ctx->HtcCtl) != 3) { QcLog("%s: bad response", name); return 0xFF; }
    status = Ctx->HtcCtl[4];
    eid = Ctx->HtcCtl[5];
    maxlen = QcGet16(Ctx->HtcCtl + 6);
    QcLog("%s: service 0x%04X status %lu eid %lu max_msg %lu", name, QcGet16(Ctx->HtcCtl + 2), status, eid, maxlen);
    return status == 0 ? eid : 0xFF;
}

/* ---------- Phase 3c: datapath hardware setup before WMI_INIT (ath12k_dp_setup and friends) ---------- */

#define QC_REO_BASE   0xa38000u
#define QC_TCL_BASE   0xa44000u
#define QC_WBM_BASE   0xa34000u

typedef struct _QC_DPDEF {
    PCSTR  Name;
    ULONG  RingId, EntryDw, Nent, R0, R2, Shadow;
    BOOLEAN Dst;        /* HAL_SRNG_DIR_DST */
    ULONG  Batch, TimerUs;
} QC_DPDEF;

/* Allocate + hw-init one UMAC ring exactly like ath12k_dp_srng_setup() -> ath12k_hal_srng_setup() */
static BOOLEAN QcDpRing(_In_ PDEVICE_CONTEXT Ctx, ULONG idx, const QC_DPDEF *d)
{
    PQC_SRNG r = &Ctx->Dp[idx];
    ULONG bytes = d->EntryDw * 4 * d->Nent;
    NTSTATUS st;
    if (Ctx->DpBuf[idx] == NULL) {
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, bytes, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->DpBuf[idx]);
        if (!NT_SUCCESS(st)) { Ctx->DpBuf[idx] = NULL; QcLog("DP ring %s: alloc %lu failed 0x%08X", d->Name, bytes, st); return FALSE; }
    }
    r->Va = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->DpBuf[idx]);
    r->La = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->DpBuf[idx]).QuadPart;
    r->RingId = d->RingId; r->EntryDw = d->EntryDw; r->Nent = d->Nent;
    r->R0 = d->R0; r->R2 = d->R2; r->Shadow = d->Shadow;
    RtlZeroMemory(r->Va, bytes);
    if (d->Dst) {
        QcSrngDstHwInit(Ctx, r, ((d->TimerUs >> 3) << 16) | (d->Batch * d->EntryDw));
    } else if (d->RingId == 120) {
        /* WBM idle link: no TP address, MSI_RING_ID_DISABLE in MISC */
        QcWrite32(Ctx, r->R0 + 0x00, (ULONG)r->La);
        QcWrite32(Ctx, r->R0 + 0x04, (ULONG)((r->La >> 32) & 0xFF) | ((r->EntryDw * r->Nent) << 8));
        QcWrite32(Ctx, r->R0 + 0x08, r->EntryDw);
        QcWrite32(Ctx, r->R0 + 0x30, (d->TimerUs << 16) | (d->Batch * d->EntryDw));
        QcWrite32(Ctx, r->R0 + 0x34, 0);
        QcWrite32(Ctx, r->R2 + 0, 0);
        QcWrite32(Ctx, r->R2 + 4, 0);
        *QcRdp(Ctx, r->RingId) = 0;
        QcWrite32(Ctx, r->R0 + 0x10, (1u << 0) | (1u << 1) | (1u << 6));
        r->Hp = 0; r->Tp = 0;
    } else {
        QcSrngSrcHwInit(Ctx, r, (d->TimerUs << 16) | (d->Batch * d->EntryDw), 0);
    }
    return TRUE;
}

static BOOLEAN QcDpSetup(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG i, n = 0, bank, nEnt, cookie, filled = 0;
    NTSTATUS st;
    QC_DPDEF d;
    PQC_SRNG idle;
    static const ULONG bankSize[3] = { 0x200000, 0x200000, 640 };   /* 32768 * 128 + 128 split as ath12k does */
    const ULONG cmem = Ctx->CmemBase;
    const ULONG nSpt = 64 * 4 + 24;                                 /* tx 32768/512 * 4 pools + rx 12288/512 */

    QcLog("--- Phase 3c: datapath setup (ath12k_dp_setup) ---");

    /* ath12k_wbm_idle_ring_setup(): n_link_desc = 18560 -> 32768 */
    d.Name = "WBM_IDLE_LINK"; d.RingId = 120; d.EntryDw = 2; d.Nent = 32768;
    d.R0 = QC_WBM_BASE + 0xd3c; d.R2 = QC_WBM_BASE + 0x30b8; d.Shadow = 19; d.Dst = FALSE; d.Batch = 1; d.TimerUs = 256;
    if (!QcDpRing(Ctx, n++, &d)) return FALSE;
    idle = &Ctx->Dp[0];

    /* ath12k_dp_link_desc_setup(): 3 banks, fill the idle ring with link descriptor addresses */
    for (bank = 0; bank < 3; bank++) {
        if (Ctx->LinkBank[bank] == NULL) {
            WDF_COMMON_BUFFER_CONFIG cfg;
            WDF_COMMON_BUFFER_CONFIG_INIT(&cfg, 127);                 /* HAL_LINK_DESC_ALIGN */
            st = WdfCommonBufferCreateWithConfig(Ctx->DmaEnabler, bankSize[bank], &cfg, WDF_NO_OBJECT_ATTRIBUTES,
                                                 &Ctx->LinkBank[bank]);
            if (!NT_SUCCESS(st)) { Ctx->LinkBank[bank] = NULL; QcLog("link desc bank %lu alloc failed 0x%08X", bank, st); return FALSE; }
        }
        RtlZeroMemory(WdfCommonBufferGetAlignedVirtualAddress(Ctx->LinkBank[bank]), bankSize[bank]);
    }
    for (bank = 0; bank < 3; bank++) {
        ULONG64 pa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->LinkBank[bank]).QuadPart;
        nEnt = bankSize[bank] / 128;
        while (nEnt) {
            ULONG size = idle->EntryDw * idle->Nent, next = (idle->Hp + idle->EntryDw) % size;
            PULONG e;
            if (next == idle->Tp) break;                          /* ring full */
            e = (PULONG)idle->Va + idle->Hp;
            cookie = ((nEnt + 0x4000) << 3) | bank;               /* DP_LINK_DESC_COOKIE_SET */
            e[0] = (ULONG)pa;
            e[1] = (ULONG)((pa >> 32) & 0xFF) | (1u << 8) /* RBM WBM_DEV0_IDLE_DESC_LIST */ | (cookie << 12);
            idle->Hp = next;
            nEnt--; pa += 128; filled++;
        }
    }
    KeMemoryBarrier();
    QcShadowWrite(Ctx, idle->Shadow, idle->Hp);
    QcLog("WBM idle ring filled with %lu link descriptors", filled);

    /* ath12k_dp_cc_init() + ath12k_dp_cmem_init(): SPT pages, PPT entries in CMEM */
    if (Ctx->SptBuf == NULL) {
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, nSpt * 4096, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->SptBuf);
        if (!NT_SUCCESS(st)) { Ctx->SptBuf = NULL; QcLog("SPT alloc failed 0x%08X", st); return FALSE; }
    }
    RtlZeroMemory(WdfCommonBufferGetAlignedVirtualAddress(Ctx->SptBuf), nSpt * 4096);
    {
        ULONG64 spt = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->SptBuf).QuadPart;
        if (spt & 0xFFF) { QcLog("SPT not 4K aligned"); return FALSE; }
        for (i = 0; i < nSpt; i++) QcWrite32(Ctx, cmem + 4 * i, (ULONG)((spt + 4096ull * i) >> 12));
        QcLog("CMEM 0x%X: %lu PPT entries written (SPT pages at 0x%llX)", cmem, nSpt, spt);
    }

    /* ath12k_dp_srng_common_setup() */
    d.Name = "SW2WBM_RELEASE"; d.RingId = 121; d.EntryDw = 8; d.Nent = 64;
    d.R0 = QC_WBM_BASE + 0x37c; d.R2 = QC_WBM_BASE + 0x3010; d.Shadow = 20; d.Dst = FALSE; d.Batch = 1; d.TimerUs = 256;
    if (!QcDpRing(Ctx, n++, &d)) return FALSE;
    for (i = 0; i < 3; i++) {
        static const ULONG wbmRing[3] = { 0, 2, 4 };               /* ath12k_hal_tcl_to_wbm_rbm_map_wcn7850 */
        ULONG w = wbmRing[i];
        d.Name = "TCL_DATA"; d.RingId = 24 + i; d.EntryDw = 8; d.Nent = 512;
        d.R0 = QC_TCL_BASE + 0x900 + 0x78 * i; d.R2 = QC_TCL_BASE + 0x2000 + 8 * i; d.Shadow = 12 + i;
        d.Dst = FALSE; d.Batch = 1; d.TimerUs = 256;
        if (!QcDpRing(Ctx, n++, &d)) return FALSE;
        d.Name = "WBM2SW tx comp"; d.RingId = 128 + w; d.EntryDw = 8; d.Nent = 32768;
        d.R0 = QC_WBM_BASE + 0xe08 + 0x78 * w; d.R2 = QC_WBM_BASE + 0x30c8 + 8 * w; d.Shadow = 21 + w;
        d.Dst = TRUE; d.Batch = 256; d.TimerUs = 1000;
        if (!QcDpRing(Ctx, n++, &d)) return FALSE;
    }
    d.Name = "REO_REINJECT"; d.RingId = 16; d.EntryDw = 8; d.Nent = 32;
    d.R0 = QC_REO_BASE + 0x304; d.R2 = QC_REO_BASE + 0x3028; d.Shadow = 9; d.Dst = FALSE; d.Batch = 1; d.TimerUs = 256;
    if (!QcDpRing(Ctx, n++, &d)) return FALSE;
    d.Name = "WBM2SW rx_rel"; d.RingId = 128 + 3; d.EntryDw = 8; d.Nent = 16384;
    d.R0 = QC_WBM_BASE + 0xe08 + 0x78 * 3; d.R2 = QC_WBM_BASE + 0x30c8 + 8 * 3; d.Shadow = 21 + 3; d.Dst = TRUE; d.Batch = 1; d.TimerUs = 256;
    if (!QcDpRing(Ctx, n++, &d)) return FALSE;
    d.Name = "REO_EXCEPTION"; d.RingId = 0; d.EntryDw = 8; d.Nent = 128;
    d.R0 = QC_REO_BASE + 0x8a4; d.R2 = QC_REO_BASE + 0x3088; d.Shadow = 8; d.Dst = TRUE; d.Batch = 1; d.TimerUs = 256;
    if (!QcDpRing(Ctx, n++, &d)) return FALSE;
    d.Name = "REO_CMD"; d.RingId = 20; d.EntryDw = 12; d.Nent = 256;
    d.R0 = QC_REO_BASE + 0x28c; d.R2 = QC_REO_BASE + 0x3020; d.Shadow = 10; d.Dst = FALSE; d.Batch = 1; d.TimerUs = 256;
    if (!QcDpRing(Ctx, n++, &d)) return FALSE;
    {   /* ath12k_wifi7_hal_reo_init_cmd_ring_tlv64(): command number in each descriptor */
        PQC_SRNG c = &Ctx->Dp[n - 1];
        for (i = 0; i < c->Nent; i++) *((PULONG)(c->Va + i * 48 + 8)) = (i + 1) & 0xFFFF;
    }
    d.Name = "REO_STATUS"; d.RingId = 21; d.EntryDw = 28; d.Nent = 2048;
    d.R0 = QC_REO_BASE + 0xa84; d.R2 = QC_REO_BASE + 0x30a8; d.Shadow = 11; d.Dst = TRUE; d.Batch = 1; d.TimerUs = 256;
    if (!QcDpRing(Ctx, n++, &d)) return FALSE;

    /* ath12k_wifi7_hal_reo_hw_setup(ring_hash_map) */
    {
        ULONG v = QcRead32(Ctx, QC_REO_BASE + 0x0);
        QcWrite32(Ctx, QC_REO_BASE + 0x0, v | (1u << 2) | (1u << 3));
        v = QcRead32(Ctx, QC_REO_BASE + 0xb7c);
        v &= ~((0xFu << 17) | (0xFu << 21));                     /* FRAG/BAR dst ring = REO2SW0 (0) */
        QcWrite32(Ctx, QC_REO_BASE + 0xb7c, v);
        QcWrite32(Ctx, QC_REO_BASE + 0xb08, 100000);
        QcWrite32(Ctx, QC_REO_BASE + 0xb0c, 100000);
        QcWrite32(Ctx, QC_REO_BASE + 0xb10, 100000);
        QcWrite32(Ctx, QC_REO_BASE + 0xb14, 40000);
        QcWrite32(Ctx, QC_REO_BASE + 0xc, 0x43214321);
        QcWrite32(Ctx, QC_REO_BASE + 0x10, 0x43214321);
    }
    Ctx->DpCount = n;
    QcLog("Datapath common rings set up (%lu rings); WBM idle R0 readback base 0x%08X misc 0x%08X", n,
          QcRead32(Ctx, QC_WBM_BASE + 0xd3c), QcRead32(Ctx, QC_WBM_BASE + 0xd3c + 0x10));
    return TRUE;
}

/* ath12k_wifi7_hal_cc_config() + ath12k_dp_rx_pdev_reo_setup(): run after SERVICE_READY, before WMI_INIT */
static BOOLEAN QcDpPreInit(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG v, i, n = Ctx->DpCount;
    QC_DPDEF d;
    const ULONG cmem = Ctx->CmemBase;

    QcWrite32(Ctx, QC_REO_BASE + 0x50, cmem);
    QcWrite32(Ctx, QC_REO_BASE + 0x54, 0x10 | (19u << 8) | (8u << 13) | (1u << 18) | (1u << 19) | (1u << 20));
    QcWrite32(Ctx, QC_WBM_BASE + 0x40, cmem);
    QcWrite32(Ctx, QC_WBM_BASE + 0x44, 0x10 | (19u << 8) | (8u << 13) | (1u << 18));
    v = QcRead32(Ctx, QC_WBM_BASE + 0x90);
    QcWrite32(Ctx, QC_WBM_BASE + 0x90, v | (1u << 0) | (1u << 1) | (1u << 3));
    v = QcRead32(Ctx, QC_WBM_BASE + 0x94);
    QcWrite32(Ctx, QC_WBM_BASE + 0x94, v | (1u << 8) | (1u << 1) | (1u << 3) | (1u << 4) | (1u << 5));
    QcLog("Cookie conversion configured (CMEM 0x%X)", cmem);

    for (i = 0; i < 8; i++) {                                     /* DP_REO_DST_RING_MAX */
        d.Name = "REO_DST"; d.RingId = 1 + i; d.EntryDw = 8; d.Nent = 2048;
        d.R0 = QC_REO_BASE + 0x4e4 + 0x78 * i; d.R2 = QC_REO_BASE + 0x3048 + 8 * i; d.Shadow = i;
        d.Dst = TRUE; d.Batch = 128; d.TimerUs = 200;
        if (!QcDpRing(Ctx, n++, &d)) return FALSE;
    }
    QcLog("REO destination rings set up (8)");
    return TRUE;
}

/* ---------- Phase 3b: WMI service parsing, WMI_INIT, WMI_READY ---------- */

static BOOLEAN QcSvc(_In_ PDEVICE_CONTEXT Ctx, ULONG bit)
{
    if (bit < 128) return (Ctx->SvcBm[bit / 4] >> (bit % 4)) & 1;              /* WMI_SERVICE_BITS_IN_SIZE32 = 4 */
    if (bit < 256) return (Ctx->SvcExtBm[(bit - 128) / 32] >> (bit % 32)) & 1;
    if ((bit - 256) / 32 < 16) return (Ctx->SvcExt2Bm[(bit - 256) / 32] >> (bit % 32)) & 1;
    return FALSE;
}

/* Walk the TLVs of one WMI event (p points at wmi_cmd_hdr) */
static VOID QcWmiParseEvent(_In_ PDEVICE_CONTEXT Ctx, ULONG id, PUCHAR p, ULONG plen)
{
    ULONG off = 4, arrIdx = 0;
    while (off + 4 <= plen) {
        ULONG h = QcGet32(p + off), tag = h >> 16, len = h & 0xFFFF, i;
        PUCHAR v = p + off + 4;
        if (off + 4 + len > plen) break;
        if (id == 0x1) {                                   /* SERVICE_READY */
            if (tag == 0x20 && len >= 40) {
                Ctx->NumRfChains = QcGet32(v + 36);
                Ctx->FwHtCap = QcGet32(v + 40); Ctx->FwVhtCap = QcGet32(v + 44);
                QcLog("  SERVICE_READY: fw_build 0x%08X phy_cap 0x%X max_frag %lu num_rf_chains %lu ht_cap 0x%X vht_cap 0x%X",
                      QcGet32(v), QcGet32(v + 28), QcGet32(v + 32), Ctx->NumRfChains, QcGet32(v + 40), QcGet32(v + 44));
                if (len >= 64) QcLog("  hw tx power min %lu max %lu, num_mem_reqs %lu", QcGet32(v + 52), QcGet32(v + 56), QcGet32(v + 72));
            } else if (tag == 0x10 && arrIdx == 0) {
                for (i = 0; i < 32 && i * 4 + 4 <= len; i++) Ctx->SvcBm[i] = QcGet32(v + i * 4);
                arrIdx++;
            }
        } else if (id == 0x3) {                            /* SERVICE_AVAILABLE */
            if (tag == 0x22F && len >= 20) {   /* WMI_TAG_SERVICE_AVAILABLE_EVENT */          /* wmi_service_segment_offset, then 4 bitmap words */
                for (i = 0; i < 4; i++) Ctx->SvcExtBm[i] = QcGet32(v + 4 + i * 4);
            } else if (tag == 0x10) {
                for (i = 0; i < 16 && i * 4 + 4 <= len; i++) Ctx->SvcExt2Bm[i] = QcGet32(v + i * 4);
            }
        } else if (id == 0x4022) {                         /* SERVICE_READY_EXT2 */
            if (tag == 0x334 && len >= 32) {
                Ctx->TargetCapFlags = QcGet32(v + 28);
                QcLog("  SERVICE_READY_EXT2: reg_db_version 0x%X target_cap_flags 0x%X", QcGet32(v), Ctx->TargetCapFlags);
                Ctx->Ext2Ready = TRUE;
            }
        } else if (id == 0x2) {                            /* READY */
            if (tag == 0x23 && len >= 32) {
                PUCHAR m = v + 24;
                QcLog("  WMI READY: status %lu, MAC %02X:%02X:%02X:%02X:%02X:%02X, extra MACs %lu, total peers %lu",
                      QcGet32(v + 32), m[0], m[1], m[2], m[3], m[4], m[5], len >= 44 ? QcGet32(v + 40) : 0,
                      len >= 48 ? QcGet32(v + 44) : 0);
                RtlCopyMemory(Ctx->MacAddr, m, 6);
                Ctx->WmiReady = TRUE;
            }
        }
        off += 4 + len;
    }
}

/* ath12k_wmi_cmd_send(): WMI header + HTC on the WMI endpoint (credit flow enabled) */
static BOOLEAN QcWmiSend(_In_ PDEVICE_CONTEXT Ctx, ULONG cmdId, PUCHAR body, ULONG len, PCSTR name)
{
    UCHAR buf[1024];
    PUCHAR p = buf;
    ULONG t0 = QcNowMs();
    if (len + 4 > sizeof(buf)) return FALSE;
    while (Ctx->WmiCredits == 0 && QcNowMs() - t0 < 3000) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcSleepMs(2); }
    if (Ctx->WmiCredits == 0) { QcLog("%s: no WMI credits", name); return FALSE; }
    QcPut32(&p, cmdId & 0xFFFFFF);
    RtlCopyMemory(p, body, len);
    if (!QcHtcSend(Ctx, Ctx->WmiEp, R_CE3_SRC, buf, len + 4, TRUE)) { QcLog("%s: CE send failed", name); return FALSE; }
    Ctx->WmiCredits--;
    QcLog("%s sent (%lu bytes), WMI credits left %lu", name, len + 4, Ctx->WmiCredits);
    return TRUE;
}

/* ---------- Phase 3d.1: rx datapath (ath12k_dp_rx_alloc + ath12k_dp_rx_htt_setup, WCN7850 params) ---------- */

/* LMAC rings: pointers live in host memory (rdp indexed by ring_id, wrp by ring_id - 160) */
#define QC_WRP_OFF      0x0000u
#define QC_RXR_SIZE     0x2D000u
/* Refill buffers posted (refill ring holds 8192, rx_mac_buf 4096). v0.22.7: 4096 as ath12k fills its RXDMA buffer ring.
   With BA the REO keeps out-of-order MPDUs (every MSDU of an A-MSDU in its own buffer) until the hole is filled:
   3 TIDs x window 64 x up to ~7 MSDUs (VHT max MPDU 11454) > 1024, so a 1024-buffer pool can be held entirely
   by REO, starving RXDMA (no ACKs, no beacons, and the retransmission that would fill the hole cannot land). */
#define QC_RX_NBUF_MAX  4096u
static ULONG g_QcRxNbuf = QC_RX_NBUF_MAX;      /* actual count: 4096, or 2048/1024 if the contiguous allocation fails */
#define QC_RX_NBUF      g_QcRxNbuf
/* v0.22.8 buffer accounting: when each refill buffer was last handed to the firmware, and how often it came back */
static ULONG g_QcRxPostMs[QC_RX_NBUF_MAX];
static ULONG g_QcRxRet[QC_RX_NBUF_MAX];
#define QC_MON_NBUF     256u           /* status buffers per ring, recycled cyclically over 1024 slots */

static volatile ULONG *QcWrp(_In_ PDEVICE_CONTEXT Ctx, ULONG idx)
{
    return (volatile ULONG *)(Ctx->RxRingVa + QC_WRP_OFF) + idx;
}

static VOID QcLRingInit(_In_ PDEVICE_CONTEXT Ctx, ULONG k, PCSTR name, ULONG ringId, ULONG off, ULONG entryDw, ULONG nent, BOOLEAN dst)
{
    PQC_LRING r = &Ctx->LRing[k];
    r->Name = name; r->RingId = ringId; r->EntryDw = entryDw; r->Nent = nent; r->Dst = dst;
    r->Va = Ctx->RxRingVa + off; r->La = Ctx->RxRingLa + off;
    r->WrpIdx = ringId - 160; r->Hp = 0; r->Tp = 0;
    RtlZeroMemory(r->Va, entryDw * 4 * nent);
    *QcRdp(Ctx, ringId) = 0;
    *QcWrp(Ctx, r->WrpIdx) = 0;
}

/* ath12k_wifi7_hal_rx_buf_addr_info_set() */
static VOID QcLRingPut(PQC_LRING r, ULONG64 pa, ULONG cookie, ULONG rbm)
{
    PULONG e = (PULONG)(r->Va + r->Hp * 4);
    e[0] = (ULONG)pa;
    e[1] = (ULONG)((pa >> 32) & 0xFF) | ((rbm & 0xF) << 8) | ((cookie & 0xFFFFF) << 12);
    r->Hp = (r->Hp + r->EntryDw) % (r->EntryDw * r->Nent);
}

/* ath12k_dp_tx_htt_srng_setup() */
static BOOLEAN QcHttSrngSetup(_In_ PDEVICE_CONTEXT Ctx, PQC_LRING r, ULONG pdev, ULONG htType, ULONG htId,
                              ULONG batch, ULONG timerUs, ULONG lowThresh)
{
    UCHAR m[52];
    PUCHAR p = m;
    ULONG64 rdpLa = Ctx->CeLa + CE_OFF_RDP + 4ull * r->RingId;
    ULONG64 wrpLa = Ctx->RxRingLa + QC_WRP_OFF + 4ull * r->WrpIdx;
    ULONG64 hp = r->Dst ? rdpLa : wrpLa, tp = r->Dst ? wrpLa : rdpLa;
    QcPut32(&p, 0x0B | (pdev << 8) | (htId << 16) | (htType << 24));
    QcPut32(&p, (ULONG)r->La);
    QcPut32(&p, (ULONG)(r->La >> 32) & 0xFF);
    QcPut32(&p, (r->EntryDw << 16) | ((r->Nent * r->EntryDw) & 0xFFFF) | (htType == 1 ? (1u << 25) : 0));
    QcPut32(&p, (ULONG)hp); QcPut32(&p, (ULONG)(hp >> 32));
    QcPut32(&p, (ULONG)tp); QcPut32(&p, (ULONG)(tp >> 32));
    QcPut32(&p, 0); QcPut32(&p, 0); QcPut32(&p, 0);           /* no MSI: polled */
    QcPut32(&p, ((batch * r->EntryDw) & 0x7FFF) | ((timerUs >> 3) << 16));
    QcPut32(&p, lowThresh & 0xFFFF);
    if (!QcHtcSend(Ctx, Ctx->HttEp, R_CE4_SRC, m, (ULONG)(p - m), FALSE)) { QcLog("HTT SRING_SETUP %s: send failed", r->Name); return FALSE; }
    QcLog("HTT SRING_SETUP %s: ring_id %lu pdev %lu htt type %lu id %lu, %lu x %lu dw at 0x%llX hp@0x%llX tp@0x%llX",
          r->Name, r->RingId, pdev, htType, htId, r->Nent, r->EntryDw, r->La, hp, tp);
    return TRUE;
}

/* ath12k_dp_rxdma_ring_sel_config_wcn7850() -> ath12k_dp_tx_htt_rx_filter_setup() */
static BOOLEAN QcHttRxSelCfg(_In_ PDEVICE_CONTEXT Ctx, ULONG pdev)
{
    UCHAR m[68];
    PUCHAR p = m;
    QcPut32(&p, 0x0C | (pdev << 8) | (0u << 16) /* HTT_RXDMA_HOST_BUF_RING */ | (1u << 26) /* offset valid */ | (1u << 28) /* EN_RXMON */);
    QcPut32(&p, 0x800);                     /* DP_RXDMA_REFILL_RING_SIZE as rx_buf_size */
    QcPut32(&p, 0);
    QcPut32(&p, 0);
    QcPut32(&p, 0x1000000);                 /* FP ctrl BAR */
    QcPut32(&p, 0x1240000);                 /* FP data MCAST | UCAST | NULL_DATA */
    QcPut32(&p, 0xD);                       /* HTT_RX_TLV_FLAGS_RXDMA_RING */
    QcPut32(&p, 400 | (272u << 16));        /* rx_packet_offset = sizeof(hal_rx_desc_wcn7850), header offset = pkt_hdr_tlv */
    QcPut32(&p, 0 | (144u << 16));          /* mpdu_end 0, mpdu_start_tag 144 */
    QcPut32(&p, 0);                         /* msdu_end_tag 0, msdu_start 0 */
    QcPut32(&p, 0);                         /* attention */
    QcPut32(&p, 0);                         /* info2 */
    QcPut32(&p, 0); QcPut32(&p, 0);         /* reserved */
    QcPut32(&p, 0); QcPut32(&p, 0);         /* word masks */
    QcPut32(&p, 0);                         /* info3 */
    if (!QcHtcSend(Ctx, Ctx->HttEp, R_CE4_SRC, m, (ULONG)(p - m), FALSE)) { QcLog("HTT RX_RING_SELECTION_CFG pdev %lu: send failed", pdev); return FALSE; }
    QcLog("HTT RX_RING_SELECTION_CFG sent for rx_mac_buf ring pdev %lu", pdev);
    return TRUE;
}

/* ---------- Phase 4b: rx data path (REO destination rings) ---------- */

static PQC_SRNG QcDpFind(_In_ PDEVICE_CONTEXT Ctx, ULONG ringId)
{
    ULONG i;
    for (i = 0; i < 24; i++) if (Ctx->Dp[i].Va && Ctx->Dp[i].RingId == ringId) return &Ctx->Dp[i];
    return NULL;
}

static VOID QcNdisIndicateRx(_In_ PDEVICE_CONTEXT Ctx, PUCHAR frame, ULONG len);

static VOID QcRxFrame(_In_ PDEVICE_CONTEXT Ctx, ULONG ringId, PULONG d, PUCHAR buf)
{
    ULONG mlen = QcGet32(buf + 80) & 0x3FFF, l3pad = (QcGet16(buf + 50) & 0xC00) >> 10, decap = (QcGet32(buf + 84) >> 8) & 3;
    ULONG first = d[4] & 1, last = (d[4] >> 1) & 1, cont = (d[4] >> 2) & 1;
    PUCHAR pl = buf + 400 + l3pad;
    ULONG et = (mlen >= 14) ? ((pl[12] << 8) | pl[13]) : 0;
    Ctx->RxFrames++;
    if (Ctx->RxFrames <= 10)
        QcLog("  RX DATA ring %lu len %lu decap %lu first/last %lu/%lu: %02X:%02X:%02X:%02X:%02X:%02X <- %02X:%02X:%02X:%02X:%02X:%02X type 0x%04X",
              ringId, mlen, decap, first, last, pl[0], pl[1], pl[2], pl[3], pl[4], pl[5], pl[6], pl[7], pl[8], pl[9], pl[10], pl[11], et);
    if (cont) { Ctx->RxDropped++; Ctx->DropFrag++; return; }        /* MSDU spans several buffers (RX_MSDU_DESC_INFO0_MSDU_CONTINUATION) */
    UNREFERENCED_PARAMETER(first); UNREFERENCED_PARAMETER(last);
    if (mlen < 14 || mlen > 2048 - 400 - l3pad) { Ctx->RxDropped++; Ctx->DropLen++; return; }
    if (decap != 2 && decap != 3) { Ctx->RxDropped++; Ctx->DropDecap++; return; }        /* only ethernet II / 802.3 frames go up */
    if (RtlCompareMemory(pl + 6, Ctx->MacAddr, 6) == 6) { Ctx->RxDropped++; Ctx->DropOwn++; return; }   /* our own broadcast echoed by the AP */
    if (Ctx->WdiMode) {
        if (!Ctx->Joined || Ctx->Wdi == NULL) { Ctx->RxDropped++; Ctx->DropNdis++; return; }
        if (et == 0x888E) Ctx->EapolRx++;
        Ctx->RcvOk++; Ctx->RcvBytes += mlen;
        if (pl[0] & 1) Ctx->RcvMcast++; else Ctx->RcvUcast++;
        Ctx->LastApRxMs = QcNowMs();
        QcWdiRxFrame(Ctx->Wdi, pl, mlen, decap == 2, Ctx->TgtBssid, Ctx->KeysInstalled);
        return;
    }
    if (decap == 2 && et == 0x888E) {
        ULONG n = mlen - 14;
        if (n <= sizeof(Ctx->EapolQ[0]) && Ctx->EapolQn < 4) {
            RtlCopyMemory(Ctx->EapolQ[Ctx->EapolQn], pl + 14, n);
            Ctx->EapolQLen[Ctx->EapolQn] = n;
            Ctx->EapolQn++;
        }
        Ctx->EapolRx++;
        return;
    }
    if (decap == 2 && et == 0x0800 && mlen >= 14 + 20 + 8 + 240 && pl[14 + 9] == 17 && pl[14 + 20 + 3] == 68 && Ctx->DhcpLogged < 6) {
        PUCHAR bp = pl + 14 + 20 + 8;
        Ctx->DhcpLogged++;
        QcLog("  DHCP from %u.%u.%u.%u: your IP %u.%u.%u.%u", pl[26], pl[27], pl[28], pl[29], bp[16], bp[17], bp[18], bp[19]);
    }
    QcNdisIndicateRx(Ctx, pl, mlen);
}

static VOID QcDpRxPoll(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG r;
    if (!Ctx->RxSetupDone || Ctx->RxDataVa == NULL || Ctx->InRxPoll) return;
    Ctx->InRxPoll = TRUE;
    for (r = 0; r <= 8; r++) {                                    /* ring 0 = REO exception, 1..8 = REO2SW dst */
        PQC_SRNG s = QcDpFind(Ctx, r);
        ULONG size, hp, n = 0;
        if (s == NULL) continue;
        size = s->EntryDw * s->Nent;
        KeMemoryBarrier();
        hp = *QcRdp(Ctx, s->RingId) % size;
        while (s->Tp != hp) {
            PULONG d = (PULONG)s->Va + s->Tp;
            ULONG64 va = ((ULONG64)d[6] << 32) | d[5];
            if (r == 0) {
                Ctx->RxExc++;
                if (Ctx->RxExc <= 10) QcLog("  REO EXCEPTION entry: info0 0x%08X (push %lu err %lu) buf 0x%08X%08X", d[7], (d[7] >> 1) & 3, (d[7] >> 3) & 0x1F, d[1], d[0]);
            } else if (va >= Ctx->RxDataLa && va < Ctx->RxDataLa + QC_RX_NBUF * 2048ull) {
                ULONG idx = (ULONG)((va - Ctx->RxDataLa) / 2048), page = 256 + idx / 512, slot = idx % 512;
                QcRxFrame(Ctx, r, d, Ctx->RxDataVa + idx * 2048ull);
                QcLRingPut(&Ctx->LRing[0], Ctx->RxDataLa + 2048ull * idx, (page << 9) | slot, 6);   /* give it back */
                g_QcRxPostMs[idx] = QcNowMs(); g_QcRxRet[idx]++;
                n++;
            } else {
                Ctx->RxBadVa++;
                if (Ctx->RxBadVa <= 5) QcLog("  REO ring %lu: descriptor VA 0x%llX not one of ours (cookie 0x%X)", r, va, d[1] >> 12);
            }
            s->Tp = (s->Tp + s->EntryDw) % size;
        }
        if (n) { KeMemoryBarrier(); *QcWrp(Ctx, Ctx->LRing[0].WrpIdx) = Ctx->LRing[0].Hp; }
        KeMemoryBarrier();
        QcShadowWrite(Ctx, s->Shadow, s->Tp);
    }
    {   /* WBM2SW rx release (errors routed by REO/RXDMA) */
        PQC_SRNG s = QcDpFind(Ctx, 131);
        if (s) {
            ULONG size = s->EntryDw * s->Nent, hp, n = 0;
            KeMemoryBarrier();
            hp = *QcRdp(Ctx, s->RingId) % size;
            while (s->Tp != hp) {
                PULONG d = (PULONG)s->Va + s->Tp;
                ULONG64 va = ((ULONG64)d[1] << 32) | d[0];          /* hal_wbm_release_ring_cc_rx: buf_va_lo/hi */
                Ctx->RxWbmRel++;
                Ctx->WbmSrc[d[2] & 7]++;
                if (Ctx->RxWbmRel <= 20) QcLog("  WBM rx release: src %lu desc_type %lu rxdma push/err %lu/%lu reo push/err %lu/%lu | %08X %08X %08X %08X %08X %08X %08X %08X",
                    d[2] & 7, (d[2] >> 6) & 7, (d[2] >> 17) & 3, (d[2] >> 19) & 0x1F, (d[2] >> 24) & 3, (d[2] >> 26) & 0x1F,
                    d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
                if (((d[2] >> 6) & 7) == 0 && va >= Ctx->RxDataLa && va < Ctx->RxDataLa + QC_RX_NBUF * 2048ull && ((va - Ctx->RxDataLa) % 2048) == 0) {
                    ULONG idx = (ULONG)((va - Ctx->RxDataLa) / 2048);
                    QcLRingPut(&Ctx->LRing[0], Ctx->RxDataLa + 2048ull * idx, ((256 + idx / 512) << 9) | (idx % 512), 6);   /* give it back */
                    g_QcRxPostMs[idx] = QcNowMs(); g_QcRxRet[idx]++;
                    Ctx->WbmRet++; n++;
                }
                s->Tp = (s->Tp + s->EntryDw) % size;
            }
            if (n) { KeMemoryBarrier(); *QcWrp(Ctx, Ctx->LRing[0].WrpIdx) = Ctx->LRing[0].Hp; }
            KeMemoryBarrier();
            QcShadowWrite(Ctx, s->Shadow, s->Tp);
        }
    }
    Ctx->InRxPoll = FALSE;
}

/* keep the monitor status rings full and drain the rxdma error ring (we do not parse them yet) */
static VOID QcTxCompPoll(_In_ PDEVICE_CONTEXT Ctx);
static VOID QcDpRxService(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG k;
    if (!Ctx->RxSetupDone) return;
    for (k = 4; k < 6; k++) {                                     /* mon status: hp chases tp */
        PQC_LRING r = &Ctx->LRing[k];
        ULONG size = r->EntryDw * r->Nent, tp = *QcRdp(Ctx, r->RingId) % size;
        ULONG want = (tp + size - r->EntryDw) % size;
        if (tp != r->Tp) { Ctx->MonStatusUsed += ((tp + size - r->Tp) % size) / r->EntryDw; r->Tp = tp; }
        if (want != r->Hp) { r->Hp = want; KeMemoryBarrier(); *QcWrp(Ctx, r->WrpIdx) = r->Hp; }
    }
    {
        PQC_LRING r = &Ctx->LRing[3];                             /* rxdma err dst */
        ULONG size = r->EntryDw * r->Nent, hp = *QcRdp(Ctx, r->RingId) % size;
        if (hp != r->Tp) {
            Ctx->RxdmaErr += ((hp + size - r->Tp) % size) / r->EntryDw;
            r->Tp = hp; KeMemoryBarrier(); *QcWrp(Ctx, r->WrpIdx) = r->Tp;
        }
    }
    QcDpRxPoll(Ctx);
    QcTxCompPoll(Ctx);
}

static BOOLEAN QcDpRxSetup(_In_ PDEVICE_CONTEXT Ctx)
{
    NTSTATUS st;
    ULONG i, t0;
    PUCHAR rxVa, monVa;
    ULONG64 rxLa, monLa;
    UCHAR v[8];
    PUCHAR p;

    QcLog("--- Phase 3d.1: rx datapath (rx_alloc + htt_setup) ---");
    if (Ctx->RxRingBuf == NULL) {
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, QC_RXR_SIZE, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->RxRingBuf);
        if (!NT_SUCCESS(st)) { Ctx->RxRingBuf = NULL; QcLog("rx ring alloc failed 0x%08X", st); return FALSE; }
        for (g_QcRxNbuf = QC_RX_NBUF_MAX; ; g_QcRxNbuf /= 2) {
            st = WdfCommonBufferCreate(Ctx->DmaEnabler, g_QcRxNbuf * 2048, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->RxDataBuf);
            if (NT_SUCCESS(st)) break;
            Ctx->RxDataBuf = NULL;
            QcLog("rx buffer alloc (%lu x 2048) failed 0x%08X", g_QcRxNbuf, st);
            if (g_QcRxNbuf <= 1024) return FALSE;
        }
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, 2 * QC_MON_NBUF * 2048, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->MonDataBuf);
        if (!NT_SUCCESS(st)) { Ctx->MonDataBuf = NULL; QcLog("mon buffer alloc failed 0x%08X", st); return FALSE; }
    }
    Ctx->RxRingVa = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->RxRingBuf);
    Ctx->RxRingLa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->RxRingBuf).QuadPart;
    rxVa = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->RxDataBuf);
    rxLa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->RxDataBuf).QuadPart;
    Ctx->RxDataVa = rxVa; Ctx->RxDataLa = rxLa;
    monVa = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->MonDataBuf);
    monLa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->MonDataBuf).QuadPart;
    RtlZeroMemory(Ctx->RxRingVa, QC_RXR_SIZE);
    RtlZeroMemory(rxVa, QC_RX_NBUF * 2048);
    RtlZeroMemory(monVa, 2 * QC_MON_NBUF * 2048);
    Ctx->MonStatusUsed = 0; Ctx->RxdmaErr = 0; Ctx->RxSetupDone = FALSE;

    /* ring ids: HAL_RXDMA_BUF start 160 (PMAC on WCN7850, 8 rings per PMAC), RXDMA_DST 186, MON_STATUS 185 */
    QcLRingInit(Ctx, 0, "rx_refill_buf",  160,         0x01000, 2, 8192, FALSE);
    QcLRingInit(Ctx, 1, "rx_mac_buf0",    161,         0x11000, 2, 4096, FALSE);
    QcLRingInit(Ctx, 2, "rx_mac_buf1",    161 + 8,     0x19000, 2, 4096, FALSE);
    QcLRingInit(Ctx, 3, "rxdma_err_dst",  186,         0x21000, 8, 1024, TRUE);
    QcLRingInit(Ctx, 4, "rx_mon_status0", 185,         0x29000, 2, 1024, FALSE);
    QcLRingInit(Ctx, 5, "rx_mon_status1", 185 + 8,     0x2B000, 2, 1024, FALSE);

    /* ath12k_dp_rx_bufs_replenish(): cookie = (rx SPT page 256+n) << 9 | slot, RBM SW1_BM (6); SPT entry gets the buffer address */
    {
        PULONG64 spt = (PULONG64)WdfCommonBufferGetAlignedVirtualAddress(Ctx->SptBuf);
        for (i = 0; i < QC_RX_NBUF; i++) {
            ULONG page = 256 + i / 512, slot = i % 512;
            spt[page * 512 + slot] = rxLa + 2048ull * i;
            QcLRingPut(&Ctx->LRing[0], rxLa + 2048ull * i, (page << 9) | slot, 6);
            g_QcRxPostMs[i] = QcNowMs(); g_QcRxRet[i] = 0;
        }
    }
    /* ath12k_dp_mon_status_bufs_replenish(): cookie = buf_id, all slots but one, cycling over QC_MON_NBUF buffers */
    for (i = 0; i < 2; i++) {
        PQC_LRING r = &Ctx->LRing[4 + i];
        ULONG s;
        for (s = 0; s < r->Nent - 1; s++)
            QcLRingPut(r, monLa + 2048ull * (i * QC_MON_NBUF + (s % QC_MON_NBUF)), s, 6);
    }
    KeMemoryBarrier();
    for (i = 0; i < 6; i++) *QcWrp(Ctx, Ctx->LRing[i].WrpIdx) = Ctx->LRing[i].Hp;
    QcLog("rx rings at 0x%llX: %lu refill buffers posted (hp %lu), mon status hp %lu/%lu",
          Ctx->RxRingLa, QC_RX_NBUF, Ctx->LRing[0].Hp, Ctx->LRing[4].Hp, Ctx->LRing[5].Hp);

    /* ath12k_dp_tx_htt_h2t_ver_req_msg() */
    p = v;
    QcPut32(&p, 0x00);                                            /* HTT_H2T_MSG_TYPE_VERSION_REQ */
    QcPut32(&p, 0x05 | (4u << 8) | (2u << 16));                   /* TCL_METADATA_VERSION, len 4, V2 */
    Ctx->HttVerMajor = 0xFF;
    if (!QcHtcSend(Ctx, Ctx->HttEp, R_CE4_SRC, v, 8, FALSE)) { QcLog("HTT VERSION_REQ send failed"); return FALSE; }
    t0 = QcNowMs();
    while (Ctx->HttVerMajor == 0xFF && QcNowMs() - t0 < 3000) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcSleepMs(5); }
    if (Ctx->HttVerMajor == 0xFF) { QcLog("HTT VERSION_CONF not received within 3 s"); return FALSE; }
    QcLog("HTT VERSION_CONF: %lu.%lu (host expects major 3) after %lu ms", Ctx->HttVerMajor, Ctx->HttVerMinor, QcNowMs() - t0);

    /* ath12k_dp_rx_htt_setup() order; ath12k_dp_tx_get_ring_id_type() mapping with rx_mac_buf_ring = true */
    if (!QcHttSrngSetup(Ctx, &Ctx->LRing[0], 0, 2 /* SW_TO_SW */, 5 /* HOST1_TO_FW_RXBUF */, 0, 200, (8192 >> 3) * 2)) return FALSE;
    for (i = 0; i < 2; i++)
        if (!QcHttSrngSetup(Ctx, &Ctx->LRing[1 + i], i + 1, 1 /* SW_TO_HW */, 0 /* RXDMA_HOST_BUF */, 0, 200, (4096 >> 3) * 2)) return FALSE;
    if (!QcHttSrngSetup(Ctx, &Ctx->LRing[3], 1, 0 /* HW_TO_SW */, 7 /* NON_MONITOR_DEST */, 1, 256, 0)) return FALSE;
    for (i = 0; i < 2; i++)
        if (!QcHttSrngSetup(Ctx, &Ctx->LRing[4 + i], i + 1, 1, 1 /* MONITOR_STATUS */, 1, 200, (1024 >> 3) * 2)) return FALSE;
    for (i = 0; i < 2; i++)
        if (!QcHttRxSelCfg(Ctx, i + 1)) return FALSE;
    Ctx->RxSetupDone = TRUE;
    t0 = QcNowMs();
    while (QcNowMs() - t0 < 300) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcDpRxService(Ctx); QcSleepMs(5); }
    QcLog("rx datapath configured: refill tp %lu (fw took %lu buffers), mac_buf0 hp %lu, mac_buf1 hp %lu",
          *QcRdp(Ctx, 160), *QcRdp(Ctx, 160) / 2, *QcWrp(Ctx, 1), *QcWrp(Ctx, 9));
    return TRUE;
}

/* ---------- Phase 3d: hw mode, vdev create, first scan (ath12k mac/wmi scan path) ---------- */

static VOID QcParseExtCaps(_In_ PDEVICE_CONTEXT Ctx, PUCHAR p, ULONG plen)
{
    /* scan the SERVICE_READY_EXT event for WMI_TAG_MAC_PHY_CAPABILITIES (0x210) elements */
    ULONG off, best = 0xFFFFFFFF;
    for (off = 4; off + 4 + 24 <= plen; off += 4) {
        ULONG h = QcGet32(p + off);
        if ((h >> 16) == 0x210 && (h & 0xFFFF) >= 0x40) {
            PUCHAR v = p + off + 4;
            ULONG hwMode = QcGet32(v), pdev = QcGet32(v + 4) & 0xFFFF, phy = QcGet32(v + 8), bands = QcGet32(v + 16);
            QcLog("  MAC_PHY_CAPS: hw_mode %lu pdev_id %lu phy_id %lu bands 0x%lX tx/rx chainmask 2G 0x%X/0x%X 5G 0x%X/0x%X",
                  hwMode, pdev, phy, bands, QcGet32(v + 48), QcGet32(v + 52), QcGet32(v + 80), QcGet32(v + 84));
            if (hwMode <= best) best = hwMode;
            /* ath12k_pull_mac_phy_cap_svc_ready_ext(): 5 GHz HE caps (he_cap_info_5g @72, he_supp_mcs_5g @76,
               he_cap_phy_info_5g[3] @100, he_ppet5g @152, he_cap_info_5g_ext @204) */
            if (!Ctx->FwHeOk && phy == 0 && (bands & 2) && (h & 0xFFFF) >= 208) {
                ULONG k;
                Ctx->FwHeMac[0] = QcGet32(v + 72); Ctx->FwHeMac[1] = QcGet32(v + 204); Ctx->FwHeMcs = QcGet32(v + 76);
                for (k = 0; k < 3; k++) Ctx->FwHePhy[k] = QcGet32(v + 100 + 4 * k);
                for (k = 0; k < 10; k++) Ctx->FwHePpet[k] = QcGet32(v + 152 + 4 * k);
                Ctx->FwHeOk = (Ctx->FwHeMac[0] | Ctx->FwHePhy[0]) != 0;
                QcLog("  HE caps 5G: mac 0x%08X/0x%08X phy 0x%08X 0x%08X 0x%08X mcs 0x%08X ppet nss-1 %lu ru 0x%lX",
                      Ctx->FwHeMac[0], Ctx->FwHeMac[1], Ctx->FwHePhy[0], Ctx->FwHePhy[1], Ctx->FwHePhy[2], Ctx->FwHeMcs,
                      Ctx->FwHePpet[0], Ctx->FwHePpet[1]);
            }
            off += (h & 0xFFFF);
        }
    }
}

static VOID QcLogBeacon(_In_ PDEVICE_CONTEXT Ctx, PUCHAR f, ULONG flen, ULONG freq, LONG rssi, ULONG snr)
{
    ULONG fc, i, pos;
    PUCHAR bssid;
    CHAR ssid[33];
    if (flen < 36) return;
    fc = f[0];
    if (fc != 0x80 && fc != 0x50) return;                       /* beacon / probe response */
    bssid = f + 16;
    for (i = 0; i < Ctx->NumBss; i++) if (RtlCompareMemory(Ctx->Bss[i], bssid, 6) == 6) return;
    if (Ctx->NumBss < 64) RtlCopyMemory(Ctx->Bss[Ctx->NumBss++], bssid, 6);
    ssid[0] = 0;
    for (pos = 36; pos + 2 <= flen; pos += 2 + f[pos + 1]) {
        if (f[pos] == 0) {
            ULONG l = f[pos + 1] > 32 ? 32 : f[pos + 1], k;
            for (k = 0; k < l && pos + 2 + k < flen; k++) ssid[k] = (f[pos + 2 + k] >= 0x20 && f[pos + 2 + k] < 0x7F) ? (CHAR)f[pos + 2 + k] : '?';
            ssid[k] = 0;
            if (l == 0) RtlStringCbCopyA(ssid, sizeof(ssid), "<hidden>");
            break;
        }
    }
    QcLog("  BSS %02X:%02X:%02X:%02X:%02X:%02X  %4lu MHz  snr %lu  rssi %ld  \"%s\"", bssid[0], bssid[1], bssid[2],
          bssid[3], bssid[4], bssid[5], freq, snr, rssi, ssid);
}

static VOID QcWmiEventPhase3d(_In_ PDEVICE_CONTEXT Ctx, ULONG id, PUCHAR p, ULONG plen)
{
    ULONG off = 4;
    PUCHAR hdr = NULL, frame = NULL;
    ULONG frameLen = 0;
    if (id == 0x4009) { QcParseExtCaps(Ctx, p, plen); return; }
    while (off + 4 <= plen) {
        ULONG h = QcGet32(p + off), tag = h >> 16, len = h & 0xFFFF;
        PUCHAR v = p + off + 4;
        if (off + 4 + len > plen) break;
        if (id == 0x3001 && tag == 0x24 && len >= 24) {         /* WMI_SCAN_EVENTID */
            static const char *ev[] = { "STARTED", "COMPLETED", "BSS_CHANNEL", "FOREIGN_CHAN", "DEQUEUED", "PREEMPTED",
                                        "START_FAILED", "RESTARTED", "FOREIGN_CHAN_EXIT", "SUSPENDED", "RESUMED" };
            ULONG t = QcGet32(v), b;
            for (b = 0; b < 11; b++) if (t == (1u << b)) break;
            if (t == 1 || t == 2 || t == 0x40 || t == 0x10 || t == 0x20)
                QcLog("  SCAN EVENT %s reason %lu freq %lu scan_id 0x%X", b < 11 ? ev[b] : "?", QcGet32(v + 4), QcGet32(v + 8), QcGet32(v + 16));
            if (t == 2 || t == 0x40) Ctx->ScanDone = TRUE;
            Ctx->ScanEvents++;
        } else if (id == 0x7001) {                              /* WMI_MGMT_RX_EVENTID */
            if (tag == 0x2c) hdr = v;
            else if (tag == 0x11 && frame == NULL) { frame = v; frameLen = len; }
        } else if (id == 0x5001 && tag == 0x28 && len >= 16) { /* VDEV_START_RESP */
            Ctx->VdevStartStatus = QcGet32(v + 12);
            QcLog("  VDEV_START_RESP: vdev %lu resp_type %lu status %lu chain_mask 0x%X cfgd tx/rx streams %lu/%lu",
                  QcGet32(v), QcGet32(v + 8), QcGet32(v + 12), QcGet32(v + 16), len >= 32 ? QcGet32(v + 28) : 0, len >= 36 ? QcGet32(v + 32) : 0);
            Ctx->VdevStartResp = TRUE;
            break;
        } else if (id == 0x6007) {                               /* PEER_DELETE_RESP */
            Ctx->PeerDeleted = TRUE;
            break;
        } else if (id == 0x5002) {                               /* VDEV_STOPPED */
            Ctx->VdevStopped = TRUE;
            break;
        } else if (id == 0xB001 && len >= 8) {                   /* ROAM event (beacon miss etc.) */
            QcLog("  ROAM event: vdev %lu reason %lu rssi %lu", QcGet32(v), QcGet32(v + 4), len >= 12 ? QcGet32(v + 8) : 0);
            if ((QcGet32(v + 4) & 0xF) == 2 && Ctx->BmissT == 0) Ctx->BmissT = QcNowMs() | 1;   /* beacon miss: 3 s grace (ATH12K_CONNECTION_LOSS_HZ) */
            break;
        } else if (id == 0x5003 && tag == 0x2A && len >= 24) { /* VDEV_INSTALL_KEY_COMPLETE */
            Ctx->KeyStatus = QcGet32(v + 20);
            Ctx->KeyDone = TRUE;
            break;
        } else if (id == 0x6006 && tag == 0x1B2 && len >= 4) { /* PEER_ASSOC_CONF */
            QcLog("  PEER_ASSOC_CONF: vdev %lu", QcGet32(v));
            Ctx->PeerAssocConf = TRUE;
            break;
        } else if (id == 0x7006 && tag == 0x1A7 && len >= 8) { /* MGMT_TX_COMPLETION */
            Ctx->MgmtAckRssi = len >= 20 ? QcGet32(v + 16) : 0;
            Ctx->MgmtComplStatus = QcGet32(v + 4);
            break;
        } else if (id == 0x6001 && len >= 8 && tag != 0x12) {  /* PEER_STA_KICKOUT */
            {   /* ath12k_peer_sta_kickout_event(): STA + INACTIVITY -> beacon-miss handling; otherwise only a low-ack report, no teardown */
                ULONG reason = len >= 12 ? QcGet32(v + 8) : 0;
                Ctx->Kickouts++;
                QcLog("  PEER_STA_KICKOUT: reason %lu (1 xretry, 2 inactivity) rssi %ld - %s", reason, len >= 16 ? (LONG)QcGet32(v + 12) : 0,
                      reason == 2 ? "starting beacon-miss grace period" : "low-ack report only, link kept");
                if (reason == 2 && Ctx->BmissT == 0) Ctx->BmissT = QcNowMs() | 1;
            }
            break;
        } else if (id == 0x4010 && len >= 8) {                  /* PDEV_SET_HW_MODE_RESP */
            QcLog("  SET_HW_MODE_RESP status %lu cfgd_hw_mode %lu", QcGet32(v), QcGet32(v + 4));
            Ctx->HwModeResp = TRUE;
            break;
        }
        off += 4 + len;
    }
    if (id == 0x7001 && hdr && frame) {
        ULONG bufLen = QcGet32(hdr + 16), snr = QcGet32(hdr + 4);
        LONG rssi = (LONG)QcGet32(hdr + 44);
        ULONG freq = QcGet32(hdr + 64), fl = bufLen < frameLen ? bufLen : frameLen;
        Ctx->MgmtRx++;
        if (fl >= 36 && frame[0] == 0x80 && Ctx->Joined && RtlCompareMemory(frame + 16, Ctx->TgtBssid, 6) == 6) {
            Ctx->LastBeaconMs = QcNowMs(); Ctx->BeaconsSeen++; Ctx->LastRssi = rssi;
        }
        if (fl >= 36 && frame[0] == 0x50 && Ctx->Joined && RtlCompareMemory(frame + 16, Ctx->TgtBssid, 6) == 6 &&
            RtlCompareMemory(frame + 4, Ctx->MacAddr, 6) == 6) Ctx->ApProbeRespMs = QcNowMs();
        if (fl >= 36 && (frame[0] == 0x80 || frame[0] == 0x50)) QcNoteTarget(Ctx, frame, fl, freq, rssi);
        QcLogBeacon(Ctx, frame, fl, freq, rssi, snr);
        if (Ctx->WdiMode && Ctx->BssTab && fl >= 36 && (frame[0] == 0x80 || frame[0] == 0x50)) {
            KIRQL irql; ULONG i, slot = QC_MAX_BSS, ief = QcIeFreq(frame, fl, freq); LONGLONG oldest = MAXLONGLONG; LARGE_INTEGER now;
            BOOLEAN offChan = (freq != 0 && ief != freq), skip = FALSE;
            KeQuerySystemTime(&now);
            KeAcquireSpinLock(&Ctx->BssLock, &irql);
            for (i = 0; i < QC_MAX_BSS; i++) {
                PQC_BSS_ENTRY b = &Ctx->BssTab[i];
                if (b->Valid && RtlCompareMemory(b->Bssid, frame + 16, 6) == 6) {
                    slot = i;
                    /* an off-channel copy (weak, leaked into another dwell) never replaces a recent on-channel one */
                    if (offChan && b->Rssi > rssi && now.QuadPart - b->Time < 600000000LL) skip = TRUE;
                    break;
                }
            }
            if (slot == QC_MAX_BSS) for (i = 0; i < QC_MAX_BSS; i++) {
                PQC_BSS_ENTRY b = &Ctx->BssTab[i];
                if (!b->Valid) { slot = i; break; }
                if (b->Time < oldest) { oldest = b->Time; slot = i; }
            }
            if (slot < QC_MAX_BSS && !skip) {
                PQC_BSS_ENTRY b = &Ctx->BssTab[slot];
                ULONG n = fl > QC_BSS_FRAME_MAX ? QC_BSS_FRAME_MAX : fl;
                RtlCopyMemory(b->Bssid, frame + 16, 6);
                b->IsProbe = frame[0] == 0x50; b->Freq = ief; b->Rssi = rssi; b->Time = now.QuadPart;
                RtlCopyMemory(b->Frame, frame, n); b->Len = n; b->Valid = 1;
            }
            KeReleaseSpinLock(&Ctx->BssLock, irql);
        }
        QcJoinRx(Ctx, frame, fl);
    }
}

static VOID QcPoll3d(_In_ PDEVICE_CONTEXT Ctx, ULONG ms)
{
    ULONG t0 = QcNowMs();
    while (QcNowMs() - t0 < ms) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcDpRxService(Ctx); QcSleepMs(5); }
}

static const USHORT g_QcChans[] = { 2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 2467, 2472,
    5180, 5200, 5220, 5240, 5260, 5280, 5300, 5320, 5500, 5520, 5540, 5560, 5580, 5600, 5620, 5640, 5660, 5680,
    5700, 5720, 5745, 5765, 5785, 5805, 5825 };
#define ch g_QcChans

/* one-time radio setup after WMI READY: hw mode, rx datapath, channel list, STA vdev */
static BOOLEAN QcRadioSetup(_In_ PDEVICE_CONTEXT Ctx)
{
    UCHAR b[1000];
    PUCHAR p;
    ULONG i, t0, nch = 0;

    QcLog("--- Phase 3d: hw mode, channel list, vdev, scan ---");
    nch = sizeof(ch) / sizeof(ch[0]);
    Ctx->PdevId = 0;          /* single_pdev_only: ath12k forces pdevs[0].pdev_id = 0 */

    /* ath12k_wmi_set_hw_mode(DBS) */
    p = b;
    QcPut32(&p, (0x203u << 16) | 12);
    QcPut32(&p, 0);          /* WMI_PDEV_ID_SOC */
    QcPut32(&p, 1);          /* WMI_HOST_HW_MODE_DBS */
    QcPut32(&p, 0);
    Ctx->HwModeResp = FALSE;
    if (!QcWmiSend(Ctx, 0x401e, b, (ULONG)(p - b), "PDEV_SET_HW_MODE(DBS)")) return FALSE;
    t0 = QcNowMs();
    while (!Ctx->HwModeResp && QcNowMs() - t0 < 2000) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcSleepMs(5); }

    if (!QcDpRxSetup(Ctx)) { QcLog("RESULT: rx datapath setup failed"); return FALSE; }

    /* ath12k_wmi_send_scan_chan_list_cmd(): 2.4 GHz list, then 5 GHz appended (reg.c channel args) */
    for (i = 0; i < 2; i++) {
        ULONG first = i ? 13 : 0, cnt = i ? nch - 13 : 13, k;
        p = b;
        QcPut32(&p, (0x4Fu << 16) | 12);
        QcPut32(&p, cnt);
        QcPut32(&p, i ? 1 : 0);                        /* WMI_APPEND_TO_EXISTING_CHAN_LIST_FLAG */
        QcPut32(&p, Ctx->PdevId);
        QcPut32(&p, (0x12u << 16) | (cnt * 28));
        for (k = first; k < first + cnt; k++) {
            ULONG f = ch[k], info, dfs = (f >= 5260 && f <= 5720);
            info = (f < 3000 ? 1u : 0u)                  /* MODE_11G / MODE_11A */
                 | (1u << 17)                            /* WMI_CHAN_INFO_ALLOW_HE (wmi.c: HE supersedes HT/VHT) */
                 | (dfs ? ((1u << 7) | (1u << 10)) : 0); /* PASSIVE | DFS */
            QcPut32(&p, (0x50u << 16) | 24);
            QcPut32(&p, f);
            QcPut32(&p, f);
            QcPut32(&p, 0);
            QcPut32(&p, info);
            QcPut32(&p, (40u << 8) | (40u << 16));      /* min 0, max 20 dBm, max reg 20 dBm (0.5 dB units) */
            QcPut32(&p, (40u << 8));
        }
        if (!QcWmiSend(Ctx, 0x3003, b, (ULONG)(p - b), i ? "SCAN_CHAN_LIST(5G append)" : "SCAN_CHAN_LIST(2G)")) return FALSE;
    }
    QcPoll3d(Ctx, 200);

    /* ath12k_wmi_vdev_create(): STA vdev 0 with the device MAC */
    p = b;
    QcPut32(&p, (0x56u << 16) | (48 - 4));
    QcPut32(&p, 0);          /* vdev_id */
    QcPut32(&p, 2);          /* WMI_VDEV_TYPE_STA */
    QcPut32(&p, 0);          /* WMI_VDEV_SUBTYPE_NONE */
    for (i = 0; i < 6; i++) QcPut8(&p, Ctx->MacAddr[i]);
    QcPut16(&p, 0);
    QcPut32(&p, 2);          /* num_cfg_txrx_streams */
    QcPut32(&p, Ctx->PdevId);
    QcPut32(&p, 1);          /* WMI_VDEV_MBSSID_FLAGS_NON_MBSSID_AP */
    QcPut32(&p, 0);
    QcPut32(&p, 1);          /* vdev_stats_id_valid */
    QcPut32(&p, 0);          /* vdev_stats_id */
    QcPut32(&p, (0x12u << 16) | (2 * 16));
    for (i = 0; i < 2; i++) {
        QcPut32(&p, (0x19bu << 16) | 12);
        QcPut32(&p, i);      /* WMI_TPC_CHAINMASK_CONFIG_BAND_2G / 5G */
        QcPut32(&p, Ctx->NumRfChains ? Ctx->NumRfChains : 2);
        QcPut32(&p, Ctx->NumRfChains ? Ctx->NumRfChains : 2);
    }
    if (!QcWmiSend(Ctx, 0x5001, b, (ULONG)(p - b), "VDEV_CREATE")) return FALSE;
    /* ath12k_mac_vdev_create() for STA: rx wake policy WAKE, tx wake threshold ALWAYS, pspoll NO_MAX, then PS mode off */
    {
        static const ULONG psp[3][2] = { { 0, 0 }, { 1, 1 }, { 2, 0 } };
        for (i = 0; i < 3; i++) {
            p = b; QcPut32(&p, (0x6Du << 16) | 12); QcPut32(&p, 0); QcPut32(&p, psp[i][0]); QcPut32(&p, psp[i][1]);
            if (!QcWmiSend(Ctx, 0x9002, b, 16, "STA_POWERSAVE_PARAM")) return FALSE;
        }
        p = b; QcPut32(&p, (0x6Cu << 16) | 8); QcPut32(&p, 0); QcPut32(&p, 0);
        if (!QcWmiSend(Ctx, 0x9001, b, 12, "STA_POWERSAVE_MODE(disabled)")) return FALSE;
    }
    QcPoll3d(Ctx, 300);
    return TRUE;
}

/* one scan pass; TRUE if the target SSID was seen */
static BOOLEAN QcScan(_In_ PDEVICE_CONTEXT Ctx)
{
    UCHAR b[1000];
    PUCHAR p;
    ULONG i, t0, nch = sizeof(g_QcChans) / sizeof(g_QcChans[0]);

    /* ath12k_wmi_send_scan_start_cmd() with ath12k_wmi_start_scan_init() defaults, wildcard SSID */
    p = b;
    QcPut32(&p, (0x4Du << 16) | (128 - 4));
    QcPut32(&p, 0xA000);     /* ATH12K_SCAN_ID */
    QcPut32(&p, 1);          /* scan_req_id */
    QcPut32(&p, 0);          /* vdev_id */
    QcPut32(&p, 1);          /* WMI_SCAN_PRIORITY_LOW */
    QcPut32(&p, 0x1F);       /* STARTED|COMPLETED|BSS_CHANNEL|FOREIGN_CHAN|DEQUEUED */
    QcPut32(&p, 50);         /* dwell_time_active */
    QcPut32(&p, 150);        /* dwell_time_passive */
    QcPut32(&p, 50);         /* min_rest_time */
    QcPut32(&p, 500);        /* max_rest_time */
    QcPut32(&p, 0); QcPut32(&p, 0); QcPut32(&p, 0);   /* repeat_probe, probe_spacing, idle */
    QcPut32(&p, 20000);      /* max_scan_time */
    QcPut32(&p, 5);          /* probe_delay */
    QcPut32(&p, 0x10);       /* scan_ctrl_flags: WMI_SCAN_CHAN_STAT_EVENT */
    QcPut32(&p, 0);          /* burst_duration */
    QcPut32(&p, nch);
    QcPut32(&p, 1);          /* num_bssid */
    QcPut32(&p, 1);          /* num_ssids */
    QcPut32(&p, 0);          /* ie_len */
    QcPut32(&p, 0);          /* n_probes */
    for (i = 0; i < 4; i++) QcPut32(&p, 0);           /* mac_addr, mac_mask */
    QcPut32(&p, 0);          /* num_vendor_oui */
    QcPut32(&p, 0);          /* scan_ctrl_flags_ext */
    QcPut32(&p, 0);          /* dwell_time_active_2g */
    QcPut32(&p, 70);         /* dwell_time_active_6g */
    QcPut32(&p, 70);         /* dwell_time_passive_6g */
    QcPut32(&p, 0);          /* scan_start_offset */
    QcPut32(&p, (0x10u << 16) | (nch * 4));
    for (i = 0; i < nch; i++) QcPut32(&p, ch[i]);
    QcPut32(&p, (0x13u << 16) | 36);                   /* one wildcard SSID */
    QcPut32(&p, 0); for (i = 0; i < 32; i++) QcPut8(&p, 0);
    QcPut32(&p, (0x13u << 16) | 8);                    /* bssid ff:ff:ff:ff:ff:ff */
    for (i = 0; i < 6; i++) QcPut8(&p, 0xFF);
    QcPut16(&p, 0);
    QcPut32(&p, (0x11u << 16) | 0);                    /* no extra IEs */

    Ctx->ScanDone = FALSE; Ctx->ScanEvents = 0; Ctx->MgmtRx = 0; Ctx->NumBss = 0; Ctx->TgtFound = FALSE; Ctx->TxSeq = 1;
    Ctx->TgtHtCapLen = Ctx->TgtVhtCapLen = Ctx->TgtHtOpLen = Ctx->TgtVhtOpLen = 0; Ctx->TgtWmm = FALSE; Ctx->TgtDtim = 0;
    Ctx->TgtHeCapLen = Ctx->TgtHeOpLen = 0;
    Ctx->RxFrames = 0; Ctx->RxExc = 0; Ctx->RxBadVa = 0; Ctx->RxWbmRel = 0; Ctx->EapolRx = 0; Ctx->EapolLen = 0;
    if (!QcWmiSend(Ctx, 0x3001, b, (ULONG)(p - b), "START_SCAN")) return FALSE;
    t0 = QcNowMs();
    {
        ULONG bo = QcRead32(Ctx, MHI_BHIOFF), lastChk = 0;
        BOOLEAN crashed = FALSE;
        while (!Ctx->ScanDone && QcNowMs() - t0 < 25000) {
            QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcDpRxService(Ctx); QcSleepMs(5);
            if (QcNowMs() - lastChk >= 100) {
                lastChk = QcNowMs();
                if (QcRead32(Ctx, bo + BHI_EXECENV) == 3) { crashed = TRUE; break; }
            }
        }
        QcLog("RESULT: scan %s after %lu ms: %lu scan events, %lu management frames, %lu unique BSSIDs; mon status used %lu, rxdma err %lu, HTT rx %lu",
              crashed ? "ABORTED - firmware crashed (EE=RDDM)" : (Ctx->ScanDone ? "completed" : "did NOT complete"),
              QcNowMs() - t0, Ctx->ScanEvents, Ctx->MgmtRx, Ctx->NumBss, Ctx->MonStatusUsed, Ctx->RxdmaErr, Ctx->HttRx);
        if (crashed) { QcRddmCollect(Ctx); return FALSE; }
    }
    return Ctx->ScanDone && Ctx->TgtFound;
}
#undef ch

/* ---------- Phase 4a: join (peer create, delayed vdev start, open auth, assoc) - mac80211 + ath12k STA order ---------- */

/* Legacy Ethernet-style test mode only (QC_WDI 0). The WDI driver never uses this: Windows picks the network,
   holds the passphrase and runs the WPA handshake. Left empty on purpose - no network name or password in the driver. */
#define QC_TARGET_SSID ""

static VOID QcLogRsn(PUCHAR ie, ULONG len)
{
    ULONG pos = 2, n, k;
    if (len < 8) { QcLog("  RSN IE too short (%lu)", len); return; }
    QcLog("  RSN version %u, group cipher %02X-%02X-%02X:%u", ie[0] | (ie[1] << 8), ie[2], ie[3], ie[4], ie[5]);
    pos = 6;
    n = ie[pos] | (ie[pos + 1] << 8); pos += 2;
    for (k = 0; k < n && pos + 4 <= len; k++, pos += 4) QcLog("  RSN pairwise %02X-%02X-%02X:%u", ie[pos], ie[pos + 1], ie[pos + 2], ie[pos + 3]);
    if (pos + 2 > len) return;
    n = ie[pos] | (ie[pos + 1] << 8); pos += 2;
    for (k = 0; k < n && pos + 4 <= len; k++, pos += 4) QcLog("  RSN AKM %02X-%02X-%02X:%u", ie[pos], ie[pos + 1], ie[pos + 2], ie[pos + 3]);
    if (pos + 2 <= len) QcLog("  RSN capabilities 0x%04X (MFPR %u MFPC %u)", ie[pos] | (ie[pos + 1] << 8), (ie[pos] >> 6) & 1, (ie[pos] >> 7) & 1);
}

/* operating channel from the frame itself (HT Operation primary channel, else DS Parameter Set): a beacon can be
   received off-channel during a scan dwell, so the frequency the firmware reports is not always the AP's channel */
static ULONG QcIeFreq(PUCHAR f, ULONG flen, ULONG rxFreq)
{
    ULONG pos, ch = 0;
    for (pos = 36; pos + 2 <= flen && pos + 2 + f[pos + 1] <= flen; pos += 2 + f[pos + 1]) {
        if (f[pos] == 61 && f[pos + 1] >= 1) { ch = f[pos + 2]; break; }
        if (f[pos] == 3 && f[pos + 1] >= 1 && ch == 0) ch = f[pos + 2];
    }
    if (ch == 0) return rxFreq;
    if (ch <= 14) return ch == 14 ? 2484 : 2407 + 5 * ch;
    if (rxFreq != 0 && rxFreq < 3000) return rxFreq;          /* inconsistent: keep what the firmware said */
    return 5000 + 5 * ch;
}

/* called for every beacon/probe response: remember the target BSS */
static VOID QcNoteTarget(_In_ PDEVICE_CONTEXT Ctx, PUCHAR f, ULONG flen, ULONG freq, LONG rssi)
{
    ULONG pos, tl = Ctx->TgtSsidLen;
    BOOLEAN match = FALSE;
    PUCHAR rsn = NULL;
    ULONG rsnLen = 0;
    if (Ctx->WantBssidSet) {                                    /* WDI: Windows picked the BSS */
        if (flen < 36 || RtlCompareMemory(f + 16, Ctx->WantBssid, 6) != 6) return;
        match = TRUE;
    } else if (tl == 0) return;
    for (pos = 36; pos + 2 <= flen && pos + 2 + f[pos + 1] <= flen; pos += 2 + f[pos + 1]) {
        if (!Ctx->WantBssidSet && f[pos] == 0 && f[pos + 1] == tl && RtlCompareMemory(f + pos + 2, Ctx->TgtSsid, tl) == tl) match = TRUE;
        if (f[pos] == 48) { rsn = f + pos + 2; rsnLen = f[pos + 1]; }
        if (f[pos] == 5 && f[pos + 1] >= 2 && match) Ctx->TgtDtim = f[pos + 3];
        if (match && !Ctx->TgtFound) {
            ULONG l = f[pos + 1];
            if (f[pos] == 45 && l >= 26) { RtlCopyMemory(Ctx->TgtHtCap, f + pos + 2, 26); Ctx->TgtHtCapLen = 26; }
            if (f[pos] == 191 && l >= 12) { RtlCopyMemory(Ctx->TgtVhtCap, f + pos + 2, 12); Ctx->TgtVhtCapLen = 12; }
            if (f[pos] == 61 && l >= 22) { RtlCopyMemory(Ctx->TgtHtOp, f + pos + 2, 22); Ctx->TgtHtOpLen = 22; }
            if (f[pos] == 192 && l >= 5) { RtlCopyMemory(Ctx->TgtVhtOp, f + pos + 2, 5); Ctx->TgtVhtOpLen = 5; }
            if (f[pos] == 255 && l >= 2 && f[pos + 2] == 35) {          /* HE Capabilities (ext 35), body after the ext id */
                Ctx->TgtHeCapLen = (l - 1) > sizeof(Ctx->TgtHeCap) ? sizeof(Ctx->TgtHeCap) : l - 1;
                RtlCopyMemory(Ctx->TgtHeCap, f + pos + 3, Ctx->TgtHeCapLen);
            }
            if (f[pos] == 255 && l >= 2 && f[pos + 2] == 36) {          /* HE Operation (ext 36) */
                Ctx->TgtHeOpLen = (l - 1) > sizeof(Ctx->TgtHeOp) ? sizeof(Ctx->TgtHeOp) : l - 1;
                RtlCopyMemory(Ctx->TgtHeOp, f + pos + 3, Ctx->TgtHeOpLen);
            }
            if (f[pos] == 221 && l >= 7 && f[pos + 2] == 0x00 && f[pos + 3] == 0x50 && f[pos + 4] == 0xF2 && f[pos + 5] == 2) Ctx->TgtWmm = TRUE;
        }
    }
    if (!match || Ctx->TgtFound) return;
    Ctx->TgtFound = TRUE;
    RtlCopyMemory(Ctx->TgtBssid, f + 16, 6);
    Ctx->TgtFreq = QcIeFreq(f, flen, freq);
    Ctx->TgtBcnInt = f[32] | (f[33] << 8);
    Ctx->TgtCap = f[34] | (f[35] << 8);
    Ctx->TgtRssi = rssi;
    Ctx->TgtRsnLen = 0;
    if (rsn && rsnLen <= sizeof(Ctx->TgtRsn)) { RtlCopyMemory(Ctx->TgtRsn, rsn, rsnLen); Ctx->TgtRsnLen = rsnLen; }
}

/* frames addressed to us while joining */
static VOID QcJoinRx(_In_ PDEVICE_CONTEXT Ctx, PUCHAR f, ULONG flen)
{
    ULONG fc;
    if (flen < 24 || !Ctx->TgtFound) return;
    if (RtlCompareMemory(f + 4, Ctx->MacAddr, 6) != 6) return;   /* addr1 = us */
    fc = f[0];
    if (fc == 0xB0 && flen >= 30) {                               /* authentication */
        Ctx->AuthAlg = f[24] | (f[25] << 8); Ctx->AuthSeq = f[26] | (f[27] << 8); Ctx->AuthStatus = f[28] | (f[29] << 8);
        Ctx->AuthRx = TRUE;
        QcLog("  RX AUTH from AP: alg %lu seq %lu status %lu", Ctx->AuthAlg, Ctx->AuthSeq, Ctx->AuthStatus);
    } else if ((fc == 0x10 || fc == 0x30) && flen >= 30) {        /* (re)association response */
        Ctx->AssocStatus = f[26] | (f[27] << 8); Ctx->Aid = (f[28] | (f[29] << 8)) & 0x3FFF;
        Ctx->AssocRespLen = (flen - 24) > sizeof(Ctx->AssocRespBody) ? sizeof(Ctx->AssocRespBody) : flen - 24;
        RtlCopyMemory(Ctx->AssocRespBody, f + 24, Ctx->AssocRespLen);
        Ctx->AssocRx = TRUE;
        QcLog("  RX ASSOC RESP: capability 0x%04X status %lu AID %lu (%lu bytes)", f[24] | (f[25] << 8), Ctx->AssocStatus, Ctx->Aid, flen);
    } else if (fc == 0xD0 && flen >= 26 && f[24] == 3) {          /* action: block ack */
        if (f[25] == 0 && flen >= 33 && Ctx->AddbaReqN < 8) {     /* ADDBA request: token, params, timeout, ssn */
            RtlCopyMemory(Ctx->AddbaReq[Ctx->AddbaReqN], f + 26, 7);
            Ctx->AddbaReqN++;
        } else if (f[25] == 2 && flen >= 30) {
            QcLog("  RX DELBA: tid %u initiator %u reason %u", (f[27] >> 4) & 0xF, (f[27] >> 3) & 1, f[28] | (f[29] << 8));
            if (((f[27] >> 3) & 1) && Ctx->DelbaN < 8) Ctx->DelbaTid[Ctx->DelbaN++] = (f[27] >> 4) & 0xF;
        } else {
            QcLog("  RX block-ack action %u (%lu bytes)", f[25], flen);
        }
    } else if (fc == 0xC0 || fc == 0xA0) {                        /* deauth / disassoc */
        QcLog("  RX %s from %02X:%02X:%02X:%02X:%02X:%02X reason %u", fc == 0xC0 ? "DEAUTH" : "DISASSOC",
              f[10], f[11], f[12], f[13], f[14], f[15], flen >= 26 ? (f[24] | (f[25] << 8)) : 0);
        Ctx->Deauth = TRUE;
    } else {
        QcLog("  RX mgmt fc 0x%02X to us, %lu bytes", fc, flen);
    }
}

/* ath12k_wmi_mgmt_send(): first 64 bytes inline, whole frame by DMA address */
static BOOLEAN QcMgmtTx(_In_ PDEVICE_CONTEXT Ctx, PUCHAR frame, ULONG flen, PCSTR name)
{
    UCHAR b[128];
    PUCHAR p = b, va;
    ULONG64 la;
    ULONG slot, inl = flen < 64 ? flen : 64, i, t0;
    NTSTATUS st;
    if (Ctx->MgmtBuf == NULL) {
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, 4096, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->MgmtBuf);
        if (!NT_SUCCESS(st)) { Ctx->MgmtBuf = NULL; QcLog("mgmt buffer alloc failed 0x%08X", st); return FALSE; }
    }
    slot = Ctx->MgmtDesc % 8;
    va = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->MgmtBuf) + slot * 512;
    la = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->MgmtBuf).QuadPart + slot * 512;
    RtlCopyMemory(va, frame, flen);
    KeMemoryBarrier();
    QcPut32(&p, (0x1A6u << 16) | (36 - 4));
    QcPut32(&p, 0);                       /* vdev_id */
    QcPut32(&p, Ctx->MgmtDesc);           /* desc_id */
    QcPut32(&p, 0);                       /* chanfreq: 0 = current vdev channel */
    QcPut32(&p, (ULONG)la);
    QcPut32(&p, (ULONG)(la >> 32));
    QcPut32(&p, flen);
    QcPut32(&p, inl);
    QcPut32(&p, 0);                       /* tx_params_valid */
    QcPut32(&p, (0x11u << 16) | ((inl + 3) & ~3u));
    for (i = 0; i < ((inl + 3) & ~3u); i++) QcPut8(&p, i < inl ? frame[i] : 0);
    Ctx->MgmtComplStatus = 0xFFFFFFFF;
    if (!QcWmiSend(Ctx, 0x7008, b, (ULONG)(p - b), name)) return FALSE;
    t0 = QcNowMs();
    while (Ctx->MgmtComplStatus == 0xFFFFFFFF && QcNowMs() - t0 < 1000) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcDpRxService(Ctx); QcSleepMs(2); }
    QcLog("  %s: tx completion %s (status %ld, desc %lu, ack rssi %lu) after %lu ms", name,
          Ctx->MgmtComplStatus == 0xFFFFFFFF ? "NOT received" : (Ctx->MgmtComplStatus == 0 ? "ACKED" : "not acked"),
          (LONG)Ctx->MgmtComplStatus, Ctx->MgmtDesc, Ctx->MgmtAckRssi, QcNowMs() - t0);
    Ctx->MgmtDesc++;
    return Ctx->MgmtComplStatus != 0xFFFFFFFF;
}

static PUCHAR QcHdr80211(PUCHAR p, UCHAR fc0, PUCHAR da, PUCHAR sa, PUCHAR bssid, USHORT seq)
{
    ULONG i;
    *p++ = fc0; *p++ = 0; *p++ = 0; *p++ = 0;
    for (i = 0; i < 6; i++) *p++ = da[i];
    for (i = 0; i < 6; i++) *p++ = sa[i];
    for (i = 0; i < 6; i++) *p++ = bssid[i];
    *p++ = (UCHAR)(seq << 4); *p++ = (UCHAR)(seq >> 4);
    return p;
}

static BOOLEAN QcWaitFlag(_In_ PDEVICE_CONTEXT Ctx, volatile BOOLEAN *flag, ULONG ms)
{
    ULONG t0 = QcNowMs();
    while (!*flag && !Ctx->Deauth && QcNowMs() - t0 < ms) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcDpRxService(Ctx); QcSleepMs(2); }
    return *flag;
}

static BOOLEAN QcVdevSetParam(_In_ PDEVICE_CONTEXT Ctx, ULONG id, ULONG val, PCSTR name)
{
    UCHAR b[16];
    PUCHAR p = b;
    QcPut32(&p, (0x5Fu << 16) | 12);
    QcPut32(&p, 0); QcPut32(&p, id); QcPut32(&p, val);
    return QcWmiSend(Ctx, 0x5008, b, 16, name);
}

static BOOLEAN QcPeerSetParam(_In_ PDEVICE_CONTEXT Ctx, PUCHAR mac, ULONG id, ULONG val, PCSTR name)
{
    UCHAR b[24];
    PUCHAR p = b;
    ULONG i;
    QcPut32(&p, (0x64u << 16) | 20);
    QcPut32(&p, 0);
    for (i = 0; i < 6; i++) QcPut8(&p, mac[i]);
    QcPut16(&p, 0);
    QcPut32(&p, id); QcPut32(&p, val);
    return QcWmiSend(Ctx, 0x6004, b, 24, name);
}

/* ath12k_dp_peer_setup(): default routing to REO ring mac_id+1 with hash, then a REO queue per TID (window 1, ssn 0, no PN) */
static BOOLEAN QcDpPeerSetup(_In_ PDEVICE_CONTEXT Ctx, PUCHAR mac)
{
    NTSTATUS st;
    PUCHAR qva;
    ULONG64 qla;
    ULONG tid, i;
    if (!QcPeerSetParam(Ctx, mac, 0x13 /* WMI_PEER_SET_DEFAULT_ROUTING */, 1 | (1u << 1), "PEER_SET_PARAM(default routing)")) return FALSE;
    /* Fresh REO queue descriptors for every peer. The REO block caches qdescs by address; Linux never hands a deleted
       peer's qdesc address back to the hardware without an UPDATE_RX_QUEUE + FLUSH_CACHE first (ath12k_dp_rx_peer_tid_delete),
       so retire the previous set (kept allocated for 16 joins) instead of rewriting it in place. */
    if (Ctx->QDescBuf != NULL) {
        ULONG k = Ctx->QDescGen % 16;
        if (Ctx->QDescOld[k] != NULL) WdfObjectDelete(Ctx->QDescOld[k]);
        Ctx->QDescOld[k] = Ctx->QDescBuf; Ctx->QDescBuf = NULL; Ctx->QDescGen++;
    }
    st = WdfCommonBufferCreate(Ctx->DmaEnabler, 17 * 2048, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->QDescBuf);
    if (!NT_SUCCESS(st)) { Ctx->QDescBuf = NULL; QcLog("REO qdesc alloc failed 0x%08X", st); return FALSE; }
    qva = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->QDescBuf);
    qla = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->QDescBuf).QuadPart;
    RtlZeroMemory(qva, 17 * 2048);
    for (tid = 0; tid <= 16; tid++) {
        /* ath12k_wifi7_hal_reo_qdesc_setup() output (computed from the Linux source with gcc) */
        PULONG q = (PULONG)(qva + tid * 2048);
        static const UCHAR ac[17] = { 0, 1, 1, 0, 2, 2, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3 };
        UCHAR b[48];
        PUCHAR p = b;
        q[0] = 0xDDBEEF84;
        q[1] = tid;
        q[2] = (tid == 16) ? 0x08000163 : (0x08000803 | ((ULONG)ac[tid] << 5));
        if (tid != 16) { q[32] = 0xADBEEF94; q[64] = 0xBDBEEF94; q[96] = 0xCDBEEF94; }
        KeMemoryBarrier();
        QcPut32(&p, (0x225u << 16) | 36);
        QcPut32(&p, 0);
        for (i = 0; i < 6; i++) QcPut8(&p, mac[i]);
        QcPut16(&p, 0);
        QcPut32(&p, tid);
        QcPut32(&p, (ULONG)(qla + tid * 2048));
        QcPut32(&p, (ULONG)((qla + tid * 2048) >> 32));
        QcPut32(&p, tid);                                   /* queue_no */
        QcPut32(&p, 1);                                     /* ba_window_size_valid */
        QcPut32(&p, 1);                                     /* ba_window_size */
        if (!QcWmiSend(Ctx, 0x6013, b, (ULONG)(p - b), "PEER_REORDER_QUEUE_SETUP")) return FALSE;
    }
    QcLog("dp peer setup done: 17 REO queues at 0x%llX", qla);
    return TRUE;
}

/* ath12k_peer_assoc_prepare() -> ath12k_wmi_send_peer_assoc_cmd(): legacy rates + h_ht + h_vht + h_qos + h_smps, WPA2-PSK */
static BOOLEAN QcPeerAssoc(_In_ PDEVICE_CONTEXT Ctx, PUCHAR mac, ULONG aid, ULONG caps)
{
    UCHAR b[400], htr[16];
    PUCHAR p = b;
    ULONG i, t0, nht = 0, flags = 0x04 | 0x10, htcaps = 0, maxMpdu = 0, density = 0, rateCaps = 0, nss = 1, vhtcaps = 0;
    ULONG vRxMax = 0, vRxSet = 0, vTxMax = 0, vTxSet = 0;
    ULONG heMac0 = 0, heMac1 = 0, hePhy[3] = { 0, 0, 0 }, heOps = 0, heRx = 0, heTx = 0, pNss = 0, pRu = 0, pPpet[8] = { 0 };
    static const UCHAR r5[8] = { 12, 18, 24, 36, 48, 72, 96, 108 };
    static const UCHAR r24[12] = { 0x82, 0x84, 0x8B, 0x96, 12, 18, 24, 36, 48, 72, 96, 108 };
    BOOLEAN g = Ctx->TgtFreq < 3000;
    ULONG nr = g ? 12 : 8;
    if (Ctx->HtOn) {
        PUCHAR h = Ctx->TgtHtCap;
        ULONG maxNss = 0, smps;
        htcaps = h[0] | (h[1] << 8);
        flags |= 0x2 /* QOS */ | 0x1000 /* HT */;
        maxMpdu = (1u << (13 + (h[2] & 3))) - 1;
        density = h[2] >> 2 & 7;
        density = density == 0 ? 0 : density <= 3 ? 1 : density == 4 ? 2 : density == 5 ? 4 : density == 6 ? 8 : 16;   /* ath12k_parse_mpdudensity */
        rateCaps |= 0x08;                                         /* WMI_HOST_RC_HT_FLAG */
        if (htcaps & 0x0001) flags |= 0x10000;                    /* LDPC */
        if (Ctx->ChanBw >= 40) { flags |= 0x2000; rateCaps |= 0x02; }   /* 40MHZ, CW40 */
        if (htcaps & 0x0060) rateCaps |= 0x04;                    /* SGI */
        if (htcaps & 0x0080) { rateCaps |= 0x20; flags |= 0x8000; }   /* TX_STBC */
        if (htcaps & 0x0300) { rateCaps |= ((htcaps & 0x0300) >> 8) << 6; flags |= 0x8000; }
        if (h[4] && h[5]) rateCaps |= 0x200; else if (h[4]) rateCaps |= 0x01;   /* TS / DS */
        for (i = 0; i < 16; i++) if (h[3 + i / 8] & (1u << (i % 8))) { htr[nht++] = (UCHAR)i; maxNss = i / 8 + 1; }
        if (nht == 0) { for (i = 0; i < 8; i++) htr[i] = (UCHAR)i; nht = 8; } else nss = maxNss;
        smps = (htcaps >> 2) & 3;
        flags |= smps == 0 ? 0x40000 : smps == 1 ? 0x20000 : smps == 3 ? 0x200000 : 0;
    }
    if (Ctx->VhtOn) {
        PUCHAR v = Ctx->TgtVhtCap;
        ULONG exp, rxMap = v[4] | (v[5] << 8), txMap = v[8] | (v[9] << 8), maxNss = 0;
        vhtcaps = v[0] | (v[1] << 8) | (v[2] << 16) | ((ULONG)v[3] << 24);
        flags |= 0x02000000;                                      /* VHT */
        exp = (vhtcaps >> 23) & 7;
        if ((1u << (13 + exp)) - 1 > maxMpdu) maxMpdu = (1u << (13 + exp)) - 1;
        if (Ctx->ChanBw == 80) flags |= 0x04000000;               /* 80MHZ */
        rxMap = (rxMap & 0x000F) | 0xFFF0;                        /* our 2 chains: streams 3-8 not supported */
        txMap = (txMap & 0x000F) | 0xFFF0;
        for (i = 0; i < 2; i++) if (((rxMap >> (2 * i)) & 3) != 3) maxNss = i + 1;
        if (maxNss) nss = maxNss;
        vTxMax = (v[6] | (v[7] << 8)) & 0x1FFF;                              /* arg->rx_max_rate -> mcs->tx_max_rate */
        vTxSet = rxMap;                                           /* arg->rx_mcs_set -> mcs->tx_mcs_set */
        vRxMax = (v[10] | (v[11] << 8)) & 0x1FFF;                            /* arg->tx_max_rate -> mcs->rx_max_rate */
        vRxSet = (txMap & ~0x00FF0000u) | 0x01000000u;            /* tx_mcs_set: MCS 10/11 disabled */
        if ((vRxSet & 3) == 3) vhtcaps &= ~0x00100000u;           /* no MU beamformee */
    }
    if (Ctx->HeOn) {                                              /* ath12k_peer_assoc_h_he() with the AP's HE cap */
        PUCHAR hm = Ctx->TgtHeCap, hp = Ctx->TgtHeCap + 6;
        ULONG f, maxNss = 0, k;
        flags |= 0x00000400;                                      /* WMI_PEER_HE */
        heMac0 = hm[0] | (hm[1] << 8) | (hm[2] << 16) | ((ULONG)hm[3] << 24);
        heMac1 = hm[4] | (hm[5] << 8);
        for (k = 0; k < 11; k++) hePhy[k / 4] |= (ULONG)hp[k] << (8 * (k % 4));
        heOps = (Ctx->TgtHeOp[0] | (Ctx->TgtHeOp[1] << 8) | (Ctx->TgtHeOp[2] << 16)) & 0xFFFFFF;   /* BSS color byte dropped */
        heRx = Ctx->TgtHeCap[17] | (Ctx->TgtHeCap[18] << 8);      /* AP rx_mcs_80 */
        heTx = Ctx->TgtHeCap[19] | (Ctx->TgtHeCap[20] << 8);      /* AP tx_mcs_80 */
        f = (hm[3] & 0x18) >> 3;                                  /* MAX_AMPDU_LEN_EXP (HE extension) */
        if (f) maxMpdu = (1u << ((Ctx->VhtOn ? 20 : 16) + f)) - 1;
        for (k = 0; k < 8; k++) if (((heTx >> (2 * k)) & 3) != 3) maxNss = k + 1;
        if (maxNss > 2) maxNss = 2;
        if (maxNss) nss = maxNss;
        if ((hp[6] & 0x80) && Ctx->TgtHeCapLen > 21) {           /* AP PPE thresholds follow the 80 MHz (and 160/80+80) MCS maps */
            ULONG off = 21 + ((hp[0] & 0x08) ? 4 : 0) + ((hp[0] & 0x10) ? 4 : 0);
            if (off < Ctx->TgtHeCapLen) {
                PUCHAR pe = Ctx->TgtHeCap + off;
                ULONG bit = 7, nssI, ru;
                pNss = pe[0] & 7; pRu = (pe[0] & 0x78) >> 3;
                for (nssI = 0; nssI <= pNss && nssI < 8; nssI++)
                    for (ru = 0; ru < 4; ru++) {
                        ULONG val = 0, i2;
                        if (!(pRu & (1u << ru))) continue;
                        for (i2 = 0; i2 < 6; i2++) {
                            val >>= 1;
                            if (off + bit / 8 < Ctx->TgtHeCapLen) val |= (ULONG)((pe[bit / 8] >> (bit % 8)) & 1) << 5;
                            bit++;
                        }
                        pPpet[nssI] |= val << (ru * 6);
                    }
            }
        }
    }
    if (nss > 2) nss = 2;
    RtlZeroMemory(b, sizeof(b));
    QcPut32(&p, (0x65u << 16) | (248 - 4));
    for (i = 0; i < 6; i++) QcPut8(&p, mac[i]);
    QcPut16(&p, 0);
    QcPut32(&p, 0);                     /* vdev_id */
    QcPut32(&p, 1);                     /* peer_new_assoc */
    QcPut32(&p, aid);
    QcPut32(&p, flags);                 /* NEED_PTK_4_WAY | NEED_GTK_2_WAY (+ QOS/HT/VHT/BW) - AUTH cleared until keys */
    QcPut32(&p, caps);
    QcPut32(&p, 10);                    /* listen interval */
    QcPut32(&p, htcaps);
    QcPut32(&p, maxMpdu);
    QcPut32(&p, density);
    QcPut32(&p, rateCaps);
    QcPut32(&p, nss);
    QcPut32(&p, vhtcaps);
    QcPut32(&p, Ctx->PhyMode);
    p = b + 72;
    QcPut32(&p, nr);                    /* num_peer_legacy_rates */
    QcPut32(&p, nht);                   /* num_peer_ht_rates */
    if (Ctx->HeOn) {                    /* wmi_peer_assoc_complete_cmd: peer_ppet @84, he_cap_info @124 ... he_cap_info_ext @148 */
        p = b + 84;
        QcPut32(&p, pNss); QcPut32(&p, pRu);
        for (i = 0; i < 8; i++) QcPut32(&p, pPpet[i]);
        QcPut32(&p, heMac0);            /* peer_he_cap_info */
        QcPut32(&p, heOps);             /* peer_he_ops */
        QcPut32(&p, hePhy[0]); QcPut32(&p, hePhy[1]); QcPut32(&p, hePhy[2]);
        QcPut32(&p, 1);                 /* peer_he_mcs: one rate set (80 MHz) */
        QcPut32(&p, heMac1);            /* peer_he_cap_info_ext */
    }
    p = b + 248;
    QcPut32(&p, (0x11u << 16) | ((nr + 3) & ~3u));
    for (i = 0; i < ((nr + 3) & ~3u); i++) QcPut8(&p, i < nr ? (g ? r24[i] : r5[i]) : 0);
    QcPut32(&p, (0x11u << 16) | ((nht + 3) & ~3u));
    for (i = 0; i < ((nht + 3) & ~3u); i++) QcPut8(&p, i < nht ? htr[i] : 0);
    QcPut32(&p, (0x66u << 16) | 20);    /* WMI_TAG_VHT_RATE_SET */
    QcPut32(&p, vRxMax); QcPut32(&p, vRxSet); QcPut32(&p, vTxMax); QcPut32(&p, vTxSet); QcPut32(&p, 0);
    if (Ctx->HeOn) {                    /* WMI_TAG_HE_RATE_SET (0x285): rx = AP rx_mcs_80, tx = AP tx_mcs_80 */
        QcPut32(&p, (0x12u << 16) | 12);
        QcPut32(&p, (0x285u << 16) | 8); QcPut32(&p, heRx); QcPut32(&p, heTx);
    } else QcPut32(&p, (0x12u << 16) | 0);   /* HE rate sets */
    QcPut32(&p, (0x12u << 16) | 0);     /* MLO params */
    QcPut32(&p, (0x12u << 16) | 0);     /* EHT rate sets */
    QcPut32(&p, (0x12u << 16) | 0);     /* MLO partner links */
    QcLog("peer assoc: phymode %lu flags 0x%08lX ht_caps 0x%04lX max_mpdu %lu density %lu rate_caps 0x%lX nss %lu ht rates %lu vht_caps 0x%08lX vht rx 0x%lX/%lu tx 0x%lX/%lu",
          Ctx->PhyMode, flags, htcaps, maxMpdu, density, rateCaps, nss, nht, vhtcaps, vRxSet, vRxMax, vTxSet, vTxMax);
    if (Ctx->HeOn) QcLog("peer assoc HE: mac 0x%08lX/0x%04lX phy 0x%08lX 0x%08lX 0x%08lX ops 0x%06lX mcs rx 0x%04lX tx 0x%04lX ppet nss-1 %lu ru 0x%lX", heMac0, heMac1, hePhy[0], hePhy[1], hePhy[2], heOps, heRx, heTx, pNss, pRu);
    Ctx->PeerAssocConf = FALSE;
    if (!QcWmiSend(Ctx, 0x6005, b, (ULONG)(p - b), "PEER_ASSOC")) return FALSE;
    t0 = QcNowMs();
    while (!Ctx->PeerAssocConf && QcNowMs() - t0 < 1000) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcDpRxService(Ctx); QcSleepMs(2); }
    if (!Ctx->PeerAssocConf) QcLog("PEER_ASSOC_CONF not received within 1 s");
    return Ctx->PeerAssocConf;
}

static BOOLEAN QcVdevUp(_In_ PDEVICE_CONTEXT Ctx, PUCHAR bssid, ULONG aid)
{
    UCHAR b[40];
    PUCHAR p = b;
    ULONG i;
    RtlZeroMemory(b, sizeof(b));
    QcPut32(&p, (0x5Cu << 16) | 36);
    QcPut32(&p, 0);
    QcPut32(&p, aid);
    for (i = 0; i < 6; i++) QcPut8(&p, bssid[i]);
    return QcWmiSend(Ctx, 0x5005, b, 40, "VDEV_UP");
}

/* ---------- Phase 4c: tx data path, WPA2-PSK 4-way handshake, key install ---------- */

#define QC_PASSPHRASE ""                /* legacy test mode only - see QC_TARGET_SSID */

/* self-contained SHA-1 (FIPS 180-4), HMAC-SHA1 (RFC 2104), PBKDF2-HMAC-SHA1 (RFC 8018), AES-128 block decrypt (FIPS 197) */
typedef struct { unsigned int h[5]; unsigned long long n; unsigned char b[64]; unsigned bl; } QC_SHA1;
#define QC_ROL(x, s) (((x) << (s)) | ((x) >> (32 - (s))))
static void QcSha1Block(QC_SHA1 *c, const unsigned char *p)
{
    unsigned int w[80], a, b, d, e, f, k, t, cc;
    int i;
    for (i = 0; i < 16; i++) w[i] = (unsigned)p[4 * i] << 24 | (unsigned)p[4 * i + 1] << 16 | (unsigned)p[4 * i + 2] << 8 | p[4 * i + 3];
    for (i = 16; i < 80; i++) { t = w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]; w[i] = QC_ROL(t, 1); }
    a = c->h[0]; b = c->h[1]; cc = c->h[2]; d = c->h[3]; e = c->h[4];
    for (i = 0; i < 80; i++) {
        if (i < 20) { f = (b & cc) | (~b & d); k = 0x5A827999; }
        else if (i < 40) { f = b ^ cc ^ d; k = 0x6ED9EBA1; }
        else if (i < 60) { f = (b & cc) | (b & d) | (cc & d); k = 0x8F1BBCDC; }
        else { f = b ^ cc ^ d; k = 0xCA62C1D6; }
        t = QC_ROL(a, 5) + f + e + k + w[i];
        e = d; d = cc; cc = QC_ROL(b, 30); b = a; a = t;
    }
    c->h[0] += a; c->h[1] += b; c->h[2] += cc; c->h[3] += d; c->h[4] += e;
}
static void QcSha1Init(QC_SHA1 *c)
{
    c->h[0] = 0x67452301; c->h[1] = 0xEFCDAB89; c->h[2] = 0x98BADCFE; c->h[3] = 0x10325476; c->h[4] = 0xC3D2E1F0; c->n = 0; c->bl = 0;
}
static void QcSha1Update(QC_SHA1 *c, const unsigned char *p, unsigned len)
{
    while (len--) { c->b[c->bl++] = *p++; c->n += 8; if (c->bl == 64) { QcSha1Block(c, c->b); c->bl = 0; } }
}
static void QcSha1Final(QC_SHA1 *c, unsigned char *out)
{
    unsigned long long n = c->n;
    int i;
    unsigned char pad = 0x80;
    QcSha1Update(c, &pad, 1);
    pad = 0;
    while (c->bl != 56) QcSha1Update(c, &pad, 1);
    for (i = 7; i >= 0; i--) { unsigned char x = (unsigned char)(n >> (8 * i)); QcSha1Update(c, &x, 1); }
    for (i = 0; i < 20; i++) out[i] = (unsigned char)(c->h[i / 4] >> (24 - 8 * (i % 4)));
}
static int QcHmacSha1(const unsigned char *key, unsigned kl, const unsigned char *d, unsigned dl, unsigned char *out)
{
    QC_SHA1 c;
    unsigned char k0[64], ih[20], pad[64];
    unsigned i;
    for (i = 0; i < 64; i++) k0[i] = 0;
    if (kl > 64) { QcSha1Init(&c); QcSha1Update(&c, key, kl); QcSha1Final(&c, k0); }
    else for (i = 0; i < kl; i++) k0[i] = key[i];
    for (i = 0; i < 64; i++) pad[i] = k0[i] ^ 0x36;
    QcSha1Init(&c); QcSha1Update(&c, pad, 64); QcSha1Update(&c, d, dl); QcSha1Final(&c, ih);
    for (i = 0; i < 64; i++) pad[i] = k0[i] ^ 0x5C;
    QcSha1Init(&c); QcSha1Update(&c, pad, 64); QcSha1Update(&c, ih, 20); QcSha1Final(&c, out);
    return 1;
}
static int QcPbkdf2Sha1(const unsigned char *pw, unsigned pl, const unsigned char *salt, unsigned sl, unsigned iter,
                        unsigned char *out, unsigned ol)
{
    unsigned char s[64 + 4], u[20], t[20];
    unsigned blk, i, j, k, pos = 0;
    if (sl > 64) return 0;
    for (blk = 1; pos < ol; blk++) {
        for (k = 0; k < sl; k++) s[k] = salt[k];
        s[sl] = (unsigned char)(blk >> 24); s[sl + 1] = (unsigned char)(blk >> 16); s[sl + 2] = (unsigned char)(blk >> 8); s[sl + 3] = (unsigned char)blk;
        QcHmacSha1(pw, pl, s, sl + 4, u);
        for (k = 0; k < 20; k++) t[k] = u[k];
        for (i = 1; i < iter; i++) { QcHmacSha1(pw, pl, u, 20, u); for (k = 0; k < 20; k++) t[k] ^= u[k]; }
        for (j = 0; j < 20 && pos < ol; j++) out[pos++] = t[j];
    }
    return 1;
}
/* AES-128 decryption: tables built at run time from GF(2^8) arithmetic */
static unsigned char g_QcSbox[256], g_QcInvSbox[256];
static int g_QcAesReady;
static unsigned char QcXt(unsigned char x) { return (unsigned char)((x << 1) ^ ((x & 0x80) ? 0x1B : 0)); }
static unsigned char QcGmul(unsigned char a, unsigned char b)
{
    unsigned char r = 0;
    while (b) { if (b & 1) r ^= a; a = QcXt(a); b >>= 1; }
    return r;
}
static void QcAesTables(void)
{
    unsigned i;
    for (i = 0; i < 256; i++) {
        unsigned char x = 0, y, s;
        unsigned j;
        if (i) { for (j = 1; j < 256; j++) if (QcGmul((unsigned char)i, (unsigned char)j) == 1) { x = (unsigned char)j; break; } }
        y = x;
        s = x ^ (unsigned char)((y << 1) | (y >> 7)) ^ (unsigned char)((y << 2) | (y >> 6)) ^ (unsigned char)((y << 3) | (y >> 5)) ^ (unsigned char)((y << 4) | (y >> 4)) ^ 0x63;
        g_QcSbox[i] = s;
        g_QcInvSbox[s] = (unsigned char)i;
    }
    g_QcAesReady = 1;
}
static int QcAesEcbDecryptBlock(const unsigned char *key, unsigned char *b)
{
    unsigned char rk[176], t[16], rcon = 1;
    int r, i, c;
    if (!g_QcAesReady) QcAesTables();
    for (i = 0; i < 16; i++) rk[i] = key[i];
    for (i = 16; i < 176; i += 4) {
        unsigned char w0 = rk[i - 4], w1 = rk[i - 3], w2 = rk[i - 2], w3 = rk[i - 1];
        if (i % 16 == 0) {
            unsigned char tmp = w0;
            w0 = g_QcSbox[w1] ^ rcon; w1 = g_QcSbox[w2]; w2 = g_QcSbox[w3]; w3 = g_QcSbox[tmp];
            rcon = QcXt(rcon);
        }
        rk[i] = rk[i - 16] ^ w0; rk[i + 1] = rk[i - 15] ^ w1; rk[i + 2] = rk[i - 14] ^ w2; rk[i + 3] = rk[i - 13] ^ w3;
    }
    for (i = 0; i < 16; i++) b[i] ^= rk[160 + i];
    for (r = 9; r >= 0; r--) {
        /* inverse shift rows + inverse sub bytes */
        for (c = 0; c < 4; c++) for (i = 0; i < 4; i++) t[4 * ((c + i) % 4) + i] = g_QcInvSbox[b[4 * c + i]];
        for (i = 0; i < 16; i++) b[i] = t[i] ^ rk[16 * r + i];
        if (r == 0) break;
        for (c = 0; c < 4; c++) {
            unsigned char a0 = b[4 * c], a1 = b[4 * c + 1], a2 = b[4 * c + 2], a3 = b[4 * c + 3];
            b[4 * c]     = QcGmul(a0, 14) ^ QcGmul(a1, 11) ^ QcGmul(a2, 13) ^ QcGmul(a3, 9);
            b[4 * c + 1] = QcGmul(a0, 9) ^ QcGmul(a1, 14) ^ QcGmul(a2, 11) ^ QcGmul(a3, 13);
            b[4 * c + 2] = QcGmul(a0, 13) ^ QcGmul(a1, 9) ^ QcGmul(a2, 14) ^ QcGmul(a3, 11);
            b[4 * c + 3] = QcGmul(a0, 11) ^ QcGmul(a1, 13) ^ QcGmul(a2, 9) ^ QcGmul(a3, 14);
        }
    }
    return 1;
}

/* portable WPA2-PSK helpers; the platform supplies QcHmacSha1 / QcAesEcbDecryptBlock / QcPbkdf2Sha1 */
/* PRF-n from IEEE 802.11-2020 12.7.1.2: HMAC-SHA1(K, A || 0 || B || i) */
static int QcPrfSha1(const unsigned char *key, unsigned keyLen, const char *label,
                     const unsigned char *data, unsigned dataLen, unsigned char *out, unsigned outLen)
{
    unsigned char buf[128 + 64], h[20];
    unsigned ll = 0, pos = 0, i;
    while (label[ll]) ll++;
    if (ll + 1 + dataLen + 1 > sizeof(buf)) return 0;
    for (i = 0; i < ll; i++) buf[i] = (unsigned char)label[i];
    buf[ll] = 0;
    for (i = 0; i < dataLen; i++) buf[ll + 1 + i] = data[i];
    for (i = 0; pos < outLen; i++) {
        unsigned n, k;
        buf[ll + 1 + dataLen] = (unsigned char)i;
        if (!QcHmacSha1(key, keyLen, buf, ll + 1 + dataLen + 1, h)) return 0;
        n = outLen - pos < 20 ? outLen - pos : 20;
        for (k = 0; k < n; k++) out[pos + k] = h[k];
        pos += n;
    }
    return 1;
}

/* RFC 3394 AES key unwrap; in is (n+1)*8 bytes, out receives n*8 bytes */
static int QcAesUnwrap(const unsigned char *kek, const unsigned char *in, unsigned inLen, unsigned char *out)
{
    unsigned char a[8], b[16];
    unsigned n = inLen / 8 - 1, i, j, k;
    if (inLen % 8 || inLen < 24) return 0;
    for (k = 0; k < 8; k++) a[k] = in[k];
    for (k = 0; k < n * 8; k++) out[k] = in[8 + k];
    for (j = 6; j-- > 0;) {
        for (i = n; i >= 1; i--) {
            unsigned long long t = (unsigned long long)n * j + i;
            for (k = 0; k < 8; k++) b[k] = a[k];
            for (k = 0; k < 8; k++) b[7 - k] ^= (unsigned char)(t >> (8 * k));
            for (k = 0; k < 8; k++) b[8 + k] = out[(i - 1) * 8 + k];
            if (!QcAesEcbDecryptBlock(kek, b)) return 0;
            for (k = 0; k < 8; k++) a[k] = b[k];
            for (k = 0; k < 8; k++) out[(i - 1) * 8 + k] = b[8 + k];
        }
    }
    for (k = 0; k < 8; k++) if (a[k] != 0xA6) return 0;
    return 1;
}

static int QcMemCmp(const unsigned char *a, const unsigned char *b, unsigned n)
{
    unsigned i; for (i = 0; i < n; i++) if (a[i] != b[i]) return a[i] < b[i] ? -1 : 1; return 0;
}

/* PTK = PRF-384(PMK, "Pairwise key expansion", min(AA,SPA)||max(AA,SPA)||min(AN,SN)||max(AN,SN)) */
static int QcDerivePtk(const unsigned char *pmk, const unsigned char *aa, const unsigned char *spa,
                       const unsigned char *anonce, const unsigned char *snonce, unsigned char *ptk48)
{
    unsigned char d[76];
    unsigned k;
    const unsigned char *lo = QcMemCmp(aa, spa, 6) < 0 ? aa : spa, *hi = lo == aa ? spa : aa;
    const unsigned char *nl = QcMemCmp(anonce, snonce, 32) < 0 ? anonce : snonce, *nh = nl == anonce ? snonce : anonce;
    for (k = 0; k < 6; k++) { d[k] = lo[k]; d[6 + k] = hi[k]; }
    for (k = 0; k < 32; k++) { d[12 + k] = nl[k]; d[44 + k] = nh[k]; }
    return QcPrfSha1(pmk, 32, "Pairwise key expansion", d, 76, ptk48, 48);
}

/* EAPOL-Key MIC for key descriptor version 2: HMAC-SHA1-128 over the frame with the MIC field zeroed (offset 81) */
static int QcEapolMic(const unsigned char *kck, unsigned char *frame, unsigned len, unsigned char *mic16)
{
    unsigned char h[20], save[16];
    unsigned k;
    for (k = 0; k < 16; k++) { save[k] = frame[81 + k]; frame[81 + k] = 0; }
    if (!QcHmacSha1(kck, 16, frame, len, h)) return 0;
    for (k = 0; k < 16; k++) { frame[81 + k] = save[k]; mic16[k] = h[k]; }
    return 1;
}

/* M2: reply to M1 (EAPOL frame starting at the 802.1X header). Writes ptk48 and the M2 frame; returns its length. */
static unsigned QcWpaBuildM2(const unsigned char *m1, unsigned m1Len, const unsigned char *pmk, const unsigned char *aa,
                             const unsigned char *spa, const unsigned char *snonce, const unsigned char *rsnIe, unsigned rsnLen,
                             unsigned char *ptk48, unsigned char *out)
{
    unsigned k, len = 99 + rsnLen;
    unsigned ki;
    if (m1Len < 99) return 0;
    if (!QcDerivePtk(pmk, aa, spa, m1 + 17, snonce, ptk48)) return 0;
    for (k = 0; k < len; k++) out[k] = 0;
    ki = ((unsigned)m1[5] << 8 | m1[6]) & 7;                 /* same descriptor version as M1 */
    out[0] = m1[0];                                           /* 802.1X version as the AP used */
    out[1] = 3;
    out[2] = (unsigned char)((len - 4) >> 8); out[3] = (unsigned char)(len - 4);
    out[4] = 2;                                               /* RSN key descriptor */
    ki |= 0x0008 | 0x0100;                                    /* pairwise | MIC */
    out[5] = (unsigned char)(ki >> 8); out[6] = (unsigned char)ki;
    for (k = 0; k < 8; k++) out[9 + k] = m1[9 + k];           /* replay counter */
    for (k = 0; k < 32; k++) out[17 + k] = snonce[k];
    out[97] = (unsigned char)(rsnLen >> 8); out[98] = (unsigned char)rsnLen;
    for (k = 0; k < rsnLen; k++) out[99 + k] = rsnIe[k];
    if (!QcEapolMic(ptk48, out, len, out + 81)) return 0;
    return len;
}

/* M3: verify MIC, unwrap key data, extract the GTK KDE. Returns 1 on success. */
static int QcWpaProcessM3(unsigned char *m3, unsigned m3Len, const unsigned char *ptk48, const unsigned char *anonceM1,
                          unsigned char *gtk, unsigned *gtkLen, unsigned *gtkIdx, int *why)
{
    unsigned char mic[16], kd[256];
    unsigned ki, dlen, k, pos;
    *why = 0;
    if (m3Len < 99) { *why = 1; return 0; }
    ki = (unsigned)m3[5] << 8 | m3[6];
    if ((ki & 0x13C8) != 0x13C8) { *why = 2; return 0; }    /* pairwise, install, ack, mic, secure, encrypted data */
    if (QcMemCmp(m3 + 17, anonceM1, 32) != 0) { *why = 3; return 0; }
    if (!QcEapolMic(ptk48, m3, m3Len, mic) || QcMemCmp(mic, m3 + 81, 16) != 0) { *why = 4; return 0; }
    dlen = (unsigned)m3[97] << 8 | m3[98];
    if (99 + dlen > m3Len || dlen < 24 || dlen > sizeof(kd) + 8) { *why = 5; return 0; }
    if (!QcAesUnwrap(ptk48 + 16, m3 + 99, dlen, kd)) { *why = 6; return 0; }
    dlen -= 8;
    for (pos = 0; pos + 2 <= dlen; pos += 2 + kd[pos + 1]) {
        if (kd[pos] == 0xDD && kd[pos + 1] >= 6 && kd[pos + 2] == 0x00 && kd[pos + 3] == 0x0F && kd[pos + 4] == 0xAC && kd[pos + 5] == 1) {
            unsigned l = kd[pos + 1] - 6;
            if (l > 32 || pos + 2 + kd[pos + 1] > dlen) { *why = 7; return 0; }
            *gtkIdx = kd[pos + 6] & 3;
            *gtkLen = l;
            for (k = 0; k < l; k++) gtk[k] = kd[pos + 8 + k];
            return 1;
        }
        if (kd[pos] == 0xDD && kd[pos + 1] == 0) break;       /* padding */
    }
    *why = 8;
    return 0;
}

/* M4: acknowledge M3 */
static unsigned QcWpaBuildM4(const unsigned char *m3, const unsigned char *ptk48, unsigned char *out)
{
    unsigned k, ki = ((unsigned)m3[5] << 8 | m3[6]) & 7;
    for (k = 0; k < 99; k++) out[k] = 0;
    out[0] = m3[0]; out[1] = 3; out[2] = 0; out[3] = 95; out[4] = 2;
    ki |= 0x0008 | 0x0100 | 0x0200;                           /* pairwise | MIC | secure */
    out[5] = (unsigned char)(ki >> 8); out[6] = (unsigned char)ki;
    for (k = 0; k < 8; k++) out[9 + k] = m3[9 + k];
    if (!QcEapolMic(ptk48, out, 99, out + 81)) return 0;
    return 99;
}

/* Group key handshake message 1 (rekey): verify MIC, unwrap, extract GTK KDE */
static int QcWpaProcessGroupM1(unsigned char *g1, unsigned len, const unsigned char *ptk48,
                               unsigned char *gtk, unsigned *gtkLen, unsigned *gtkIdx, int *why)
{
    unsigned char mic[16], kd[256];
    unsigned ki, dlen, k, pos;
    *why = 0;
    if (len < 99) { *why = 1; return 0; }
    ki = (unsigned)g1[5] << 8 | g1[6];
    if ((ki & 0x1388) != 0x1380) { *why = 2; return 0; }     /* group, ack, mic, secure, encrypted data */
    if (!QcEapolMic(ptk48, g1, len, mic) || QcMemCmp(mic, g1 + 81, 16) != 0) { *why = 4; return 0; }
    dlen = (unsigned)g1[97] << 8 | g1[98];
    if (99 + dlen > len || dlen < 24 || dlen > sizeof(kd) + 8) { *why = 5; return 0; }
    if (!QcAesUnwrap(ptk48 + 16, g1 + 99, dlen, kd)) { *why = 6; return 0; }
    dlen -= 8;
    for (pos = 0; pos + 2 <= dlen; pos += 2 + kd[pos + 1]) {
        if (kd[pos] == 0xDD && kd[pos + 1] >= 6 && kd[pos + 2] == 0x00 && kd[pos + 3] == 0x0F && kd[pos + 4] == 0xAC && kd[pos + 5] == 1) {
            unsigned l = kd[pos + 1] - 6;
            if (l > 32 || pos + 2 + kd[pos + 1] > dlen) { *why = 7; return 0; }
            *gtkIdx = kd[pos + 6] & 3; *gtkLen = l;
            for (k = 0; k < l; k++) gtk[k] = kd[pos + 8 + k];
            return 1;
        }
        if (kd[pos] == 0xDD && kd[pos + 1] == 0) break;
    }
    *why = 8;
    return 0;
}

static unsigned QcWpaBuildGroupM2(const unsigned char *g1, const unsigned char *ptk48, unsigned char *out)
{
    unsigned k, ki = ((unsigned)g1[5] << 8 | g1[6]) & 7;
    for (k = 0; k < 99; k++) out[k] = 0;
    out[0] = g1[0]; out[1] = 3; out[2] = 0; out[3] = 95; out[4] = 2;
    ki |= 0x0100 | 0x0200;                                    /* MIC | secure (group: pairwise bit clear) */
    out[5] = (unsigned char)(ki >> 8); out[6] = (unsigned char)ki;
    for (k = 0; k < 8; k++) out[9 + k] = g1[9 + k];
    if (!QcEapolMic(ptk48, out, 99, out + 81)) return 0;
    return 99;
}

/* TX completions on WBM2SW0 (tx ring 0) */
static VOID QcTxCompPoll(_In_ PDEVICE_CONTEXT Ctx)
{
    PQC_SRNG s = QcDpFind(Ctx, 128);
    ULONG size, hp;
    if (s == NULL) return;
    size = s->EntryDw * s->Nent;
    KeMemoryBarrier();
    hp = *QcRdp(Ctx, s->RingId) % size;
    if (hp == s->Tp) return;
    while (s->Tp != hp) {
        PULONG d = (PULONG)s->Va + s->Tp;
        Ctx->TxCompl++;
        Ctx->TxLastStatus = d[2];
        if (((d[2] >> 13) & 0xF) != 0) Ctx->TxNotAcked++;
        Ctx->TxRel[(d[2] >> 13) & 0xF]++;
        if (Ctx->TxCompl <= 3)
            QcLog("  TX COMPLETION: va 0x%08X%08X info0 0x%08X (src module %lu, tqm reason %lu) info1 0x%08X info2 0x%08X",
                  d[1], d[0], d[2], d[2] & 7, (d[2] >> 13) & 0xF, d[3], d[4]);
        s->Tp = (s->Tp + s->EntryDw) % size;
    }
    KeMemoryBarrier();
    QcShadowWrite(Ctx, s->Shadow, s->Tp);
}

/* ath12k_wifi7_dp_tx() for an ethernet-encapsulated frame on TCL ring 0 (asynchronous: 64 copy slots) */
/* 512 = one tx SPT page. 64 capped uplink at ~150 Mbps: with A-MPDU/BA a frame's completion comes back several ms
   after it is queued, so 63 frames in flight limited the rate to 63 frames per completion round trip. */
#define QC_TX_SLOTS_DP 512
static BOOLEAN QcDataTx(_In_ PDEVICE_CONTEXT Ctx, PUCHAR frame, ULONG len, ULONG tid, PCSTR name)
{
    PQC_SRNG r = QcDpFind(Ctx, 24);
    NTSTATUS st;
    PUCHAR va;
    ULONG64 la;
    ULONG slot, size, next, t0;
    PULONG d;
    if (r == NULL || len > 2048 || len < 14) return FALSE;
    if (Ctx->TxBuf == NULL) {
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, QC_TX_SLOTS_DP * 2048, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->TxBuf);
        if (!NT_SUCCESS(st)) { Ctx->TxBuf = NULL; QcLog("tx buffer alloc failed 0x%08X", st); return FALSE; }
    }
    if (!Ctx->BankDone) {
        /* ath12k_wifi7_dp_tx_get_vdev_bank_config(): ENCAP ethernet(2), INDEX_LOOKUP_EN, ADDRY_EN, VDEV_ID_CHECK_EN -> bank 0 */
        QcWrite32(Ctx, 0x00a4408c, (2u << 1) | (1u << 9) | (1u << 11) | (1u << 14));
        Ctx->BankDone = TRUE;
    }
    /* keep at most QC_TX_SLOTS_DP - 1 frames in flight so a slot is never reused before its completion */
    t0 = QcNowMs();
    while (Ctx->TxDesc - Ctx->TxCompl >= QC_TX_SLOTS_DP - 1) {
        QcTxCompPoll(Ctx);
        if (QcNowMs() - t0 > 200) { Ctx->TxCompl = Ctx->TxDesc - (QC_TX_SLOTS_DP - 2); Ctx->TxStall++; break; }
        QcSleepMs(1);
    }
    slot = Ctx->TxDesc % QC_TX_SLOTS_DP;
    va = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->TxBuf) + slot * 2048;
    la = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->TxBuf).QuadPart + slot * 2048;
    RtlCopyMemory(va, frame, len);
    ((PULONG64)WdfCommonBufferGetAlignedVirtualAddress(Ctx->SptBuf))[slot] = la;   /* tx SPT page 0 */
    size = r->EntryDw * r->Nent;
    next = (r->Hp + r->EntryDw) % size;
    r->Tp = *QcRdp(Ctx, r->RingId) % size;
    if (next == r->Tp) { Ctx->TxRingFull++; return FALSE; }
    d = (PULONG)r->Va + r->Hp;
    d[0] = (ULONG)la;
    d[1] = (ULONG)((la >> 32) & 0xFF) | (5u << 8) /* HAL_RX_BUF_RBM_SW0_BM */ | (slot << 12) /* cookie: ppt 0, spt slot */;
    d[2] = 0;                                                       /* desc type buffer, bank 0 */
    d[3] = 1u << 16;                                                /* tcl_metadata: type 1 (vdev), vdev 0, pdev 0 */
    d[4] = len & 0xFFFF;
    d[5] = 1u | ((tid & 0xF) << 4) | (0u << 9) | (0u << 24);       /* TID_OVERWRITE, tid, pmac 0, vdev 0 */
    d[6] = (Ctx->HwPeerId & 0xFFFFF) | ((Ctx->AstHash & 0xF) << 20);
    d[7] = 0;
    KeMemoryBarrier();
    r->Hp = next;
    QcShadowWrite(Ctx, r->Shadow, r->Hp);
    Ctx->TxDesc++;
    if (name) QcLog("  %s: %lu bytes queued on TCL0", name, len);
    return TRUE;
}

/* wait until every queued frame has a completion (used before installing keys after M4) */
static VOID QcTxDrain(_In_ PDEVICE_CONTEXT Ctx, ULONG ms)
{
    ULONG t0 = QcNowMs();
    while (Ctx->TxCompl < Ctx->TxDesc && QcNowMs() - t0 < ms) { QcTxCompPoll(Ctx); QcSleepMs(1); }
}

static BOOLEAN QcSendEapol(_In_ PDEVICE_CONTEXT Ctx, PUCHAR eapol, ULONG len, PCSTR name)
{
    UCHAR f[300];
    ULONG i;
    if (len + 14 > sizeof(f)) return FALSE;
    for (i = 0; i < 6; i++) { f[i] = Ctx->TgtBssid[i]; f[6 + i] = Ctx->MacAddr[i]; }
    f[12] = 0x88; f[13] = 0x8E;
    RtlCopyMemory(f + 14, eapol, len);
    return QcDataTx(Ctx, f, len + 14, 7, name);
}

/* ath12k_wmi_vdev_install_key() + wait for WMI_VDEV_INSTALL_KEY_COMPLETE */
static BOOLEAN QcInstallKey(_In_ PDEVICE_CONTEXT Ctx, ULONG idx, ULONG flags, PUCHAR key, ULONG klen, PCSTR name)
{
    UCHAR b[128];
    PUCHAR p = b;
    ULONG i, t0;
    RtlZeroMemory(b, sizeof(b));
    QcPut32(&p, (0x60u << 16) | (104 - 4));
    QcPut32(&p, 0);
    for (i = 0; i < 6; i++) QcPut8(&p, Ctx->TgtBssid[i]);
    QcPut16(&p, 0);
    QcPut32(&p, idx);
    QcPut32(&p, flags);                                             /* WMI_KEY_PAIRWISE 0 / WMI_KEY_GROUP 1 */
    QcPut32(&p, 4);                                                 /* WMI_CIPHER_AES_CCM */
    p = b + 84;
    QcPut32(&p, klen);
    QcPut32(&p, 0); QcPut32(&p, 0); QcPut32(&p, 0); QcPut32(&p, 0);
    QcPut32(&p, (0x11u << 16) | ((klen + 3) & ~3u));
    for (i = 0; i < ((klen + 3) & ~3u); i++) QcPut8(&p, i < klen ? key[i] : 0);
    Ctx->KeyDone = FALSE;
    if (!QcWmiSend(Ctx, 0x5009, b, (ULONG)(p - b), name)) return FALSE;
    t0 = QcNowMs();
    while (!Ctx->KeyDone && QcNowMs() - t0 < 1000) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcDpRxService(Ctx); QcSleepMs(2); }
    QcLog("  %s: install %s, status %lu", name, Ctx->KeyDone ? "completed" : "NOT confirmed", Ctx->KeyStatus);
    return Ctx->KeyDone && Ctx->KeyStatus == 0;
}

static USHORT QcIpCsum(PUCHAR h, ULONG n)
{
    ULONG s = 0, i;
    for (i = 0; i + 1 < n; i += 2) s += (h[i] << 8) | h[i + 1];
    while (s >> 16) s = (s & 0xFFFF) + (s >> 16);
    return (USHORT)~s;
}

/* DHCPDISCOVER broadcast: proves encrypted tx + rx once keys are in */
static VOID QcSendDhcpDiscoverVar(_In_ PDEVICE_CONTEXT Ctx, PUCHAR dstMac, PCSTR name, ULONG variant)
{
    UCHAR f[400];
    PUCHAR ip = f + 14, udp = ip + 20, bp = udp + 8, o;
    ULONG i, blen, ulen, ilen;
    USHORT cs;
    RtlZeroMemory(f, sizeof(f));
    for (i = 0; i < 6; i++) { f[i] = dstMac ? dstMac[i] : 0xFF; f[6 + i] = Ctx->MacAddr[i]; }
    f[12] = 0x08; f[13] = 0x00;
    bp[0] = 1; bp[1] = 1; bp[2] = 6;
    bp[4] = 0x51; bp[5] = 0xC0; bp[6] = 0xDE; bp[7] = 0x01;          /* xid */
    bp[10] = (variant & 2) ? 0x00 : 0x80;                           /* broadcast flag (variant 2: unicast reply) */
    bp[4] = (UCHAR)(0x51 + variant);
    for (i = 0; i < 6; i++) bp[28 + i] = Ctx->MacAddr[i];
    bp[236] = 0x63; bp[237] = 0x82; bp[238] = 0x53; bp[239] = 0x63;
    o = bp + 240;
    *o++ = 53; *o++ = 1; *o++ = 1;
    if (!(variant & 1)) { *o++ = 61; *o++ = 7; *o++ = 1; for (i = 0; i < 6; i++) *o++ = Ctx->MacAddr[i]; }
    *o++ = 55; *o++ = 3; *o++ = 1; *o++ = 3; *o++ = 6;
    *o++ = 255;
    blen = (ULONG)(o - bp); if (blen < 300) blen = 300;
    ulen = 8 + blen; ilen = 20 + ulen;
    ip[0] = 0x45; ip[2] = (UCHAR)(ilen >> 8); ip[3] = (UCHAR)ilen; ip[8] = 64; ip[9] = 17;
    for (i = 0; i < 4; i++) ip[16 + i] = 0xFF;
    cs = QcIpCsum(ip, 20); ip[10] = (UCHAR)(cs >> 8); ip[11] = (UCHAR)cs;
    udp[0] = 0; udp[1] = 68; udp[2] = 0; udp[3] = 67; udp[4] = (UCHAR)(ulen >> 8); udp[5] = (UCHAR)ulen;
    QcDataTx(Ctx, f, 14 + ilen, 0, name);
}

static VOID QcSendDhcpDiscoverTo(_In_ PDEVICE_CONTEXT Ctx, PUCHAR dstMac, PCSTR name) { QcSendDhcpDiscoverVar(Ctx, dstMac, name, 0); }
static VOID QcSendDhcpDiscover(_In_ PDEVICE_CONTEXT Ctx) { QcSendDhcpDiscoverTo(Ctx, NULL, "TX DHCPDISCOVER"); }

NTSYSAPI ULONG NTAPI RtlRandomEx(_Inout_ PULONG Seed);   /* exported by ntoskrnl */

/* Our HT/VHT capabilities as mac80211 builds them from ath12k_create_ht_cap()/ath12k_create_vht_cap():
   SM PS disabled (mac80211 SMPS off), 64K A-MPDU, density none, 2 streams MCS 0-9, no 160 MHz.
   A-MSDU limited to 3839 / MPDU 3895 so every MSDU fits one 2048-byte rx buffer. */
static USHORT QcOurHtCapInfo(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG w = Ctx->FwHtCap;
    USHORT c = 0x0002 | 0x1000 | 0x000C;                 /* SUP_WIDTH_20_40 | DSSSCCK40 | SM_PS disabled */
    if (w & 0x0002) c |= 0x0020;                          /* WMI_HT_CAP_HT20_SGI -> SGI_20 */
    if (w & 0x0800) c |= 0x0040;                          /* WMI_HT_CAP_HT40_SGI -> SGI_40 */
    if (w & 0x0008) c |= 0x0080;                          /* TX_STBC */
    c |= (USHORT)((((w & 0x30) >> 4) << 8) & 0x0300);     /* RX_STBC */
    if (w & 0x1000) c |= 0x0001;                          /* WMI_HT_CAP_RX_LDPC -> LDPC_CODING */
    return c;
}
static ULONG QcOurVhtCapInfo(_In_ PDEVICE_CONTEXT Ctx)
{
    return Ctx->FwVhtCap & ~(0x00000003u | 0x0000000Cu | 0x00000040u | 0xC0000000u);   /* MPDU 3895, no 160/80+80, no SGI160, no ext NSS */
}

/* Our HE Capabilities element body (after the ext id), as ath12k_mac_copy_he_cap() builds it for a station:
   firmware MAC/PHY caps, 2 chains, 80 MHz MCS map only (160 and 80+80 not offered), PPE thresholds if present.
   Departure from ath12k: TWT requester is not advertised (we never enable TWT in the firmware). */
static VOID QcBuildOurHeCap(_In_ PDEVICE_CONTEXT Ctx)
{
    PUCHAR c = Ctx->OurHeCap, mac = c, phy = c + 6;
    ULONG i, n = 0;
    for (i = 0; i < 4; i++) mac[i] = (UCHAR)(Ctx->FwHeMac[0] >> (8 * i));
    mac[4] = (UCHAR)Ctx->FwHeMac[1]; mac[5] = (UCHAR)(Ctx->FwHeMac[1] >> 8);
    for (i = 0; i < 11; i++) phy[i] = (UCHAR)(Ctx->FwHePhy[i / 4] >> (8 * (i % 4)));
    mac[1] &= 0x0C;                                   /* IEEE80211_HE_MAC_CAP1_TF_MAC_PAD_DUR_MASK */
    mac[0] &= ~(0x04 | 0x02);                         /* no TWT responder; no TWT requester (see above) */
    phy[0] &= 0x02 | 0x04;                            /* 40 MHz 2G, 40/80 MHz 5G: no 160, no 80+80 */
    phy[5] &= ~0x07; phy[5] |= 2 - 1;                 /* BEAMFORMEE_NUM_SND_DIM_UNDER_80MHZ = num_tx_chains - 1 */
    phy[9] |= 0x04;                                   /* TX_1024_QAM_LESS_THAN_242_TONE_RU */
    n = 17;
    c[n++] = 0xFA; c[n++] = 0xFF;                     /* rx_mcs_80: NSS 1-2 MCS 0-11 */
    c[n++] = 0xFA; c[n++] = 0xFF;                     /* tx_mcs_80 */
    if (phy[6] & 0x80) {                              /* ath12k_gen_ppe_thresh() */
        ULONG nss, ru, bit = 7, numss = Ctx->FwHePpet[0] & 7, mask = Ctx->FwHePpet[1] & 0xF, bits, bytes;
        PUCHAR pe = c + n;
        bits = 7;
        for (ru = 0; ru < 4; ru++) if (mask & (1u << ru)) bits += 6 * (numss + 1);
        bytes = (bits + 7) / 8;
        if (n + bytes > sizeof(Ctx->OurHeCap)) { phy[6] &= ~0x80; }
        else {
            RtlZeroMemory(pe, bytes);
            pe[0] = (UCHAR)((numss & 7) | ((mask << 3) & 0x78));
            for (nss = 0; nss <= numss; nss++)
                for (ru = 0; ru < 4; ru++) {
                    ULONG val; LONG k;
                    if (!(mask & (1u << ru))) continue;
                    val = (Ctx->FwHePpet[2 + nss] >> (ru * 6)) & 0x3F;
                    val = ((val >> 3) & 7) | ((val & 7) << 3);
                    for (k = 5; k >= 0; k--) { pe[bit / 8] |= (UCHAR)(((val >> k) & 1) << (bit % 8)); bit++; }
                }
            n += bytes;
        }
    }
    Ctx->OurHeCapLen = n;
}

/* WMI_VDEV_PARAM_SET_HEMU_MODE value: ath12k_mac_vif_recalc_sta_he_txbf() */
static ULONG QcHeMuMode(_In_ PDEVICE_CONTEXT Ctx)
{
    PUCHAR own = Ctx->OurHeCap + 6, ap = Ctx->TgtHeCap + 6;
    ULONG m = 0;
    if (own[4] & 0x01) {                              /* we are SU beamformee */
        if (ap[3] & 0x80) m |= 1u << 0;               /* AP SU beamformer -> HE_MODE_SU_TX_BFEE */
        if (ap[4] & 0x02) m |= 1u << 2;               /* AP MU beamformer -> HE_MODE_MU_TX_BFEE */
    }
    m |= (1u << 4) | (1u << 5);                       /* DL / UL OFDMA */
    if ((own[2] & 0x40) && (ap[2] & 0x40)) m |= 1u << 6;   /* UL MU-MIMO */
    if (m & (1u << 2)) m |= 1u << 0;
    return m;
}

/* Pick the operating channel width from the AP's HT/VHT operation elements (mac80211 ieee80211_determine_chan_mode) */
static VOID QcChanSelect(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG f = Ctx->TgtFreq;
    Ctx->HtOn = Ctx->VhtOn = FALSE;
    Ctx->ChanCenter = f; Ctx->ChanBw = 20;
    Ctx->PhyMode = f < 3000 ? 1u : 0u;                    /* MODE_11G / MODE_11A */
    if (f < 5000 || !Ctx->TgtWmm || !Ctx->TgtHtCapLen || !Ctx->TgtHtOpLen || !(Ctx->FwHtCap & 1)) {
        QcLog("channel: legacy 20 MHz (wmm %u ht cap %lu ht op %lu)", Ctx->TgtWmm, Ctx->TgtHtCapLen, Ctx->TgtHtOpLen);
        return;
    }
    Ctx->HtOn = TRUE;
    Ctx->VhtOn = Ctx->TgtVhtCapLen && Ctx->TgtVhtOpLen;
    Ctx->PhyMode = Ctx->VhtOn ? 8u : 4u;                  /* MODE_11AC_VHT20 / MODE_11NA_HT20 */
    if ((Ctx->TgtHtOp[1] & 0x04) && (Ctx->TgtHtOp[1] & 3) != 0 && (Ctx->TgtHtOp[1] & 3) != 2) {
        Ctx->ChanBw = 40;
        Ctx->ChanCenter = (Ctx->TgtHtOp[1] & 3) == 1 ? f + 10 : f - 10;
        Ctx->PhyMode = Ctx->VhtOn ? 9u : 6u;              /* MODE_11AC_VHT40 / MODE_11NA_HT40 */
    }
    if (Ctx->VhtOn && Ctx->TgtVhtOp[0] >= 1 && Ctx->TgtVhtOp[1] != 0) {
        ULONG c = 5000 + 5 * (ULONG)Ctx->TgtVhtOp[1];
        if (f + 30 >= c && f <= c + 30) { Ctx->ChanBw = 80; Ctx->ChanCenter = c; Ctx->PhyMode = 10u; }   /* MODE_11AC_VHT80 */
    }
    /* HE (802.11ax) on 5 GHz when the firmware and the AP both have it: ath12k_mac_get_phymode_he() */
    Ctx->HeOn = FALSE;
    if (Ctx->FwHeOk && !Ctx->HeDisable && Ctx->TgtHeCapLen >= 21 && Ctx->TgtHeOpLen >= 6) {
        QcBuildOurHeCap(Ctx);
        Ctx->HeOn = TRUE; Ctx->HeTried = TRUE;
        Ctx->PhyMode = Ctx->ChanBw == 80 ? 18u : Ctx->ChanBw == 40 ? 17u : 16u;   /* MODE_11AX_HE80 / HE40 / HE20 */
        QcLog("channel: HE on, phymode %lu | AP HE mac %02X %02X %02X %02X %02X %02X phy0 0x%02X mcs80 rx 0x%04X tx 0x%04X | HE op %02X %02X %02X color %02X",
              Ctx->PhyMode, Ctx->TgtHeCap[0], Ctx->TgtHeCap[1], Ctx->TgtHeCap[2], Ctx->TgtHeCap[3], Ctx->TgtHeCap[4], Ctx->TgtHeCap[5],
              Ctx->TgtHeCap[6], Ctx->TgtHeCap[17] | (Ctx->TgtHeCap[18] << 8), Ctx->TgtHeCap[19] | (Ctx->TgtHeCap[20] << 8),
              Ctx->TgtHeOp[0], Ctx->TgtHeOp[1], Ctx->TgtHeOp[2], Ctx->TgtHeOp[3]);
    } else if (Ctx->TgtHeCapLen) {
        QcLog("channel: HE not used (fw %lu, disabled %lu, AP cap %lu op %lu)", Ctx->FwHeOk, Ctx->HeDisable, Ctx->TgtHeCapLen, Ctx->TgtHeOpLen);
    }
    QcLog("channel: %s %lu MHz, primary %lu center %lu, phymode %lu | AP HT cap 0x%04X op %02X %02X VHT cap 0x%08X op %u/%u/%u",
          Ctx->VhtOn ? "VHT" : "HT", Ctx->ChanBw, f, Ctx->ChanCenter, Ctx->PhyMode,
          Ctx->TgtHtCap[0] | (Ctx->TgtHtCap[1] << 8), Ctx->TgtHtOp[0], Ctx->TgtHtOp[1],
          Ctx->TgtVhtCap[0] | (Ctx->TgtVhtCap[1] << 8) | (Ctx->TgtVhtCap[2] << 16) | ((ULONG)Ctx->TgtVhtCap[3] << 24),
          Ctx->TgtVhtOp[0], Ctx->TgtVhtOp[1], Ctx->TgtVhtOp[2]);
}

static BOOLEAN QcJoin(_In_ PDEVICE_CONTEXT Ctx)
{
    UCHAR b[256], fr[256];
    PUCHAR p;
    ULONG i, t0, tl = Ctx->TgtSsidLen;
    PUCHAR bs = Ctx->TgtBssid;
    BOOLEAN open;
    BOOLEAN mfpr = FALSE, mfpc = FALSE;
    UCHAR rsnSent[22] = { 48, 20, 1, 0, 0x00, 0x0F, 0xAC, 4, 1, 0, 0x00, 0x0F, 0xAC, 4, 1, 0, 0x00, 0x0F, 0xAC, 2, 0, 0 };

    QcLog("--- Phase 4a: join \"%s\" (peer create, vdev start, auth, assoc) ---", Ctx->TgtSsid);
    Ctx->JoinWdiStatus = 1;                               /* WDI_ASSOC_STATUS_FAILURE until proven otherwise */
    Ctx->AssocReqLen = Ctx->AssocRespLen = 0;
    if (!Ctx->TgtFound) { QcLog("RESULT: target SSID not seen in scan"); Ctx->JoinWdiStatus = 31; return FALSE; }
    open = (Ctx->TgtRsnLen == 0);
    Ctx->BankDone = FALSE; Ctx->DhcpOffer = FALSE; Ctx->RouterIpKnown = FALSE; Ctx->ArpRx = 0; Ctx->UniIpRx = 0; Ctx->HostIpKnown = FALSE; Ctx->RouterBoxKnown = FALSE; Ctx->McastPeerMode = FALSE;
    QcLog("target %02X:%02X:%02X:%02X:%02X:%02X  %lu MHz  rssi %ld  beacon int %lu TU  capability 0x%04X  RSN IE %lu bytes",
          bs[0], bs[1], bs[2], bs[3], bs[4], bs[5], Ctx->TgtFreq, Ctx->TgtRssi, Ctx->TgtBcnInt, Ctx->TgtCap, Ctx->TgtRsnLen);
    if (Ctx->TgtRsnLen) {
        QcLogRsn(Ctx->TgtRsn, Ctx->TgtRsnLen);
        /* RSN capabilities follow version(2) group(4) pcount(2) pairwise(4n) akmcount(2) akm(4m) */
        {
            ULONG pos = 6, n;
            n = Ctx->TgtRsn[pos] | (Ctx->TgtRsn[pos + 1] << 8); pos += 2 + 4 * n;
            if (pos + 2 <= Ctx->TgtRsnLen) { n = Ctx->TgtRsn[pos] | (Ctx->TgtRsn[pos + 1] << 8); pos += 2 + 4 * n; }
            if (pos + 2 <= Ctx->TgtRsnLen) { mfpr = (Ctx->TgtRsn[pos] >> 6) & 1; mfpc = (Ctx->TgtRsn[pos] >> 7) & 1; }
        }
    }

    /* ath12k_mac_update_vif_offload(): ethernet encap/decap (mac80211 enables offload on ath12k STA) */
    if (!QcVdevSetParam(Ctx, 0x30, 2, "VDEV_SET_PARAM(tx encap ethernet)")) return FALSE;
    if (!QcVdevSetParam(Ctx, 0x5B, 2, "VDEV_SET_PARAM(rx decap ethernet)")) return FALSE;

    /* ath12k_mac_station_add() -> ath12k_peer_create(): WMI_PEER_CREATE + wait for HTT PEER_MAP */
    p = b;
    QcPut32(&p, (0x61u << 16) | (20 - 4));
    QcPut32(&p, 0);                                       /* vdev_id */
    for (i = 0; i < 6; i++) QcPut8(&p, bs[i]);
    QcPut16(&p, 0);
    QcPut32(&p, 0);                                       /* WMI_PEER_TYPE_DEFAULT */
    QcPut32(&p, (0x12u << 16) | 8);
    QcPut32(&p, (0x3D5u << 16) | 4);                      /* WMI_TAG_MLO_PEER_CREATE_PARAMS */
    QcPut32(&p, 0);                                       /* not MLO */
    Ctx->PeerMapped = FALSE;
    if (!QcWmiSend(Ctx, 0x6001, b, (ULONG)(p - b), "PEER_CREATE(AP)")) return FALSE;
    if (!QcWaitFlag(Ctx, &Ctx->PeerMapped, 3000)) { QcLog("RESULT: no HTT PEER_MAP for the AP within 3 s"); return FALSE; }
    QcLog("peer mapped: peer_id %lu", Ctx->PeerId);
    if (!QcDpPeerSetup(Ctx, bs)) { QcLog("RESULT: dp peer setup failed"); return FALSE; }
    QcChanSelect(Ctx);

    /* ath12k_start_vdev_delay() -> ath12k_mac_vdev_start(): 20 MHz legacy 11a on the AP channel */
    p = b;
    QcPut32(&p, (0x58u << 16) | (116 - 4));
    QcPut32(&p, 0);                                       /* vdev_id */
    QcPut32(&p, 0);                                       /* requestor_id */
    QcPut32(&p, Ctx->TgtBcnInt ? Ctx->TgtBcnInt : 100);   /* beacon_interval */
    QcPut32(&p, 1);                                       /* dtim_period */
    QcPut32(&p, (1u << 3));                               /* WMI_VDEV_START_LDPC_RX_ENABLED */
    for (i = 0; i < 9; i++) QcPut32(&p, 0);               /* ssid (STA: none) */
    QcPut32(&p, 0); QcPut32(&p, 0); QcPut32(&p, 0); QcPut32(&p, 0);  /* bcn_tx_rate, bcn_txpower, noa, disable_hw_ack */
    QcPut32(&p, 2); QcPut32(&p, 2);                       /* preferred tx/rx streams */
    QcPut32(&p, 0); QcPut32(&p, 0); QcPut32(&p, 0); QcPut32(&p, 0);  /* he_ops, cac, regdomain, min_data_rate */
    QcPut32(&p, 1);                                       /* WMI_VDEV_MBSSID_FLAGS_NON_MBSSID_AP */
    QcPut32(&p, 0); QcPut32(&p, 0);                       /* mbssid_tx_vdev_id, eht_ops */
    QcPut32(&p, 0xFFFFFFFF);                              /* punct_bitmap = ~0 */
    QcPut32(&p, (0x50u << 16) | 24);                      /* channel */
    QcPut32(&p, Ctx->TgtFreq);                            /* mhz */
    QcPut32(&p, Ctx->ChanCenter);                         /* band_center_freq1 */
    QcPut32(&p, 0);                                       /* band_center_freq2 */
    QcPut32(&p, Ctx->PhyMode & 0x3F);                     /* info: WMI_CHAN_INFO_MODE */
    QcPut32(&p, (23u << 8) | (23u << 16));                /* max power / max reg power (dBm) */
    QcPut32(&p, (23u << 8));
    QcPut32(&p, (0x12u << 16) | 0);                       /* no NoA descriptors */
    Ctx->VdevStartResp = FALSE;
    if (!QcWmiSend(Ctx, 0x5003, b, (ULONG)(p - b), "VDEV_START")) return FALSE;
    if (!QcWaitFlag(Ctx, &Ctx->VdevStartResp, 3000)) { QcLog("RESULT: no VDEV_START_RESP within 3 s"); return FALSE; }
    if (Ctx->VdevStartStatus != 0) { QcLog("RESULT: VDEV_START failed, status %lu", Ctx->VdevStartStatus); return FALSE; }

    /* open system authentication, seq 1 */
    p = QcHdr80211(fr, 0xB0, bs, Ctx->MacAddr, bs, (USHORT)Ctx->TxSeq++);
    *p++ = 0; *p++ = 0; *p++ = 1; *p++ = 0; *p++ = 0; *p++ = 0;
    Ctx->AuthRx = FALSE; Ctx->Deauth = FALSE;
    for (i = 0; i < 3 && !Ctx->AuthRx; i++) {
        if (!QcMgmtTx(Ctx, fr, (ULONG)(p - fr), "TX AUTH(open)")) return FALSE;
        QcWaitFlag(Ctx, &Ctx->AuthRx, 300);
    }
    if (!Ctx->AuthRx) { QcLog("RESULT: no authentication response from the AP"); Ctx->JoinWdiStatus = 41; return FALSE; }
    if (Ctx->AuthStatus != 0) { QcLog("RESULT: authentication rejected, status %lu", Ctx->AuthStatus); Ctx->JoinWdiStatus = 44; return FALSE; }

    /* association request: ESS|privacy, listen 10, SSID, 11a rates, RSN WPA2-PSK CCMP */
    p = QcHdr80211(fr, 0x00, bs, Ctx->MacAddr, bs, (USHORT)Ctx->TxSeq++);
    {                                                     /* capability: ESS (| Privacy); 2.4 GHz: short preamble + short slot */
        USHORT cap = open ? 0x0001 : 0x0011;
        if (Ctx->TgtFreq < 3000) cap |= 0x0020 | (Ctx->TgtCap & 0x0400);
        *p++ = (UCHAR)cap; *p++ = (UCHAR)(cap >> 8);
    }
    *p++ = 10; *p++ = 0;                                  /* listen interval */
    *p++ = 0; *p++ = (UCHAR)tl; RtlCopyMemory(p, Ctx->TgtSsid, tl); p += tl;
    if (Ctx->TgtFreq < 3000) {
        static const UCHAR r24[] = { 1, 8, 0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24, 50, 4, 0x30, 0x48, 0x60, 0x6C };
        RtlCopyMemory(p, r24, sizeof(r24)); p += sizeof(r24);
    } else {
        static const UCHAR r5[] = { 1, 8, 0x8C, 0x12, 0x98, 0x24, 0xB0, 0x48, 0x60, 0x6C };
        RtlCopyMemory(p, r5, sizeof(r5)); p += sizeof(r5);
    }
    if (!open) {
        if (mfpr) rsnSent[20] = 0xC0;                     /* PMF only if the AP requires it */
        RtlCopyMemory(p, rsnSent, sizeof(rsnSent));
        p += sizeof(rsnSent);
    }
    if (Ctx->HtOn) {                                      /* HT Capabilities (45) */
        USHORT hc = QcOurHtCapInfo(Ctx);
        *p++ = 45; *p++ = 26;
        *p++ = (UCHAR)hc; *p++ = (UCHAR)(hc >> 8);
        *p++ = 0x03;                                      /* A-MPDU: max length 64K, no density restriction */
        *p++ = 0xFF; *p++ = 0xFF;                         /* rx MCS 0-15 */
        RtlZeroMemory(p, 8); p += 8;
        *p++ = 0; *p++ = 0;                               /* rx highest */
        *p++ = 0x01;                                      /* TX MCS set defined */
        *p++ = 0; *p++ = 0; *p++ = 0;
        RtlZeroMemory(p, 7); p += 7;                      /* ext caps, TxBF, ASEL */
    }
    if (Ctx->VhtOn) {                                     /* VHT Capabilities (191) */
        ULONG vc = QcOurVhtCapInfo(Ctx);
        *p++ = 191; *p++ = 12;
        *p++ = (UCHAR)vc; *p++ = (UCHAR)(vc >> 8); *p++ = (UCHAR)(vc >> 16); *p++ = (UCHAR)(vc >> 24);
        *p++ = 0xFA; *p++ = 0xFF; *p++ = 0; *p++ = 0;     /* rx MCS map: 2 SS MCS 0-9, rx highest 0 */
        *p++ = 0xFA; *p++ = 0xFF; *p++ = 0; *p++ = 0;     /* tx MCS map */
    }
    if (Ctx->HeOn) {                                      /* HE Capabilities (255 / ext 35) */
        *p++ = 255; *p++ = (UCHAR)(1 + Ctx->OurHeCapLen); *p++ = 35;
        RtlCopyMemory(p, Ctx->OurHeCap, Ctx->OurHeCapLen); p += Ctx->OurHeCapLen;
    }
    if (Ctx->HtOn) {                                      /* WMM information element */
        static const UCHAR wmm[] = { 221, 7, 0x00, 0x50, 0xF2, 0x02, 0x00, 0x01, 0x00 };
        RtlCopyMemory(p, wmm, sizeof(wmm)); p += sizeof(wmm);
    }
    Ctx->AssocReqLen = (ULONG)(p - fr) - 24;
    if (Ctx->AssocReqLen > sizeof(Ctx->AssocReqBody)) Ctx->AssocReqLen = sizeof(Ctx->AssocReqBody);
    RtlCopyMemory(Ctx->AssocReqBody, fr + 24, Ctx->AssocReqLen);
    Ctx->AssocRx = FALSE;
    for (i = 0; i < 3 && !Ctx->AssocRx && !Ctx->Deauth; i++) {
        if (!QcMgmtTx(Ctx, fr, (ULONG)(p - fr), "TX ASSOC REQ")) return FALSE;
        QcWaitFlag(Ctx, &Ctx->AssocRx, 500);
    }
    if (!Ctx->AssocRx) { QcLog("RESULT: no association response from the AP%s", Ctx->Deauth ? " (deauth/disassoc received)" : ""); Ctx->JoinWdiStatus = 51; return FALSE; }
    if (Ctx->AssocStatus != 0) { QcLog("RESULT: association rejected, status %lu", Ctx->AssocStatus); Ctx->JoinWdiStatus = 54; return FALSE; }
    QcLog("RESULT: ASSOCIATED to \"%s\" %02X:%02X:%02X:%02X:%02X:%02X, AID %lu", Ctx->TgtSsid, bs[0], bs[1], bs[2], bs[3], bs[4], bs[5], Ctx->Aid);
    /* ath12k_bss_assoc(): HE MU mode (before peer assoc), peer assoc, vdev up */
    if (Ctx->HeOn) QcVdevSetParam(Ctx, 0x8002 /* WMI_VDEV_PARAM_SET_HEMU_MODE */, QcHeMuMode(Ctx), "VDEV_SET_PARAM(HE MU mode)");
    if (!QcPeerAssoc(Ctx, bs, Ctx->Aid, 0x0011)) { QcLog("RESULT: peer assoc failed"); return FALSE; }
    if (!QcVdevUp(Ctx, bs, Ctx->Aid)) return FALSE;
    /* ath12k_mac_bss_info_changed(): BEACON_INT and DTIM period */
    QcVdevSetParam(Ctx, 0x3, Ctx->TgtBcnInt ? Ctx->TgtBcnInt : 100, "VDEV_SET_PARAM(beacon interval)");
    QcVdevSetParam(Ctx, 0xD, Ctx->TgtDtim ? Ctx->TgtDtim : 1, "VDEV_SET_PARAM(dtim period)");
    Ctx->BmissT = 0; Ctx->LastBeaconMs = QcNowMs();
    RtlCopyMemory(Ctx->OurRsn, rsnSent, sizeof(rsnSent));
    Ctx->OurRsnLen = sizeof(rsnSent);
    Ctx->JoinWdiStatus = 0;
    UNREFERENCED_PARAMETER(t0);
    return TRUE;
}

static VOID QcWmiInit(_In_ PDEVICE_CONTEXT Ctx)
{
    UCHAR b[512];
    PUCHAR p = b;
    ULONG chains, metaVer, t0, i;
    BOOLEAN regCcExt, wdsNull, md1ab;
    ULONG cfg[72];
    ULONG n = 0;

    t0 = QcNowMs();
    while (!Ctx->Ext2Ready && QcNowMs() - t0 < 3000) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcSleepMs(5); }

    regCcExt = QcSvc(Ctx, 281);       /* WMI_TLV_SERVICE_REG_CC_EXT_EVENT_SUPPORT */
    md1ab = QcSvc(Ctx, 365);          /* WMI_TLV_SERVICE_PEER_METADATA_V1A_V1B_SUPPORT */
    wdsNull = QcSvc(Ctx, 421);        /* WMI_TLV_SERVICE_WDS_NULL_FRAME_SUPPORT */
    metaVer = md1ab ? 2 /* V1A */ : (Ctx->TargetCapFlags & 3);
    chains = Ctx->NumRfChains ? Ctx->NumRfChains : 2;
    QcLog("WMI init inputs: num_rf_chains %lu, reg_cc_ext %u, peer_metadata_v1a_v1b %u (ver %lu), wds_null %u, ext2_msg %u",
          chains, regCcExt, md1ab, metaVer, wdsNull, QcSvc(Ctx, 220));

    /* ath12k_wifi7_wmi_init_wcn7850() + ath12k_wmi_copy_resource_config(), in struct order */
    cfg[n++] = 4;    /* num_vdevs */
    cfg[n++] = 16;   /* num_peers */
    cfg[n++] = 3;    /* num_offload_peers */
    cfg[n++] = 3;    /* num_offload_reorder_buffs */
    cfg[n++] = 2;    /* num_peer_keys */
    cfg[n++] = 32;   /* num_tids */
    cfg[n++] = 16;   /* ast_skid_limit */
    cfg[n++] = (1u << chains) - 1;   /* tx_chain_mask */
    cfg[n++] = (1u << chains) - 1;   /* rx_chain_mask */
    cfg[n++] = 100; cfg[n++] = 100; cfg[n++] = 100; cfg[n++] = 40;   /* rx_timeout_pri[4] */
    cfg[n++] = 1;    /* rx_decap_mode = NATIVE_WIFI */
    cfg[n++] = 4;    /* scan_max_pending_req */
    cfg[n++] = 3;    /* bmiss_offload_max_vdev */
    cfg[n++] = 3;    /* roam_offload_max_vdev */
    cfg[n++] = 8;    /* roam_offload_max_ap_profiles */
    cfg[n++] = 0;    /* num_mcast_groups */
    cfg[n++] = 0;    /* num_mcast_table_elems */
    cfg[n++] = 0;    /* mcast2ucast_mode */
    cfg[n++] = 1024; /* tx_dbg_log_size */
    cfg[n++] = 0;    /* num_wds_entries */
    cfg[n++] = 0;    /* dma_burst_size */
    cfg[n++] = 0;    /* mac_aggr_delim */
    cfg[n++] = 0;    /* rx_skip_defrag_timeout_dup_detection_check */
    cfg[n++] = 0;    /* vow_config */
    cfg[n++] = 2;    /* gtk_offload_max_vdev */
    cfg[n++] = 0x400;/* num_msdu_desc */
    cfg[n++] = 0xa;  /* max_frag_entries */
    cfg[n++] = 1;    /* num_tdls_vdevs */
    cfg[n++] = 8;    /* num_tdls_conn_table_entries */
    cfg[n++] = 2;    /* beacon_tx_offload_max_vdev */
    cfg[n++] = 0x20; /* num_multicast_filter_entries */
    cfg[n++] = 0x16; /* num_wow_filters */
    cfg[n++] = 0;    /* num_keep_alive_pattern */
    cfg[n++] = 0;    /* keep_alive_pattern_size */
    cfg[n++] = 0;    /* max_tdls_concurrent_sleep_sta */
    cfg[n++] = 0;    /* max_tdls_concurrent_buffer_sta */
    cfg[n++] = 0;    /* wmi_send_separate */
    cfg[n++] = 0;    /* num_ocb_vdevs */
    cfg[n++] = 0;    /* num_ocb_channels */
    cfg[n++] = 0;    /* num_ocb_schedules */
    cfg[n++] = (1u << 5) | (1u << 18);   /* flag1: BSS_CHANNEL_INFO_64 | ACK_RSSI */
    cfg[n++] = 0;    /* smart_ant_cap */
    cfg[n++] = 0; cfg[n++] = 0; cfg[n++] = 0; cfg[n++] = 0;   /* bk/be/vi/vo_minfree */
    cfg[n++] = 0;    /* alloc_frag_desc_for_data_pkt */
    cfg[n++] = 0;    /* num_ns_ext_tuples_cfg */
    cfg[n++] = 0;    /* bpf_instruction_size */
    cfg[n++] = 0;    /* max_bssid_rx_filters */
    cfg[n++] = 1;    /* use_pdev_id */
    cfg[n++] = 0;    /* max_num_dbs_scan_duty_cycle */
    cfg[n++] = 0;    /* max_num_group_keys */
    cfg[n++] = 1;    /* peer_map_unmap_version */
    cfg[n++] = 0;    /* sched_params */
    cfg[n++] = 0;    /* twt_ap_pdev_count */
    cfg[n++] = 0;    /* twt_ap_sta_count */
    cfg[n++] = 0;    /* max_nlo_ssids */
    cfg[n++] = 0;    /* num_pkt_filters */
    cfg[n++] = 0;    /* num_max_sta_vdevs */
    cfg[n++] = 0;    /* max_bssid_indicator */
    cfg[n++] = 0;    /* ul_resp_config */
    cfg[n++] = 0;    /* msdu_flow_override_config0 */
    cfg[n++] = 0;    /* msdu_flow_override_config1 */
    cfg[n++] = ((metaVer & 3) << 4) | (1u << 9) | (1u << 18) | (wdsNull ? (1u << 22) : 0);   /* flags2 */
    cfg[n++] = regCcExt ? (1u << 4) : 0;                  /* host_service_flags */
    cfg[n++] = 0;    /* max_rnr_neighbours */
    cfg[n++] = 0;    /* ema_max_vap_cnt */
    cfg[n++] = 0;    /* ema_max_profile_period */

    /* wmi_init_cmd: tlv hdr, host_abi_vers (6 x u32, zero as ath12k leaves it), num_host_mem_chunks */
    QcPut32(&p, (0x4Au << 16) | (32 - 4));   /* WMI_TAG_INIT_CMD */
    for (i = 0; i < 6; i++) QcPut32(&p, 0);
    QcPut32(&p, 0);
    /* resource config TLV */
    QcPut32(&p, (0x4Bu << 16) | (n * 4));   /* WMI_TAG_RESOURCE_CONFIG */
    for (i = 0; i < n; i++) QcPut32(&p, cfg[i]);
    /* empty host memory chunk array */
    QcPut32(&p, (0x12u << 16) | 0);
    QcLog("WMI_INIT: resource config %lu words (expected 72)", n);

    if (!QcDpPreInit(Ctx)) return;
    Ctx->WmiReady = FALSE;
    if (!QcWmiSend(Ctx, 0x1 /* WMI_INIT_CMDID */, b, (ULONG)(p - b), "WMI_INIT")) return;

    t0 = QcNowMs();
    while (!Ctx->WmiReady && QcNowMs() - t0 < 5000) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcSleepMs(5); }
    if (Ctx->WmiReady) {
        QcLog("RESULT: WMI READY after %lu ms - radio initialised, MAC %02X:%02X:%02X:%02X:%02X:%02X", QcNowMs() - t0,
              Ctx->MacAddr[0], Ctx->MacAddr[1], Ctx->MacAddr[2], Ctx->MacAddr[3], Ctx->MacAddr[4], Ctx->MacAddr[5]);
    } else {
        ULONG bo = QcRead32(Ctx, MHI_BHIOFF);
        QcLog("RESULT: no WMI READY within 5 s (MHISTATUS 0x%08X EE=%s BHI_STATUS 0x%08X ERRCODE 0x%08X)",
              QcRead32(Ctx, MHI_MHISTATUS), QcEeStr(QcRead32(Ctx, bo + BHI_EXECENV)),
              QcRead32(Ctx, bo + BHI_STATUS), QcRead32(Ctx, bo + BHI_ERRCODE));
        if (QcRead32(Ctx, bo + BHI_EXECENV) == 3) QcRddmCollect(Ctx);
    }
    t0 = QcNowMs();
    while (QcNowMs() - t0 < 2000) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcSleepMs(5); }
}

static VOID QcPhase3(_In_ PDEVICE_CONTEXT Ctx)
{
    PUCHAR p;
    ULONG i, n, shadow[40];
    NTSTATUS st;
    static const ULONG tgt[9][5] = {   /* pipe, dir, nentries, nbytes_max, flags (target_ce_config_wlan_wcn7850) */
        {0, 2, 32, 2048, 0}, {1, 1, 32, 2048, 0}, {2, 1, 32, 2048, 0}, {3, 2, 32, 2048, 0},
        {4, 2, 256, 256, 8}, {5, 1, 32, 2048, 0}, {6, 3, 32, 16384, 0}, {7, 4, 0, 0, 8}, {8, 3, 32, 16384, 0} };
    static const ULONG svc[14][3] = {  /* service, dir, pipe (target_service_to_ce_map_wlan_wcn7850) */
        {0x104, 2, 3}, {0x104, 1, 2}, {0x102, 2, 3}, {0x102, 1, 2}, {0x101, 2, 3}, {0x101, 1, 2},
        {0x103, 2, 3}, {0x103, 1, 2}, {0x100, 2, 3}, {0x100, 1, 2}, {0x001, 2, 0}, {0x001, 1, 2},
        {0x300, 2, 4}, {0x300, 1, 1} };

    QcLog("--- Phase 3a: firmware start, copy engines, HTC, WMI ---");

    /* ath12k_qmi_wlanfw_wlan_ini_send() */
    p = Ctx->QmiTx + 7;
    QcTlv8(&p, 0x10, 1);
    if (!QcQmiTxn(Ctx, 0x002F, (ULONG)(p - (Ctx->QmiTx + 7)), 10000, "WLAN_INI", FALSE)) return;

    /* ath12k_qmi_wlanfw_wlan_cfg_send() */
    p = Ctx->QmiTx + 7;
    QcPut8(&p, 0x10); QcPut16(&p, 3); RtlCopyMemory(p, "WIN", 3); p += 3;
    QcPut8(&p, 0x11); QcPut16(&p, (USHORT)(1 + 9 * 20)); QcPut8(&p, 9);
    for (i = 0; i < 9; i++) { ULONG k; for (k = 0; k < 5; k++) QcPut32(&p, tgt[i][k]); }
    QcPut8(&p, 0x12); QcPut16(&p, (USHORT)(1 + 14 * 12)); QcPut8(&p, 14);
    for (i = 0; i < 14; i++) { ULONG k; for (k = 0; k < 3; k++) QcPut32(&p, svc[i][k]); }
    n = QcBuildShadowList(shadow);
    QcPut8(&p, 0x17); QcPut16(&p, (USHORT)(1 + 4 * n)); QcPut8(&p, (UCHAR)n);
    for (i = 0; i < n; i++) QcPut32(&p, shadow[i]);
    QcLog("wlan_cfg: 9 CE configs, 14 service maps, %lu shadow registers", n);
    if (!QcQmiTxn(Ctx, 0x0023, (ULONG)(p - (Ctx->QmiTx + 7)), 10000, "WLAN_CFG", FALSE)) return;

    /* ath12k_qmi_wlanfw_mode_send(MISSION) */
    p = Ctx->QmiTx + 7;
    QcTlv32(&p, 0x01, 0);
    QcTlv8(&p, 0x10, 0);
    if (!QcQmiTxn(Ctx, 0x0022, (ULONG)(p - (Ctx->QmiTx + 7)), 10000, "WLAN_MODE(mission)", FALSE)) return;

    /* ath12k_ce_alloc_pipes() + ath12k_ce_init_pipes() */
    if (Ctx->CeBuf == NULL) {
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, CE_BUF_SIZE, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->CeBuf);
        if (!NT_SUCCESS(st)) { Ctx->CeBuf = NULL; QcLog("CE ring alloc failed 0x%08X", st); return; }
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, 2 * QC_RX_POST * QC_RX_BUF_SZ, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->CeRxBuf);
        if (!NT_SUCCESS(st)) { Ctx->CeRxBuf = NULL; QcLog("CE rx alloc failed 0x%08X", st); return; }
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, QC_TX_SLOTS * QC_RX_BUF_SZ, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->CeTxBuf);
        if (!NT_SUCCESS(st)) { Ctx->CeTxBuf = NULL; QcLog("CE tx alloc failed 0x%08X", st); return; }
    }
    Ctx->CeVa = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->CeBuf);
    Ctx->CeLa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->CeBuf).QuadPart;
    Ctx->CeRxVa = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->CeRxBuf);
    Ctx->CeRxLa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->CeRxBuf).QuadPart;
    Ctx->CeTxVa = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->CeTxBuf);
    Ctx->CeTxLa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->CeTxBuf).QuadPart;
    RtlZeroMemory(Ctx->CeVa, CE_BUF_SIZE);
    QcLog("CE rings at 0x%llX, rx buffers at 0x%llX, tx buffers at 0x%llX", Ctx->CeLa, Ctx->CeRxLa, Ctx->CeTxLa);

    /* ring ids: CE src 64+n, CE dst 81+n, CE dst status 100+n; shadow indexes 29..35 */
    QcRingDef(Ctx, R_CE0_SRC, CE_OFF_CE0S, 64, 4, 16,  QC_CE_SRC_BASE(0), QC_CE_SRC_BASE(0) + 0x400, 29);
    QcRingDef(Ctx, R_CE1_DST, CE_OFF_CE1D, 82, 2, 512, QC_CE_DST_BASE(1), QC_CE_DST_BASE(1) + 0x400, 30);
    QcRingDef(Ctx, R_CE1_STS, CE_OFF_CE1S, 101, 4, 512, QC_CE_DST_BASE(1) + 0x58, QC_CE_DST_BASE(1) + 0x408, 31);
    QcRingDef(Ctx, R_CE2_DST, CE_OFF_CE2D, 83, 2, 64,  QC_CE_DST_BASE(2), QC_CE_DST_BASE(2) + 0x400, 32);
    QcRingDef(Ctx, R_CE2_STS, CE_OFF_CE2S, 102, 4, 64, QC_CE_DST_BASE(2) + 0x58, QC_CE_DST_BASE(2) + 0x408, 33);
    QcRingDef(Ctx, R_CE3_SRC, CE_OFF_CE3S, 67, 4, 32,  QC_CE_SRC_BASE(3), QC_CE_SRC_BASE(3) + 0x400, 34);
    QcRingDef(Ctx, R_CE4_SRC, CE_OFF_CE4S, 68, 4, 2048, QC_CE_SRC_BASE(4), QC_CE_SRC_BASE(4) + 0x400, 35);

    /* ath12k_ce_init_ring() parameters per ring (interrupt thresholds as ath12k sets them) */
    QcSrngSrcHwInit(Ctx, &Ctx->Ring[R_CE0_SRC], 1 * 4, 0);
    QcSrngSrcHwInit(Ctx, &Ctx->Ring[R_CE1_DST], 1024u << 16, (512 - 3) * 2);
    QcSrngDstHwInit(Ctx, &Ctx->Ring[R_CE1_STS], ((0x1000u >> 3) << 16) | 4);
    QcSrngSrcHwInit(Ctx, &Ctx->Ring[R_CE2_DST], 1024u << 16, (64 - 3) * 2);
    QcSrngDstHwInit(Ctx, &Ctx->Ring[R_CE2_STS], ((0x1000u >> 3) << 16) | 4);
    QcSrngSrcHwInit(Ctx, &Ctx->Ring[R_CE3_SRC], 1 * 4, 0);
    QcSrngSrcHwInit(Ctx, &Ctx->Ring[R_CE4_SRC], 0, 0);
    for (i = 1; i <= 2; i++) {   /* ath12k_wifi7_hal_ce_dst_setup(): DEST_CTRL max length = src_sz_max */
        ULONG a = QC_CE_DST_BASE(i) + 0xB0, v = QcRead32(Ctx, a);
        QcWrite32(Ctx, a, (v & ~0xFFFFu) | 2048);
    }
    QcLog("CE0 src R0 readback: base 0x%08X msb 0x%08X misc 0x%08X", QcRead32(Ctx, QC_CE_SRC_BASE(0)),
          QcRead32(Ctx, QC_CE_SRC_BASE(0) + 4), QcRead32(Ctx, QC_CE_SRC_BASE(0) + 0x10));

    /* ath12k_dp_cmn_device_init() */
    if (Ctx->CmemBase == 0) { QcLog("No CMEM base from TARGET_CAP"); return; }
    if (!QcDpSetup(Ctx)) return;

    /* hif start: post rx buffers (ath12k_ce_rx_post_buf) */
    Ctx->Ring[R_CE1_DST].Sw = 0; Ctx->Ring[R_CE2_DST].Sw = 0;
    for (i = 0; i < QC_RX_POST; i++) QcCePostRx(Ctx, R_CE1_DST, i);
    for (i = 0; i < QC_RX_POST; i++) QcCePostRx(Ctx, R_CE2_DST, QC_RX_POST + i);
    KeMemoryBarrier();
    QcShadowWrite(Ctx, Ctx->Ring[R_CE1_DST].Shadow, Ctx->Ring[R_CE1_DST].Hp);
    QcShadowWrite(Ctx, Ctx->Ring[R_CE2_DST].Shadow, Ctx->Ring[R_CE2_DST].Hp);
    QcLog("Posted %u rx buffers on CE1 and CE2", QC_RX_POST);

    /* ath12k_htc_wait_target() */
    Ctx->HttEp = 0; Ctx->HttRx = 0; Ctx->RxSetupDone = FALSE; Ctx->WmiEp = 0; Ctx->WmiCredits = 0; Ctx->WmiEvents = 0; Ctx->WmiSvcReady = FALSE; Ctx->HtcOther = 0;
    Ctx->Ext2Ready = FALSE; Ctx->WmiReady = FALSE; Ctx->NumRfChains = 0; Ctx->TargetCapFlags = 0; Ctx->FwHeOk = FALSE;
    RtlZeroMemory(Ctx->SvcBm, sizeof(Ctx->SvcBm)); RtlZeroMemory(Ctx->SvcExtBm, sizeof(Ctx->SvcExtBm));
    RtlZeroMemory(Ctx->SvcExt2Bm, sizeof(Ctx->SvcExt2Bm));
    RtlZeroMemory(Ctx->HtcSeq, sizeof(Ctx->HtcSeq));
    Ctx->HtcCtlReady = FALSE;
    if (!QcWaitHtcCtl(Ctx, 5000, "HTC READY")) {
        QcLog("CE1 sts hp(rdp)=%lu CE2 sts hp(rdp)=%lu CE0 tp(rdp)=%lu", *QcRdp(Ctx, 101), *QcRdp(Ctx, 102), *QcRdp(Ctx, 64));
        return;
    }
    if (QcGet16(Ctx->HtcCtl) != 1 || Ctx->HtcCtlLen < 8) { QcLog("Unexpected first HTC message"); return; }
    Ctx->HtcCredits = QcGet16(Ctx->HtcCtl + 2);
    QcLog("HTC READY: credits %lu, credit size %u, max endpoints %u", Ctx->HtcCredits,
          QcGet16(Ctx->HtcCtl + 4), Ctx->HtcCtl[6]);

    /* ath12k_dp_htt_connect() then ath12k_wmi_connect() */
    Ctx->HttEp = QcHtcConnect(Ctx, 0x300, 0, TRUE, "HTC connect HTT");
    if (Ctx->HttEp == 0xFF) { Ctx->HttEp = 0; return; }
    Ctx->WmiEp = QcHtcConnect(Ctx, 0x100, Ctx->HtcCredits, FALSE, "HTC connect WMI_CONTROL");
    if (Ctx->WmiEp == 0xFF) { Ctx->WmiEp = 0; return; }
    Ctx->WmiCredits = Ctx->HtcCredits;

    /* ath12k_htc_start(): SETUP_COMPLETE_EX */
    {
        UCHAR m[12] = { 0 };
        m[0] = 5;
        if (!QcHtcSend(Ctx, 0, R_CE0_SRC, m, 12, FALSE)) { QcLog("SETUP_COMPLETE_EX send failed"); return; }
        QcLog("HTC SETUP_COMPLETE_EX sent");
    }

    /* ath12k_wmi_wait_for_service_ready() */
    {
        ULONG t0 = QcNowMs();
        while (QcNowMs() - t0 < 5000 && !Ctx->WmiSvcReady) {
            QcCePoll(Ctx);
            QcPollEvents(Ctx, t0);
            QcSleepMs(5);
        }
    }
    QcLog("SERVICE_READY %s, WMI credits %lu", Ctx->WmiSvcReady ? "received" : "NOT received", Ctx->WmiCredits);
    if (Ctx->WmiSvcReady) QcWmiInit(Ctx);
}

static VOID QcQrtrBringup(_In_ PDEVICE_CONTEXT Ctx)
{
    PMHI_CTXT chan = (PMHI_CTXT)(Ctx->CtrlVa + CB_CHAN_CTXT);
    PULONG pkt;
    ULONG i, t0;
    NTSTATUS st;

    QcLog("--- Phase 2d: IPCR channels 20/21 + QRTR HELLO ---");
    if (Ctx->RxBuffer == NULL) {
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, QC_RX_BUFS * QC_RX_BUF_LEN, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->RxBuffer);
        if (!NT_SUCCESS(st)) { QcLog("RX buffer alloc failed 0x%08X", st); return; }
    }
    if (Ctx->TxBuffer == NULL) {
        st = WdfCommonBufferCreate(Ctx->DmaEnabler, TXB_SIZE, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->TxBuffer);
        if (!NT_SUCCESS(st)) { Ctx->TxBuffer = NULL; QcLog("TX buffer alloc failed 0x%08X", st); return; }
    }
    Ctx->TxVa = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->TxBuffer);
    Ctx->TxLa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->TxBuffer).QuadPart;
    RtlZeroMemory(Ctx->TxVa, TXB_SIZE);
    Ctx->Ch20Queued = 0; Ctx->Ch20Done = 0; Ctx->CtrlSlot = 0;
    Ctx->WlfwFound = FALSE; Ctx->QmiRespReady = FALSE; Ctx->IndFlags = 0;
    Ctx->RxVa = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->RxBuffer);
    Ctx->RxLa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->RxBuffer).QuadPart;
    RtlZeroMemory(Ctx->RxVa, QC_RX_BUFS * QC_RX_BUF_LEN);

    /* mhi_init_chan_ctxt(): ring base/len/rp/wp, chstate = ENABLED(1) */
    for (i = 20; i <= 21; i++) {
        ULONG off = (i == 20) ? CB_CH20_RING : CB_CH21_RING;
        RtlZeroMemory(Ctx->CtrlVa + off, QC_CH_ELEMENTS * QC_EL_SIZE);
        chan[i].Dw0 = (chan[i].Dw0 & ~0xFF) | 1;
        chan[i].RBase = Ctx->CtrlLa + off;
        chan[i].RLen = (ULONG64)QC_CH_ELEMENTS * QC_EL_SIZE;
        chan[i].Rp = chan[i].RBase;
        chan[i].Wp = chan[i].RBase;
    }
    Ctx->Ch20Wp = 0;
    Ctx->Ch21Wp = 0;
    KeMemoryBarrier();

    /* MHI_CMD_START_CHAN (18) for each channel: dw1 = chid<<24 | 18<<16 */
    if (!QcSendCmd(Ctx, (20u << 24) | (18u << 16), "START_CHAN 20")) return;
    if (!QcSendCmd(Ctx, (21u << 24) | (18u << 16), "START_CHAN 21")) return;

    /* Pre-post downlink buffers (qrtr-mhi uses auto-queued DL buffers) */
    for (i = 0; i < QC_RX_BUFS; i++) QcQueueRx(Ctx);
    QcRingChDb(Ctx, 21, Ctx->Ch21Wp, CB_CH21_RING);
    QcLog("Queued %u downlink buffers of %u bytes on ch21", QC_RX_BUFS, QC_RX_BUF_LEN);

    /* QRTR HELLO from (node 1, CTRL) to (node -1, CTRL), as qrtr_hello_work() sends it */
    pkt = (PULONG)(Ctx->TxVa + TXB_CTRL + 256 * (Ctx->CtrlSlot++ & 3));
    RtlZeroMemory(pkt, 64);
    QcQrtrHeader(pkt, 2, QRTR_PORT_CTRL, 0xFFFFFFFF, QRTR_PORT_CTRL, 20);
    pkt[8] = 2;                 /* ctrl cmd = HELLO */
    QcCh20Queue(Ctx, (ULONG)((PUCHAR)pkt - Ctx->TxVa), 52);
    QcLog("Sent QRTR HELLO (52 bytes) on ch20");

    t0 = QcNowMs();
    while (QcNowMs() - t0 < 5000 && !Ctx->WlfwFound) {
        QcPollEvents(Ctx, t0);
        QcSleepMs(5);
    }
    QcLog("Phase 2d complete: %lu QRTR packets received, WLFW %s", Ctx->RxPackets, Ctx->WlfwFound ? "found" : "NOT found");
    if (Ctx->WlfwFound) QcQmiBringup(Ctx);
}

/* mhi_alloc_bhie_table() + mhi_firmware_copy_bhie() + mhi_fw_load_bhie() for the whole amss.bin */
static VOID QcBhieLoadAmss(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG bhieOff = QcRead32(Ctx, MHI_BHIEOFF);
    ULONG bhiOff = QcRead32(Ctx, MHI_BHIOFF);
    UNICODE_STRING name;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    FILE_STANDARD_INFORMATION fsi;
    HANDLE h;
    NTSTATUS status;
    ULONGLONG fileSize, left;
    ULONG nseg, i, seq, st, t0, v;
    PUCHAR vec;
    ULONG64 vecLa;
    ULONG lastEe = 0xFFFFFFFF, lastSt = 0xFFFFFFFF;

    QcLog("--- Phase 2c: BHIe AMSS download ---");
    RtlInitUnicodeString(&name, L"\\??\\C:\\QcProbe\\fw\\amss.bin");
    InitializeObjectAttributes(&oa, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    status = ZwCreateFile(&h, GENERIC_READ | SYNCHRONIZE, &oa, &iosb, NULL, FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ,
                          FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(status)) { QcLog("amss.bin open failed 0x%08X", status); return; }
    status = ZwQueryInformationFile(h, &iosb, &fsi, sizeof(fsi), FileStandardInformation);
    fileSize = NT_SUCCESS(status) ? (ULONGLONG)fsi.EndOfFile.QuadPart : 0;
    nseg = (ULONG)((fileSize + QC_SEG_LEN - 1) / QC_SEG_LEN);
    if (fileSize == 0 || nseg > QC_MAX_SEGS || Ctx->DmaEnabler == NULL) {
        QcLog("Bad size %llu / %lu segments - aborting", fileSize, nseg);
        ZwClose(h);
        return;
    }

    /* Vector table: one {dma_addr, size} pair per segment */
    status = WdfCommonBufferCreate(Ctx->DmaEnabler, PAGE_SIZE, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->VecTable);
    if (!NT_SUCCESS(status)) { QcLog("Vector table alloc failed 0x%08X", status); ZwClose(h); return; }
    vec = (PUCHAR)WdfCommonBufferGetAlignedVirtualAddress(Ctx->VecTable);
    vecLa = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->VecTable).QuadPart;
    RtlZeroMemory(vec, PAGE_SIZE);

    left = fileSize;
    for (i = 0; i < nseg; i++) {
        ULONG chunk = (left > QC_SEG_LEN) ? QC_SEG_LEN : (ULONG)left;
        PVOID va;
        status = WdfCommonBufferCreate(Ctx->DmaEnabler, QC_SEG_LEN, WDF_NO_OBJECT_ATTRIBUTES, &Ctx->Seg[i]);
        if (!NT_SUCCESS(status)) { QcLog("Segment %lu alloc failed 0x%08X", i, status); ZwClose(h); return; }
        va = WdfCommonBufferGetAlignedVirtualAddress(Ctx->Seg[i]);
        status = ZwReadFile(h, NULL, NULL, NULL, &iosb, va, chunk, NULL, NULL);
        if (!NT_SUCCESS(status) || iosb.Information != chunk) {
            QcLog("Segment %lu read failed 0x%08X", i, status); ZwClose(h); return;
        }
        ((PULONG64)vec)[i * 2] = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->Seg[i]).QuadPart;
        ((PULONG64)vec)[i * 2 + 1] = chunk;
        left -= chunk;
    }
    ZwClose(h);
    KeMemoryBarrier();
    QcLog("amss.bin %llu bytes in %lu segments; vector table at 0x%llX (%lu bytes)", fileSize, nseg, vecLa, nseg * 16);

    seq = ((ULONG)KeQueryPerformanceCounter(NULL).LowPart & 0x3FFFFFFF) | 1;
    QcWrite32(Ctx, bhieOff + BHIE_TXVECADDR_HIGH, (ULONG)(vecLa >> 32));
    QcWrite32(Ctx, bhieOff + BHIE_TXVECADDR_LOW, (ULONG)vecLa);
    QcWrite32(Ctx, bhieOff + BHIE_TXVECSIZE, nseg * 16);
    v = QcRead32(Ctx, bhieOff + BHIE_TXVECDB);
    QcWrite32(Ctx, bhieOff + BHIE_TXVECDB, (v & ~0x3FFFFFFF) | seq);
    QcLog("BHIe doorbell rung, sequence 0x%08X", seq);

    t0 = QcNowMs();
    st = 0;
    while (QcNowMs() - t0 < 10000) {
        QcPollEvents(Ctx, t0);
        st = (QcRead32(Ctx, bhieOff + BHIE_TXVECSTATUS) >> 30) & 3;
        if (st) break;
        QcSleepMs(10);
    }
    QcLog("BHIe status after %lu ms: %lu (%s) TXVECSTATUS=0x%08X", QcNowMs() - t0, st,
          st == 2 ? "XFER_COMPL" : st == 3 ? "ERROR" : "TIMEOUT", QcRead32(Ctx, bhieOff + BHIE_TXVECSTATUS));

    /* Watch for mission mode (EE WFW/AMSS) for up to 12 s */
    t0 = QcNowMs();
    while (QcNowMs() - t0 < 12000) {
        if (lastEe == 2 || lastEe == 4) {
            QcSleepMs(300);
            QcPollEvents(Ctx, t0);
            break;
        }
        ULONG ee = QcRead32(Ctx, bhiOff + BHI_EXECENV);
        ULONG ms = QcRead32(Ctx, MHI_MHISTATUS);
        QcPollEvents(Ctx, t0);
        if (ee != lastEe || ms != lastSt) {
            QcLog("t+%5lu ms: EE=%s  MHISTATUS=0x%08X state=%s syserr=%lu", QcNowMs() - t0, QcEeStr(ee), ms,
                  QcMhiStateStr((ms >> 8) & 0xFF), (ms >> 2) & 1);
            lastEe = ee;
            lastSt = ms;
        }
        QcSleepMs(20);
    }
    {
        PMHI_CTXT er = (PMHI_CTXT)(Ctx->CtrlVa + CB_ER_CTXT);
        PMHI_EL ev = (PMHI_EL)(Ctx->CtrlVa + CB_EV0_RING);
        ULONG k;
        QcLog("Watch end t+%lu ms: EE=%s MHISTATUS=0x%08X BHI_STATUS=0x%08X ERRCODE=0x%08X TXVECSTATUS=0x%08X",
              QcNowMs() - t0, QcEeStr(QcRead32(Ctx, bhiOff + BHI_EXECENV)), QcRead32(Ctx, MHI_MHISTATUS),
              QcRead32(Ctx, bhiOff + BHI_STATUS), QcRead32(Ctx, bhiOff + BHI_ERRCODE),
              QcRead32(Ctx, bhieOff + BHIE_TXVECSTATUS));
        QcLog("ER0 ctxt rp=0x%llX wp=0x%llX host localRp=%lu", er[0].Rp, er[0].Wp, Ctx->EvLocalRp[0]);
        for (k = 0; k < 6; k++) {
            QcLog("ev0[%lu] raw: ptr=0x%llX dw0=0x%08X dw1=0x%08X", k, ev[k].Ptr, ev[k].Dw0, ev[k].Dw1);
        }
    }
    QcLog("Phase 2c watch complete");
    if (lastEe == 2 || lastEe == 4) {
        QcQrtrBringup(Ctx);
    }
}

/* ---------- Phase 5: connection manager (EAPOL state machine, join/leave) ---------- */

static BOOLEAN QcWaitEvt(_In_ PDEVICE_CONTEXT Ctx, volatile BOOLEAN *flag, ULONG ms)
{
    ULONG t0 = QcNowMs();
    while (!*flag && QcNowMs() - t0 < ms) { QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcDpRxService(Ctx); QcSleepMs(2); }
    return *flag;
}

static VOID QcNdisLinkState(_In_ PDEVICE_CONTEXT Ctx, BOOLEAN up);

/* ath12k_bss_disassoc() + peer delete + vdev stop, so the next join starts clean */
static VOID QcLeave(_In_ PDEVICE_CONTEXT Ctx, PCSTR why)
{
    UCHAR b[24];
    PUCHAR p;
    ULONG i;
    QcLog("--- leaving %02X:%02X:%02X:%02X:%02X:%02X: %s ---", Ctx->TgtBssid[0], Ctx->TgtBssid[1], Ctx->TgtBssid[2],
          Ctx->TgtBssid[3], Ctx->TgtBssid[4], Ctx->TgtBssid[5], why);
    if (Ctx->LinkUp && !Ctx->WdiMode) QcNdisLinkState(Ctx, FALSE);
    Ctx->AddbaReqN = 0; Ctx->BaSessions = 0; Ctx->BaTidMask = 0; Ctx->DelbaN = 0;
    p = b; QcPut32(&p, (0x5Eu << 16) | 4); QcPut32(&p, 0);
    QcWmiSend(Ctx, 0x5007, b, 8, "VDEV_DOWN");
    if (Ctx->PeerMapped) {
        p = b; QcPut32(&p, (0x62u << 16) | 12); QcPut32(&p, 0);
        for (i = 0; i < 6; i++) QcPut8(&p, Ctx->TgtBssid[i]);
        QcPut16(&p, 0);
        Ctx->PeerDeleted = FALSE;
        if (QcWmiSend(Ctx, 0x6002, b, 16, "PEER_DELETE")) QcWaitEvt(Ctx, &Ctx->PeerDeleted, 2000);
    }
    p = b; QcPut32(&p, (0x5Du << 16) | 4); QcPut32(&p, 0);
    Ctx->VdevStopped = FALSE;
    if (QcWmiSend(Ctx, 0x5006, b, 8, "VDEV_STOP")) QcWaitEvt(Ctx, &Ctx->VdevStopped, 2000);
    Ctx->Joined = FALSE; Ctx->KeysInstalled = FALSE; Ctx->HaveM1 = FALSE; Ctx->SnonceValid = FALSE;
    Ctx->PeerMapped = FALSE; Ctx->Deauth = FALSE; Ctx->EapolQn = 0;
}

static VOID QcNewSnonce(_In_ PDEVICE_CONTEXT Ctx)
{
    QC_SHA1 c;
    unsigned char h[20];
    ULONG seed = (ULONG)KeQueryPerformanceCounter(NULL).QuadPart, r, k;
    LARGE_INTEGER pc;
    for (k = 0; k < 2; k++) {
        QcSha1Init(&c);
        pc = KeQueryPerformanceCounter(NULL); QcSha1Update(&c, (unsigned char *)&pc, sizeof(pc));
        pc.QuadPart = (LONGLONG)KeQueryInterruptTime(); QcSha1Update(&c, (unsigned char *)&pc, sizeof(pc));
        for (r = 0; r < 8; r++) { ULONG x = RtlRandomEx(&seed); QcSha1Update(&c, (unsigned char *)&x, 4); }
        QcSha1Update(&c, Ctx->MacAddr, 6); QcSha1Update(&c, (unsigned char *)&k, 4);
        QcSha1Update(&c, Ctx->Snonce, 32);
        QcSha1Final(&c, h);
        RtlCopyMemory(Ctx->Snonce + 16 * k, h, 16);
    }
    Ctx->SnonceValid = TRUE;
}

static VOID QcEapolProcess(_In_ PDEVICE_CONTEXT Ctx, PUCHAR ev, ULONG len)
{
    UCHAR out[200], gtk[32];
    ULONG ki, l, gtkLen = 0, gtkIdx = 0;
    int why;
    if (len < 99 || ev[1] != 3 || ev[4] != 2) return;
    ki = (ev[5] << 8) | ev[6];
    if ((ki & 0x0088) == 0x0088 && !(ki & 0x0100)) {                         /* pairwise M1 */
        if (!Ctx->SnonceValid) QcNewSnonce(Ctx);
        RtlCopyMemory(Ctx->Anonce, ev + 17, 32);
        l = QcWpaBuildM2(ev, len, Ctx->Pmk, Ctx->TgtBssid, Ctx->MacAddr, Ctx->Snonce, Ctx->OurRsn, Ctx->OurRsnLen, Ctx->PtkNew, out);
        if (!l) { QcLog("EAPOL: building M2 failed"); return; }
        Ctx->HaveM1 = TRUE;
        QcSendEapol(Ctx, out, l, "TX EAPOL M2");
    } else if ((ki & 0x13C8) == 0x13C8 && Ctx->HaveM1) {                     /* pairwise M3 */
        if (!QcWpaProcessM3(ev, len, Ctx->PtkNew, Ctx->Anonce, gtk, &gtkLen, &gtkIdx, &why)) {
            QcLog("EAPOL: M3 rejected (reason %d) - wrong passphrase if this repeats", why);
            return;
        }
        l = QcWpaBuildM4(ev, Ctx->PtkNew, out);
        QcSendEapol(Ctx, out, l, "TX EAPOL M4");
        QcTxDrain(Ctx, 200);
        if (!QcInstallKey(Ctx, 0, 0, Ctx->PtkNew + 32, 16, "VDEV_INSTALL_KEY(PTK)")) { QcLog("EAPOL: PTK install failed"); return; }
        if (!QcInstallKey(Ctx, gtkIdx, 1, gtk, gtkLen, "VDEV_INSTALL_KEY(GTK)")) { QcLog("EAPOL: GTK install failed"); return; }
        QcPeerSetParam(Ctx, Ctx->TgtBssid, 3 /* WMI_PEER_AUTHORIZE */, 1, "PEER_SET_PARAM(authorize)");
        RtlCopyMemory(Ctx->Ptk, Ctx->PtkNew, 48);
        Ctx->HaveM1 = FALSE; Ctx->SnonceValid = FALSE;
        if (!Ctx->KeysInstalled) QcLog("RESULT: 4-way handshake complete %lu ms after association - port authorized", QcNowMs() - Ctx->JoinT0);
        else QcLog("EAPOL: pairwise rekey complete");
        Ctx->KeysInstalled = TRUE;
        if (!Ctx->LinkUp) QcNdisLinkState(Ctx, TRUE);
    } else if ((ki & 0x1388) == 0x1380 && Ctx->KeysInstalled) {              /* group key handshake M1 */
        if (!QcWpaProcessGroupM1(ev, len, Ctx->Ptk, gtk, &gtkLen, &gtkIdx, &why)) { QcLog("EAPOL: group M1 rejected (reason %d)", why); return; }
        QcInstallKey(Ctx, gtkIdx, 1, gtk, gtkLen, "VDEV_INSTALL_KEY(GTK rekey)");
        l = QcWpaBuildGroupM2(ev, Ctx->Ptk, out);
        QcSendEapol(Ctx, out, l, "TX EAPOL group M2");
    } else {
        QcLog("EAPOL: ignored key_info 0x%04X", ki);
    }
    RtlSecureZeroMemory(gtk, sizeof(gtk));
}

/* ---------- Phase 5: NDIS 6.20 miniport (NDIS-WDM mode with KMDF objects) ---------- */

static NDIS_HANDLE g_QcNdisDriver;
static WDFDRIVER g_QcWdfDriver;

#define QC_LINK_SPEED   866700000ULL        /* max: VHT80 2x2 MCS9 short GI */
/* PHY rate of the negotiated mode at its top MCS, 2 streams, short GI (legacy: 54) */
static ULONG64 QcLinkSpeed(_In_ PDEVICE_CONTEXT Ctx)
{
    if (!Ctx->HtOn) return 54000000ULL;
    if (Ctx->HeOn) return Ctx->ChanBw == 80 ? 1201000000ULL : Ctx->ChanBw == 40 ? 573500000ULL : 286800000ULL;   /* 2 SS, HE-MCS 11, 0.8 us GI */
    if (Ctx->ChanBw == 80) return 866700000ULL;
    if (Ctx->ChanBw == 40) return Ctx->VhtOn ? 400000000ULL : 300000000ULL;
    return Ctx->VhtOn ? 173300000ULL : 144400000ULL;
}
#define QC_MAX_MCAST    32

static NDIS_OID g_QcOids[] = {
    OID_GEN_SUPPORTED_LIST, OID_GEN_HARDWARE_STATUS, OID_GEN_MEDIA_SUPPORTED, OID_GEN_MEDIA_IN_USE,
    OID_GEN_MAXIMUM_FRAME_SIZE, OID_GEN_MAXIMUM_TOTAL_SIZE, OID_GEN_TRANSMIT_BLOCK_SIZE, OID_GEN_RECEIVE_BLOCK_SIZE,
    OID_GEN_TRANSMIT_BUFFER_SPACE, OID_GEN_RECEIVE_BUFFER_SPACE, OID_GEN_VENDOR_ID, OID_GEN_VENDOR_DESCRIPTION,
    OID_GEN_VENDOR_DRIVER_VERSION, OID_GEN_DRIVER_VERSION, OID_GEN_CURRENT_PACKET_FILTER, OID_GEN_CURRENT_LOOKAHEAD,
    OID_GEN_MAXIMUM_LOOKAHEAD, OID_GEN_MAC_OPTIONS, OID_GEN_MEDIA_CONNECT_STATUS, OID_GEN_LINK_SPEED,
    OID_GEN_XMIT_OK, OID_GEN_RCV_OK, OID_GEN_XMIT_ERROR, OID_GEN_RCV_ERROR, OID_GEN_RCV_NO_BUFFER, OID_GEN_STATISTICS,
    OID_GEN_INTERRUPT_MODERATION, OID_802_3_PERMANENT_ADDRESS, OID_802_3_CURRENT_ADDRESS, OID_802_3_MULTICAST_LIST,
    OID_802_3_MAXIMUM_LIST_SIZE, OID_802_3_RCV_ERROR_ALIGNMENT, OID_802_3_XMIT_ONE_COLLISION, OID_802_3_XMIT_MORE_COLLISIONS
};

MINIPORT_INITIALIZE QcMpInitialize;
MINIPORT_HALT QcMpHalt;
DRIVER_UNLOAD QcMpUnload;
MINIPORT_PAUSE QcMpPause;
MINIPORT_RESTART QcMpRestart;
MINIPORT_OID_REQUEST QcMpOidRequest;
MINIPORT_SEND_NET_BUFFER_LISTS QcMpSend;
MINIPORT_RETURN_NET_BUFFER_LISTS QcMpReturn;
MINIPORT_CANCEL_SEND QcMpCancelSend;
MINIPORT_DEVICE_PNP_EVENT_NOTIFY QcMpPnp;
MINIPORT_SHUTDOWN QcMpShutdown;
MINIPORT_CANCEL_OID_REQUEST QcMpCancelOid;

static VOID QcNdisLinkState(_In_ PDEVICE_CONTEXT Ctx, BOOLEAN up)
{
    NDIS_LINK_STATE ls;
    NDIS_STATUS_INDICATION si;
    NdisZeroMemory(&ls, sizeof(ls));
    ls.Header.Type = NDIS_OBJECT_TYPE_DEFAULT;
    ls.Header.Revision = NDIS_LINK_STATE_REVISION_1;
    ls.Header.Size = NDIS_SIZEOF_LINK_STATE_REVISION_1;
    ls.MediaConnectState = up ? MediaConnectStateConnected : MediaConnectStateDisconnected;
    ls.MediaDuplexState = up ? MediaDuplexStateHalf : MediaDuplexStateUnknown;
    ls.XmitLinkSpeed = up ? QcLinkSpeed(Ctx) : NDIS_LINK_SPEED_UNKNOWN;
    ls.RcvLinkSpeed = up ? QcLinkSpeed(Ctx) : NDIS_LINK_SPEED_UNKNOWN;
    ls.PauseFunctions = NdisPauseFunctionsUnsupported;
    NdisZeroMemory(&si, sizeof(si));
    si.Header.Type = NDIS_OBJECT_TYPE_STATUS_INDICATION;
    si.Header.Revision = NDIS_STATUS_INDICATION_REVISION_1;
    si.Header.Size = NDIS_SIZEOF_STATUS_INDICATION_REVISION_1;
    si.SourceHandle = Ctx->NdisHandle;
    si.StatusCode = NDIS_STATUS_LINK_STATE;
    si.StatusBuffer = &ls;
    si.StatusBufferSize = sizeof(ls);
    Ctx->LinkUp = up;
    NdisMIndicateStatusEx(Ctx->NdisHandle, &si);
    QcLog("NDIS link %s, %llu Mbps", up ? "UP" : "DOWN", up ? QcLinkSpeed(Ctx) / 1000000ULL : 0ULL);
}

static VOID QcNdisIndicateRx(_In_ PDEVICE_CONTEXT Ctx, PUCHAR frame, ULONG len)
{
    PNET_BUFFER nb;
    if (Ctx->RxNbl == NULL || !Ctx->NdisRunning || Ctx->Paused || Ctx->PacketFilter == 0 || len > 2048) { Ctx->RxDropped++; Ctx->DropNdis++; return; }
    if (!(frame[0] & 1) && RtlCompareMemory(frame, Ctx->MacAddr, 6) != 6 && !(Ctx->PacketFilter & NDIS_PACKET_TYPE_PROMISCUOUS)) { Ctx->RxDropped++; Ctx->DropFilt++; return; }
    RtlCopyMemory(Ctx->RxNdisBuf, frame, len);
    nb = NET_BUFFER_LIST_FIRST_NB(Ctx->RxNbl);
    NET_BUFFER_DATA_LENGTH(nb) = len;
    NET_BUFFER_DATA_OFFSET(nb) = 0;
    NET_BUFFER_CURRENT_MDL(nb) = Ctx->RxMdl;
    NET_BUFFER_CURRENT_MDL_OFFSET(nb) = 0;
    NET_BUFFER_LIST_NEXT_NBL(Ctx->RxNbl) = NULL;
    NET_BUFFER_LIST_STATUS(Ctx->RxNbl) = NDIS_STATUS_SUCCESS;
    Ctx->RxNbl->SourceHandle = Ctx->NdisHandle;
    NdisMIndicateReceiveNetBufferLists(Ctx->NdisHandle, Ctx->RxNbl, NDIS_DEFAULT_PORT_NUMBER, 1, NDIS_RECEIVE_FLAGS_RESOURCES);
    Ctx->RcvOk++;
    Ctx->RcvBytes += len;
    if (frame[0] & 1) Ctx->RcvMcast++; else Ctx->RcvUcast++;
}

/* Windows asks DHCP servers for broadcast replies; on this AP those never arrive, unicast replies do (v0.18.5) */
static VOID QcDhcpShim(_In_ PDEVICE_CONTEXT Ctx, PUCHAR f, ULONG len)
{
    ULONG ihl, u;
    if (len < 14 + 20 + 8 + 12 || f[12] != 0x08 || f[13] != 0x00 || f[23] != 17) return;
    ihl = (f[14] & 0xF) * 4;
    u = 14 + ihl;
    if (ihl < 20 || len < u + 8 + 12) return;
    if (f[u] != 0 || f[u + 1] != 68 || f[u + 2] != 0 || f[u + 3] != 67) return;
    if (f[u + 8 + 10] & 0x80) {
        f[u + 8 + 10] &= 0x7F;
        f[u + 6] = 0; f[u + 7] = 0;                                /* UDP checksum optional for IPv4 */
        if (Ctx->DhcpShimCount++ < 3) QcLog("DHCP: cleared broadcast flag on an outgoing DHCP request");
    }
}

static VOID QcCompleteNbls(_In_ PDEVICE_CONTEXT Ctx, PNET_BUFFER_LIST chain, NDIS_STATUS st, BOOLEAN atDispatch)
{
    PNET_BUFFER_LIST n;
    if (chain == NULL) return;
    for (n = chain; n; n = NET_BUFFER_LIST_NEXT_NBL(n)) NET_BUFFER_LIST_STATUS(n) = st;
    NdisMSendNetBufferListsComplete(Ctx->NdisHandle, chain, atDispatch ? NDIS_SEND_COMPLETE_FLAGS_DISPATCH_LEVEL : 0);
}

static VOID QcProcessTxQueue(_In_ PDEVICE_CONTEXT Ctx)
{
    PNET_BUFFER_LIST chain, nbl;
    KIRQL irql;
    KeAcquireSpinLock(&Ctx->TxQLock, &irql);
    chain = Ctx->TxQHead; Ctx->TxQHead = Ctx->TxQTail = NULL;
    KeReleaseSpinLock(&Ctx->TxQLock, irql);
    if (chain == NULL) return;
    for (nbl = chain; nbl; nbl = NET_BUFFER_LIST_NEXT_NBL(nbl)) {
        PNET_BUFFER nb;
        NDIS_STATUS st = NDIS_STATUS_SUCCESS;
        for (nb = NET_BUFFER_LIST_FIRST_NB(nbl); nb; nb = NET_BUFFER_NEXT_NB(nb)) {
            ULONG len = NET_BUFFER_DATA_LENGTH(nb);
            PUCHAR data;
            if (len < 14 || len > 2048) { st = NDIS_STATUS_INVALID_LENGTH; Ctx->XmitErr++; continue; }
            if (!Ctx->KeysInstalled) { st = NDIS_STATUS_MEDIA_DISCONNECTED; Ctx->XmitErr++; continue; }
            data = (PUCHAR)NdisGetDataBuffer(nb, len, Ctx->TxScratch, 1, 0);
            if (data == NULL) { st = NDIS_STATUS_RESOURCES; Ctx->XmitErr++; continue; }
            if (data != Ctx->TxScratch) RtlCopyMemory(Ctx->TxScratch, data, len);
            QcDhcpShim(Ctx, Ctx->TxScratch, len);
            if (QcDataTx(Ctx, Ctx->TxScratch, len, 0, NULL)) {
                Ctx->XmitOk++; Ctx->XmitBytes += len;
                if (Ctx->TxScratch[0] & 1) Ctx->XmitMcast++; else Ctx->XmitUcast++;
            } else { st = NDIS_STATUS_RESOURCES; Ctx->XmitErr++; }
        }
        NET_BUFFER_LIST_STATUS(nbl) = st;
    }
    NdisMSendNetBufferListsComplete(Ctx->NdisHandle, chain, 0);
}


/* ath12k_wifi7_hal_reo_cmd_update_rx_queue() on the REO command ring (ring 20, TLV64 header, command number pre-set) */
static BOOLEAN QcReoUpdateWindow(_In_ PDEVICE_CONTEXT Ctx, ULONG64 qla, ULONG win, ULONG ssn, BOOLEAN setSsn)
{
    PQC_SRNG r = QcDpFind(Ctx, 20);
    ULONG size, next, tp;
    PULONG e;
    if (r == NULL) return FALSE;
    size = r->EntryDw * r->Nent;
    next = (r->Hp + r->EntryDw) % size;
    tp = *QcRdp(Ctx, r->RingId) % size;
    if (next == tp) { QcLog("REO_CMD ring full"); return FALSE; }
    e = (PULONG)r->Va + r->Hp;
    if (win < 1) win = 1;
    if (win == 1) win = 2;
    e[0] = (0x153u << 1) | (36u << 10);                   /* HAL_REO_UPDATE_RX_REO_QUEUE, len 36 */
    e[1] = 0;
    e[2] = (e[2] & 0xFFFF) | (1u << 16);                  /* keep command number, STATUS_REQUIRED */
    e[3] = (ULONG)qla;
    e[4] = (ULONG)((qla >> 32) & 0xFF) | (1u << 18) | (setSsn ? (1u << 26) : 0);   /* UPD_BA_WINDOW_SIZE | UPD_SSN */
    e[5] = 0;
    e[6] = ((win - 1) & 0x3FF) | (setSsn ? ((ssn & 0xFFF) << 13) : 0);
    e[7] = e[8] = e[9] = e[10] = e[11] = 0;
    KeMemoryBarrier();
    r->Hp = next;
    QcShadowWrite(Ctx, r->Shadow, r->Hp);
    Ctx->ReoCmds++;
    return TRUE;
}

static VOID QcReoStatusDrain(_In_ PDEVICE_CONTEXT Ctx)
{
    PQC_SRNG s = QcDpFind(Ctx, 21);
    ULONG size, hp;
    if (s == NULL) return;
    size = s->EntryDw * s->Nent;
    KeMemoryBarrier();
    hp = *QcRdp(Ctx, s->RingId) % size;
    if (hp == s->Tp) return;
    while (s->Tp != hp) {
        PULONG d = (PULONG)s->Va + s->Tp;
        Ctx->ReoStatus++;
        if (Ctx->ReoStatus <= 20) QcLog("  REO status: tlv 0x%08X hdr 0x%08X (cmd %lu exec status %lu) %08X %08X", d[0], d[2], d[2] & 0xFFFF, (d[2] >> 16) & 3, d[3], d[4]);
        s->Tp = (s->Tp + s->EntryDw) % size;
    }
    KeMemoryBarrier();
    QcShadowWrite(Ctx, s->Shadow, s->Tp);
}

/* mac80211 ieee80211_process_addba_request() -> ath12k_dp_rx_ampdu_start() -> ath12k_dp_rx_peer_tid_setup() (active tid):
   REO UPDATE_RX_QUEUE(window, ssn) on the existing queue + WMI PEER_REORDER_QUEUE_SETUP(same address, window), then the response. */
#ifndef QC_ACCEPT_BA
#define QC_ACCEPT_BA 1       /* v0.23.0: on again - the 4096-buffer pool fixed the RX stall (9 min, 168k frames, no BA) */
#endif
static VOID QcAddbaService(_In_ PDEVICE_CONTEXT Ctx)
{
    QcReoStatusDrain(Ctx);
    while (Ctx->AddbaReqN) {
        UCHAR r[8], fr[64], b[48];
        PUCHAR p;
        ULONG k, tid, win, ssn, params, status = 0, i;
        ULONG64 qla = 0;
        RtlCopyMemory(r, Ctx->AddbaReq[0], 8);
        for (k = 1; k < Ctx->AddbaReqN; k++) RtlCopyMemory(Ctx->AddbaReq[k - 1], Ctx->AddbaReq[k], 8);
        Ctx->AddbaReqN--;
        params = r[1] | (r[2] << 8);
        tid = (params >> 2) & 0xF;
        win = (params >> 6) & 0x3FF;
        ssn = (r[5] | (r[6] << 8)) >> 4;
        if (win == 0 || win > 64) win = 64;
        if (!Ctx->HtOn || tid > 7 || !(params & 2) || Ctx->QDescBuf == NULL) status = 37;   /* WLAN_STATUS_REQUEST_DECLINED */
#if !QC_ACCEPT_BA
        status = 37;                                                /* v0.22.5 test: no RX block-ack sessions */
#endif
        if (status == 0) {
            qla = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->QDescBuf).QuadPart + tid * 2048ull;
            if (!QcReoUpdateWindow(Ctx, qla, win, ssn, TRUE)) status = 37;
        }
        if (status == 0) {
            p = b;
            QcPut32(&p, (0x225u << 16) | 36);
            QcPut32(&p, 0);
            for (i = 0; i < 6; i++) QcPut8(&p, Ctx->TgtBssid[i]);
            QcPut16(&p, 0);
            QcPut32(&p, tid);
            QcPut32(&p, (ULONG)qla);
            QcPut32(&p, (ULONG)(qla >> 32));
            QcPut32(&p, tid);
            QcPut32(&p, 1);
            QcPut32(&p, win);
            if (!QcWmiSend(Ctx, 0x6013, b, (ULONG)(p - b), "PEER_REORDER_QUEUE_SETUP(BA)")) status = 37;
        }
        /* ADDBA response */
        p = QcHdr80211(fr, 0xD0, Ctx->TgtBssid, Ctx->MacAddr, Ctx->TgtBssid, (USHORT)Ctx->TxSeq++);
        *p++ = 3; *p++ = 1; *p++ = r[0];
        *p++ = (UCHAR)status; *p++ = (UCHAR)(status >> 8);
        params = (params & 0x2) | (tid << 2) | (win << 6);          /* immediate policy, no A-MSDU in A-MPDU */
        *p++ = (UCHAR)params; *p++ = (UCHAR)(params >> 8);
        *p++ = r[3]; *p++ = r[4];                                   /* timeout as requested */
        QcMgmtTx(Ctx, fr, (ULONG)(p - fr), "TX ADDBA RESP");
        if (status == 0 && !(Ctx->BaTidMask & (1u << tid))) { Ctx->BaTidMask |= 1u << tid; Ctx->BaSessions++; }
        QcLog("ADDBA: tid %lu window %lu ssn %lu token %u -> %s", tid, win, ssn, r[0], status ? "declined" : "accepted");
    }
    while (Ctx->DelbaN) {                                           /* ath12k_dp_rx_ampdu_stop(): window back to 1 */
        ULONG tid = Ctx->DelbaTid[--Ctx->DelbaN];
        if (Ctx->QDescBuf && tid < 8) {
            ULONG64 qla = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress(Ctx->QDescBuf).QuadPart + tid * 2048ull;
            QcReoUpdateWindow(Ctx, qla, 1, 0, FALSE);
            if (Ctx->BaTidMask & (1u << tid)) { Ctx->BaTidMask &= ~(1u << tid); Ctx->BaSessions--; }
        }
    }
}

static VOID QcWorkerIdle(_In_ PDEVICE_CONTEXT Ctx, ULONG ms)
{
    LARGE_INTEGER to;
    to.QuadPart = -10000LL * ms;
    KeWaitForSingleObject(&Ctx->WorkEvent, Executive, KernelMode, FALSE, &to);
}

static VOID QcWorkerPauseCheck(_In_ PDEVICE_CONTEXT Ctx)
{
    if (Ctx->Paused && !Ctx->PauseAcked) {
        PNET_BUFFER_LIST chain;
        KIRQL irql;
        KeAcquireSpinLock(&Ctx->TxQLock, &irql);
        chain = Ctx->TxQHead; Ctx->TxQHead = Ctx->TxQTail = NULL;
        KeReleaseSpinLock(&Ctx->TxQLock, irql);
        QcCompleteNbls(Ctx, chain, NDIS_STATUS_PAUSED, FALSE);
        Ctx->PauseAcked = TRUE;
        KeSetEvent(&Ctx->PauseEvent, 0, FALSE);
    }
}


/* ---------- WDI connection manager (runs on the worker thread) ---------- */

static VOID QcWdiDoConnect(_In_ PDEVICE_CONTEXT Ctx)
{
    QC_ASSOC_INFO ai;
    PQC_CONNECT_REQ r = &Ctx->ConnReq;
    BOOLEAN ok = FALSE;
    RtlZeroMemory(&ai, sizeof(ai));
    if (Ctx->Joined || Ctx->PeerMapped) QcLeave(Ctx, "new connect request from Windows");
    Ctx->Joined = FALSE; Ctx->KeysInstalled = FALSE;
    RtlZeroMemory(Ctx->TgtSsid, sizeof(Ctx->TgtSsid));
    Ctx->TgtSsidLen = r->SsidLen > 32 ? 32 : r->SsidLen;
    RtlCopyMemory(Ctx->TgtSsid, r->Ssid, Ctx->TgtSsidLen);
    RtlCopyMemory(Ctx->WantBssid, r->Bssid, 6);
    Ctx->WantBssidSet = TRUE;
    Ctx->TgtFound = FALSE;
    Ctx->TgtHtCapLen = Ctx->TgtVhtCapLen = Ctx->TgtHtOpLen = Ctx->TgtVhtOpLen = 0; Ctx->TgtWmm = FALSE; Ctx->TgtDtim = 0;
    Ctx->TgtHeCapLen = Ctx->TgtHeOpLen = 0;
    if (Ctx->HeTried && !Ctx->HeKeysOk && !Ctx->HeDisable) {
        Ctx->HeDisable = TRUE;
        QcLog("HE: the last HE connection never got its keys - using VHT until the driver reloads");
    }
    Ctx->HeTried = FALSE; Ctx->HeKeysOk = FALSE;
    QcLog("WDI connect: \"%s\" %02X:%02X:%02X:%02X:%02X:%02X %lu MHz (%lu-byte beacon/probe from Windows)", Ctx->TgtSsid,
          r->Bssid[0], r->Bssid[1], r->Bssid[2], r->Bssid[3], r->Bssid[4], r->Bssid[5], r->Freq, r->FrameLen);
    if (r->FrameLen >= 36) QcNoteTarget(Ctx, r->Frame, r->FrameLen, r->Freq, r->Rssi);
    if (!Ctx->TgtFound && Ctx->BssTab) {                       /* fall back to our own copy of the beacon */
        KIRQL irql; ULONG i;
        PQC_BSS_ENTRY tmp = (PQC_BSS_ENTRY)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(QC_BSS_ENTRY), 'tbcQ');
        if (tmp) {
            BOOLEAN have = FALSE;
            KeAcquireSpinLock(&Ctx->BssLock, &irql);
            for (i = 0; i < QC_MAX_BSS; i++)
                if (Ctx->BssTab[i].Valid && RtlCompareMemory(Ctx->BssTab[i].Bssid, r->Bssid, 6) == 6) { RtlCopyMemory(tmp, &Ctx->BssTab[i], sizeof(*tmp)); have = TRUE; break; }
            KeReleaseSpinLock(&Ctx->BssLock, irql);
            if (have) QcNoteTarget(Ctx, tmp->Frame, tmp->Len, tmp->Freq, tmp->Rssi);
            ExFreePoolWithTag(tmp, 'tbcQ');
        }
    }
    Ctx->TxSeq = 1;
    if (Ctx->RadioOk && !Ctx->FwDead && QcJoin(Ctx)) {
        ok = TRUE;
        Ctx->Joined = TRUE; Ctx->JoinT0 = QcNowMs(); Ctx->BeaconsSeen = 0; Ctx->KeysInstalled = FALSE; Ctx->BmissT = 0;
        Ctx->LastBeaconMs = QcNowMs(); Ctx->Deauth = FALSE; Ctx->BmissProbes = 0; Ctx->LastApRxMs = 0; Ctx->ApProbeRespMs = 0;
        QcLog("WDI connect: associated - Windows runs the 4-way handshake next");
    } else {
        if (Ctx->PeerMapped) QcLeave(Ctx, "join failed");
        QcLog("WDI connect: failed (WDI status %lu)", Ctx->JoinWdiStatus);
    }
    ai.Ok = ok;
    ai.WdiStatus = ok ? 0 : (Ctx->JoinWdiStatus ? Ctx->JoinWdiStatus : 1);
    ai.StatusCode = Ctx->AuthRx && Ctx->AuthStatus ? Ctx->AuthStatus : Ctx->AssocStatus;
    RtlCopyMemory(ai.Bssid, r->Bssid, 6);
    ai.Freq = Ctx->TgtFreq ? Ctx->TgtFreq : r->Freq;
    ai.Rssi = Ctx->TgtRssi;
    ai.Qos = Ctx->HtOn || Ctx->TgtWmm;
    ai.LinkKbps = (ULONG)(QcLinkSpeed(Ctx) / 1000ULL);
    ai.AssocReq = Ctx->AssocReqBody; ai.AssocReqLen = Ctx->AssocReqLen;
    ai.AssocResp = Ctx->AssocRespBody; ai.AssocRespLen = Ctx->AssocRespLen;
    ai.Beacon = r->FrameLen > 24 ? r->Frame + 24 : NULL; ai.BeaconLen = r->FrameLen > 24 ? r->FrameLen - 24 : 0;
    QcWdiOnConnectDone(Ctx->Wdi, &ai);
}

static VOID QcWdiDoDisconnect(_In_ PDEVICE_CONTEXT Ctx)
{
    if (Ctx->Joined || Ctx->PeerMapped) {
        UCHAR fr[32];
        PUCHAR p = QcHdr80211(fr, 0xC0, Ctx->TgtBssid, Ctx->MacAddr, Ctx->TgtBssid, (USHORT)Ctx->TxSeq++);
        *p++ = (UCHAR)Ctx->WdiDiscReason; *p++ = (UCHAR)(Ctx->WdiDiscReason >> 8);
        QcMgmtTx(Ctx, fr, (ULONG)(p - fr), "TX DEAUTH");
        QcLeave(Ctx, "disconnect requested by Windows");
    }
    Ctx->Joined = FALSE; Ctx->KeysInstalled = FALSE; Ctx->WantBssidSet = FALSE;
    QcWdiOnDisconnectDone(Ctx->Wdi);
}

static VOID QcWdiLinkLost(_In_ PDEVICE_CONTEXT Ctx, ULONG wdiReason, PCSTR why)
{
    UCHAR bs[6];
    RtlCopyMemory(bs, Ctx->TgtBssid, 6);
    QcLeave(Ctx, why);
    Ctx->Joined = FALSE; Ctx->KeysInstalled = FALSE; Ctx->WantBssidSet = FALSE;
    QcWdiOnLinkLost(Ctx->Wdi, bs, wdiReason);
}

static VOID QcWdiTxPump(_In_ PDEVICE_CONTEXT Ctx, ULONG max)
{
    ULONG len, tid, n = 0;
    while (n < max && QcWdiTxDequeue(Ctx->Wdi, Ctx->TxScratch, &len, &tid)) {
        n++;
        if (!Ctx->Joined) { Ctx->XmitErr++; continue; }
        if (QcDataTx(Ctx, Ctx->TxScratch, len, tid, NULL)) {
            Ctx->XmitOk++; Ctx->XmitBytes += len;
            if (Ctx->TxScratch[0] & 1) Ctx->XmitMcast++; else Ctx->XmitUcast++;
        } else Ctx->XmitErr++;
    }
}

/* SET_ADD_CIPHER_KEYS: everything Windows queued before the key (EAPOL M4) goes out unencrypted first */
static VOID QcWdiDoKey(_In_ PDEVICE_CONTEXT Ctx)
{
    ULONG t0 = QcNowMs();
    BOOLEAN ok = FALSE;
    while (QcWdiTxDequeuedCount(Ctx->Wdi) < Ctx->KeyReqMark && QcNowMs() - t0 < 500) QcWdiTxPump(Ctx, 1);
    QcTxDrain(Ctx, 200);
    if (Ctx->Joined) {
        ok = QcInstallKey(Ctx, Ctx->KeyReqIdx, Ctx->KeyReqGroup ? 1 : 0, Ctx->KeyReqKey, Ctx->KeyReqLen,
                          Ctx->KeyReqGroup ? "VDEV_INSTALL_KEY(GTK from Windows)" : "VDEV_INSTALL_KEY(PTK from Windows)");
        if (ok && !Ctx->KeyReqGroup) {
            Ctx->HeKeysOk = TRUE;
            QcPeerSetParam(Ctx, Ctx->TgtBssid, 3 /* WMI_PEER_AUTHORIZE */, 1, "PEER_SET_PARAM(authorize)");
            if (!Ctx->KeysInstalled) QcLog("RESULT: pairwise key installed %lu ms after association - port authorized", QcNowMs() - Ctx->JoinT0);
            Ctx->KeysInstalled = TRUE;
        }
    }
    RtlSecureZeroMemory(Ctx->KeyReqKey, sizeof(Ctx->KeyReqKey));
    Ctx->KeyReqOk = ok;
    InterlockedExchange(&Ctx->WdiKeyReq, 0);
    KeSetEvent(&Ctx->KeyReqEvent, 0, FALSE);
}

/* directed probe request to the associated AP (mac80211 ieee80211_mgd_probe_ap) */
static VOID QcProbeAp(_In_ PDEVICE_CONTEXT Ctx)
{
    UCHAR fr[96];
    PUCHAR p = QcHdr80211(fr, 0x40, Ctx->TgtBssid, Ctx->MacAddr, Ctx->TgtBssid, (USHORT)Ctx->TxSeq++);
    static const UCHAR r5[] = { 1, 8, 0x8C, 0x12, 0x98, 0x24, 0xB0, 0x48, 0x60, 0x6C };
    static const UCHAR r24[] = { 1, 8, 0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24 };
    *p++ = 0; *p++ = (UCHAR)Ctx->TgtSsidLen; RtlCopyMemory(p, Ctx->TgtSsid, Ctx->TgtSsidLen); p += Ctx->TgtSsidLen;
    if (Ctx->TgtFreq < 3000) { RtlCopyMemory(p, r24, sizeof(r24)); p += sizeof(r24); }
    else { RtlCopyMemory(p, r5, sizeof(r5)); p += sizeof(r5); }
    QcMgmtTx(Ctx, fr, (ULONG)(p - fr), "TX PROBE REQ(AP check)");
}

/* hardware vs software ring pointers and REO queue state, to see where RX stops when the link dies */
static VOID QcDpDump(_In_ PDEVICE_CONTEXT Ctx)
{
    static const ULONG ids[] = { 0, 1, 2, 3, 4, 131, 24, 128 };
    CHAR line[400];
    size_t used = 0;
    ULONG i;
    line[0] = 0;
    for (i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) {
        PQC_SRNG s = QcDpFind(Ctx, ids[i]);
        if (s == NULL) continue;
        RtlStringCbPrintfA(line + used, sizeof(line) - used, "r%lu sw %lu hw %lu | ", ids[i], s->Tp, *QcRdp(Ctx, s->RingId) % (s->EntryDw * s->Nent));
        RtlStringCbLengthA(line, sizeof(line), &used);
    }
    QcLog("  rings: %s", line);
    if (Ctx->QDescBuf) {
        PULONG q = (PULONG)WdfCommonBufferGetAlignedVirtualAddress(Ctx->QDescBuf);
        ULONG t;
        for (t = 0; t < 8; t += 1) {
            PULONG d = q + t * 512;
            if (t != 0 && t != 6 && t != 7 && t != 3) continue;
            QcLog("  qdesc tid %lu: %08X %08X %08X %08X | %08X %08X %08X %08X | %08X %08X %08X %08X | %08X %08X %08X %08X",
                  t, d[0], d[1], d[2], d[3], d[16], d[17], d[18], d[19], d[20], d[21], d[22], d[23], d[24], d[25], d[26], d[27]);
        }
    }
}

static VOID QcBmissDiag(_In_ PDEVICE_CONTEXT Ctx, PCSTR why)
{
    ULONG now = QcNowMs();
    QcDpDump(Ctx);
    QcLog("link check (%s): last beacon %lu ms ago, last data from AP %lu ms ago, beacons %lu, rx %llu tx %llu, rssi %ld",
          why, now - Ctx->LastBeaconMs, Ctx->LastApRxMs ? now - Ctx->LastApRxMs : 0, Ctx->BeaconsSeen, Ctx->RcvOk, Ctx->XmitOk, Ctx->LastRssi);
    if (Ctx->RxSetupDone) {
        ULONG rsz = Ctx->LRing[0].EntryDw * Ctx->LRing[0].Nent, ftp = *QcRdp(Ctx, 160) % rsz;
        QcLog("  rx refill: host hp %lu fw tp %lu -> %lu buffers queued for fw (of %lu) | tx desc %lu compl %lu | reo exc %lu wbm rel %lu rxdma err %lu",
              Ctx->LRing[0].Hp, ftp, ((Ctx->LRing[0].Hp + rsz - ftp) % rsz) / Ctx->LRing[0].EntryDw, QC_RX_NBUF,
              Ctx->TxDesc, Ctx->TxCompl, Ctx->RxExc, Ctx->RxWbmRel, Ctx->RxdmaErr);
        {   /* v0.22.8: where are the buffers? rx_mac_buf rings (fw producer hp in host wrp, RXDMA consumer tp in rdp) */
            ULONG k, ref = Ctx->LastApRxMs ? Ctx->LastApRxMs : now, stale = 0, never = 0, rmin = 0xFFFFFFFF, rmax = 0;
            for (k = 1; k <= 2; k++) {
                PQC_LRING m = &Ctx->LRing[k];
                ULONG msz = m->EntryDw * m->Nent, mhp = *QcWrp(Ctx, m->WrpIdx) % msz, mtp = *QcRdp(Ctx, m->RingId) % msz;
                QcLog("  %s: fw hp %lu hw tp %lu -> %lu buffers available to RXDMA", m->Name, mhp, mtp, ((mhp + msz - mtp) % msz) / m->EntryDw);
            }
            for (k = 0; k < QC_RX_NBUF; k++) {
                if ((LONG)(ref - g_QcRxPostMs[k]) >= 5000) stale++;
                if (g_QcRxRet[k] == 0) never++;
                if (g_QcRxRet[k] < rmin) rmin = g_QcRxRet[k];
                if (g_QcRxRet[k] > rmax) rmax = g_QcRxRet[k];
            }
            QcLog("  rx buffers: %lu posted | out >= 5 s before last AP frame: %lu | never returned: %lu | returns per buffer min %lu max %lu",
                  QC_RX_NBUF, stale, never, rmin, rmax);
        }
    }
}

static KSTART_ROUTINE QcWorker;
static VOID QcWorker(_In_ PVOID Context)
{
    PDEVICE_CONTEXT Ctx = (PDEVICE_CONTEXT)Context;
    ULONG lastStat = QcNowMs(), lastHealth = 0, retry = 0, bo;
    ExSetTimerResolution(10000, TRUE);
    QcLog("worker: radio setup");
    Ctx->RadioOk = QcRadioSetup(Ctx);
    if (!Ctx->RadioOk) QcLog("RESULT: radio setup failed - adapter stays disconnected");
    if (!Ctx->WdiMode) QcPbkdf2Sha1((const unsigned char *)QC_PASSPHRASE, (unsigned)strlen(QC_PASSPHRASE), (const unsigned char *)QC_TARGET_SSID,
                 (unsigned)strlen(QC_TARGET_SSID), 4096, Ctx->Pmk, 32);
    bo = QcRead32(Ctx, MHI_BHIOFF);
    if (!Ctx->WdiMode) {
        RtlZeroMemory(Ctx->TgtSsid, sizeof(Ctx->TgtSsid));
        Ctx->TgtSsidLen = (ULONG)strlen(QC_TARGET_SSID);
        RtlCopyMemory(Ctx->TgtSsid, QC_TARGET_SSID, Ctx->TgtSsidLen);
    }
    if (Ctx->WdiMode) {
        /* WDI: Windows decides when to scan, connect and disconnect, and runs the 4-way handshake */
        while (!Ctx->StopReq) {
            QcCePoll(Ctx); QcPollEvents(Ctx, Ctx->Joined ? Ctx->JoinT0 : 0); QcDpRxService(Ctx);
            QcWdiRxIndicate(Ctx->Wdi);
            if (InterlockedExchange(&Ctx->WdiConnReq, 0)) { QcWdiDoConnect(Ctx); QcLog("worker: connect handled"); }
            if (InterlockedExchange(&Ctx->WdiDiscReq, 0)) { QcWdiDoDisconnect(Ctx); QcLog("worker: disconnect handled"); }
            if (Ctx->WdiKeyReq) { QcWdiDoKey(Ctx); QcLog("worker: key handled"); }
            QcWdiTxPump(Ctx, 256);
            if (Ctx->Joined) {
                QcTxCompPoll(Ctx);
                QcAddbaService(Ctx);
                if (Ctx->Deauth) { QcWdiLinkLost(Ctx, 13 /* WDI_ASSOC_STATUS_PEER_DEAUTHENTICATED */, "AP sent deauth/disassoc"); continue; }
                if (Ctx->BmissT) {
                    ULONG el = QcNowMs() - Ctx->BmissT;
                    if (Ctx->BmissProbes == 0) QcBmissDiag(Ctx, "firmware beacon-miss report");
                    if (Ctx->LastBeaconMs > Ctx->BmissT || Ctx->ApProbeRespMs > Ctx->BmissT) {
                        QcLog("beacon miss cleared after %lu ms (%s)", el, Ctx->LastBeaconMs > Ctx->BmissT ? "beacon" : "probe response");
                        Ctx->BmissT = 0; Ctx->BmissProbes = 0;
                    } else if (Ctx->BmissProbes < 3 && el >= Ctx->BmissProbes * 700) {
                        QcProbeAp(Ctx);                    /* ieee80211_beacon_loss(): probe the AP before giving up */
                        Ctx->BmissProbes++;
                    } else if (el > 3000) {
                        QcBmissDiag(Ctx, "giving up");
                        Ctx->BmissT = 0; Ctx->BmissProbes = 0;
                        QcWdiLinkLost(Ctx, 11 /* ROAMING_ASSOCIATION_LOST */, "connection lost (beacon miss, AP did not answer probes)");
                        continue;
                    }
                }
            }
            if (InterlockedExchange(&Ctx->WdiScanReq, 0)) {
                BOOLEAN ok = FALSE;
                if (Ctx->Joined) ok = TRUE;                    /* connected: report what we hear on the channel, no off-channel scan */
                else if (Ctx->RadioOk && !Ctx->FwDead) { Ctx->WantBssidSet = FALSE; QcScan(Ctx); ok = Ctx->ScanDone; }
                QcWdiOnScanDone(Ctx->Wdi, ok);
                QcLog("worker: scan indicated");
            }
            if (!Ctx->Joined && QcNowMs() - lastStat >= QC_IDLE_MS) {
                CHAR ds[640];
                lastStat = QcNowMs();
                QcWdiDpSummary(Ctx->Wdi, ds, sizeof(ds));
                QcLog("worker: alive, not connected | %s", ds);
            }
            if (QcNowMs() - lastHealth >= 1000) {
                lastHealth = QcNowMs();
                if (!Ctx->FwDead && QcRead32(Ctx, bo + BHI_EXECENV) == 3) {
                    QcLog("RESULT: firmware crashed (EE=RDDM) - collecting dump");
                    QcRddmCollect(Ctx); Ctx->FwDead = TRUE;
                    if (Ctx->Joined) { Ctx->Joined = FALSE; QcWdiOnLinkLost(Ctx->Wdi, Ctx->TgtBssid, 60 /* DISASSOCIATE_BY_DEVICE_RESET */); }
                }
            }
            if (Ctx->Joined && QcNowMs() - lastStat >= QC_STAT_MS) {
                lastStat = QcNowMs();
                QcBmissDiag(Ctx, "periodic");
                { CHAR ds[640]; QcWdiDpSummary(Ctx->Wdi, ds, sizeof(ds)); QcLog("  %s", ds); }
                QcLog("stats: keys %s | tx ok %llu err %llu (not acked %lu, stalls %lu, ring full %lu) | rx up %llu (eapol %lu) dropped %lu | beacons %lu rssi %ld | BA %lu | %lu MHz mode %lu",
                      Ctx->KeysInstalled ? "yes" : "no", Ctx->XmitOk, Ctx->XmitErr, Ctx->TxNotAcked, Ctx->TxStall, Ctx->TxRingFull,
                      Ctx->RcvOk, Ctx->EapolRx, Ctx->RxDropped, Ctx->BeaconsSeen, Ctx->LastRssi, Ctx->BaSessions, Ctx->ChanBw, Ctx->PhyMode);
                QcLog("  rx drops: frag %lu len %lu decap %lu own %lu notjoined %lu | tx release: acked %lu 1:%lu 2:%lu 3:%lu 4:%lu",
                      Ctx->DropFrag, Ctx->DropLen, Ctx->DropDecap, Ctx->DropOwn, Ctx->DropNdis, Ctx->TxRel[0], Ctx->TxRel[1], Ctx->TxRel[2], Ctx->TxRel[3], Ctx->TxRel[4]);
            }
            QcWorkerIdle(Ctx, Ctx->Joined ? 1 : 5);
        }
        if (Ctx->Joined && !Ctx->FwDead) QcLeave(Ctx, "adapter closing");
        ExSetTimerResolution(0, FALSE);
        QcLog("worker: exit");
        PsTerminateSystemThread(STATUS_SUCCESS);
        return;
    }
    while (!Ctx->StopReq) {
        QcWorkerPauseCheck(Ctx);
        if (Ctx->FwDead || !Ctx->RadioOk) { QcWorkerIdle(Ctx, 100); continue; }
        if (!Ctx->Joined) {
            if (retry > 0) {
                ULONG t0 = QcNowMs(), w = retry < 4 ? 3000 : 15000;
                while (!Ctx->StopReq && QcNowMs() - t0 < w) { QcWorkerPauseCheck(Ctx); QcCePoll(Ctx); QcPollEvents(Ctx, t0); QcWorkerIdle(Ctx, 20); }
                if (Ctx->StopReq) break;
            }
            retry++;
            if (QcScan(Ctx) && QcJoin(Ctx)) {
                Ctx->Joined = TRUE; Ctx->JoinT0 = QcNowMs(); Ctx->BeaconsSeen = 0; Ctx->KeysInstalled = FALSE; Ctx->HaveM1 = FALSE; Ctx->SnonceValid = FALSE;
                QcLog("worker: associated (attempt %lu), waiting for the 4-way handshake", retry);
            } else if (Ctx->PeerMapped) {
                QcLeave(Ctx, "join failed");
            }
            continue;
        }
        QcCePoll(Ctx);
        QcPollEvents(Ctx, Ctx->JoinT0);
        QcDpRxService(Ctx);
        while (Ctx->EapolQn) {
            UCHAR ev[256];
            ULONG n = Ctx->EapolQLen[0], k;
            RtlCopyMemory(ev, Ctx->EapolQ[0], n);
            for (k = 1; k < Ctx->EapolQn; k++) { RtlCopyMemory(Ctx->EapolQ[k - 1], Ctx->EapolQ[k], Ctx->EapolQLen[k]); Ctx->EapolQLen[k - 1] = Ctx->EapolQLen[k]; }
            Ctx->EapolQn--;
            QcEapolProcess(Ctx, ev, n);
        }
        QcAddbaService(Ctx);
        if (!Ctx->Paused) QcProcessTxQueue(Ctx);
        if (Ctx->Deauth) { QcLeave(Ctx, "AP sent deauth/disassoc or link lost"); continue; }
        if (Ctx->BmissT) {
            if (Ctx->LastBeaconMs > Ctx->BmissT) {
                QcLog("beacon miss cleared: beacons resumed (%lu seen, rssi %ld)", Ctx->BeaconsSeen, Ctx->LastRssi);
                Ctx->BmissT = 0;
            } else if (QcNowMs() - Ctx->BmissT > 3000) {
                QcLog("beacon miss: no beacon from the AP for 3 s after the firmware report (%lu beacons seen since join)", Ctx->BeaconsSeen);
                Ctx->BmissT = 0;
                QcLeave(Ctx, "connection lost (beacon miss)");
                continue;
            }
        }
        if (!Ctx->KeysInstalled && QcNowMs() - Ctx->JoinT0 > 12000) { QcLeave(Ctx, "4-way handshake timed out"); continue; }
        if (Ctx->KeysInstalled) retry = 0;
        if (QcNowMs() - lastHealth >= 1000) {
            lastHealth = QcNowMs();
            if (QcRead32(Ctx, bo + BHI_EXECENV) == 3) {
                QcLog("RESULT: firmware crashed (EE=RDDM) - collecting dump, adapter down");
                if (Ctx->LinkUp) QcNdisLinkState(Ctx, FALSE);
                QcRddmCollect(Ctx);
                Ctx->FwDead = TRUE;
                continue;
            }
        }
        if (QcNowMs() - lastStat >= 15000) {
            lastStat = QcNowMs();
            QcLog("stats: link %s | tx ok %llu err %llu (not acked %lu, stalls %lu, ring full %lu) | rx up %llu dropped %lu | beacons %lu rssi %ld",
                  Ctx->LinkUp ? "up" : "down", Ctx->XmitOk, Ctx->XmitErr, Ctx->TxNotAcked, Ctx->TxStall, Ctx->TxRingFull, Ctx->RcvOk, Ctx->RxDropped, Ctx->BeaconsSeen, Ctx->LastRssi);
            QcLog("  rx drops: frag %lu len %lu decap %lu own %lu ndis %lu filter %lu | reo exc %lu badva %lu | wbm rel %lu (returned %lu; src tqm %lu rxdma %lu reo %lu fw %lu sw %lu) | rxdma err %lu",
                  Ctx->DropFrag, Ctx->DropLen, Ctx->DropDecap, Ctx->DropOwn, Ctx->DropNdis, Ctx->DropFilt, Ctx->RxExc, Ctx->RxBadVa,
                  Ctx->RxWbmRel, Ctx->WbmRet, Ctx->WbmSrc[0], Ctx->WbmSrc[1], Ctx->WbmSrc[2], Ctx->WbmSrc[3], Ctx->WbmSrc[4], Ctx->RxdmaErr);
            if (Ctx->RxSetupDone) {
                ULONG rsz = Ctx->LRing[0].EntryDw * Ctx->LRing[0].Nent, ftp = *QcRdp(Ctx, 160) % rsz;
                QcLog("  rx refill: host hp %lu fw tp %lu -> %lu buffers queued for fw (of %lu) | kickouts %lu | rx BA sessions %lu (reo cmds %lu status %lu) | mode %lu %lu MHz",
                      Ctx->LRing[0].Hp, ftp, ((Ctx->LRing[0].Hp + rsz - ftp) % rsz) / Ctx->LRing[0].EntryDw, QC_RX_NBUF, Ctx->Kickouts, Ctx->BaSessions, Ctx->ReoCmds, Ctx->ReoStatus, Ctx->PhyMode, Ctx->ChanBw);
            }
            QcLog("  tx release reasons: acked %lu | 1:%lu 2:%lu 3:%lu 4:%lu 5:%lu 6:%lu 7:%lu 8:%lu 9:%lu 10+:%lu",
                  Ctx->TxRel[0], Ctx->TxRel[1], Ctx->TxRel[2], Ctx->TxRel[3], Ctx->TxRel[4], Ctx->TxRel[5], Ctx->TxRel[6], Ctx->TxRel[7], Ctx->TxRel[8], Ctx->TxRel[9],
                  Ctx->TxRel[10] + Ctx->TxRel[11] + Ctx->TxRel[12] + Ctx->TxRel[13] + Ctx->TxRel[14] + Ctx->TxRel[15]);
        }
        QcWorkerIdle(Ctx, 1);
    }
    if (Ctx->Joined && !Ctx->FwDead) QcLeave(Ctx, "adapter halting");
    ExSetTimerResolution(0, FALSE);
    QcLog("worker: exit");
    PsTerminateSystemThread(STATUS_SUCCESS);
}

/* --- PCI config space through NDIS (replaces BUS_INTERFACE_STANDARD) --- */
static VOID QcCfgRead(_In_ PDEVICE_CONTEXT Ctx, PVOID buf, ULONG off, ULONG len)
{
    NdisMGetBusData(Ctx->NdisHandle, PCI_WHICHSPACE_CONFIG, off, buf, len);
}
static VOID QcCfgWrite(_In_ PDEVICE_CONTEXT Ctx, PVOID buf, ULONG off, ULONG len)
{
    NdisMSetBusData(Ctx->NdisHandle, PCI_WHICHSPACE_CONFIG, off, buf, len);
}

static VOID QcFreeAdapter(_In_ PDEVICE_CONTEXT Ctx)
{
    if (Ctx->RxNbl) { NdisFreeNetBufferList(Ctx->RxNbl); Ctx->RxNbl = NULL; }
    if (Ctx->RxMdl) { NdisFreeMdl(Ctx->RxMdl); Ctx->RxMdl = NULL; }
    if (Ctx->RxNdisBuf) { NdisFreeMemory(Ctx->RxNdisBuf, 0, 0); Ctx->RxNdisBuf = NULL; }
    if (Ctx->NblPool) { NdisFreeNetBufferListPool(Ctx->NblPool); Ctx->NblPool = NULL; }
    if (Ctx->Bar0) { MmUnmapIoSpace(Ctx->Bar0, Ctx->Bar0Length); Ctx->Bar0 = NULL; }
}

/* ---------- WDI hardware entry points (called from QcWdi.cpp) ---------- */

static NDIS_STATUS QcWdiHwOpenOnce(_In_ NDIS_HANDLE MiniportHandle, _In_ PVOID WdiAdapter, _In_ PNDIS_MINIPORT_INIT_PARAMETERS InitParams, _Out_ PVOID *HwCtx);

/* The firmware occasionally crashes (MHI SYS_ERR) during QMI memory setup on a restart. A full chip reset and a
   second boot clears it - the same thing a manual disable/enable does. Up to 3 attempts, each from a clean adapter. */
NDIS_STATUS QcWdiHwOpen(_In_ NDIS_HANDLE MiniportHandle, _In_ PVOID WdiAdapter, _In_ PNDIS_MINIPORT_INIT_PARAMETERS InitParams, _Out_ PVOID *HwCtx)
{
    NDIS_STATUS ns = NDIS_STATUS_DEVICE_FAILED;
    ULONG attempt;
    for (attempt = 1; attempt <= 3; attempt++) {
        ns = QcWdiHwOpenOnce(MiniportHandle, WdiAdapter, InitParams, HwCtx);
        if (ns != NDIS_STATUS_DEVICE_FAILED) break;
        QcLog("OpenAdapter attempt %lu failed: firmware did not start%s", attempt, attempt < 3 ? " - resetting and retrying" : " - giving up");
        if (attempt < 3) QcSleepMs(500);
    }
    if (ns == NDIS_STATUS_SUCCESS && attempt > 1) QcLog("RESULT: firmware started on attempt %lu", attempt);
    return ns;
}

static NDIS_STATUS QcWdiHwOpenOnce(_In_ NDIS_HANDLE MiniportHandle, _In_ PVOID WdiAdapter, _In_ PNDIS_MINIPORT_INIT_PARAMETERS InitParams, _Out_ PVOID *HwCtx)
{
    PDEVICE_OBJECT pdo = NULL, fdo = NULL, next = NULL;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDFDEVICE dev = NULL;
    PDEVICE_CONTEXT ctx;
    NTSTATUS st;
    ULONG i, hwVer;
    OBJECT_ATTRIBUTES oa;
    HANDLE th;

    *HwCtx = NULL;
    QcLog("---- QcProbe v0.24.4 (WDI Wi-Fi adapter: connect, keys, data path) OpenAdapter ----");
    NdisMGetDeviceProperty(MiniportHandle, &pdo, &fdo, &next, NULL, NULL);
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DEVICE_CONTEXT);
    st = WdfDeviceMiniportCreate(g_QcWdfDriver, &attrs, fdo, next, pdo, &dev);
    QcLog("WdfDeviceMiniportCreate status=0x%08X", st);
    if (!NT_SUCCESS(st)) return NDIS_STATUS_FAILURE;
    ctx = QcGetContext(dev);
    ctx->WdfDev = dev;
    ctx->NdisHandle = MiniportHandle;
    ctx->BusIfValid = TRUE;
    ctx->WdiMode = TRUE;
    ctx->Wdi = WdiAdapter;
    ctx->Paused = FALSE;
    KeInitializeSpinLock(&ctx->TxQLock);
    KeInitializeSpinLock(&ctx->BssLock);
    KeInitializeEvent(&ctx->WorkEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&ctx->PauseEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&ctx->KeyReqEvent, NotificationEvent, FALSE);
    ExInitializeFastMutex(&ctx->KeyReqMutex);
    ctx->BssTab = (PQC_BSS_ENTRY)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(QC_BSS_ENTRY) * QC_MAX_BSS, 'sbcQ');

    for (i = 0; InitParams->AllocatedResources && i < InitParams->AllocatedResources->Count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR d = &InitParams->AllocatedResources->PartialDescriptors[i];
        if (d->Type == CmResourceTypeMemory && ctx->Bar0 == NULL) {
            ctx->Bar0Phys = d->u.Memory.Start;
            ctx->Bar0Length = d->u.Memory.Length;
            ctx->Bar0 = (PUCHAR)MmMapIoSpaceEx(d->u.Memory.Start, d->u.Memory.Length, PAGE_READWRITE | PAGE_NOCACHE);
            QcLog("BAR0 0x%llX len 0x%lX mapped at %p", (ULONGLONG)d->u.Memory.Start.QuadPart, d->u.Memory.Length, ctx->Bar0);
        }
    }
    if (ctx->Bar0 == NULL || ctx->Bar0Length < (QC_WINDOW_START + QC_WINDOW_RANGE_MASK + 1)) {
        QcLog("RESULT: no usable BAR0"); QcWdiHwClose(ctx); return NDIS_STATUS_RESOURCES;
    }
    {
        WDF_DMA_ENABLER_CONFIG dmaCfg;
        WdfDeviceSetAlignmentRequirement(dev, FILE_OCTA_ALIGNMENT);
        WDF_DMA_ENABLER_CONFIG_INIT(&dmaCfg, WdfDmaProfileScatterGather, QC_SBL_SIZE);
        st = WdfDmaEnablerCreate(dev, &dmaCfg, WDF_NO_OBJECT_ATTRIBUTES, &ctx->DmaEnabler);
        QcLog("WdfDmaEnablerCreate status=0x%08X", st);
        if (!NT_SUCCESS(st)) { QcWdiHwClose(ctx); return NDIS_STATUS_RESOURCES; }
        st = WdfCommonBufferCreate(ctx->DmaEnabler, QC_SBL_SIZE, WDF_NO_OBJECT_ATTRIBUTES, &ctx->SblBuffer);
        if (!NT_SUCCESS(st)) ctx->SblBuffer = NULL;
        st = WdfCommonBufferCreate(ctx->DmaEnabler, CB_SIZE, WDF_NO_OBJECT_ATTRIBUTES, &ctx->CtrlBuffer);
        if (!NT_SUCCESS(st)) ctx->CtrlBuffer = NULL;
    }
    hwVer = QcRead32(ctx, QC_TCSR_SOC_HW_VERSION);
    QcLog("TCSR_SOC_HW_VERSION = 0x%08X (major %lu)", hwVer, QC_HWVER_MAJOR(hwVer));
    QcAspmDisable(ctx);
    if (QcSwReset(ctx) && (QcRddmPrepare(ctx), TRUE) && QcBhiLoadSbl(ctx) && QcMhiReadyToM0(ctx)) {
        QcBhieLoadAmss(ctx);
    }
    if (!ctx->WmiReady) {
        QcLog("RESULT: firmware did not reach WMI READY - open failed");
        QcSwReset(ctx);
        QcWdiHwClose(ctx);
        return NDIS_STATUS_DEVICE_FAILED;
    }
    InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
    st = PsCreateSystemThread(&th, THREAD_ALL_ACCESS, &oa, NULL, NULL, QcWorker, ctx);
    if (NT_SUCCESS(st)) {
        ObReferenceObjectByHandle(th, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&ctx->WorkerThread, NULL);
        ZwClose(th);
    }
    QcLog("OpenAdapter done: MAC %02X:%02X:%02X:%02X:%02X:%02X, worker 0x%08X", ctx->MacAddr[0], ctx->MacAddr[1],
          ctx->MacAddr[2], ctx->MacAddr[3], ctx->MacAddr[4], ctx->MacAddr[5], st);
    *HwCtx = ctx;
    return NDIS_STATUS_SUCCESS;
}

VOID QcWdiHwClose(_In_ PVOID HwCtx)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)HwCtx;
    WDFDEVICE dev;
    if (ctx == NULL) return;
    dev = ctx->WdfDev;
    QcLog("CloseAdapter: stopping hardware");
    ctx->StopReq = TRUE;
    KeSetEvent(&ctx->WorkEvent, 0, FALSE);
    if (ctx->WorkerThread) {
        LARGE_INTEGER to;
        to.QuadPart = -10000LL * 15000;
        if (KeWaitForSingleObject(ctx->WorkerThread, Executive, KernelMode, FALSE, &to) != STATUS_SUCCESS) {
            /* a stuck worker must not hang driver updates and shutdown: stop the device and leave its memory alone */
            QcLog("CloseAdapter: worker did not exit within 15 s - device reset, context abandoned");
            if (ctx->Bar0) QcSwReset(ctx);
            return;
        }
        ObDereferenceObject(ctx->WorkerThread);
        ctx->WorkerThread = NULL;
    }
    QcLog("CloseAdapter: worker stopped");
    if (ctx->Bar0) QcSwReset(ctx);           /* stop all device DMA before the buffers go away */
    QcFreeAdapter(ctx);
    if (ctx->BssTab) { ExFreePoolWithTag(ctx->BssTab, 'sbcQ'); ctx->BssTab = NULL; }
    WdfObjectDelete(dev);                    /* DMA enabler and every common buffer are children of the device */
}

VOID QcWdiGetMac(_In_ PVOID HwCtx, _Out_writes_(6) PUCHAR Mac)
{
    RtlCopyMemory(Mac, ((PDEVICE_CONTEXT)HwCtx)->MacAddr, 6);
}

/* OID_WDI_GET_STATISTICS: plain counter reads (any IRQL, no locking: a torn 64-bit read is harmless for statistics) */
VOID QcWdiGetStats(_In_ PVOID HwCtx, _Out_ PQC_STATS S)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)HwCtx;
    ULONG i;
    RtlZeroMemory(S, sizeof(*S));
    S->Joined = ctx->Joined;
    RtlCopyMemory(S->Bssid, ctx->TgtBssid, 6);
    S->TxOk = ctx->XmitOk; S->TxMcast = ctx->XmitMcast; S->TxErr = ctx->XmitErr;
    S->TxFailed = ctx->TxNotAcked;                         /* WBM release reason != acked (dropped / aged / removed) */
    for (i = 1; i < 16; i++) S->TxRelNonAck += ctx->TxRel[i];
    S->RxOk = ctx->RcvOk; S->RxMcast = ctx->RcvMcast; S->RxDropped = ctx->RxDropped;
    S->RxDecrypted = ctx->KeysInstalled ? ctx->RcvOk : 0;  /* hardware decrypts every frame once keys are in */
    S->ChanFreq = ctx->TgtFreq;
}

VOID QcWdiRequestScan(_In_ PVOID HwCtx)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)HwCtx;
    InterlockedExchange(&ctx->WdiScanReq, 1);
    KeSetEvent(&ctx->WorkEvent, 0, FALSE);
}

VOID QcWdiKick(_In_ PVOID HwCtx)
{
    if (HwCtx) KeSetEvent(&((PDEVICE_CONTEXT)HwCtx)->WorkEvent, 0, FALSE);
}

VOID QcWdiRequestConnect(_In_ PVOID HwCtx, _In_ const QC_CONNECT_REQ *Req)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)HwCtx;
    RtlCopyMemory(&ctx->ConnReq, Req, sizeof(*Req));
    InterlockedExchange(&ctx->WdiConnReq, 1);
    KeSetEvent(&ctx->WorkEvent, 0, FALSE);
}

VOID QcWdiRequestDisconnect(_In_ PVOID HwCtx, _In_ USHORT Reason80211)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)HwCtx;
    ctx->WdiDiscReason = Reason80211 ? Reason80211 : 3;      /* 3 = deauthenticated because the station is leaving */
    InterlockedExchange(&ctx->WdiDiscReq, 1);
    KeSetEvent(&ctx->WorkEvent, 0, FALSE);
}

/* called at PASSIVE_LEVEL from the SET_ADD_CIPHER_KEYS OID; returns once the firmware has the key */
BOOLEAN QcWdiInstallKey(_In_ PVOID HwCtx, _In_ BOOLEAN Group, _In_ ULONG KeyIdx, _In_reads_(KeyLen) const UCHAR *Key, _In_ ULONG KeyLen, _In_ ULONG TxMark)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)HwCtx;
    LARGE_INTEGER to;
    NTSTATUS st;
    BOOLEAN ok;
    if (KeyLen == 0 || KeyLen > sizeof(ctx->KeyReqKey) || ctx->WorkerThread == NULL) return FALSE;
    ExAcquireFastMutex(&ctx->KeyReqMutex);
    ctx->KeyReqGroup = Group; ctx->KeyReqIdx = KeyIdx; ctx->KeyReqLen = KeyLen; ctx->KeyReqMark = TxMark; ctx->KeyReqOk = FALSE;
    RtlCopyMemory(ctx->KeyReqKey, Key, KeyLen);
    KeClearEvent(&ctx->KeyReqEvent);
    InterlockedExchange(&ctx->WdiKeyReq, 1);
    KeSetEvent(&ctx->WorkEvent, 0, FALSE);
    to.QuadPart = -10000LL * 3000;
    st = KeWaitForSingleObject(&ctx->KeyReqEvent, Executive, KernelMode, FALSE, &to);
    ok = (st == STATUS_SUCCESS) && ctx->KeyReqOk;
    ExReleaseFastMutex(&ctx->KeyReqMutex);
    return ok;
}

ULONG QcWdiSnapshotBss(_In_ PVOID HwCtx, _Out_writes_(Max) PQC_BSS_ENTRY Out, _In_ ULONG Max)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)HwCtx;
    KIRQL irql;
    ULONG i, n = 0;
    if (ctx->BssTab == NULL) return 0;
    KeAcquireSpinLock(&ctx->BssLock, &irql);
    for (i = 0; i < QC_MAX_BSS && n < Max; i++) if (ctx->BssTab[i].Valid) RtlCopyMemory(&Out[n++], &ctx->BssTab[i], sizeof(QC_BSS_ENTRY));
    KeReleaseSpinLock(&ctx->BssLock, irql);
    return n;
}

/* System shutdown/reboot (MiniportShutdownEx, PASSIVE only): CloseAdapter never runs when WdiWiFi is wedged, and a warm
   reboot keeps the chip powered with firmware and DMA live - the device then fails to enumerate (Code 45 / phantom)
   until the PSU is cut. Stop the worker and reset the SoC as ath12k_pci_shutdown() does. */
VOID QcWdiShutdown(_In_ PVOID HwCtx)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)HwCtx;
    if (ctx == NULL || ctx->Bar0 == NULL || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    QcLog("Shutdown: stopping worker and resetting the chip");
    ctx->StopReq = TRUE;
    KeSetEvent(&ctx->WorkEvent, 0, FALSE);
    if (ctx->WorkerThread) {
        LARGE_INTEGER to;
        to.QuadPart = -10000LL * 2000;
        if (KeWaitForSingleObject(ctx->WorkerThread, Executive, KernelMode, FALSE, &to) != STATUS_SUCCESS)
            QcLog("Shutdown: worker still running after 2 s - resetting anyway");
    }
    QcSwReset(ctx);
    QcLog("Shutdown: chip reset done");
}

/* OID_WDI_SET_POWER_STATE D2/D3: no MMIO may reach the device in Dx, and on a desktop S3/S4/S5 the slot loses power
   (D3cold) so the firmware is gone anyway. Stop the worker and reset the chip; the WDI layer has the adapter rebuilt
   (firmware-stalled indication -> wdiwifi!CAdapter::ReenumerateFailedAdapter) when D0 comes back. */
VOID QcWdiSuspend(_In_ PVOID HwCtx)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)HwCtx;
    if (ctx == NULL || ctx->Bar0 == NULL || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    QcLog("Suspend: stopping worker and resetting the chip");
    ctx->StopReq = TRUE;
    KeSetEvent(&ctx->WorkEvent, 0, FALSE);
    if (ctx->WorkerThread) {
        LARGE_INTEGER to;
        to.QuadPart = -10000LL * 8000;
        if (KeWaitForSingleObject(ctx->WorkerThread, Executive, KernelMode, FALSE, &to) == STATUS_SUCCESS) {
            ObDereferenceObject(ctx->WorkerThread);
            ctx->WorkerThread = NULL;
        } else QcLog("Suspend: worker still running after 8 s - resetting anyway");
    }
    ctx->Joined = FALSE; ctx->KeysInstalled = FALSE;
    QcSwReset(ctx);
    ctx->Suspended = TRUE;
    QcLog("Suspend: chip reset, adapter needs a rebuild on resume");
}

NDIS_STATUS QcMpInitialize(_In_ NDIS_HANDLE MiniportAdapterHandle, _In_ NDIS_HANDLE MiniportDriverContext,
                           _In_ PNDIS_MINIPORT_INIT_PARAMETERS InitParams)
{
    PDEVICE_OBJECT pdo = NULL, fdo = NULL, next = NULL;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDFDEVICE dev = NULL;
    PDEVICE_CONTEXT ctx;
    NTSTATUS st;
    NDIS_STATUS ns;
    ULONG i, hwVer;
    NDIS_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES ra;
    NDIS_MINIPORT_ADAPTER_GENERAL_ATTRIBUTES ga;
    NET_BUFFER_LIST_POOL_PARAMETERS pp;
    OBJECT_ATTRIBUTES oa;
    HANDLE th;

    UNREFERENCED_PARAMETER(MiniportDriverContext);
    QcLog("---- QcProbe v0.20.1 (NDIS miniport: Ethernet adapter over WPA2 to %s) MiniportInitializeEx ----", QC_TARGET_SSID);

    NdisMGetDeviceProperty(MiniportAdapterHandle, &pdo, &fdo, &next, NULL, NULL);
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DEVICE_CONTEXT);
    st = WdfDeviceMiniportCreate(g_QcWdfDriver, &attrs, fdo, next, pdo, &dev);
    QcLog("WdfDeviceMiniportCreate status=0x%08X", st);
    if (!NT_SUCCESS(st)) return NDIS_STATUS_FAILURE;
    ctx = QcGetContext(dev);
    ctx->WdfDev = dev;
    ctx->NdisHandle = MiniportAdapterHandle;
    ctx->BusIfValid = TRUE;
    KeInitializeSpinLock(&ctx->TxQLock);
    KeInitializeEvent(&ctx->WorkEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&ctx->PauseEvent, NotificationEvent, FALSE);
    ctx->Paused = TRUE;                      /* NDIS starts the adapter paused; Restart clears this */

    NdisZeroMemory(&ra, sizeof(ra));
    ra.Header.Type = NDIS_OBJECT_TYPE_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES;
    ra.Header.Revision = NDIS_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES_REVISION_1;
    ra.Header.Size = NDIS_SIZEOF_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES_REVISION_1;
    ra.MiniportAdapterContext = ctx;
    ra.AttributeFlags = NDIS_MINIPORT_ATTRIBUTES_HARDWARE_DEVICE | NDIS_MINIPORT_ATTRIBUTES_NDIS_WDM;
    ra.CheckForHangTimeInSeconds = 0;
    ra.InterfaceType = NdisInterfacePci;
    ns = NdisMSetMiniportAttributes(MiniportAdapterHandle, (PNDIS_MINIPORT_ADAPTER_ATTRIBUTES)&ra);
    if (ns != NDIS_STATUS_SUCCESS) { QcLog("registration attributes failed 0x%08X", ns); WdfObjectDelete(dev); return ns; }

    /* BAR0 from the translated resource list NDIS hands us */
    for (i = 0; InitParams->AllocatedResources && i < InitParams->AllocatedResources->Count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR d = &InitParams->AllocatedResources->PartialDescriptors[i];
        if (d->Type == CmResourceTypeMemory && ctx->Bar0 == NULL) {
            ctx->Bar0Phys = d->u.Memory.Start;
            ctx->Bar0Length = d->u.Memory.Length;
            ctx->Bar0 = (PUCHAR)MmMapIoSpaceEx(d->u.Memory.Start, d->u.Memory.Length, PAGE_READWRITE | PAGE_NOCACHE);
            QcLog("BAR0 0x%llX len 0x%lX mapped at %p", (ULONGLONG)d->u.Memory.Start.QuadPart, d->u.Memory.Length, ctx->Bar0);
        }
    }
    if (ctx->Bar0 == NULL || ctx->Bar0Length < (QC_WINDOW_START + QC_WINDOW_RANGE_MASK + 1)) {
        QcLog("RESULT: no usable BAR0"); QcFreeAdapter(ctx); WdfObjectDelete(dev); return NDIS_STATUS_RESOURCES;
    }

    {
        WDF_DMA_ENABLER_CONFIG dmaCfg;
        WdfDeviceSetAlignmentRequirement(dev, FILE_OCTA_ALIGNMENT);
        WDF_DMA_ENABLER_CONFIG_INIT(&dmaCfg, WdfDmaProfileScatterGather, QC_SBL_SIZE);
        st = WdfDmaEnablerCreate(dev, &dmaCfg, WDF_NO_OBJECT_ATTRIBUTES, &ctx->DmaEnabler);
        QcLog("WdfDmaEnablerCreate status=0x%08X", st);
        if (!NT_SUCCESS(st)) { QcFreeAdapter(ctx); WdfObjectDelete(dev); return NDIS_STATUS_RESOURCES; }
        st = WdfCommonBufferCreate(ctx->DmaEnabler, QC_SBL_SIZE, WDF_NO_OBJECT_ATTRIBUTES, &ctx->SblBuffer);
        if (!NT_SUCCESS(st)) ctx->SblBuffer = NULL;
        st = WdfCommonBufferCreate(ctx->DmaEnabler, CB_SIZE, WDF_NO_OBJECT_ATTRIBUTES, &ctx->CtrlBuffer);
        if (!NT_SUCCESS(st)) ctx->CtrlBuffer = NULL;
    }

    /* firmware bring-up to WMI READY (same sequence as the bring-up builds) */
    hwVer = QcRead32(ctx, QC_TCSR_SOC_HW_VERSION);
    QcLog("TCSR_SOC_HW_VERSION = 0x%08X (major %lu)", hwVer, QC_HWVER_MAJOR(hwVer));
    QcAspmDisable(ctx);
    if (QcSwReset(ctx) && (QcRddmPrepare(ctx), TRUE) && QcBhiLoadSbl(ctx) && QcMhiReadyToM0(ctx)) {
        QcBhieLoadAmss(ctx);
    }
    if (!ctx->WmiReady) {
        QcLog("RESULT: firmware did not reach WMI READY - initialization failed");
        QcSwReset(ctx);
        QcFreeAdapter(ctx); WdfObjectDelete(dev);
        return NDIS_STATUS_DEVICE_FAILED;
    }

    /* receive indication resources: one NBL reused with NDIS_RECEIVE_FLAGS_RESOURCES */
    NdisZeroMemory(&pp, sizeof(pp));
    pp.Header.Type = NDIS_OBJECT_TYPE_DEFAULT;
    pp.Header.Revision = NET_BUFFER_LIST_POOL_PARAMETERS_REVISION_1;
    pp.Header.Size = NDIS_SIZEOF_NET_BUFFER_LIST_POOL_PARAMETERS_REVISION_1;
    pp.ProtocolId = NDIS_PROTOCOL_ID_DEFAULT;
    pp.fAllocateNetBuffer = TRUE;
    pp.PoolTag = 'pcQ';
    ctx->NblPool = NdisAllocateNetBufferListPool(MiniportAdapterHandle, &pp);
    ctx->RxNdisBuf = (PUCHAR)NdisAllocateMemoryWithTagPriority(MiniportAdapterHandle, 2048, 'bcQ', NormalPoolPriority);
    if (ctx->RxNdisBuf) ctx->RxMdl = NdisAllocateMdl(MiniportAdapterHandle, ctx->RxNdisBuf, 2048);
    if (ctx->NblPool && ctx->RxMdl) ctx->RxNbl = NdisAllocateNetBufferAndNetBufferList(ctx->NblPool, 0, 0, ctx->RxMdl, 0, 0);
    if (ctx->RxNbl == NULL) { QcLog("RESULT: NBL allocation failed"); QcSwReset(ctx); QcFreeAdapter(ctx); WdfObjectDelete(dev); return NDIS_STATUS_RESOURCES; }

    NdisZeroMemory(&ga, sizeof(ga));
    ga.Header.Type = NDIS_OBJECT_TYPE_MINIPORT_ADAPTER_GENERAL_ATTRIBUTES;
    ga.Header.Revision = NDIS_MINIPORT_ADAPTER_GENERAL_ATTRIBUTES_REVISION_2;
    ga.Header.Size = NDIS_SIZEOF_MINIPORT_ADAPTER_GENERAL_ATTRIBUTES_REVISION_2;
    ga.MediaType = NdisMedium802_3;
    ga.PhysicalMediumType = NdisPhysicalMedium802_3;
    ga.MtuSize = 1500;
    ga.MaxXmitLinkSpeed = QC_LINK_SPEED;
    ga.MaxRcvLinkSpeed = QC_LINK_SPEED;
    ga.XmitLinkSpeed = NDIS_LINK_SPEED_UNKNOWN;
    ga.RcvLinkSpeed = NDIS_LINK_SPEED_UNKNOWN;
    ga.MediaConnectState = MediaConnectStateDisconnected;
    ga.MediaDuplexState = MediaDuplexStateUnknown;
    ga.LookaheadSize = 1500;
    ga.MacOptions = NDIS_MAC_OPTION_COPY_LOOKAHEAD_DATA | NDIS_MAC_OPTION_TRANSFERS_NOT_PEND | NDIS_MAC_OPTION_NO_LOOPBACK;
    ga.SupportedPacketFilters = NDIS_PACKET_TYPE_DIRECTED | NDIS_PACKET_TYPE_MULTICAST | NDIS_PACKET_TYPE_ALL_MULTICAST | NDIS_PACKET_TYPE_BROADCAST;
    ga.MaxMulticastListSize = QC_MAX_MCAST;
    ga.MacAddressLength = 6;
    RtlCopyMemory(ga.PermanentMacAddress, ctx->MacAddr, 6);
    RtlCopyMemory(ga.CurrentMacAddress, ctx->MacAddr, 6);
    ga.AccessType = NET_IF_ACCESS_BROADCAST;
    ga.DirectionType = NET_IF_DIRECTION_SENDRECEIVE;
    ga.ConnectionType = NET_IF_CONNECTION_DEDICATED;
    ga.IfType = IF_TYPE_ETHERNET_CSMACD;
    ga.IfConnectorPresent = TRUE;
    ga.SupportedStatistics = NDIS_STATISTICS_XMIT_OK_SUPPORTED | NDIS_STATISTICS_RCV_OK_SUPPORTED | NDIS_STATISTICS_XMIT_ERROR_SUPPORTED |
                             NDIS_STATISTICS_RCV_ERROR_SUPPORTED | NDIS_STATISTICS_RCV_NO_BUFFER_SUPPORTED;
    ga.SupportedPauseFunctions = NdisPauseFunctionsUnsupported;
    ga.SupportedOidList = g_QcOids;
    ga.SupportedOidListLength = sizeof(g_QcOids);
    ns = NdisMSetMiniportAttributes(MiniportAdapterHandle, (PNDIS_MINIPORT_ADAPTER_ATTRIBUTES)&ga);
    if (ns != NDIS_STATUS_SUCCESS) { QcLog("general attributes failed 0x%08X", ns); QcSwReset(ctx); QcFreeAdapter(ctx); WdfObjectDelete(dev); return ns; }

    ctx->PacketFilter = 0;
    ctx->NdisRunning = TRUE;
    InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
    st = PsCreateSystemThread(&th, THREAD_ALL_ACCESS, &oa, NULL, NULL, QcWorker, ctx);
    if (NT_SUCCESS(st)) {
        ObReferenceObjectByHandle(th, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&ctx->WorkerThread, NULL);
        ZwClose(th);
    }
    QcLog("MiniportInitializeEx done: MAC %02X:%02X:%02X:%02X:%02X:%02X, worker 0x%08X", ctx->MacAddr[0], ctx->MacAddr[1],
          ctx->MacAddr[2], ctx->MacAddr[3], ctx->MacAddr[4], ctx->MacAddr[5], st);
    return NDIS_STATUS_SUCCESS;
}

VOID QcMpHalt(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ NDIS_HALT_ACTION HaltAction)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)MiniportAdapterContext;
    WDFDEVICE dev = ctx->WdfDev;
    UNREFERENCED_PARAMETER(HaltAction);
    QcLog("MiniportHaltEx");
    ctx->NdisRunning = FALSE;
    ctx->StopReq = TRUE;
    KeSetEvent(&ctx->WorkEvent, 0, FALSE);
    if (ctx->WorkerThread) {
        KeWaitForSingleObject(ctx->WorkerThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(ctx->WorkerThread);
        ctx->WorkerThread = NULL;
    }
    QcSwReset(ctx);                         /* stop all device DMA before the buffers go away */
    QcFreeAdapter(ctx);
    WdfObjectDelete(dev);
}

VOID QcMpUnload(_In_ PDRIVER_OBJECT DriverObject)
{
    UNREFERENCED_PARAMETER(DriverObject);
    QcLog("MiniportDriverUnload");
#if QC_WDI
    QcWdiDeregister(g_QcNdisDriver);
#else
    NdisMDeregisterMiniportDriver(g_QcNdisDriver);
#endif
    WdfDriverMiniportUnload(g_QcWdfDriver);
}

NDIS_STATUS QcMpPause(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ PNDIS_MINIPORT_PAUSE_PARAMETERS PauseParameters)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)MiniportAdapterContext;
    LARGE_INTEGER to;
    UNREFERENCED_PARAMETER(PauseParameters);
    KeClearEvent(&ctx->PauseEvent);
    ctx->PauseAcked = FALSE;
    ctx->Paused = TRUE;
    KeSetEvent(&ctx->WorkEvent, 0, FALSE);
    to.QuadPart = -10000LL * 10000;
    if (ctx->WorkerThread) KeWaitForSingleObject(&ctx->PauseEvent, Executive, KernelMode, FALSE, &to);
    return NDIS_STATUS_SUCCESS;
}

NDIS_STATUS QcMpRestart(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ PNDIS_MINIPORT_RESTART_PARAMETERS RestartParameters)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)MiniportAdapterContext;
    UNREFERENCED_PARAMETER(RestartParameters);
    ctx->Paused = FALSE;
    ctx->PauseAcked = FALSE;
    if (ctx->LinkUp) QcNdisLinkState(ctx, TRUE);
    return NDIS_STATUS_SUCCESS;
}

VOID QcMpSend(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ PNET_BUFFER_LIST NetBufferLists, _In_ NDIS_PORT_NUMBER PortNumber, _In_ ULONG SendFlags)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)MiniportAdapterContext;
    PNET_BUFFER_LIST tail = NetBufferLists;
    KIRQL irql;
    BOOLEAN atDispatch = (SendFlags & NDIS_SEND_FLAGS_DISPATCH_LEVEL) != 0;
    UNREFERENCED_PARAMETER(PortNumber);
    if (ctx->Paused || !ctx->NdisRunning) { QcCompleteNbls(ctx, NetBufferLists, NDIS_STATUS_PAUSED, atDispatch); return; }
    if (!ctx->LinkUp) { QcCompleteNbls(ctx, NetBufferLists, NDIS_STATUS_MEDIA_DISCONNECTED, atDispatch); return; }
    while (NET_BUFFER_LIST_NEXT_NBL(tail)) tail = NET_BUFFER_LIST_NEXT_NBL(tail);
    KeAcquireSpinLock(&ctx->TxQLock, &irql);
    if (ctx->TxQTail) NET_BUFFER_LIST_NEXT_NBL(ctx->TxQTail) = NetBufferLists; else ctx->TxQHead = NetBufferLists;
    ctx->TxQTail = tail;
    KeReleaseSpinLock(&ctx->TxQLock, irql);
    KeSetEvent(&ctx->WorkEvent, 0, FALSE);
}

VOID QcMpReturn(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ PNET_BUFFER_LIST NetBufferLists, _In_ ULONG ReturnFlags)
{
    /* receive indications use NDIS_RECEIVE_FLAGS_RESOURCES, so NDIS never holds our NBL */
    UNREFERENCED_PARAMETER(MiniportAdapterContext); UNREFERENCED_PARAMETER(NetBufferLists); UNREFERENCED_PARAMETER(ReturnFlags);
}

VOID QcMpCancelSend(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ PVOID CancelId)
{
    UNREFERENCED_PARAMETER(MiniportAdapterContext); UNREFERENCED_PARAMETER(CancelId);
}

VOID QcMpPnp(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ PNET_DEVICE_PNP_EVENT NetDevicePnPEvent)
{
    UNREFERENCED_PARAMETER(MiniportAdapterContext); UNREFERENCED_PARAMETER(NetDevicePnPEvent);
}

VOID QcMpShutdown(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ NDIS_SHUTDOWN_ACTION ShutdownAction)
{
    ULONG mark;
    if (ShutdownAction != NdisShutdownPowerOff || KeGetCurrentIrql() != PASSIVE_LEVEL) return;   /* never on the bugcheck path */
    /* the log file may no longer be writable this late in shutdown: leave a registry marker (hives are flushed after
       driver shutdown notifications) that DriverEntry reports on the next boot. 1 = handler entered, 2 = chip reset done */
    mark = 1; RtlWriteRegistryValue(RTL_REGISTRY_SERVICES, L"QcProbe", L"QcShutdownMark", REG_DWORD, &mark, sizeof(mark));
    QcLog("MiniportShutdownEx (power off/reboot)");
#if QC_WDI
    QcWdiAdapterShutdown(MiniportAdapterContext);    /* WDI: wdiwifi!MPWrapperShutdown passes our (QcWdi) adapter context */
#else
    {
        PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)MiniportAdapterContext;
        if (ctx && ctx->Bar0) QcSwReset(ctx);
    }
#endif
    mark = 2; RtlWriteRegistryValue(RTL_REGISTRY_SERVICES, L"QcProbe", L"QcShutdownMark", REG_DWORD, &mark, sizeof(mark));
}

/* DriverEntry: report (then clear) the marker the previous shutdown left */
static VOID QcReportShutdownMark(VOID)
{
    ULONG mark = 0, def = 0;
    RTL_QUERY_REGISTRY_TABLE q[2];
    NTSTATUS st;
    RtlZeroMemory(q, sizeof(q));
    q[0].Flags = RTL_QUERY_REGISTRY_DIRECT | RTL_QUERY_REGISTRY_TYPECHECK;
    q[0].Name = L"QcShutdownMark";
    q[0].EntryContext = &mark;
    q[0].DefaultType = (REG_DWORD << RTL_QUERY_REGISTRY_TYPECHECK_SHIFT) | REG_NONE;
    q[0].DefaultData = &def; q[0].DefaultLength = 0;
    st = RtlQueryRegistryValues(RTL_REGISTRY_SERVICES, L"QcProbe", q, NULL, NULL);
    QcLog("previous shutdown: %s (mark %lu, 0x%08X)",
          mark == 2 ? "MiniportShutdownEx ran and reset the chip" : mark == 1 ? "MiniportShutdownEx entered but did not finish the chip reset"
                    : "no MiniportShutdownEx (crash, power loss, fast-startup hibernate, or driver newly installed)", mark, st);
    RtlDeleteRegistryValue(RTL_REGISTRY_SERVICES, L"QcProbe", L"QcShutdownMark");
}

VOID QcMpCancelOid(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ PVOID RequestId)
{
    UNREFERENCED_PARAMETER(MiniportAdapterContext); UNREFERENCED_PARAMETER(RequestId);
}

static NDIS_STATUS QcOidPut(PVOID dst, ULONG dstLen, PVOID src, ULONG srcLen, PULONG written, PULONG needed)
{
    if (dstLen < srcLen) { *needed = srcLen; return NDIS_STATUS_BUFFER_TOO_SHORT; }
    RtlCopyMemory(dst, src, srcLen);
    *written = srcLen;
    return NDIS_STATUS_SUCCESS;
}

NDIS_STATUS QcMpOidRequest(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ PNDIS_OID_REQUEST Req)
{
    PDEVICE_CONTEXT ctx = (PDEVICE_CONTEXT)MiniportAdapterContext;
    if (Req->RequestType == NdisRequestQueryInformation || Req->RequestType == NdisRequestQueryStatistics) {
        PVOID buf = Req->DATA.QUERY_INFORMATION.InformationBuffer;
        ULONG len = Req->DATA.QUERY_INFORMATION.InformationBufferLength;
        PULONG wr = &Req->DATA.QUERY_INFORMATION.BytesWritten, nd = &Req->DATA.QUERY_INFORMATION.BytesNeeded;
        ULONG u = 0;
        ULONG64 u64 = 0;
        switch (Req->DATA.QUERY_INFORMATION.Oid) {
        case OID_GEN_SUPPORTED_LIST: return QcOidPut(buf, len, g_QcOids, sizeof(g_QcOids), wr, nd);
        case OID_GEN_HARDWARE_STATUS: u = NdisHardwareStatusReady; break;
        case OID_GEN_MEDIA_SUPPORTED: case OID_GEN_MEDIA_IN_USE: u = NdisMedium802_3; break;
        case OID_GEN_MAXIMUM_FRAME_SIZE: case OID_GEN_CURRENT_LOOKAHEAD: case OID_GEN_MAXIMUM_LOOKAHEAD: u = 1500; break;
        case OID_GEN_MAXIMUM_TOTAL_SIZE: case OID_GEN_TRANSMIT_BLOCK_SIZE: case OID_GEN_RECEIVE_BLOCK_SIZE: u = 1514; break;
        case OID_GEN_TRANSMIT_BUFFER_SPACE: case OID_GEN_RECEIVE_BUFFER_SPACE: u = 1514 * 64; break;
        case OID_GEN_VENDOR_ID: u = 0x00FFFFFF; break;
        case OID_GEN_VENDOR_DESCRIPTION: { static const char d[] = "QcProbe WCN785x Wi-Fi (WPA2 client)"; return QcOidPut(buf, len, (PVOID)d, sizeof(d), wr, nd); }
        case OID_GEN_VENDOR_DRIVER_VERSION: u = 0x00000013; break;
        case OID_GEN_DRIVER_VERSION: { USHORT v = 0x0614; return QcOidPut(buf, len, &v, sizeof(v), wr, nd); }
        case OID_GEN_CURRENT_PACKET_FILTER: u = ctx->PacketFilter; break;
        case OID_GEN_MAC_OPTIONS: u = NDIS_MAC_OPTION_COPY_LOOKAHEAD_DATA | NDIS_MAC_OPTION_TRANSFERS_NOT_PEND | NDIS_MAC_OPTION_NO_LOOPBACK; break;
        case OID_GEN_MEDIA_CONNECT_STATUS: u = ctx->LinkUp ? NdisMediaStateConnected : NdisMediaStateDisconnected; break;
        case OID_GEN_LINK_SPEED: u = ctx->LinkUp ? (ULONG)(QcLinkSpeed(ctx) / 100) : 0; break;
        case OID_GEN_XMIT_OK: u64 = ctx->XmitOk; goto put64;
        case OID_GEN_RCV_OK: u64 = ctx->RcvOk; goto put64;
        case OID_GEN_XMIT_ERROR: u64 = ctx->XmitErr; goto put64;
        case OID_GEN_RCV_ERROR: case OID_GEN_RCV_NO_BUFFER: case OID_802_3_RCV_ERROR_ALIGNMENT:
        case OID_802_3_XMIT_ONE_COLLISION: case OID_802_3_XMIT_MORE_COLLISIONS: u = 0; break;
        case OID_802_3_PERMANENT_ADDRESS: case OID_802_3_CURRENT_ADDRESS: return QcOidPut(buf, len, ctx->MacAddr, 6, wr, nd);
        case OID_802_3_MULTICAST_LIST: return QcOidPut(buf, len, ctx->McastList, ctx->McastCount * 6, wr, nd);
        case OID_802_3_MAXIMUM_LIST_SIZE: u = QC_MAX_MCAST; break;
        case OID_GEN_INTERRUPT_MODERATION: {
            NDIS_INTERRUPT_MODERATION_PARAMETERS im;
            NdisZeroMemory(&im, sizeof(im));
            im.Header.Type = NDIS_OBJECT_TYPE_DEFAULT;
            im.Header.Revision = NDIS_INTERRUPT_MODERATION_PARAMETERS_REVISION_1;
            im.Header.Size = NDIS_SIZEOF_INTERRUPT_MODERATION_PARAMETERS_REVISION_1;
            im.InterruptModeration = NdisInterruptModerationNotSupported;
            return QcOidPut(buf, len, &im, sizeof(im), wr, nd);
        }
        case OID_GEN_STATISTICS: {
            NDIS_STATISTICS_INFO si;
            NdisZeroMemory(&si, sizeof(si));
            si.Header.Type = NDIS_OBJECT_TYPE_DEFAULT;
            si.Header.Revision = NDIS_STATISTICS_INFO_REVISION_1;
            si.Header.Size = NDIS_SIZEOF_STATISTICS_INFO_REVISION_1;
            si.SupportedStatistics = NDIS_STATISTICS_FLAGS_VALID_DIRECTED_FRAMES_RCV | NDIS_STATISTICS_FLAGS_VALID_MULTICAST_FRAMES_RCV |
                                     NDIS_STATISTICS_FLAGS_VALID_BYTES_RCV | NDIS_STATISTICS_FLAGS_VALID_RCV_DISCARDS |
                                     NDIS_STATISTICS_FLAGS_VALID_DIRECTED_FRAMES_XMIT | NDIS_STATISTICS_FLAGS_VALID_MULTICAST_FRAMES_XMIT |
                                     NDIS_STATISTICS_FLAGS_VALID_BYTES_XMIT | NDIS_STATISTICS_FLAGS_VALID_XMIT_ERROR;
            si.ifHCInUcastPkts = ctx->RcvUcast;
            si.ifHCInMulticastPkts = ctx->RcvMcast;
            si.ifHCInOctets = ctx->RcvBytes;
            si.ifInDiscards = ctx->RxDropped;
            si.ifHCOutUcastPkts = ctx->XmitUcast;
            si.ifHCOutMulticastPkts = ctx->XmitMcast;
            si.ifHCOutOctets = ctx->XmitBytes;
            si.ifOutErrors = ctx->XmitErr;
            return QcOidPut(buf, len, &si, sizeof(si), wr, nd);
        }
        default: return NDIS_STATUS_NOT_SUPPORTED;
        }
        return QcOidPut(buf, len, &u, sizeof(u), wr, nd);
    put64:
        if (len >= sizeof(ULONG64)) return QcOidPut(buf, len, &u64, sizeof(u64), wr, nd);
        u = (ULONG)u64;
        return QcOidPut(buf, len, &u, sizeof(u), wr, nd);
    }
    if (Req->RequestType == NdisRequestSetInformation) {
        PVOID buf = Req->DATA.SET_INFORMATION.InformationBuffer;
        ULONG len = Req->DATA.SET_INFORMATION.InformationBufferLength;
        switch (Req->DATA.SET_INFORMATION.Oid) {
        case OID_GEN_CURRENT_PACKET_FILTER:
            if (len < sizeof(ULONG)) { Req->DATA.SET_INFORMATION.BytesNeeded = sizeof(ULONG); return NDIS_STATUS_INVALID_LENGTH; }
            ctx->PacketFilter = *(PULONG)buf;
            Req->DATA.SET_INFORMATION.BytesRead = sizeof(ULONG);
            return NDIS_STATUS_SUCCESS;
        case OID_GEN_CURRENT_LOOKAHEAD:
            Req->DATA.SET_INFORMATION.BytesRead = len;
            return NDIS_STATUS_SUCCESS;
        case OID_802_3_MULTICAST_LIST:
            if (len % 6 || len / 6 > QC_MAX_MCAST) return NDIS_STATUS_MULTICAST_FULL;
            RtlCopyMemory(ctx->McastList, buf, len);
            ctx->McastCount = len / 6;
            Req->DATA.SET_INFORMATION.BytesRead = len;
            return NDIS_STATUS_SUCCESS;
        default:
            return NDIS_STATUS_NOT_SUPPORTED;
        }
    }
    return NDIS_STATUS_NOT_SUPPORTED;
}

NTSTATUS DriverEntry(_In_ PDRIVER_OBJECT DriverObject, _In_ PUNICODE_STRING RegistryPath)
{
    WDF_DRIVER_CONFIG config;
    NDIS_MINIPORT_DRIVER_CHARACTERISTICS mc;
    NTSTATUS status;
    NDIS_STATUS ns;

    QcLog("---- QcProbe v0.24.4 DriverEntry (%s, KMDF %u.%u) ----", QC_WDI ? "WDI Wi-Fi miniport" : "NDIS 6.20 Ethernet miniport", 1, 15);
    QcReportShutdownMark();
    WDF_DRIVER_CONFIG_INIT(&config, WDF_NO_EVENT_CALLBACK);
    config.DriverInitFlags |= WdfDriverInitNoDispatchOverride;
    status = WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, &g_QcWdfDriver);
    QcLog("WdfDriverCreate status=0x%08X", status);
    if (!NT_SUCCESS(status)) return status;

#if QC_WDI
    NdisZeroMemory(&mc, sizeof(mc));
    mc.Header.Type = NDIS_OBJECT_TYPE_MINIPORT_DRIVER_CHARACTERISTICS;
    mc.Header.Revision = NDIS_MINIPORT_DRIVER_CHARACTERISTICS_REVISION_2;
    mc.Header.Size = NDIS_SIZEOF_MINIPORT_DRIVER_CHARACTERISTICS_REVISION_2;
    mc.MajorNdisVersion = 6;
    mc.MinorNdisVersion = 50;
    mc.MajorDriverVersion = 0;
    mc.MinorDriverVersion = 21;
    mc.OidRequestHandler = QcWdiOidRequest;
    mc.CancelOidRequestHandler = QcWdiCancelOid;
    mc.UnloadHandler = QcMpUnload;
    mc.DevicePnPEventNotifyHandler = QcMpPnp;
    mc.ShutdownHandlerEx = QcMpShutdown;
    ns = QcWdiRegister(DriverObject, RegistryPath, &mc, &g_QcNdisDriver);
    if (ns != NDIS_STATUS_SUCCESS) {
        WdfDriverMiniportUnload(g_QcWdfDriver);
        return STATUS_UNSUCCESSFUL;
    }
    return STATUS_SUCCESS;
#endif
    NdisZeroMemory(&mc, sizeof(mc));
    mc.Header.Type = NDIS_OBJECT_TYPE_MINIPORT_DRIVER_CHARACTERISTICS;
    mc.Header.Revision = NDIS_MINIPORT_DRIVER_CHARACTERISTICS_REVISION_2;
    mc.Header.Size = NDIS_SIZEOF_MINIPORT_DRIVER_CHARACTERISTICS_REVISION_2;
    mc.MajorNdisVersion = 6;
    mc.MinorNdisVersion = 20;
    mc.MajorDriverVersion = 0;
    mc.MinorDriverVersion = 19;
    mc.InitializeHandlerEx = QcMpInitialize;
    mc.HaltHandlerEx = QcMpHalt;
    mc.UnloadHandler = QcMpUnload;
    mc.PauseHandler = QcMpPause;
    mc.RestartHandler = QcMpRestart;
    mc.OidRequestHandler = QcMpOidRequest;
    mc.SendNetBufferListsHandler = QcMpSend;
    mc.ReturnNetBufferListsHandler = QcMpReturn;
    mc.CancelSendHandler = QcMpCancelSend;
    mc.DevicePnPEventNotifyHandler = QcMpPnp;
    mc.ShutdownHandlerEx = QcMpShutdown;
    mc.CancelOidRequestHandler = QcMpCancelOid;
    ns = NdisMRegisterMiniportDriver(DriverObject, RegistryPath, NULL, &mc, &g_QcNdisDriver);
    QcLog("NdisMRegisterMiniportDriver status=0x%08X", ns);
    if (ns != NDIS_STATUS_SUCCESS) {
        WdfDriverMiniportUnload(g_QcWdfDriver);
        return STATUS_UNSUCCESSFUL;
    }
    return STATUS_SUCCESS;
}
