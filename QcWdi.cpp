/*
 * QcWdi.cpp - WDI (WLAN Device Driver Interface) layer for QcProbe.
 *
 * Windows 10 Wi-Fi drivers register with NdisMRegisterWdiMiniportDriver; Microsoft's WdiWiFi.sys is the NDIS
 * miniport above us and sends WDI commands (tasks and properties) as method OIDs carrying TLV payloads.
 * This file translates those commands onto the hardware core in QcProbe.c.
 *
 * W1: adapter capabilities, open/close, port create/delete, radio state, reset, scan with BSS list indications.
 * W2: connect (association result, link state, connect complete), host-run WPA2 handshake with keys installed through
 *     SET_ADD_CIPHER_KEYS, disconnect / link-loss indications, and the WDI data path. WDI carries 802.11 MSDUs
 *     (24-byte header + LLC/SNAP); the firmware keeps ethernet encap/decap, so frames are translated here.
 *
 * Flow and field usage follow Microsoft's WDI sample (Windows-driver-samples/network/wlan/WDI).
 */

#define NDIS650_MINIPORT 1
#define NDIS_MINIPORT_DRIVER 1

extern "C" {
#include <ntddk.h>
#include <ndis.h>
#include <ntstrsafe.h>
}
#include <dot11wdi.h>
#include <wditypes.hpp>
#include <wlan\1.0\TlvGeneratorParser.hpp>
#include "QcShared.h"

#define QCW_TAG 'wdcQ'

/* ---------- C++ allocation hooks used by the TLV generator/parser ---------- */

void * __cdecl operator new(size_t Size, ULONG_PTR AllocationContext) throw()
{
    UNREFERENCED_PARAMETER(AllocationContext);
    return ExAllocatePool2(POOL_FLAG_NON_PAGED, Size ? Size : 1, QCW_TAG);
}
void * __cdecl operator new[](size_t Size, ULONG_PTR AllocationContext) throw()
{
    UNREFERENCED_PARAMETER(AllocationContext);
    return ExAllocatePool2(POOL_FLAG_NON_PAGED, Size ? Size : 1, QCW_TAG);
}
void __cdecl operator delete(void *p) { if (p) ExFreePoolWithTag(p, QCW_TAG); }
void __cdecl operator delete[](void *p) { if (p) ExFreePoolWithTag(p, QCW_TAG); }
void __cdecl operator delete(void *p, size_t) { if (p) ExFreePoolWithTag(p, QCW_TAG); }
void __cdecl operator delete[](void *p, size_t) { if (p) ExFreePoolWithTag(p, QCW_TAG); }

/* ---------- adapter state ---------- */

typedef struct _QCW_ADAPTER {
    NDIS_HANDLE                 NdisHandle;
    PVOID                       Hw;
    PNDIS_WDI_INIT_PARAMETERS   WdiInit;
    TLV_CONTEXT                 Tlv;
    UCHAR                       Mac[6];
    BOOLEAN                     Opened;
    BOOLEAN                     Suspended;        /* SET_POWER_STATE D2/D3 handled: chip reset, rebuild on D0 */
    volatile LONG               StallQueued;

    /* the one outstanding scan task (WDI serializes tasks between M1 and M4) */
    KSPIN_LOCK                  ScanLock;
    BOOLEAN                     ScanPending;
    PVOID                       ScanRequestId;
    WDI_MESSAGE_HEADER          ScanHdr;
    PQC_BSS_ENTRY               BssSnap;

    /* data path */
    NDIS_HANDLE                 DpHandle;
    NDIS_WDI_DATA_API           DpApi;

    /* connect / disconnect tasks */
    BOOLEAN                     ConnPending, DiscPending;
    PVOID                       ConnRequestId, DiscRequestId;
    WDI_MESSAGE_HEADER          ConnHdr, DiscHdr;
    WDI_PORT_ID                 PortId;
    WDI_AUTH_ALGORITHM          ConnAuth;
    WDI_CIPHER_ALGORITHM        ConnUcast, ConnMcast;
    BOOLEAN                     PeerCreated;
    UCHAR                       PeerMac[6];

    /* TX: copies of dequeued MSDUs (already translated to ethernet) waiting for the worker thread */
    KSPIN_LOCK                  TxLock;
    PUCHAR                      TxQ;              /* QCW_TXQ slots of QCW_SLOT bytes */
    ULONG                       TxQLen[256], TxQTid[256];   /* QCW_TXQ */
    volatile ULONG              TxProd, TxCons;
    BOOLEAN                     TxPaused;
    UCHAR                       TxConv[2048];
    ULONG                       TxFrames, TxDropped;
    ULONG                       TxPauseInd, TxRestartInd, TxWdogInd, TxCplReq, TxLastId;
    LONG                        TxWdogSend;       /* C_TXDATASEND at the last watchdog sample */
    ULONGLONG                   TxWdogT;          /* interrupt time (100 ns) of that sample */
    BOOLEAN                     TxWdogActive;     /* WDI sent something since the last restart */

    /* RX: preallocated NBLs handed to WDI */
    NDIS_HANDLE                 RxPool;
    PNET_BUFFER_LIST            RxNbl[256];
    PMDL                        RxMdl[256];
    PUCHAR                      RxBuf[256];
    ULONG                       RxFree[256], RxFreeN;
    KSPIN_LOCK                  RxLock;
    PNET_BUFFER_LIST            RxHead, RxTail;
    ULONG                       RxPendN;
    BOOLEAN                     RxPaused, RxStopped;
    volatile LONG               Cnt[16];          /* datapath handler call counters (handlers can run at DISPATCH: no file logging) */
    ULONG                       RxFrames, RxDropped, TxSendCalls, RxIndCalls, RxGetCalls, RxGetFrames, RxReturned;
} QCW_ADAPTER, *PQCW_ADAPTER;

enum { C_TXABORT, C_RXSTOP, C_RXFLUSH, C_RXRESTART, C_RXRESUME, C_PEERDELCONF, C_RESETPORT, C_SETOPMODE, C_DELPORT, C_PEERCFG,
       C_TXRXSTOP, C_BACKLOG, C_QINORDER, C_TALSEND, C_TXDATASEND, C_THROTTLE };
#define QCW_CNT(a, i) InterlockedIncrement(&(a)->Cnt[i])
#define QCW_TXQ   256
#define QCW_SLOT  2048
#define QCW_RXN   256
#define QCW_AP_PEER ((WDI_PEER_ID)0)

static NDIS_HANDLE g_QcwDriverHandle;

#define QCLOG QcLogX

/* ---------- indications ---------- */

/* Send a WDI indication: header (copied from the originating request when there is one) + TLV payload. */
static VOID QcwIndicate(_In_ PQCW_ADAPTER A, _In_ NDIS_STATUS Code, _In_opt_ PVOID RequestId,
                        _In_opt_ const WDI_MESSAGE_HEADER *ReqHdr, _In_ NDIS_STATUS Status,
                        _In_reads_bytes_opt_(TlvLen) const UINT8 *Tlv, _In_ ULONG TlvLen, _In_ BOOLEAN Unsolicited)
{
    ULONG total = sizeof(WDI_MESSAGE_HEADER) + TlvLen;
    PUCHAR buf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, total, QCW_TAG);
    WDI_MESSAGE_HEADER *h;
    NDIS_STATUS_INDICATION ind;
    if (buf == NULL) { QCLOG("WDI: indication 0x%08X dropped (no memory)", Code); return; }
    h = (WDI_MESSAGE_HEADER *)buf;
    if (ReqHdr) *h = *ReqHdr;
    h->Status = Status;
    if (Unsolicited) h->TransactionId = WDI_TRANSACTION_ID_UNSOLICIT;
    if (TlvLen && Tlv) RtlCopyMemory(buf + sizeof(WDI_MESSAGE_HEADER), Tlv, TlvLen);
    RtlZeroMemory(&ind, sizeof(ind));
    ind.Header.Type = NDIS_OBJECT_TYPE_STATUS_INDICATION;
    ind.Header.Revision = NDIS_STATUS_INDICATION_REVISION_1;
    ind.Header.Size = NDIS_SIZEOF_STATUS_INDICATION_REVISION_1;
    ind.SourceHandle = A->NdisHandle;
    ind.PortNumber = 0;
    ind.StatusCode = Code;
    ind.StatusBuffer = buf;
    ind.StatusBufferSize = total;
    ind.RequestId = RequestId;
    NdisMIndicateStatusEx(A->NdisHandle, &ind);
    ExFreePoolWithTag(buf, QCW_TAG);
}

/* M4: task completion */
static VOID QcwCompleteTask(_In_ PQCW_ADAPTER A, _In_ PNDIS_OID_REQUEST Req, _In_ NDIS_STATUS Code, _In_ NDIS_STATUS Status,
                            _In_reads_bytes_opt_(TlvLen) const UINT8 *Tlv, _In_ ULONG TlvLen)
{
    const WDI_MESSAGE_HEADER *hdr = (const WDI_MESSAGE_HEADER *)Req->DATA.METHOD_INFORMATION.InformationBuffer;
    QcwIndicate(A, Code, Req->RequestId, hdr, Status, Tlv, TlvLen, FALSE);
}

/* ---------- adapter capabilities ---------- */

static WDI_CHANNEL_MAPPING_ENTRY g_QcwCh24[] = {
    { 1, 2412 }, { 2, 2417 }, { 3, 2422 }, { 4, 2427 }, { 5, 2432 }, { 6, 2437 }, { 7, 2442 },
    { 8, 2447 }, { 9, 2452 }, { 10, 2457 }, { 11, 2462 }, { 12, 2467 }, { 13, 2472 },
};
static WDI_CHANNEL_MAPPING_ENTRY g_QcwCh5[] = {
    { 36, 5180 }, { 40, 5200 }, { 44, 5220 }, { 48, 5240 }, { 52, 5260 }, { 56, 5280 }, { 60, 5300 }, { 64, 5320 },
    { 100, 5500 }, { 104, 5520 }, { 108, 5540 }, { 112, 5560 }, { 116, 5580 }, { 120, 5600 }, { 124, 5620 },
    { 128, 5640 }, { 132, 5660 }, { 136, 5680 }, { 140, 5700 }, { 144, 5720 },
    { 149, 5745 }, { 153, 5765 }, { 157, 5785 }, { 161, 5805 }, { 165, 5825 },
};
static UINT32 g_QcwWidth24[] = { 20, 40 };
static UINT32 g_QcwWidth5[] = { 20, 40, 80 };
/* one PHY list shared by both bands, as Microsoft's WDI sample builds it: 2.4 GHz entries first, then 5 GHz;
   PhyInfo carries one entry per element of this list, in the same order */
static WDI_PHY_TYPE g_QcwPhyList[6] = { WDI_PHY_TYPE_HT, WDI_PHY_TYPE_ERP, WDI_PHY_TYPE_HRDSSS,
                                        WDI_PHY_TYPE_VHT, WDI_PHY_TYPE_HT, WDI_PHY_TYPE_OFDM };
static UINT32 g_QcwTxPower[] = { 10, 20 };

/* data rates in units of 500 kbps; HT/VHT values are the ones Microsoft's WDI sample reports */
static const UINT16 g_QcwRatesDsss[] = { 2, 4, 11, 22 };
static const UINT16 g_QcwRatesErp[] = { 2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108 };
static const UINT16 g_QcwRatesOfdm[] = { 12, 18, 24, 36, 48, 72, 96, 108 };
static const UINT16 g_QcwRatesHt[] = { 30, 60, 90, 120, 180, 240, 270, 300, 360, 480, 600, 720, 900, 960, 1200 };
static const UINT16 g_QcwRatesVht[] = { 65, 130, 195, 260, 390, 520, 585, 650, 780, 867, 1300, 1560, 1734 };
static CHAR g_QcwFwVersion[] = "QcProbe-WCN785x";

static NDIS_STATUS QcwGetAdapterCaps(_In_ PQCW_ADAPTER A, _Inout_ PNDIS_OID_REQUEST Req)
{
    WDI_GET_ADAPTER_CAPABILITIES_PARAMETERS caps;
    WDI_BAND_INFO_CONTAINER bands[2];
    WDI_PHY_INFO_CONTAINER phys[6];
    UINT8 *out = NULL;
    ULONG len = 0, i, k;
    NDIS_STATUS st;
    PUCHAR info = (PUCHAR)Req->DATA.METHOD_INFORMATION.InformationBuffer;
    WDI_ALGO_PAIRS ucast[2], mcast[2];
    WDI_DATA_RATE_LIST rates[6][15];
    static const UINT16 *rateTab[6] = { g_QcwRatesHt, g_QcwRatesErp, g_QcwRatesDsss, g_QcwRatesVht, g_QcwRatesHt, g_QcwRatesOfdm };
    static const ULONG rateCnt[6] = { ARRAYSIZE(g_QcwRatesHt), ARRAYSIZE(g_QcwRatesErp), ARRAYSIZE(g_QcwRatesDsss),
                                      ARRAYSIZE(g_QcwRatesVht), ARRAYSIZE(g_QcwRatesHt), ARRAYSIZE(g_QcwRatesOfdm) };

    ucast[0].AuthAlgorithm = WDI_AUTH_ALGO_80211_OPEN; ucast[0].CipherAlgorithm = WDI_CIPHER_ALGO_NONE;
    ucast[1].AuthAlgorithm = WDI_AUTH_ALGO_RSNA_PSK;   ucast[1].CipherAlgorithm = WDI_CIPHER_ALGO_CCMP;
    mcast[0] = ucast[0]; mcast[1] = ucast[1];
    for (i = 0; i < 6; i++)
        for (k = 0; k < rateCnt[i]; k++) { rates[i][k].DataRateFlag = WDI_DATA_RATE_RX_RATE | WDI_DATA_RATE_TX_RATE; rates[i][k].DataRateValue = rateTab[i][k]; }

    /* communication */
    caps.Optional.CommunicationAttributes_IsPresent = TRUE;
    caps.CommunicationAttributes.Optional.CommunicationCapabilities_IsPresent = TRUE;
    caps.CommunicationAttributes.CommunicationCapabilities.MaxCommandSize = 0x800;   /* sample value */

    /* interface */
    RtlZeroMemory(&caps.InterfaceAttributes.InterfaceCapabilities, sizeof(caps.InterfaceAttributes.InterfaceCapabilities));
    caps.InterfaceAttributes.InterfaceCapabilities.MTUSize = 1500;
    caps.InterfaceAttributes.InterfaceCapabilities.MaxMultiCastListSize = 32;
    caps.InterfaceAttributes.InterfaceCapabilities.BackFillSize = 8;
    RtlCopyMemory(caps.InterfaceAttributes.InterfaceCapabilities.Address.Address, A->Mac, 6);
    caps.InterfaceAttributes.InterfaceCapabilities.MaxTxRate = 866700;   /* kbps */
    caps.InterfaceAttributes.InterfaceCapabilities.MaxRxRate = 866700;
    caps.InterfaceAttributes.InterfaceCapabilities.HardwareRadioState = TRUE;
    caps.InterfaceAttributes.InterfaceCapabilities.SoftwareRadioState = TRUE;
    caps.InterfaceAttributes.InterfaceCapabilities.SupportPLR = FALSE;
    caps.InterfaceAttributes.InterfaceCapabilities.SupportFLR = FALSE;
    caps.InterfaceAttributes.InterfaceCapabilities.ActionFramesSupported = FALSE;
    caps.InterfaceAttributes.InterfaceCapabilities.NumRxStreams = 2;
    caps.InterfaceAttributes.InterfaceCapabilities.NumTxStreams = 2;
    caps.InterfaceAttributes.InterfaceCapabilities.NumChannels = 1;
    caps.InterfaceAttributes.InterfaceCapabilities.BluetoothCoexistenceSupport = WDI_BLUETOOTH_COEXISTENCE_UNKNOWN;
    caps.InterfaceAttributes.InterfaceCapabilities.SupportsNonWdiOidRequests = FALSE;
    caps.InterfaceAttributes.FirmwareVersion.ElementCount = sizeof(g_QcwFwVersion);
    caps.InterfaceAttributes.FirmwareVersion.pElements = g_QcwFwVersion;

    /* station */
    RtlZeroMemory(&caps.StationAttributes.StationCapabilities, sizeof(caps.StationAttributes.StationCapabilities));
    caps.StationAttributes.StationCapabilities.ScanSSIDListSize = 4;
    caps.StationAttributes.StationCapabilities.DesiredBSSIDListSize = 8;
    caps.StationAttributes.StationCapabilities.DesiredSSIDListSize = 1;
    caps.StationAttributes.StationCapabilities.PrivacyExemptionListSize = 32;
    caps.StationAttributes.StationCapabilities.KeyMappingTableSize = 32;
    caps.StationAttributes.StationCapabilities.DefaultKeyTableSize = 4;
    caps.StationAttributes.StationCapabilities.WEPKeyValueMaxLength = 13;
    caps.StationAttributes.StationCapabilities.MaxNumPerSTA = 32;
    caps.StationAttributes.StationCapabilities.SupportedQOSFlags = 0;
    caps.StationAttributes.StationCapabilities.HostFIPSModeImplemented = FALSE;
    caps.StationAttributes.StationCapabilities.MFPCapable = FALSE;
    caps.StationAttributes.StationCapabilities.AutoPowerSaveMode = FALSE;
    caps.StationAttributes.StationCapabilities.BSSListCachemanagement = FALSE;
    caps.StationAttributes.StationCapabilities.ConnectBSSSelectionOverride = FALSE;
    caps.StationAttributes.StationCapabilities.uMaxNetworkOffloadListSize = 0;
    caps.StationAttributes.Optional.UnicastAlgorithms_IsPresent = TRUE;
    caps.StationAttributes.UnicastAlgorithms.ElementCount = 2;
    caps.StationAttributes.UnicastAlgorithms.pElements = ucast;
    caps.StationAttributes.Optional.MulticastDataAlgorithms_IsPresent = TRUE;
    caps.StationAttributes.MulticastDataAlgorithms.ElementCount = 2;
    caps.StationAttributes.MulticastDataAlgorithms.pElements = mcast;

    /* virtualization: one station port (Microsoft's WDI sample always reports this block) */
    caps.Optional.VirtualizationAttributes_IsPresent = TRUE;
    caps.VirtualizationAttributes.VirtualizationCapabilities.ExtSTACount = 1;
    caps.VirtualizationAttributes.VirtualizationCapabilities.WiFiDirectGroupCount = 0;
    caps.VirtualizationAttributes.VirtualizationCapabilities.APCount = 0;
    caps.VirtualizationAttributes.VirtualizationCapabilities.SimultaneousGoCount = 0;
    caps.VirtualizationAttributes.VirtualizationCapabilities.SimultaneousMultiChannelOperationLimit = 1;
    caps.VirtualizationAttributes.VirtualizationCapabilities.SimultaneousSTAWFDClientCount = 1;

    /* data path */
    caps.Optional.DatapathAttributes_IsPresent = TRUE;
    caps.DatapathAttributes.Optional.DataPathCapabilities_IsPresent = TRUE;
    RtlZeroMemory(&caps.DatapathAttributes.DataPathCapabilities, sizeof(caps.DatapathAttributes.DataPathCapabilities));
    caps.DatapathAttributes.DataPathCapabilities.InterconnectType = WDI_INTERCONNECT_MEMORY_MAPPED;
    caps.DatapathAttributes.DataPathCapabilities.MaxNumPeers = 4;
    caps.DatapathAttributes.DataPathCapabilities.TxTargetPriorityQueueing = TRUE;   /* port queuing, as Microsoft's sample; no per-peer PEER_CREATE pause */
    caps.DatapathAttributes.DataPathCapabilities.TxMaxScatterGatherElementsPerFrame = 0xFF;
    /* TRUE: WDI sets bTxCompleteRequired on the frames it wants a TxSendCompleteIndication for; all others are
       send-completed to NDIS on TxTransferCompleteIndication. With FALSE, wdiwifi!CTxMgr::TxTransferCompleteInd
       holds EVERY frame for a send-complete (it tests this byte, offset 8 of WDI_DATAPATH_CAPABILITIES), and we
       send-complete only flagged frames: no NBL went back to NDIS, the 16-bit frame-ID bitmap
       (CFrameIdLookupTable) filled after 65536 frames and TX stopped for good (v0.23.0/v0.23.1). */
    caps.DatapathAttributes.DataPathCapabilities.TxExplicitSendCompleteFlagRequired = TRUE;
    caps.DatapathAttributes.DataPathCapabilities.TxMinEffectiveFrameSize = 0;
    caps.DatapathAttributes.DataPathCapabilities.TxFrameSizeGranularity = 1;
    caps.DatapathAttributes.DataPathCapabilities.RxTxForwarding = FALSE;
    caps.DatapathAttributes.DataPathCapabilities.RxMaxThroughput = 867;

    /* bands */
    bands[0].BandCapabilities.BandID = WDI_BAND_ID_2400;
    bands[0].BandCapabilities.BandState = TRUE;
    bands[0].ValidPhyTypes.ElementCount = 3;
    bands[0].ValidPhyTypes.pElements = &g_QcwPhyList[0];
    bands[0].ValidChannelTypes.ElementCount = ARRAYSIZE(g_QcwCh24);
    bands[0].ValidChannelTypes.pElements = g_QcwCh24;
    bands[0].ChannelWidthList.ElementCount = ARRAYSIZE(g_QcwWidth24);
    bands[0].ChannelWidthList.pElements = g_QcwWidth24;
    bands[1].BandCapabilities.BandID = WDI_BAND_ID_5000;
    bands[1].BandCapabilities.BandState = TRUE;
    bands[1].ValidPhyTypes.ElementCount = 3;
    bands[1].ValidPhyTypes.pElements = &g_QcwPhyList[3];
    bands[1].ValidChannelTypes.ElementCount = ARRAYSIZE(g_QcwCh5);
    bands[1].ValidChannelTypes.pElements = g_QcwCh5;
    bands[1].ChannelWidthList.ElementCount = ARRAYSIZE(g_QcwWidth5);
    bands[1].ChannelWidthList.pElements = g_QcwWidth5;
    caps.Optional.BandInfo_IsPresent = TRUE;
    caps.BandInfo.ElementCount = 2;
    caps.BandInfo.pElements = bands;

    /* PHYs */
    for (i = 0; i < 6; i++) {
        phys[i].PhyCapabilities.PhyType = g_QcwPhyList[i];
        phys[i].PhyCapabilities.SupportsCFPoll = FALSE;
        phys[i].PhyCapabilities.MPDUMaxLength = 1500;
        phys[i].PhyCapabilities.TemperatureClass = dot11_temp_type_unknown;
        phys[i].PhyCapabilities.DiversitySupport = dot11_diversity_support_dynamic;
        phys[i].TxPowerLevelList.ElementCount = ARRAYSIZE(g_QcwTxPower);
        phys[i].TxPowerLevelList.pElements = g_QcwTxPower;
    }
    for (i = 0; i < 6; i++) { phys[i].DataRateList.ElementCount = rateCnt[i]; phys[i].DataRateList.pElements = rates[i]; }
    caps.Optional.PhyInfo_IsPresent = TRUE;
    caps.PhyInfo.ElementCount = 6;
    caps.PhyInfo.pElements = phys;

    /* power management: no wake-on-WLAN */
    caps.Optional.PmCapabilities_IsPresent = TRUE;
    RtlZeroMemory(&caps.PmCapabilities, sizeof(caps.PmCapabilities));
    caps.PmCapabilities.MinMagicPacketWakeUp = NdisDeviceStateUnspecified;
    caps.PmCapabilities.MinPatternWakeUp = NdisDeviceStateUnspecified;
    caps.PmCapabilities.MinLinkChangeWakeUp = NdisDeviceStateUnspecified;

    /* WDI_TLV_OS_POWER_MANAGEMENT_FEATURES: required in the response since WDI 1.1.6 (Windows 10 1803) */
    caps.Optional.OsPowerMgmtFeatures_IsPresent = TRUE;
    caps.OsPowerMgmtFeatures.EnableFlags = WDI_OS_POWER_MANAGEMENT_NONE;

    st = GenerateWdiGetAdapterCapabilities(&caps, 0, &A->Tlv, &len, &out);
    /* the arrays above point at static/stack storage: keep the destructors from freeing them */
    caps.BandInfo.ElementCount = 0; caps.BandInfo.pElements = NULL;
    caps.PhyInfo.ElementCount = 0; caps.PhyInfo.pElements = NULL;
    for (i = 0; i < 2; i++) {
        bands[i].ValidPhyTypes.pElements = NULL; bands[i].ValidPhyTypes.ElementCount = 0;
        bands[i].ValidChannelTypes.pElements = NULL; bands[i].ValidChannelTypes.ElementCount = 0;
        bands[i].ChannelWidthList.pElements = NULL; bands[i].ChannelWidthList.ElementCount = 0;
    }
    for (i = 0; i < 6; i++) {
        phys[i].TxPowerLevelList.pElements = NULL; phys[i].TxPowerLevelList.ElementCount = 0;
        phys[i].DataRateList.pElements = NULL; phys[i].DataRateList.ElementCount = 0;
    }
    caps.StationAttributes.UnicastAlgorithms.pElements = NULL; caps.StationAttributes.UnicastAlgorithms.ElementCount = 0;
    caps.StationAttributes.MulticastDataAlgorithms.pElements = NULL; caps.StationAttributes.MulticastDataAlgorithms.ElementCount = 0;
    caps.InterfaceAttributes.FirmwareVersion.pElements = NULL; caps.InterfaceAttributes.FirmwareVersion.ElementCount = 0;

    if (st != NDIS_STATUS_SUCCESS) { QCLOG("WDI: GenerateWdiGetAdapterCapabilities failed 0x%08X", st); return st; }
    if (Req->DATA.METHOD_INFORMATION.OutputBufferLength >= len + sizeof(WDI_MESSAGE_HEADER)) {
        RtlCopyMemory(info + sizeof(WDI_MESSAGE_HEADER), out, len);
        Req->DATA.METHOD_INFORMATION.BytesWritten = sizeof(WDI_MESSAGE_HEADER) + len;
        st = NDIS_STATUS_SUCCESS;
    } else {
        Req->DATA.METHOD_INFORMATION.BytesNeeded = sizeof(WDI_MESSAGE_HEADER) + len;
        st = NDIS_STATUS_BUFFER_TOO_SHORT;
    }
    QCLOG("WDI: GET_ADAPTER_CAPABILITIES -> %lu TLV bytes, status 0x%08X", len, st);
    FreeGenerated(out);
    return st;
}

/* OID_WDI_GET_STATISTICS (property, completes inline): one MAC entry for the AP peer and one PHY entry */
static NDIS_STATUS QcwGetStatistics(_In_ PQCW_ADAPTER A, _Inout_ PNDIS_OID_REQUEST Req)
{
    WDI_GET_STATISTICS_PARAMETERS p;
    WDI_MAC_STATISTICS_CONTAINER mac;
    WDI_PHY_STATISTICS_CONTAINER phy;
    QC_STATS s;
    UINT8 *out = NULL;
    ULONG len = 0;
    NDIS_STATUS st;
    PUCHAR info = (PUCHAR)Req->DATA.METHOD_INFORMATION.InformationBuffer;
    static LONG logged;

    if (A->Hw) QcWdiGetStats(A->Hw, &s); else RtlZeroMemory(&s, sizeof(s));
    RtlCopyMemory(mac.MACAddress.Address, s.Bssid, 6);
    mac.TransmittedFrameCount = s.TxOk;
    mac.ReceivedFrameCount = s.RxOk;
    mac.DecryptSuccessCount = s.RxDecrypted;
    phy.PhyType = (s.ChanFreq && s.ChanFreq < 3000) ? WDI_PHY_TYPE_HT : WDI_PHY_TYPE_VHT;
    phy.TransmittedFrameCount = s.TxOk;
    phy.GroupTransmittedFrameCount = s.TxMcast;
    phy.FailedCount = s.TxFailed + s.TxErr;
    phy.ReceivedFrameCount = s.RxOk;
    phy.GroupReceivedFrameCount = s.RxMcast;
    phy.TransmittedFragmentCount = s.TxOk - (s.TxOk >= s.TxFailed ? s.TxFailed : 0);
    phy.ReceivedFragmentCount = s.RxOk;
    /* the generator rejects an empty MAC list (0xC0010015 when not joined): always send one entry (zero BSSID when idle) */
    p.PeerMACStatistics.SimpleAssign(&mac, 1);
    p.PhyStatistics.SimpleAssign(&phy, 1);
    st = GenerateWdiGetStatisticsFromIhv(&p, 0, &A->Tlv, &len, &out);
    /* stack storage: keep the destructors from freeing it */
    p.PeerMACStatistics.ElementCount = 0; p.PeerMACStatistics.pElements = NULL;
    p.PhyStatistics.ElementCount = 0; p.PhyStatistics.pElements = NULL;
    if (st != NDIS_STATUS_SUCCESS) { QCLOG("WDI: GenerateWdiGetStatisticsFromIhv failed 0x%08X", st); return st; }
    if (Req->DATA.METHOD_INFORMATION.OutputBufferLength >= len + sizeof(WDI_MESSAGE_HEADER)) {
        RtlCopyMemory(info + sizeof(WDI_MESSAGE_HEADER), out, len);
        Req->DATA.METHOD_INFORMATION.BytesWritten = sizeof(WDI_MESSAGE_HEADER) + len;
    } else {
        Req->DATA.METHOD_INFORMATION.BytesNeeded = sizeof(WDI_MESSAGE_HEADER) + len;
        st = NDIS_STATUS_BUFFER_TOO_SHORT;
    }
    if (InterlockedIncrement(&logged) <= 2)
        QCLOG("WDI: GET_STATISTICS -> %lu TLV bytes, status 0x%08X (tx %I64u rx %I64u fail %I64u)", len, st, s.TxOk, s.RxOk, phy.FailedCount);
    FreeGenerated(out);
    return st;
}

/* ---------- power ---------- */

/* runs shortly after the D0 SET_POWER_STATE completed: WDI's set-power job must be done before the indication */
static VOID QcwStallWorkItem(_In_ PVOID Ctx, _In_ NDIS_HANDLE WorkItem)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)Ctx;
    LARGE_INTEGER d;
    d.QuadPart = -10000LL * 300;
    KeDelayExecutionThread(KernelMode, FALSE, &d);
    QcWdiOnScanDone(A, FALSE);                     /* fail any scan task still open, so the recovery job is not queued behind it */
    QCLOG("WDI: resume - indicating FIRMWARE_STALLED so WDI rebuilds the adapter (Halt + Initialize)");
    {
        WDI_MESSAGE_HEADER h;                      /* adapter-scoped indication */
        RtlZeroMemory(&h, sizeof(h));
        h.PortId = WDI_PORT_ID_ADAPTER;
        QcwIndicate(A, NDIS_STATUS_WDI_INDICATION_FIRMWARE_STALLED, NULL, &h, NDIS_STATUS_SUCCESS, NULL, 0, TRUE);
    }
    NdisFreeIoWorkItem(WorkItem);
}

/* OID_WDI_SET_POWER_STATE (adapter property; "set power commands cannot fail"). WDI_TLV_POWER_STATE: 1 = D0, 3 = D2, 4 = D3. */
static NDIS_STATUS QcwSetPowerState(_In_ PQCW_ADAPTER A, _In_ PNDIS_OID_REQUEST Req)
{
    PUCHAR info = (PUCHAR)Req->DATA.METHOD_INFORMATION.InformationBuffer;
    ULONG inLen = Req->DATA.METHOD_INFORMATION.InputBufferLength, state = 0, wake = 0, why = 0;
    WDI_SET_POWER_PARAMETERS p;
    if (ParseWdiSetPowerState(inLen - sizeof(WDI_MESSAGE_HEADER), info + sizeof(WDI_MESSAGE_HEADER), &A->Tlv, &p) == NDIS_STATUS_SUCCESS) {
        state = p.PowerState;
        wake = p.Optional.WakeEventMask_IsPresent;
        why = p.Optional.SetPowerDxReason_IsPresent ? (ULONG)p.SetPowerDxReason : 0;
        CleanupParsedWdiSetPowerState(&p);
    }
    QCLOG("WDI: SET_POWER_STATE %lu (%s), wake events %s, dx reason %lu", state,
          state == 1 ? "D0" : state == 3 ? "D2" : state == 4 ? "D3" : "?", wake ? "armed" : "none", why);
    if (state == 3 || state == 4) {
        if (!A->Suspended) {
            if (A->Hw) QcWdiSuspend(A->Hw);
            A->Suspended = TRUE;
        }
    } else if (state == 1 && A->Suspended) {
        NDIS_HANDLE wi = NdisAllocateIoWorkItem(A->NdisHandle);
        if (wi && InterlockedExchange(&A->StallQueued, 1) == 0) NdisQueueIoWorkItem(wi, QcwStallWorkItem, A);
        else if (wi) NdisFreeIoWorkItem(wi);
        if (wi == NULL) QCLOG("WDI: resume - work item allocation failed, adapter stays down");
    }
    return NDIS_STATUS_SUCCESS;
}

/* ---------- tasks ---------- */

static VOID QcwTaskCreatePort(_In_ PQCW_ADAPTER A, _In_ PNDIS_OID_REQUEST Req)
{
    PUCHAR info = (PUCHAR)Req->DATA.METHOD_INFORMATION.InformationBuffer;
    ULONG inLen = Req->DATA.METHOD_INFORMATION.InputBufferLength;
    WDI_TASK_CREATE_PORT_PARAMETERS p;
    WDI_INDICATION_CREATE_PORT_COMPLETE_PARAMETERS c;
    UINT8 *out = NULL;
    ULONG len = 0;
    NDIS_STATUS st = NDIS_STATUS_SUCCESS;
    UINT32 portNo = 0;
    if (inLen > sizeof(WDI_MESSAGE_HEADER)) {
        st = ParseWdiTaskCreatePort(inLen - sizeof(WDI_MESSAGE_HEADER), info + sizeof(WDI_MESSAGE_HEADER), &A->Tlv, &p);
        if (st == NDIS_STATUS_SUCCESS) {
            portNo = p.CreatePortParameters.NdisPortNumber;
            QCLOG("WDI: CREATE_PORT opmode 0x%X ndis port %lu", p.CreatePortParameters.OpModeMask, portNo);
            CleanupParsedWdiTaskCreatePort(&p);
        }
    }
    RtlCopyMemory(c.PortAttributes.MacAddress.Address, A->Mac, 6);
    c.PortAttributes.PortNumber = (UINT16)portNo;
    if (st == NDIS_STATUS_SUCCESS) st = GenerateWdiIndicationCreatePortComplete(&c, 0, &A->Tlv, &len, &out);
    QcwCompleteTask(A, Req, NDIS_STATUS_WDI_INDICATION_CREATE_PORT_COMPLETE, st, out, len);
    if (out) FreeGenerated(out);
}

static VOID QcwTaskScan(_In_ PQCW_ADAPTER A, _In_ PNDIS_OID_REQUEST Req)
{
    KIRQL irql;
    BOOLEAN busy;
    KeAcquireSpinLock(&A->ScanLock, &irql);
    busy = A->ScanPending;
    if (!busy) {
        A->ScanPending = TRUE;
        A->ScanRequestId = Req->RequestId;
        A->ScanHdr = *(const WDI_MESSAGE_HEADER *)Req->DATA.METHOD_INFORMATION.InformationBuffer;
    }
    KeReleaseSpinLock(&A->ScanLock, irql);
    if (busy) {
        QcwCompleteTask(A, Req, NDIS_STATUS_WDI_INDICATION_SCAN_COMPLETE, NDIS_STATUS_REQUEST_ABORTED, NULL, 0);
        return;
    }
    QCLOG("WDI: TASK_SCAN accepted (transaction %lu)", A->ScanHdr.TransactionId);
    /* suspended: the worker is stopped and the chip is reset, so the scan would never complete and WDI's
       FIRMWARE_STALLED recovery would queue behind it (seen: a 30 s stall between the indication and Halt) */
    if (A->Hw == NULL || A->Suspended) { QcWdiOnScanDone(A, FALSE); return; }
    QcWdiRequestScan(A->Hw);
}

/* called by the worker thread in QcProbe.c when the firmware scan is over */
extern "C" VOID QcWdiOnScanDone(_In_ PVOID WdiAdapter, _In_ BOOLEAN Ok)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)WdiAdapter;
    KIRQL irql;
    BOOLEAN pending;
    PVOID reqId;
    WDI_MESSAGE_HEADER hdr;
    ULONG n, i, sent = 0;
    LARGE_INTEGER now;
    KeAcquireSpinLock(&A->ScanLock, &irql);
    pending = A->ScanPending;
    reqId = A->ScanRequestId;
    hdr = A->ScanHdr;
    KeReleaseSpinLock(&A->ScanLock, irql);
    if (!pending) return;
    n = (A->BssSnap != NULL && A->Hw != NULL) ? QcWdiSnapshotBss(A->Hw, A->BssSnap, QC_MAX_BSS) : 0;
    KeQuerySystemTime(&now);
    for (i = 0; i < n; i++) {
        PQC_BSS_ENTRY b = &A->BssSnap[i];
        WDI_INDICATION_BSS_ENTRY_LIST_PARAMETERS p;
        WDI_BSS_ENTRY_CONTAINER e;
        UINT8 *out = NULL;
        ULONG len = 0;
        NDIS_STATUS st;
        if (b->Len <= 24 + 12) continue;
        RtlCopyMemory(e.BSSID.Address, b->Bssid, 6);
        if (b->IsProbe) {
            e.Optional.ProbeResponseFrame_IsPresent = TRUE;
            e.ProbeResponseFrame.ElementCount = b->Len - 24;           /* frame body: fixed fields + IEs */
            e.ProbeResponseFrame.pElements = b->Frame + 24;
        } else {
            e.Optional.BeaconFrame_IsPresent = TRUE;
            e.BeaconFrame.ElementCount = b->Len - 24;
            e.BeaconFrame.pElements = b->Frame + 24;
        }
        e.SignalInfo.RSSI = b->Rssi;
        e.SignalInfo.LinkQuality = (UINT32)(b->Rssi >= -50 ? 100 : (b->Rssi <= -100 ? 0 : 2 * (b->Rssi + 100)));
        if (b->Freq < 3000) {
            e.ChannelInfo.BandId = WDI_BAND_ID_2400;
            e.ChannelInfo.ChannelNumber = (b->Freq == 2484) ? 14 : (b->Freq - 2407) / 5;
        } else {
            e.ChannelInfo.BandId = WDI_BAND_ID_5000;
            e.ChannelInfo.ChannelNumber = (b->Freq - 5000) / 5;
        }
        e.Optional.EntryAgeInfo_IsPresent = TRUE;
        e.EntryAgeInfo.HostTimeStamp = (UINT64)b->Time;
        e.EntryAgeInfo.CachedInformation = FALSE;
        p.Optional.DeviceDescriptor_IsPresent = TRUE;
        p.DeviceDescriptor.ElementCount = 1;
        p.DeviceDescriptor.pElements = &e;
        st = GenerateWdiIndicationBssEntryList(&p, 0, &A->Tlv, &len, &out);
        p.DeviceDescriptor.ElementCount = 0; p.DeviceDescriptor.pElements = NULL;
        e.ProbeResponseFrame.ElementCount = 0; e.ProbeResponseFrame.pElements = NULL;
        e.BeaconFrame.ElementCount = 0; e.BeaconFrame.pElements = NULL;
        if (st != NDIS_STATUS_SUCCESS) { QCLOG("WDI: GenerateWdiIndicationBssEntryList failed 0x%08X", st); continue; }
        QcwIndicate(A, NDIS_STATUS_WDI_INDICATION_BSS_ENTRY_LIST, reqId, &hdr, NDIS_STATUS_SUCCESS, out, len, TRUE);
        FreeGenerated(out);
        sent++;
    }
    KeAcquireSpinLock(&A->ScanLock, &irql);
    A->ScanPending = FALSE;
    KeReleaseSpinLock(&A->ScanLock, irql);
    QCLOG("WDI: scan %s, %lu BSS entries indicated", Ok ? "complete" : "failed", sent);
    QcwIndicate(A, NDIS_STATUS_WDI_INDICATION_SCAN_COMPLETE, reqId, &hdr, Ok ? NDIS_STATUS_SUCCESS : NDIS_STATUS_FAILURE, NULL, 0, FALSE);
}


/* ---------- connect / disconnect / keys ---------- */

static ULONG QcwChanToFreq(UINT32 ch, UINT32 band)
{
    if (band == WDI_BAND_ID_2400) return ch == 14 ? 2484 : 2407 + 5 * ch;
    return 5000 + 5 * ch;
}

static VOID QcwTaskConnect(_In_ PQCW_ADAPTER A, _In_ PNDIS_OID_REQUEST Req)
{
    PUCHAR info = (PUCHAR)Req->DATA.METHOD_INFORMATION.InformationBuffer;
    ULONG inLen = Req->DATA.METHOD_INFORMATION.InputBufferLength;
    const WDI_MESSAGE_HEADER *hdr = (const WDI_MESSAGE_HEADER *)info;
    WDI_TASK_CONNECT_PARAMETERS p;
    PQC_CONNECT_REQ cr = NULL;
    NDIS_STATUS st;
    WDI_CONNECT_BSS_ENTRY_CONTAINER *e;
    const UINT8 *body = NULL;
    ULONG bodyLen = 0;
    BOOLEAN probe = FALSE;

    st = ParseWdiTaskConnect(inLen - sizeof(WDI_MESSAGE_HEADER), info + sizeof(WDI_MESSAGE_HEADER), &A->Tlv, &p);
    if (st != NDIS_STATUS_SUCCESS) {
        QCLOG("WDI: CONNECT parse failed 0x%08X", st);
        QcwCompleteTask(A, Req, NDIS_STATUS_WDI_INDICATION_CONNECT_COMPLETE, st, NULL, 0);
        return;
    }
    if (p.PreferredBSSEntryList.ElementCount == 0 || A->Hw == NULL ||
        (cr = (PQC_CONNECT_REQ)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(QC_CONNECT_REQ), QCW_TAG)) == NULL) {
        QCLOG("WDI: CONNECT with %lu candidate BSS entries - cannot start", p.PreferredBSSEntryList.ElementCount);
        CleanupParsedWdiTaskConnect(&p);
        QcwCompleteTask(A, Req, NDIS_STATUS_WDI_INDICATION_CONNECT_COMPLETE, NDIS_STATUS_FAILURE, NULL, 0);
        return;
    }
    e = &p.PreferredBSSEntryList.pElements[0];
    RtlCopyMemory(cr->Bssid, e->BSSID.Address, 6);
    if (p.ConnectParameters.SSIDList.ElementCount) {
        cr->SsidLen = p.ConnectParameters.SSIDList.pElements[0].ElementCount;
        if (cr->SsidLen > 32) cr->SsidLen = 32;
        RtlCopyMemory(cr->Ssid, p.ConnectParameters.SSIDList.pElements[0].pElements, cr->SsidLen);
    }
    cr->Freq = QcwChanToFreq(e->ChannelInfo.ChannelNumber, e->ChannelInfo.BandId);
    cr->Rssi = e->SignalInfo.RSSI;
    if (e->Optional.ProbeResponseFrame_IsPresent && e->ProbeResponseFrame.ElementCount) {
        body = e->ProbeResponseFrame.pElements; bodyLen = e->ProbeResponseFrame.ElementCount; probe = TRUE;
    } else if (e->Optional.BeaconFrame_IsPresent && e->BeaconFrame.ElementCount) {
        body = e->BeaconFrame.pElements; bodyLen = e->BeaconFrame.ElementCount;
    }
    if (body) {                                          /* rebuild a full frame: 24-byte header + body */
        if (bodyLen > QC_BSS_FRAME_MAX - 24) bodyLen = QC_BSS_FRAME_MAX - 24;
        RtlZeroMemory(cr->Frame, 24);
        cr->Frame[0] = probe ? 0x50 : 0x80;
        RtlFillMemory(cr->Frame + 4, 6, 0xFF);
        RtlCopyMemory(cr->Frame + 10, cr->Bssid, 6);
        RtlCopyMemory(cr->Frame + 16, cr->Bssid, 6);
        RtlCopyMemory(cr->Frame + 24, body, bodyLen);
        cr->FrameLen = 24 + bodyLen;
    }
    A->ConnAuth = p.ConnectParameters.AuthenticationAlgorithms.ElementCount ? p.ConnectParameters.AuthenticationAlgorithms.pElements[0] : WDI_AUTH_ALGO_80211_OPEN;
    A->ConnUcast = p.ConnectParameters.UnicastCipherAlgorithms.ElementCount ? p.ConnectParameters.UnicastCipherAlgorithms.pElements[0] : WDI_CIPHER_ALGO_NONE;
    A->ConnMcast = p.ConnectParameters.MulticastCipherAlgorithms.ElementCount ? p.ConnectParameters.MulticastCipherAlgorithms.pElements[0] : WDI_CIPHER_ALGO_NONE;
    QCLOG("WDI: CONNECT \"%.*s\" %02X:%02X:%02X:%02X:%02X:%02X ch %lu (%lu MHz) auth %lu ucast 0x%X mcast 0x%X, %lu candidates, port %u",
          (int)cr->SsidLen, cr->Ssid, cr->Bssid[0], cr->Bssid[1], cr->Bssid[2], cr->Bssid[3], cr->Bssid[4], cr->Bssid[5],
          e->ChannelInfo.ChannelNumber, cr->Freq, (ULONG)A->ConnAuth, (ULONG)A->ConnUcast, (ULONG)A->ConnMcast,
          p.PreferredBSSEntryList.ElementCount, hdr->PortId);
    CleanupParsedWdiTaskConnect(&p);
    A->PortId = hdr->PortId;
    A->ConnHdr = *hdr;
    A->ConnRequestId = Req->RequestId;
    A->ConnPending = TRUE;
    QcWdiRequestConnect(A->Hw, cr);
    ExFreePoolWithTag(cr, QCW_TAG);
}

static VOID QcwIndicateUnsolicited(_In_ PQCW_ADAPTER A, _In_ NDIS_STATUS Code, _In_ PVOID RequestId,
                                   _In_reads_bytes_opt_(TlvLen) const UINT8 *Tlv, _In_ ULONG TlvLen)
{
    WDI_MESSAGE_HEADER h;
    RtlZeroMemory(&h, sizeof(h));
    h.PortId = A->PortId;
    QcwIndicate(A, Code, RequestId, &h, NDIS_STATUS_SUCCESS, Tlv, TlvLen, TRUE);
}

static VOID QcwRxFlushPending(_In_ PQCW_ADAPTER A);

static VOID QcwPeerDelete(_In_ PQCW_ADAPTER A)
{
    NDIS_STATUS st = NDIS_STATUS_SUCCESS;
    if (!A->PeerCreated) return;
    A->PeerCreated = FALSE;
    QcwRxFlushPending(A);
    if (A->DpApi.PeerDeleteIndication) A->DpApi.PeerDeleteIndication(A->DpHandle, A->PortId, QCW_AP_PEER, &st);
    QCLOG("WDI: peer %u deleted (0x%08X)", QCW_AP_PEER, st);
}

static VOID QcwIndicateDisassoc(_In_ PQCW_ADAPTER A, _In_reads_(6) const UCHAR *Bssid, _In_ ULONG Reason)
{
    WDI_INDICATION_DISASSOCIATION_PARAMETERS d;
    UINT8 *out = NULL;
    ULONG len = 0;
    RtlCopyMemory(d.DisconnectIndicationParameters.MacAddress.Address, Bssid, 6);
    d.DisconnectIndicationParameters.DisassociationWABIReason = (WDI_ASSOC_STATUS)Reason;
    if (GenerateWdiIndicationDisassociation(&d, 0, &A->Tlv, &len, &out) == NDIS_STATUS_SUCCESS) {
        QcwIndicateUnsolicited(A, NDIS_STATUS_WDI_INDICATION_DISASSOCIATION, NULL, out, len);
        FreeGenerated(out);
    }
    QCLOG("WDI: DISASSOCIATION indicated (reason %lu)", Reason);
}

extern "C" VOID QcWdiOnConnectDone(_In_ PVOID WdiAdapter, _In_ const QC_ASSOC_INFO *I)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)WdiAdapter;
    WDI_INDICATION_ASSOCIATION_RESULT_LIST list;
    WDI_ASSOCIATION_RESULT_CONTAINER ar;
    WDI_PHY_TYPE phy = I->Freq < 3000 ? WDI_PHY_TYPE_HT : WDI_PHY_TYPE_VHT;
    UINT8 *out = NULL;
    ULONG len = 0;
    NDIS_STATUS st;

    if (I->Ok && A->DpApi.PeerCreateIndication) {
        WDI_MAC_ADDRESS m;
        RtlCopyMemory(m.Address, I->Bssid, 6);
        RtlCopyMemory(A->PeerMac, I->Bssid, 6);
        A->RxPaused = FALSE; A->RxStopped = FALSE;
        A->DpApi.PeerCreateIndication(A->DpHandle, A->PortId, QCW_AP_PEER, m);
        A->PeerCreated = TRUE;
        QCLOG("WDI: peer %u created for the AP", QCW_AP_PEER);
    }
    RtlZeroMemory(&ar.AssociationResultParameters, sizeof(ar.AssociationResultParameters));
    RtlCopyMemory(ar.BSSID.Address, I->Bssid, 6);
    ar.AssociationResultParameters.AssociationStatus = I->Ok ? WDI_ASSOC_STATUS_SUCCESS : (WDI_ASSOC_STATUS)I->WdiStatus;
    ar.AssociationResultParameters.StatusCode = I->StatusCode;
    ar.AssociationResultParameters.ReAssociation = FALSE;
    ar.AssociationResultParameters.AuthAlgorithm = A->ConnAuth;
    ar.AssociationResultParameters.UnicastCipherAlgorithm = A->ConnUcast;
    ar.AssociationResultParameters.MulticastDataCipherAlgorithm = A->ConnMcast;
    ar.AssociationResultParameters.MulticastMgmtCipherAlgorithm = WDI_CIPHER_ALGO_NONE;
    ar.AssociationResultParameters.FourAddressSupported = FALSE;
    ar.AssociationResultParameters.PortAuthorized = FALSE;
    ar.AssociationResultParameters.WMMQoSEnabled = I->Qos;
    ar.AssociationResultParameters.DSInfo = WDI_DS_UNKNOWN;
    ar.AssociationResultParameters.AssociationComebackTime = 0;
    ar.AssociationResultParameters.BandID = I->Freq < 3000 ? WDI_BAND_ID_2400 : WDI_BAND_ID_5000;
    if (I->AssocReqLen) { ar.Optional.AssociationRequestFrame_IsPresent = TRUE; ar.AssociationRequestFrame.SimpleAssign(I->AssocReq, I->AssocReqLen); }
    if (I->AssocRespLen) { ar.Optional.AssociationResponseFrame_IsPresent = TRUE; ar.AssociationResponseFrame.SimpleAssign(I->AssocResp, I->AssocRespLen); }
    if (I->BeaconLen) { ar.Optional.BeaconProbeResponse_IsPresent = TRUE; ar.BeaconProbeResponse.SimpleAssign(I->Beacon, I->BeaconLen); }
    ar.ActivePhyTypeList.SimpleAssign(&phy, 1);
    list.AssociationResults.SimpleAssign(&ar, 1);
    st = GenerateWdiIndicationAssociationResult(&list, 0, &A->Tlv, &len, &out);
    if (st == NDIS_STATUS_SUCCESS) {
        QcwIndicateUnsolicited(A, NDIS_STATUS_WDI_INDICATION_ASSOCIATION_RESULT, A->ConnRequestId, out, len);
        FreeGenerated(out); out = NULL;
    }
    QCLOG("WDI: ASSOCIATION_RESULT %s (wdi status %lu, 802.11 status %lu, req %lu resp %lu beacon %lu bytes) gen 0x%08X",
          I->Ok ? "success" : "failure", I->WdiStatus, I->StatusCode, I->AssocReqLen, I->AssocRespLen, I->BeaconLen, st);
    if (I->Ok) {
        WDI_INDICATION_LINK_STATE_CHANGE_PARAMETERS ls;
        RtlCopyMemory(ls.LinkStateChangeParameters.PeerMACAddress.Address, I->Bssid, 6);
        ls.LinkStateChangeParameters.TxLinkSpeed = I->LinkKbps;
        ls.LinkStateChangeParameters.RxLinkSpeed = I->LinkKbps;
        ls.LinkStateChangeParameters.LinkQuality = (UINT8)(I->Rssi >= -50 ? 100 : (I->Rssi <= -100 ? 0 : 2 * (I->Rssi + 100)));
        if (GenerateWdiIndicationLinkStateChange(&ls, 0, &A->Tlv, &len, &out) == NDIS_STATUS_SUCCESS) {
            QcwIndicateUnsolicited(A, NDIS_STATUS_WDI_INDICATION_LINK_STATE_CHANGE, NULL, out, len);
            FreeGenerated(out); out = NULL;
        }
    }
    if (A->ConnPending) {
        A->ConnPending = FALSE;
        QcwIndicate(A, NDIS_STATUS_WDI_INDICATION_CONNECT_COMPLETE, A->ConnRequestId, &A->ConnHdr,
                    I->Ok ? NDIS_STATUS_SUCCESS : NDIS_STATUS_FAILURE, NULL, 0, FALSE);
        QCLOG("WDI: CONNECT_COMPLETE %s", I->Ok ? "success" : "failure");
    }
}

static VOID QcwTaskDisconnect(_In_ PQCW_ADAPTER A, _In_ PNDIS_OID_REQUEST Req)
{
    PUCHAR info = (PUCHAR)Req->DATA.METHOD_INFORMATION.InformationBuffer;
    ULONG inLen = Req->DATA.METHOD_INFORMATION.InputBufferLength;
    WDI_TASK_DISCONNECT_PARAMETERS p;
    USHORT reason = 3;
    if (inLen > sizeof(WDI_MESSAGE_HEADER) &&
        ParseWdiTaskDisconnect(inLen - sizeof(WDI_MESSAGE_HEADER), info + sizeof(WDI_MESSAGE_HEADER), &A->Tlv, &p) == NDIS_STATUS_SUCCESS) {
        reason = p.DisconnectParameters.Disassociation80211Reason;
        CleanupParsedWdiTaskDisconnect(&p);
    }
    QCLOG("WDI: DISCONNECT (reason %u, peer %s)", reason, A->PeerCreated ? "present" : "none");
    if (A->Hw == NULL || !A->PeerCreated) {
        QcwCompleteTask(A, Req, NDIS_STATUS_WDI_INDICATION_DISCONNECT_COMPLETE, NDIS_STATUS_SUCCESS, NULL, 0);
        return;
    }
    A->DiscHdr = *(const WDI_MESSAGE_HEADER *)info;
    A->DiscRequestId = Req->RequestId;
    A->DiscPending = TRUE;
    QcWdiRequestDisconnect(A->Hw, reason);
}

extern "C" VOID QcWdiOnDisconnectDone(_In_ PVOID WdiAdapter)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)WdiAdapter;
    if (A->PeerCreated) {
        QcwIndicateDisassoc(A, A->PeerMac, WDI_ASSOC_STATUS_DISASSOCIATED_BY_HOST);
        QcwPeerDelete(A);
    }
    if (A->DiscPending) {
        A->DiscPending = FALSE;
        QcwIndicate(A, NDIS_STATUS_WDI_INDICATION_DISCONNECT_COMPLETE, A->DiscRequestId, &A->DiscHdr, NDIS_STATUS_SUCCESS, NULL, 0, FALSE);
        QCLOG("WDI: DISCONNECT_COMPLETE");
    }
}

extern "C" VOID QcWdiOnLinkLost(_In_ PVOID WdiAdapter, _In_reads_(6) const UCHAR *Bssid, _In_ ULONG WdiReason)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)WdiAdapter;
    if (!A->PeerCreated) return;
    QcwIndicateDisassoc(A, Bssid, WdiReason);
    QcwPeerDelete(A);
}

static NDIS_STATUS QcwSetAddKeys(_In_ PQCW_ADAPTER A, _In_ PNDIS_OID_REQUEST Req)
{
    PUCHAR info = (PUCHAR)Req->DATA.METHOD_INFORMATION.InformationBuffer;
    ULONG inLen = Req->DATA.METHOD_INFORMATION.InputBufferLength, i;
    WDI_SET_ADD_CIPHER_KEYS_PARAMETERS p;
    NDIS_STATUS st = ParseWdiSetAddCipherKeys(inLen - sizeof(WDI_MESSAGE_HEADER), info + sizeof(WDI_MESSAGE_HEADER), &A->Tlv, &p);
    if (st != NDIS_STATUS_SUCCESS) { QCLOG("WDI: ADD_CIPHER_KEYS parse failed 0x%08X", st); return st; }
    for (i = 0; i < p.SetCipherKey.ElementCount && st == NDIS_STATUS_SUCCESS; i++) {
        WDI_SET_ADD_CIPHER_KEYS_CONTAINER *k = &p.SetCipherKey.pElements[i];
        ULONG type = (ULONG)k->CipherKeyTypeInfo.KeyType, idx = k->Optional.CipherKeyID_IsPresent ? k->CipherKeyID.CipherKeyID : 0;
        BOOLEAN group = (type == WDI_CIPHER_KEY_TYPE_GROUP_KEY);
        if (type == WDI_CIPHER_KEY_TYPE_IGTK || type == WDI_CIPHER_KEY_TYPE_BIGTK) {
            QCLOG("WDI: key %lu: management-frame key type %lu ignored", i, type);
            continue;
        }
        if (!k->Optional.CCMPKey_IsPresent || k->CCMPKey.ElementCount == 0) {
            QCLOG("WDI: key %lu: cipher 0x%X not supported (CCMP only)", i, (ULONG)k->CipherKeyTypeInfo.CipherAlgorithm);
            st = NDIS_STATUS_NOT_SUPPORTED;
            break;
        }
        if (A->Hw == NULL || !QcWdiInstallKey(A->Hw, group, group ? idx : 0, k->CCMPKey.pElements, k->CCMPKey.ElementCount, A->TxProd))
            st = NDIS_STATUS_FAILURE;
        QCLOG("WDI: key %lu: %s CCMP key id %lu (%lu bytes, direction %lu) -> 0x%08X", i, group ? "group" : "pairwise", idx,
              k->CCMPKey.ElementCount, (ULONG)k->CipherKeyTypeInfo.Direction, st);
    }
    CleanupParsedWdiSetAddCipherKeys(&p);
    return st;
}

/* ---------- OID entry point (NDIS miniport OID handler) ---------- */

extern "C" NDIS_STATUS QcWdiOidRequest(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ PNDIS_OID_REQUEST Req)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)MiniportAdapterContext;
    NDIS_OID oid;
    WDI_MESSAGE_HEADER *hdr;
    NDIS_STATUS st = NDIS_STATUS_SUCCESS;

    if (Req->RequestType != NdisRequestMethod) { QCLOG("WDI: non-method OID request type %u oid 0x%08X", Req->RequestType, Req->DATA.QUERY_INFORMATION.Oid); return NDIS_STATUS_NOT_SUPPORTED; }
    oid = Req->DATA.METHOD_INFORMATION.Oid;
    hdr = (WDI_MESSAGE_HEADER *)Req->DATA.METHOD_INFORMATION.InformationBuffer;
    if (hdr == NULL || Req->DATA.METHOD_INFORMATION.InputBufferLength < sizeof(WDI_MESSAGE_HEADER)) return NDIS_STATUS_INVALID_LENGTH;
    if (oid != OID_WDI_GET_STATISTICS)          /* polled every few seconds: logged inside its handler instead */
    QCLOG("WDI: OID 0x%08X (in %lu, out %lu, port %u, txn %lu)", oid, Req->DATA.METHOD_INFORMATION.InputBufferLength,
          Req->DATA.METHOD_INFORMATION.OutputBufferLength, hdr->PortId, hdr->TransactionId);
    Req->DATA.METHOD_INFORMATION.BytesWritten = sizeof(WDI_MESSAGE_HEADER);
    Req->DATA.METHOD_INFORMATION.BytesRead = Req->DATA.METHOD_INFORMATION.InputBufferLength;
    hdr->Status = NDIS_STATUS_SUCCESS;

    switch (oid) {
    case OID_WDI_GET_ADAPTER_CAPABILITIES:
        st = QcwGetAdapterCaps(A, Req);
        break;
    case OID_WDI_GET_STATISTICS:
        st = QcwGetStatistics(A, Req);
        break;
    case OID_WDI_SET_POWER_STATE:
        st = QcwSetPowerState(A, Req);
        break;

    /* tasks: the OID completes now (accepted); the result follows as the M4 indication */
    case OID_WDI_TASK_OPEN:
        QCLOG("WDI: TASK_OPEN");
        QcwCompleteTask(A, Req, NDIS_STATUS_WDI_INDICATION_OPEN_COMPLETE, NDIS_STATUS_SUCCESS, NULL, 0);
        break;
    case OID_WDI_TASK_CLOSE:
        QCLOG("WDI: TASK_CLOSE");
        QcwCompleteTask(A, Req, NDIS_STATUS_WDI_INDICATION_CLOSE_COMPLETE, NDIS_STATUS_SUCCESS, NULL, 0);
        break;
    case OID_WDI_TASK_CREATE_PORT:
        QcwTaskCreatePort(A, Req);
        break;
    case OID_WDI_TASK_DELETE_PORT:
        QCLOG("WDI: DELETE_PORT");
        QcwCompleteTask(A, Req, NDIS_STATUS_WDI_INDICATION_DELETE_PORT_COMPLETE, NDIS_STATUS_SUCCESS, NULL, 0);
        break;
    case OID_WDI_TASK_SET_RADIO_STATE:
        QCLOG("WDI: SET_RADIO_STATE");
        QcwCompleteTask(A, Req, NDIS_STATUS_WDI_INDICATION_SET_RADIO_STATE_COMPLETE, NDIS_STATUS_SUCCESS, NULL, 0);
        break;
    case OID_WDI_TASK_DOT11_RESET:
        QCLOG("WDI: DOT11_RESET");
        QcwCompleteTask(A, Req, NDIS_STATUS_WDI_INDICATION_DOT11_RESET_COMPLETE, NDIS_STATUS_SUCCESS, NULL, 0);
        break;
    case OID_WDI_TASK_SCAN:
        QcwTaskScan(A, Req);
        break;
    case OID_WDI_TASK_DISCONNECT:
        QcwTaskDisconnect(A, Req);
        break;
    case OID_WDI_TASK_CONNECT:
        QcwTaskConnect(A, Req);
        break;
    case OID_WDI_SET_ADD_CIPHER_KEYS:
        st = QcwSetAddKeys(A, Req);
        break;

    /* properties accepted without action in W1 */
    case OID_WDI_SET_ADAPTER_CONFIGURATION:
    case OID_WDI_SET_RECEIVE_PACKET_FILTER:
    case OID_WDI_SET_MULTICAST_LIST:
    case OID_WDI_SET_PRIVACY_EXEMPTION_LIST:
    case OID_WDI_SET_CONNECTION_QUALITY:
    case OID_WDI_SET_NETWORK_LIST_OFFLOAD:
    case OID_WDI_SET_RECEIVE_COALESCING:
    case OID_WDI_SET_CLEAR_RECEIVE_COALESCING:
    case OID_WDI_SET_ADVERTISEMENT_INFORMATION:
    case OID_WDI_SET_FLUSH_BSS_ENTRY:
    case OID_WDI_SET_DEFAULT_KEY_ID:
    case OID_WDI_SET_DELETE_CIPHER_KEYS:
    case OID_WDI_ABORT_TASK:
        QCLOG("WDI: property 0x%08X accepted (no action)", oid);
        break;

    default:
        QCLOG("WDI: OID 0x%08X not supported", oid);
        st = NDIS_STATUS_NOT_SUPPORTED;
        break;
    }
    if (st != NDIS_STATUS_PENDING) hdr->Status = st;
    return st;
}

extern "C" VOID QcWdiAdapterShutdown(_In_ NDIS_HANDLE MiniportAdapterContext)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)MiniportAdapterContext;
    if (A && A->Hw) QcWdiShutdown(A->Hw);
}

extern "C" VOID QcWdiCancelOid(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ PVOID RequestId)
{
    UNREFERENCED_PARAMETER(MiniportAdapterContext);
    UNREFERENCED_PARAMETER(RequestId);
}

/* ---------- WDI control path handlers ---------- */

static NDIS_STATUS QcwAllocateAdapter(_In_ NDIS_HANDLE NdisMiniportHandle, _In_ NDIS_HANDLE MiniportDriverContext,
                                      _In_ PNDIS_MINIPORT_INIT_PARAMETERS InitParams, _In_ PNDIS_WDI_INIT_PARAMETERS WdiInit,
                                      _Inout_ PNDIS_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES Reg)
{
    PQCW_ADAPTER A;
    NDIS_STATUS st;
    UNREFERENCED_PARAMETER(MiniportDriverContext);
    UNREFERENCED_PARAMETER(InitParams);
    QCLOG("WDI: AllocateAdapter (OS WDI version 0x%08X)", WdiInit->WdiVersion);
    A = (PQCW_ADAPTER)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(QCW_ADAPTER), QCW_TAG);
    if (A == NULL) return NDIS_STATUS_RESOURCES;
    A->NdisHandle = NdisMiniportHandle;
    A->WdiInit = WdiInit;
    A->Tlv.AllocationContext = 0;
    A->Tlv.PeerVersion = WdiInit->WdiVersion;
    KeInitializeSpinLock(&A->ScanLock);
    KeInitializeSpinLock(&A->TxLock);
    KeInitializeSpinLock(&A->RxLock);
    A->TxQ = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, QCW_TXQ * QCW_SLOT, QCW_TAG);
    if (A->TxQ == NULL || A->BssSnap == NULL) { /* checked below */ }
    A->BssSnap = (PQC_BSS_ENTRY)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(QC_BSS_ENTRY) * QC_MAX_BSS, QCW_TAG);
    if (A->TxQ == NULL || A->BssSnap == NULL) {
        if (A->TxQ) ExFreePoolWithTag(A->TxQ, QCW_TAG);
        if (A->BssSnap) ExFreePoolWithTag(A->BssSnap, QCW_TAG);
        ExFreePoolWithTag(A, QCW_TAG);
        return NDIS_STATUS_RESOURCES;
    }
    st = NDIS_STATUS_SUCCESS;
    Reg->Header.Type = NDIS_OBJECT_TYPE_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES;
    Reg->Header.Revision = NDIS_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES_REVISION_2;
    Reg->Header.Size = NDIS_SIZEOF_MINIPORT_ADAPTER_REGISTRATION_ATTRIBUTES_REVISION_2;
    Reg->AttributeFlags = NDIS_MINIPORT_ATTRIBUTES_HARDWARE_DEVICE | NDIS_MINIPORT_ATTRIBUTES_NDIS_WDM | NDIS_MINIPORT_ATTRIBUTES_NO_PAUSE_ON_SUSPEND;
    Reg->InterfaceType = NdisInterfacePci;
    Reg->MiniportAdapterContext = A;
    return NDIS_STATUS_SUCCESS;
}

static VOID QcwFreeAdapter(_In_ NDIS_HANDLE MiniportAdapterContext)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)MiniportAdapterContext;
    QCLOG("WDI: FreeAdapter");
    if (A->Hw) { QcWdiHwClose(A->Hw); A->Hw = NULL; }
    if (A->BssSnap) ExFreePoolWithTag(A->BssSnap, QCW_TAG);
    if (A->TxQ) ExFreePoolWithTag(A->TxQ, QCW_TAG);
    ExFreePoolWithTag(A, QCW_TAG);
}

static NDIS_STATUS QcwOpenAdapter(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ PNDIS_MINIPORT_INIT_PARAMETERS InitParams)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)MiniportAdapterContext;
    NDIS_STATUS st = QcWdiHwOpen(A->NdisHandle, A, InitParams, &A->Hw);
    if (st == NDIS_STATUS_SUCCESS) { QcWdiGetMac(A->Hw, A->Mac); A->Opened = TRUE; }
    QCLOG("WDI: OpenAdapter -> 0x%08X, MAC %02X:%02X:%02X:%02X:%02X:%02X", st, A->Mac[0], A->Mac[1], A->Mac[2], A->Mac[3], A->Mac[4], A->Mac[5]);
    A->WdiInit->OpenAdapterCompleteHandler(A->NdisHandle, st);
    return NDIS_STATUS_SUCCESS;
}

static NDIS_STATUS QcwCloseAdapter(_In_ NDIS_HANDLE MiniportAdapterContext)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)MiniportAdapterContext;
    QCLOG("WDI: CloseAdapter");
    if (A->Opened) { QcWdiHwClose(A->Hw); A->Hw = NULL; A->Opened = FALSE; }
    A->WdiInit->CloseAdapterCompleteHandler(A->NdisHandle, NDIS_STATUS_SUCCESS);
    return NDIS_STATUS_SUCCESS;
}

static NDIS_STATUS QcwStartOperation(_In_ NDIS_HANDLE MiniportAdapterContext)
{
    UNREFERENCED_PARAMETER(MiniportAdapterContext);
    QCLOG("WDI: StartOperation");
    return NDIS_STATUS_SUCCESS;
}

static VOID QcwStopOperation(_In_ NDIS_HANDLE MiniportAdapterContext)
{
    UNREFERENCED_PARAMETER(MiniportAdapterContext);
    QCLOG("WDI: StopOperation");
}

static NDIS_STATUS QcwHangDiagnose(_In_ NDIS_HANDLE MiniportDriverContext, _In_ eDiagnoseLevel Level, _In_ UINT32 BufferSize,
                                   _Out_writes_bytes_to_(BufferSize, *pOutputSize) UINT8 *Blob, _Out_ UINT32 *pOutputSize)
{
    UNREFERENCED_PARAMETER(MiniportDriverContext);
    UNREFERENCED_PARAMETER(Level);
    UNREFERENCED_PARAMETER(BufferSize);
    UNREFERENCED_PARAMETER(Blob);
    QCLOG("WDI: HangDiagnose");
    *pOutputSize = 0;
    return NDIS_STATUS_SUCCESS;
}

/* ---------- WDI data path ---------- */

/* 802.11 MSDU (as WDI hands it over) -> ethernet II / 802.3 frame for the firmware's ethernet encap */
static ULONG Qcw80211ToEth(_In_reads_(len) const UCHAR *f, _In_ ULONG len, _Out_writes_(QCW_SLOT) PUCHAR out)
{
    ULONG hl = 24, fc0, fc1;
    const UCHAR *da, *sa, *b;
    ULONG bl;
    if (len < 24) return 0;
    fc0 = f[0]; fc1 = f[1];
    if (((fc0 >> 2) & 3) != 2) return 0;                         /* data frames only */
    if ((fc1 & 3) == 3) hl += 6;                                 /* 4-address */
    if (fc0 & 0x80) { hl += 2; if (fc1 & 0x80) hl += 4; }        /* QoS control, HT control */
    if (len < hl) return 0;
    switch (fc1 & 3) {
    case 0: da = f + 4;  sa = f + 10; break;                     /* IBSS / direct */
    case 1: da = f + 16; sa = f + 10; break;                     /* to DS: A1 BSSID, A2 SA, A3 DA */
    case 2: da = f + 4;  sa = f + 16; break;                     /* from DS */
    default: da = f + 16; sa = f + 24; break;
    }
    b = f + hl; bl = len - hl;
    RtlCopyMemory(out, da, 6);
    RtlCopyMemory(out + 6, sa, 6);
    if (bl >= 8 && b[0] == 0xAA && b[1] == 0xAA && b[2] == 0x03 && b[3] == 0 && b[4] == 0 && (b[5] == 0 || b[5] == 0xF8)) {
        if (14 + bl - 8 > QCW_SLOT) return 0;
        out[12] = b[6]; out[13] = b[7];
        RtlCopyMemory(out + 14, b + 8, bl - 8);
        return 14 + bl - 8;
    }
    if (14 + bl > QCW_SLOT) return 0;                            /* non-SNAP LLC: 802.3 length frame */
    out[12] = (UCHAR)(bl >> 8); out[13] = (UCHAR)bl;
    RtlCopyMemory(out + 14, b, bl);
    return 14 + bl;
}

static void QcwTxAbort(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId, _In_ WDI_PEER_ID PeerId, _Out_ NDIS_STATUS *pSt)
{ QCW_CNT(((PQCW_ADAPTER)C), C_TXABORT);
    PQCW_ADAPTER A = (PQCW_ADAPTER)C;
    KIRQL irql;
    UNREFERENCED_PARAMETER(PortId); UNREFERENCED_PARAMETER(PeerId);
    KeAcquireSpinLock(&A->TxLock, &irql);
    A->TxCons = A->TxProd;                                       /* our copies are already transfer-complete */
    KeReleaseSpinLock(&A->TxLock, irql);
    *pSt = NDIS_STATUS_SUCCESS;                                  /* completed inline, as in Microsoft's sample */
}
static void QcwTxTargetDescInit(_In_ TAL_TXRX_HANDLE C, _In_ PNET_BUFFER_LIST pNBL, _Out_ NDIS_STATUS *pSt)
{
    PWDI_FRAME_METADATA m = (PWDI_FRAME_METADATA)pNBL->MiniportReserved[0];
    UNREFERENCED_PARAMETER(C);
    if (m) m->u.txMetaData.TxCost = 1;
    *pSt = NDIS_STATUS_SUCCESS;
}
static void QcwTxTargetDescDeInit(_In_ TAL_TXRX_HANDLE C, _In_ PNET_BUFFER_LIST pNBL)
{ UNREFERENCED_PARAMETER(C); UNREFERENCED_PARAMETER(pNBL); }

/* dequeue what WDI has, copy each MSDU into our queue (ethernet), complete the transfer at once */
static void QcwTxPull(_In_ PQCW_ADAPTER A)
{
    PNET_BUFFER_LIST chain = NULL, n;
    WDI_FRAME_ID ids[QCW_TXQ];
    UINT16 nid = 0;
    KIRQL irql;
    ULONG freeSlots;
    if (A->DpApi.TxDequeueIndication == NULL) return;
    /* The pause is indicated while TxLock is held, so the worker (QcWdiTxDequeue) can only see TxPaused == TRUE
       after WDI has the pause: its restart can never reach WDI ahead of the pause it answers (v0.23.0 left WDI
       paused for good with TxPaused clear). A pause does not call back into TxDataSend; the restart is issued
       outside the lock because it can. */
    KeAcquireSpinLock(&A->TxLock, &irql);
    freeSlots = QCW_TXQ - (A->TxProd - A->TxCons);
    if (freeSlots == 0 && !A->TxPaused) {
        A->TxPaused = TRUE;
        A->TxPauseInd++;
        A->DpApi.TxSendPauseIndication(A->DpHandle, WDI_PORT_ANY, WDI_PEER_ANY, 0xFFFFFFFF, WDI_TX_PAUSE_REASON_CREDIT);
    }
    KeReleaseSpinLock(&A->TxLock, irql);
    if (freeSlots == 0) return;
    A->DpApi.TxDequeueIndication(A->DpHandle, WDI_QUANTUM_INVALID, WDI_TX_MAX_FRAME_COUNT_INVALID, (UINT16)freeSlots, &chain);
    if (++A->TxSendCalls <= 8) {
        ULONG c = 0; for (n = chain; n; n = NET_BUFFER_LIST_NEXT_NBL(n)) c++;
        QCLOG("WDI: tx dequeue #%lu: %lu frames (credit %lu)", A->TxSendCalls, c, freeSlots);
    }
    if (chain == NULL) return;
    KeAcquireSpinLock(&A->TxLock, &irql);
    for (n = chain; n; n = NET_BUFFER_LIST_NEXT_NBL(n)) {
        PWDI_FRAME_METADATA m = (PWDI_FRAME_METADATA)n->MiniportReserved[0];
        PNET_BUFFER nb = NET_BUFFER_LIST_FIRST_NB(n);
        ULONG len = nb ? NET_BUFFER_DATA_LENGTH(nb) : 0, el = 0, slot;
        PUCHAR d;
        if (m) A->TxLastId = m->FrameID;
        if (m && m->u.txMetaData.bTxCompleteRequired && nid < QCW_TXQ) { ids[nid++] = m->FrameID; A->TxCplReq++; }
        if (len == 0 || len > QCW_SLOT || A->TxProd - A->TxCons >= QCW_TXQ) { A->TxDropped++; continue; }
        slot = A->TxProd % QCW_TXQ;
        d = (PUCHAR)NdisGetDataBuffer(nb, len, A->TxConv, 1, 0);
        if (d == NULL) { A->TxDropped++; continue; }
        if (d != A->TxConv) RtlCopyMemory(A->TxConv, d, len);
        el = Qcw80211ToEth(A->TxConv, len, A->TxQ + slot * QCW_SLOT);
        if (el < 14) { A->TxDropped++; continue; }
        A->TxQLen[slot] = el;
        A->TxQTid[slot] = (m && m->u.txMetaData.ExTID < 8) ? m->u.txMetaData.ExTID : 0;
        A->TxProd++;
        A->TxFrames++;
    }
    KeReleaseSpinLock(&A->TxLock, irql);
    A->DpApi.TxTransferCompleteIndication(A->DpHandle, WDI_TxFrameStatus_Ok, chain);
    if (nid) A->DpApi.TxSendCompleteIndication(A->DpHandle, WDI_TxFrameStatus_Ok, nid, ids, NULL);
    if (A->Hw) QcWdiKick(A->Hw);
}

static void QcwTxDataSend(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId, _In_ WDI_PEER_ID PeerId, _In_ WDI_EXTENDED_TID ExTid,
                          _In_ UINT16 NumQueueFrames, _In_ UINT32 NumActiveFrames, _In_ BOOLEAN bRobust)
{ QCW_CNT(((PQCW_ADAPTER)C), C_TXDATASEND);
    UNREFERENCED_PARAMETER(PortId); UNREFERENCED_PARAMETER(PeerId); UNREFERENCED_PARAMETER(ExTid);
    UNREFERENCED_PARAMETER(NumQueueFrames); UNREFERENCED_PARAMETER(NumActiveFrames); UNREFERENCED_PARAMETER(bRobust);
    QcwTxPull((PQCW_ADAPTER)C);
}
static void QcwTxTalSend(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId, _In_ WDI_PEER_ID PeerId, _In_ WDI_EXTENDED_TID ExTid,
                         _In_ UINT16 NumQueueFrames, _In_ UINT32 NumActiveFrames, _In_ BOOLEAN bRobust)
{ QCW_CNT(((PQCW_ADAPTER)C), C_TALSEND);
    UNREFERENCED_PARAMETER(PortId); UNREFERENCED_PARAMETER(PeerId); UNREFERENCED_PARAMETER(ExTid);
    UNREFERENCED_PARAMETER(NumQueueFrames); UNREFERENCED_PARAMETER(NumActiveFrames); UNREFERENCED_PARAMETER(bRobust);
    QcwTxPull((PQCW_ADAPTER)C);
}
static void QcwTxTalSendComplete(_In_ TAL_TXRX_HANDLE C, _In_ PNET_BUFFER_LIST pNBL, _In_ WDI_TX_FRAME_STATUS S)
{ UNREFERENCED_PARAMETER(C); UNREFERENCED_PARAMETER(pNBL); UNREFERENCED_PARAMETER(S); }
static void QcwTxTalQueueInOrder(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PEER_ID PeerId, _In_ UINT32 Mask)
{ QCW_CNT(((PQCW_ADAPTER)C), C_QINORDER); UNREFERENCED_PARAMETER(C); UNREFERENCED_PARAMETER(PeerId); UNREFERENCED_PARAMETER(Mask); }
static void QcwTxPeerBacklog(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId, _In_ WDI_PEER_ID PeerId, _In_ BOOLEAN b)
{ QCW_CNT(((PQCW_ADAPTER)C), C_BACKLOG); UNREFERENCED_PARAMETER(C); UNREFERENCED_PARAMETER(PortId); UNREFERENCED_PARAMETER(PeerId); UNREFERENCED_PARAMETER(b); }

/* worker thread: next queued frame for the firmware */
extern "C" BOOLEAN QcWdiTxDequeue(_In_ PVOID WdiAdapter, _Out_writes_(2048) PUCHAR Eth, _Out_ PULONG Len, _Out_ PULONG Tid)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)WdiAdapter;
    KIRQL irql;
    BOOLEAN got = FALSE, restart = FALSE;
    *Len = 0; *Tid = 0;
    KeAcquireSpinLock(&A->TxLock, &irql);
    if (A->TxCons != A->TxProd) {
        ULONG slot = A->TxCons % QCW_TXQ;
        *Len = A->TxQLen[slot]; *Tid = A->TxQTid[slot];
        RtlCopyMemory(Eth, A->TxQ + slot * QCW_SLOT, *Len);
        A->TxCons++;
        got = TRUE;
    }
    if (A->TxPaused && A->TxProd - A->TxCons < QCW_TXQ / 2) { A->TxPaused = FALSE; restart = TRUE; A->TxRestartInd++; }
    /* watchdog: WDI was sending, has gone silent for 2 s, our queue is empty and we hold no pause -> one
       defensive credit restart (clears a pause WDI may still hold; no effect on an idle link) */
    if (!got && !restart && !A->TxPaused) {
        ULONGLONG now = KeQueryInterruptTime();
        LONG sends = A->Cnt[C_TXDATASEND] + A->Cnt[C_TALSEND];
        if (sends != A->TxWdogSend) { A->TxWdogSend = sends; A->TxWdogT = now; A->TxWdogActive = TRUE; }
        else if (A->TxWdogActive && now - A->TxWdogT > 20000000ull) {
            A->TxWdogActive = FALSE; restart = TRUE; A->TxWdogInd++;
        }
    }
    KeReleaseSpinLock(&A->TxLock, irql);
    if (restart && A->DpApi.TxSendRestartIndication)
        A->DpApi.TxSendRestartIndication(A->DpHandle, WDI_PORT_ANY, WDI_PEER_ANY, 0xFFFFFFFF, WDI_TX_PAUSE_REASON_CREDIT);
    return got;
}

extern "C" ULONG QcWdiTxDequeuedCount(_In_ PVOID WdiAdapter)
{
    return ((PQCW_ADAPTER)WdiAdapter)->TxCons;
}

/* ---- RX ---- */

static VOID QcwRxPutFree(_In_ PQCW_ADAPTER A, _In_ PNET_BUFFER_LIST n)
{
    PWDI_FRAME_METADATA m = (PWDI_FRAME_METADATA)n->MiniportReserved[0];
    ULONG idx = (ULONG)(ULONG_PTR)n->MiniportReserved[1];
    KIRQL irql;
    if (m && A->DpApi.FreeWiFiFrameMetaData) A->DpApi.FreeWiFiFrameMetaData(A->DpHandle, m);
    n->MiniportReserved[0] = NULL;
    NET_BUFFER_LIST_NEXT_NBL(n) = NULL;
    if (idx == 0 || idx > QCW_RXN) return;
    KeAcquireSpinLock(&A->RxLock, &irql);
    if (A->RxFreeN < QCW_RXN) A->RxFree[A->RxFreeN++] = idx - 1;
    KeReleaseSpinLock(&A->RxLock, irql);
}

static VOID QcwRxFlushPending(_In_ PQCW_ADAPTER A)
{
    PNET_BUFFER_LIST c, n;
    KIRQL irql;
    KeAcquireSpinLock(&A->RxLock, &irql);
    c = A->RxHead; A->RxHead = A->RxTail = NULL; A->RxPendN = 0;
    KeReleaseSpinLock(&A->RxLock, irql);
    while (c) { n = NET_BUFFER_LIST_NEXT_NBL(c); QcwRxPutFree(A, c); c = n; }
}

/* worker thread: one received ethernet frame from the firmware -> 802.11 MSDU queued for WDI */
extern "C" VOID QcWdiRxFrame(_In_ PVOID WdiAdapter, _In_reads_(Len) const UCHAR *Eth, _In_ ULONG Len, _In_ BOOLEAN EthernetII,
                             _In_reads_(6) const UCHAR *Bssid, _In_ BOOLEAN Protected)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)WdiAdapter;
    PWDI_FRAME_METADATA m;
    PNET_BUFFER_LIST nbl;
    PNET_BUFFER nb;
    PUCHAR f;
    ULONG idx, n, pl;
    KIRQL irql;
    if (!A->PeerCreated || A->RxStopped || A->RxPool == NULL || Len < 14 || A->DpApi.AllocateWiFiFrameMetaData == NULL) { A->RxDropped++; return; }
    pl = Len - 14;
    if (!EthernetII) { ULONG l = ((ULONG)Eth[12] << 8) | Eth[13]; if (l < pl) pl = l; }
    n = 24 + (EthernetII ? 8 : 0) + pl;
    if (n > QCW_SLOT) { A->RxDropped++; return; }
    KeAcquireSpinLock(&A->RxLock, &irql);
    idx = A->RxFreeN ? A->RxFree[--A->RxFreeN] : QCW_RXN;
    KeReleaseSpinLock(&A->RxLock, irql);
    if (idx >= QCW_RXN) { A->RxDropped++; return; }
    f = A->RxBuf[idx];
    f[0] = 0x08;                                                 /* data */
    f[1] = 0x02 | (Protected ? 0x40 : 0);                        /* from DS (| protected) */
    f[2] = f[3] = 0;
    RtlCopyMemory(f + 4, Eth, 6);                                /* A1 = DA */
    RtlCopyMemory(f + 10, Bssid, 6);                             /* A2 = BSSID */
    RtlCopyMemory(f + 16, Eth + 6, 6);                           /* A3 = SA */
    f[22] = f[23] = 0;
    if (EthernetII) {
        f[24] = 0xAA; f[25] = 0xAA; f[26] = 0x03; f[27] = 0; f[28] = 0; f[29] = 0;
        f[30] = Eth[12]; f[31] = Eth[13];
        RtlCopyMemory(f + 32, Eth + 14, pl);
    } else {
        RtlCopyMemory(f + 24, Eth + 14, pl);
    }
    nbl = A->RxNbl[idx];
    nb = NET_BUFFER_LIST_FIRST_NB(nbl);
    NET_BUFFER_DATA_LENGTH(nb) = n;
    NET_BUFFER_DATA_OFFSET(nb) = 0;
    NET_BUFFER_CURRENT_MDL(nb) = A->RxMdl[idx];
    NET_BUFFER_CURRENT_MDL_OFFSET(nb) = 0;
    NET_BUFFER_LIST_NEXT_NBL(nbl) = NULL;
    NET_BUFFER_LIST_STATUS(nbl) = NDIS_STATUS_SUCCESS;
    nbl->SourceHandle = A->NdisHandle;
    nbl->MiniportReserved[1] = (PVOID)(ULONG_PTR)(idx + 1);
    m = A->DpApi.AllocateWiFiFrameMetaData(A->DpHandle);
    if (m == NULL) { nbl->MiniportReserved[0] = NULL; QcwRxPutFree(A, nbl); A->RxDropped++; return; }
    m->u.rxMetaData.PayloadType = WDI_FRAME_MSDU;
    m->pNBL = nbl;
    nbl->MiniportReserved[0] = m;
    KeAcquireSpinLock(&A->RxLock, &irql);
    if (A->RxTail) NET_BUFFER_LIST_NEXT_NBL(A->RxTail) = nbl; else A->RxHead = nbl;
    A->RxTail = nbl;
    A->RxPendN++;
    KeReleaseSpinLock(&A->RxLock, irql);
    A->RxFrames++;
}

/* worker thread (PASSIVE): tell WDI there is in-order data for the AP peer; WDI pulls it with RxGetMpdus */
extern "C" VOID QcWdiRxIndicate(_In_ PVOID WdiAdapter)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)WdiAdapter;
    NDIS_STATUS st = NDIS_STATUS_SUCCESS;
    if (A == NULL || A->RxHead == NULL || A->RxPaused || A->RxStopped || !A->PeerCreated || A->DpApi.RxInorderDataIndication == NULL) return;
    A->DpApi.RxInorderDataIndication(A->DpHandle, WDI_RX_INDICATION_PASSIVE, QCW_AP_PEER, 0, NULL, &st);
    if (++A->RxIndCalls <= 8 || st != NDIS_STATUS_SUCCESS)
        QCLOG("WDI: rx indicate #%lu -> 0x%08X (get calls %lu, frames taken %lu, returned %lu, still queued %lu)",
              A->RxIndCalls, st, A->RxGetCalls, A->RxGetFrames, A->RxReturned, A->RxPendN);
    if (st == NDIS_STATUS_PAUSED) A->RxPaused = TRUE;
}

static void QcwRxStop(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId, _Out_ NDIS_STATUS *pSt)
{ QCW_CNT(((PQCW_ADAPTER)C), C_RXSTOP);
    PQCW_ADAPTER A = (PQCW_ADAPTER)C;
    UNREFERENCED_PARAMETER(PortId);
    A->RxStopped = TRUE;
    QcwRxFlushPending(A);
    *pSt = NDIS_STATUS_SUCCESS;
}
static void QcwRxFlush(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId)
{ QCW_CNT(((PQCW_ADAPTER)C), C_RXFLUSH);
    PQCW_ADAPTER A = (PQCW_ADAPTER)C;
    UNREFERENCED_PARAMETER(PortId);
    QcwRxFlushPending(A);
    if (A->DpApi.RxFlushConfirm) A->DpApi.RxFlushConfirm(A->DpHandle);
}
static void QcwRxRestart(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId)
{ QCW_CNT(((PQCW_ADAPTER)C), C_RXRESTART);
    PQCW_ADAPTER A = (PQCW_ADAPTER)C;
    UNREFERENCED_PARAMETER(PortId);
    A->RxStopped = FALSE;
}
static void QcwRxGetMpdus(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PEER_ID PeerId, _In_ WDI_EXTENDED_TID ExTid, _Out_ PNET_BUFFER_LIST *ppNBL)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)C;
    KIRQL irql;
    UNREFERENCED_PARAMETER(ExTid);
    *ppNBL = NULL;
    if (PeerId != QCW_AP_PEER && PeerId != WDI_PEER_ANY) return;
    KeAcquireSpinLock(&A->RxLock, &irql);
    *ppNBL = A->RxHead;
    A->RxGetCalls++; A->RxGetFrames += A->RxPendN;
    A->RxHead = A->RxTail = NULL;
    A->RxPendN = 0;
    KeReleaseSpinLock(&A->RxLock, irql);
}
static void QcwRxReturnFrames(_In_ TAL_TXRX_HANDLE C, _In_ PNET_BUFFER_LIST pNBL)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)C;
    PNET_BUFFER_LIST n;
    while (pNBL) { n = NET_BUFFER_LIST_NEXT_NBL(pNBL); QcwRxPutFree(A, pNBL); A->RxReturned++; pNBL = n; }
}
static void QcwRxResume(_In_ TAL_TXRX_HANDLE C)
{ QCW_CNT(((PQCW_ADAPTER)C), C_RXRESUME);
    PQCW_ADAPTER A = (PQCW_ADAPTER)C;
    A->RxPaused = FALSE;
    if (A->Hw) QcWdiKick(A->Hw);
}
static void QcwRxThrottle(_In_ TAL_TXRX_HANDLE C, _In_ WDI_RX_THROTTLE_LEVEL L)
{ QCW_CNT(((PQCW_ADAPTER)C), C_THROTTLE); UNREFERENCED_PARAMETER(C); UNREFERENCED_PARAMETER(L); }
static void QcwRxPpduRssi(_In_ TAL_TXRX_HANDLE C, _In_ PNET_BUFFER_LIST pNBL, _Out_ UINT8 *pRssi)
{ UNREFERENCED_PARAMETER(C); UNREFERENCED_PARAMETER(pNBL); *pRssi = 0; }

static VOID QcwRxPoolFree(_In_ PQCW_ADAPTER A)
{
    ULONG i;
    for (i = 0; i < QCW_RXN; i++) {
        if (A->RxNbl[i]) { NdisFreeNetBufferList(A->RxNbl[i]); A->RxNbl[i] = NULL; }
        if (A->RxMdl[i]) { NdisFreeMdl(A->RxMdl[i]); A->RxMdl[i] = NULL; }
        if (A->RxBuf[i]) { ExFreePoolWithTag(A->RxBuf[i], QCW_TAG); A->RxBuf[i] = NULL; }
    }
    if (A->RxPool) { NdisFreeNetBufferListPool(A->RxPool); A->RxPool = NULL; }
    A->RxFreeN = 0;
}

static NDIS_STATUS QcwRxPoolAlloc(_In_ PQCW_ADAPTER A)
{
    NET_BUFFER_LIST_POOL_PARAMETERS pp;
    ULONG i;
    RtlZeroMemory(&pp, sizeof(pp));
    pp.Header.Type = NDIS_OBJECT_TYPE_DEFAULT;
    pp.Header.Revision = NET_BUFFER_LIST_POOL_PARAMETERS_REVISION_1;
    pp.Header.Size = NDIS_SIZEOF_NET_BUFFER_LIST_POOL_PARAMETERS_REVISION_1;
    pp.ProtocolId = NDIS_PROTOCOL_ID_DEFAULT;
    pp.fAllocateNetBuffer = TRUE;
    pp.PoolTag = 'rwcQ';
    A->RxPool = NdisAllocateNetBufferListPool(A->NdisHandle, &pp);
    if (A->RxPool == NULL) return NDIS_STATUS_RESOURCES;
    A->RxFreeN = 0;
    for (i = 0; i < QCW_RXN; i++) {
        A->RxBuf[i] = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, QCW_SLOT, QCW_TAG);
        if (A->RxBuf[i] == NULL) break;
        A->RxMdl[i] = NdisAllocateMdl(A->NdisHandle, A->RxBuf[i], QCW_SLOT);
        if (A->RxMdl[i] == NULL) break;
        A->RxNbl[i] = NdisAllocateNetBufferAndNetBufferList(A->RxPool, 0, 0, A->RxMdl[i], 0, 0);
        if (A->RxNbl[i] == NULL) break;
        A->RxNbl[i]->MiniportReserved[1] = (PVOID)(ULONG_PTR)(i + 1);
        A->RxFree[A->RxFreeN++] = i;
    }
    QCLOG("WDI: rx pool %lu buffers", A->RxFreeN);
    return A->RxFreeN ? NDIS_STATUS_SUCCESS : NDIS_STATUS_RESOURCES;
}

static NDIS_STATUS QcwTalTxRxStart(_In_ TAL_TXRX_HANDLE C, _In_ PWDI_TXRX_TARGET_CONFIGURATION Cfg, _Out_ PTAL_TXRX_PARAMETERS P)
{
    UNREFERENCED_PARAMETER(C); UNREFERENCED_PARAMETER(Cfg);
    if (P) P->MaxOutstandingTransfers = QCW_TXQ;
    QCLOG("WDI: TalTxRxStart");
    return NDIS_STATUS_SUCCESS;
}
static void QcwTalTxRxStop(_In_ TAL_TXRX_HANDLE C) { QCW_CNT(((PQCW_ADAPTER)C), C_TXRXSTOP); UNREFERENCED_PARAMETER(C); QCLOG("WDI: TalTxRxStop"); }
static void QcwTalTxRxAddPort(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId, _In_ WDI_OPERATION_MODE M)
{ UNREFERENCED_PARAMETER(C); QCLOG("WDI: TalTxRxAddPort %u mode 0x%X", PortId, M); }
static void QcwTalTxRxDeletePort(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId)
{ QCW_CNT(((PQCW_ADAPTER)C), C_DELPORT); UNREFERENCED_PARAMETER(C); UNREFERENCED_PARAMETER(PortId); }
static void QcwTalTxRxSetPortOpMode(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId, _In_ WDI_OPERATION_MODE M)
{ QCW_CNT(((PQCW_ADAPTER)C), C_SETOPMODE); UNREFERENCED_PARAMETER(C); UNREFERENCED_PARAMETER(PortId); UNREFERENCED_PARAMETER(M); }
static void QcwTalTxRxResetPort(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId)
{ QCW_CNT(((PQCW_ADAPTER)C), C_RESETPORT); UNREFERENCED_PARAMETER(C); UNREFERENCED_PARAMETER(PortId); }
static void QcwTalTxRxPeerConfig(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId, _In_ WDI_PEER_ID PeerId, _In_ PWDI_TXRX_PEER_CFG Cfg)
{ QCW_CNT(((PQCW_ADAPTER)C), C_PEERCFG); UNREFERENCED_PARAMETER(C); UNREFERENCED_PARAMETER(Cfg); QCLOG("WDI: TalTxRxPeerConfig port %u peer %u", PortId, PeerId); }
static void QcwTalTxRxPeerDeleteConfirm(_In_ TAL_TXRX_HANDLE C, _In_ WDI_PORT_ID PortId, _In_ WDI_PEER_ID PeerId)
{ QCW_CNT(((PQCW_ADAPTER)C), C_PEERDELCONF); UNREFERENCED_PARAMETER(C); QCLOG("WDI: TalTxRxPeerDeleteConfirm port %u peer %u", PortId, PeerId); }

static NDIS_STATUS QcwTalTxRxInitialize(_In_ NDIS_HANDLE MiniportAdapterContext, _In_ NDIS_HANDLE DpHandle,
                                        _In_ PNDIS_WDI_DATA_API Api, _Out_ PTAL_TXRX_HANDLE pCtx,
                                        _Inout_ PNDIS_MINIPORT_WDI_DATA_HANDLERS H, _Out_ UINT32 *pExtra)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)MiniportAdapterContext;
    NDIS_MINIPORT_WDI_DATA_HANDLERS h;
    QCLOG("WDI: TalTxRxInitialize");
    A->DpHandle = DpHandle;
    RtlZeroMemory(&A->DpApi, sizeof(A->DpApi));
    RtlCopyMemory(&A->DpApi, Api, min((ULONG)Api->Header.Size, (ULONG)sizeof(NDIS_WDI_DATA_API)));
    if (A->RxPool == NULL) QcwRxPoolAlloc(A);
    *pExtra = 0;
    *pCtx = (TAL_TXRX_HANDLE)A;
    RtlZeroMemory(&h, sizeof(h));
    h.Header.Type = NDIS_OBJECT_TYPE_MINIPORT_WDI_DATA_HANDLERS;
    h.Header.Revision = NDIS_OBJECT_TYPE_MINIPORT_WDI_DATA_HANDLERS_REVISION_1;
    h.Header.Size = NDIS_SIZEOF_MINIPORT_WDI_DATA_HANDLERS_REVISION_1;
    h.TxAbortHandler = QcwTxAbort;
    h.TxTargetDescInitHandler = QcwTxTargetDescInit;
    h.TxTargetDescDeInitHandler = QcwTxTargetDescDeInit;
    h.TxDataSendHandler = QcwTxDataSend;
    h.TxTalSendHandler = QcwTxTalSend;
    h.TxTalSendCompleteHandler = QcwTxTalSendComplete;
    h.TxTalQueueInOrderHandler = QcwTxTalQueueInOrder;
    h.TxPeerBacklogHandler = QcwTxPeerBacklog;
    h.RxStopHandler = QcwRxStop;
    h.RxFlushHandler = QcwRxFlush;
    h.RxRestartHandler = QcwRxRestart;
    h.RxGetMpdusHandler = QcwRxGetMpdus;
    h.RxReturnFramesHandler = QcwRxReturnFrames;
    h.RxResumeHandler = QcwRxResume;
    h.RxThrottleHandler = QcwRxThrottle;
    h.RxPpduRssiHandler = QcwRxPpduRssi;
    h.TalTxRxStartHandler = QcwTalTxRxStart;
    h.TalTxRxStopHandler = QcwTalTxRxStop;
    h.TalTxRxAddPortHandler = QcwTalTxRxAddPort;
    h.TalTxRxDeletePortHandler = QcwTalTxRxDeletePort;
    h.TalTxRxSetPortOpModeHandler = QcwTalTxRxSetPortOpMode;
    h.TalTxRxResetPortHandler = QcwTalTxRxResetPort;
    h.TalTxRxPeerConfigHandler = QcwTalTxRxPeerConfig;
    h.TalTxRxPeerDeleteConfirmHandler = QcwTalTxRxPeerDeleteConfirm;
    RtlCopyMemory(H, &h, sizeof(h));
    return NDIS_STATUS_SUCCESS;
}

static VOID QcwTalTxRxDeinitialize(_In_ TAL_TXRX_HANDLE C)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)C;
    QCLOG("WDI: TalTxRxDeinitialize (tx %lu dropped %lu, rx %lu dropped %lu)", A->TxFrames, A->TxDropped, A->RxFrames, A->RxDropped);
    A->PeerCreated = FALSE;
    QcwRxFlushPending(A);
    QcwRxPoolFree(A);
    A->DpHandle = NULL;
    RtlZeroMemory(&A->DpApi, sizeof(A->DpApi));
}

/* ---------- registration ---------- */

extern "C" NDIS_STATUS QcWdiRegister(_In_ PDRIVER_OBJECT DriverObject, _In_ PUNICODE_STRING RegistryPath,
                                     _In_ PNDIS_MINIPORT_DRIVER_CHARACTERISTICS Chars, _Out_ NDIS_HANDLE *DriverHandle)
{
    NDIS_MINIPORT_DRIVER_WDI_CHARACTERISTICS wc;
    NDIS_STATUS st;
    RtlZeroMemory(&wc, sizeof(wc));
    wc.Header.Type = NDIS_OBJECT_TYPE_MINIPORT_WDI_CHARACTERISTICS;
    wc.Header.Revision = NDIS_MINIPORT_DRIVER_WDI_CHARACTERISTICS_REVISION_1;
    wc.Header.Size = NDIS_SIZEOF_MINIPORT_WDI_CHARACTERISTICS_REVISION_1;
    wc.WdiVersion = WDI_VERSION_1_1_10;      /* the framework on this PC reports 1.1.10 */
    wc.AllocateAdapterHandler = QcwAllocateAdapter;
    wc.FreeAdapterHandler = QcwFreeAdapter;
    wc.OpenAdapterHandler = QcwOpenAdapter;
    wc.CloseAdapterHandler = QcwCloseAdapter;
    wc.StartOperationHandler = QcwStartOperation;
    wc.StopOperationHandler = QcwStopOperation;
    wc.HangDiagnoseHandler = QcwHangDiagnose;
    wc.TalTxRxInitializeHandler = QcwTalTxRxInitialize;
    wc.TalTxRxDeinitializeHandler = QcwTalTxRxDeinitialize;
    st = NdisMRegisterWdiMiniportDriver(DriverObject, RegistryPath, NULL, Chars, &wc, &g_QcwDriverHandle);
    *DriverHandle = g_QcwDriverHandle;
    QCLOG("NdisMRegisterWdiMiniportDriver (WDI 0x%08X) status=0x%08X", wc.WdiVersion, st);
    return st;
}

extern "C" VOID QcWdiDeregister(_In_ NDIS_HANDLE DriverHandle)
{
    NdisMDeregisterWdiMiniportDriver(DriverHandle);
}

/* worker thread: one-line summary of datapath handler activity */
extern "C" VOID QcWdiDpSummary(_In_ PVOID WdiAdapter, _Out_writes_(Len) PCHAR Buf, _In_ ULONG Len)
{
    PQCW_ADAPTER A = (PQCW_ADAPTER)WdiAdapter;
    RtlStringCbPrintfA(Buf, Len,
        "dp: txsend %ld talsend %ld abort %ld | rxstop %ld flush %ld restart %ld resume %ld throttle %ld | peercfg %ld peerdelconf %ld | "
        "resetport %ld opmode %ld delport %ld txrxstop %ld | txq %lu/%lu paused %u | tx frames %lu drop %lu cplreq %lu lastid %lu "
        "pause %lu restart %lu wdog %lu | rx free %lu pend %lu paused %u stopped %u peer %u",
        A->Cnt[C_TXDATASEND], A->Cnt[C_TALSEND], A->Cnt[C_TXABORT], A->Cnt[C_RXSTOP], A->Cnt[C_RXFLUSH], A->Cnt[C_RXRESTART],
        A->Cnt[C_RXRESUME], A->Cnt[C_THROTTLE], A->Cnt[C_PEERCFG], A->Cnt[C_PEERDELCONF], A->Cnt[C_RESETPORT], A->Cnt[C_SETOPMODE],
        A->Cnt[C_DELPORT], A->Cnt[C_TXRXSTOP], A->TxProd - A->TxCons, (ULONG)QCW_TXQ, A->TxPaused,
        A->TxFrames, A->TxDropped, A->TxCplReq, A->TxLastId, A->TxPauseInd, A->TxRestartInd, A->TxWdogInd, A->RxFreeN, A->RxPendN,
        A->RxPaused, A->RxStopped, A->PeerCreated);
}
