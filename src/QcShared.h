/*
 * QcShared.h - interface between the hardware core (QcProbe.c, C) and the WDI layer (QcWdi.cpp, C++).
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#define QC_MAX_BSS        48
#define QC_BSS_FRAME_MAX  1400

typedef struct _QC_BSS_ENTRY {
    UCHAR   Bssid[6];
    UCHAR   IsProbe;            /* 1 = probe response, 0 = beacon */
    UCHAR   Valid;
    ULONG   Freq;               /* MHz */
    LONG    Rssi;               /* dBm */
    ULONG   Len;                /* bytes in Frame (802.11 header included) */
    LONGLONG Time;              /* KeQuerySystemTime when last seen */
    UCHAR   Frame[QC_BSS_FRAME_MAX];
} QC_BSS_ENTRY, *PQC_BSS_ENTRY;

/* connect request handed from the WDI layer to the hardware core */
typedef struct _QC_CONNECT_REQ {
    UCHAR   Bssid[6];
    UCHAR   Ssid[32];
    ULONG   SsidLen;
    ULONG   Freq;               /* MHz */
    LONG    Rssi;
    ULONG   FrameLen;           /* beacon/probe response incl. a 24-byte 802.11 header */
    UCHAR   Frame[QC_BSS_FRAME_MAX];
} QC_CONNECT_REQ, *PQC_CONNECT_REQ;

/* association outcome handed back to the WDI layer */
typedef struct _QC_ASSOC_INFO {
    BOOLEAN Ok;
    BOOLEAN Qos;
    ULONG   WdiStatus;          /* WDI_ASSOC_STATUS */
    ULONG   StatusCode;         /* 802.11 status code from the AP */
    UCHAR   Bssid[6];
    ULONG   Freq;
    LONG    Rssi;
    ULONG   LinkKbps;
    PUCHAR  AssocReq;  ULONG AssocReqLen;      /* frame bodies (no 802.11 header) */
    PUCHAR  AssocResp; ULONG AssocRespLen;
    PUCHAR  Beacon;    ULONG BeaconLen;
} QC_ASSOC_INFO, *PQC_ASSOC_INFO;

/* counters for OID_WDI_GET_STATISTICS */
typedef struct _QC_STATS {
    ULONG64 TxOk, TxMcast, TxErr, TxFailed, TxRelNonAck, RxOk, RxMcast, RxDropped, RxDecrypted;
    ULONG   ChanFreq;
    BOOLEAN Joined;
    UCHAR   Bssid[6];
} QC_STATS, *PQC_STATS;

/* ---- implemented in QcProbe.c ---- */
VOID        QcWdiGetStats(_In_ PVOID HwCtx, _Out_ PQC_STATS S);
VOID        QcLogX(_In_z_ _Printf_format_string_ PCSTR Format, ...);
NDIS_STATUS QcWdiHwOpen(_In_ NDIS_HANDLE MiniportHandle, _In_ PVOID WdiAdapter, _In_ PNDIS_MINIPORT_INIT_PARAMETERS InitParams, _Out_ PVOID *HwCtx);
VOID        QcWdiHwClose(_In_ PVOID HwCtx);
VOID        QcWdiShutdown(_In_ PVOID HwCtx);
VOID        QcWdiSuspend(_In_ PVOID HwCtx);
VOID        QcWdiGetMac(_In_ PVOID HwCtx, _Out_writes_(6) PUCHAR Mac);
VOID        QcWdiRequestScan(_In_ PVOID HwCtx);
ULONG       QcWdiSnapshotBss(_In_ PVOID HwCtx, _Out_writes_(Max) PQC_BSS_ENTRY Out, _In_ ULONG Max);
VOID        QcWdiRequestConnect(_In_ PVOID HwCtx, _In_ const QC_CONNECT_REQ *Req);
VOID        QcWdiRequestDisconnect(_In_ PVOID HwCtx, _In_ USHORT Reason80211);
BOOLEAN     QcWdiInstallKey(_In_ PVOID HwCtx, _In_ BOOLEAN Group, _In_ ULONG KeyIdx, _In_reads_(KeyLen) const UCHAR *Key, _In_ ULONG KeyLen, _In_ ULONG TxMark);
VOID        QcWdiKick(_In_ PVOID HwCtx);

/* ---- implemented in QcWdi.cpp ---- */
NDIS_STATUS QcWdiRegister(_In_ PDRIVER_OBJECT DriverObject, _In_ PUNICODE_STRING RegistryPath,
                          _In_ PNDIS_MINIPORT_DRIVER_CHARACTERISTICS Chars, _Out_ NDIS_HANDLE *DriverHandle);
VOID        QcWdiDeregister(_In_ NDIS_HANDLE DriverHandle);
VOID        QcWdiAdapterShutdown(_In_ NDIS_HANDLE MiniportAdapterContext);   /* MiniportShutdownEx, PASSIVE */
MINIPORT_OID_REQUEST        QcWdiOidRequest;
MINIPORT_CANCEL_OID_REQUEST QcWdiCancelOid;
VOID        QcWdiOnScanDone(_In_ PVOID WdiAdapter, _In_ BOOLEAN Ok);
VOID        QcWdiOnConnectDone(_In_ PVOID WdiAdapter, _In_ const QC_ASSOC_INFO *Info);
VOID        QcWdiOnDisconnectDone(_In_ PVOID WdiAdapter);
VOID        QcWdiOnLinkLost(_In_ PVOID WdiAdapter, _In_reads_(6) const UCHAR *Bssid, _In_ ULONG WdiReason);
BOOLEAN     QcWdiTxDequeue(_In_ PVOID WdiAdapter, _Out_writes_(2048) PUCHAR Eth, _Out_ PULONG Len, _Out_ PULONG Tid);
ULONG       QcWdiTxDequeuedCount(_In_ PVOID WdiAdapter);
VOID        QcWdiRxFrame(_In_ PVOID WdiAdapter, _In_reads_(Len) const UCHAR *Eth, _In_ ULONG Len, _In_ BOOLEAN EthernetII,
                         _In_reads_(6) const UCHAR *Bssid, _In_ BOOLEAN Protected);
VOID        QcWdiRxIndicate(_In_ PVOID WdiAdapter);
VOID        QcWdiDpSummary(_In_ PVOID WdiAdapter, _Out_writes_(Len) PCHAR Buf, _In_ ULONG Len);

#ifdef __cplusplus
}
#endif
