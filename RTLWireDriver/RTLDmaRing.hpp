//
//  RTLDmaRing.hpp
//  RTLWireDriver
//
//  100% AppleVTD (IOMMU)-safe Tx/Rx DMA ring engine built exclusively on
//  IOBufferMemoryDescriptor + IODMACommand (kMapped / gen64IOVMSegments).
//  Supports hardware IPv4/IPv6 checksum offload, TSO v1/v2, 802.1Q VLAN,
//  and dynamic Jumbo Frame MTU up to 9018 bytes.
//

#ifndef RTLDmaRing_hpp
#define RTLDmaRing_hpp

#include "RTLHal.hpp"
#include <IOKit/IOLocks.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODMACommand.h>
#include <IOKit/network/IOEthernetController.h>
#include <IOKit/network/IOEthernetInterface.h>
#include <sys/kpi_mbuf.h>

class RTLWireDriver;

class RTLDmaRing {
public:
    static constexpr uint32_t kTxDescCount      = 512U;
    static constexpr uint32_t kRxDescCount      = 512U;
    static constexpr uint32_t kTxDescMask       = kTxDescCount - 1U;
    static constexpr uint32_t kRxDescMask       = kRxDescCount - 1U;
    static constexpr uint32_t kTxNormalBufSize  = 2048U;
    static constexpr uint32_t kTxLargeBufSize   = 65536U;
    static constexpr uint32_t kTxLargePoolCount = 64U;
    static constexpr uint32_t kMaxLargeSegs     = 20U;
    static constexpr uint32_t kRxStdBufSize     = 2048U;
    static constexpr uint32_t kRxJumboBufSize   = 9216U;

    RTLDmaRing() = default;
    ~RTLDmaRing();

    RTLDmaRing(const RTLDmaRing &) = delete;
    RTLDmaRing &operator=(const RTLDmaRing &) = delete;

    // Lifecycle
    bool init(uint32_t mtu, bool debugLog);
    void cleanup();
    bool isAllocated() const { return fTxRing != nullptr && fRxRing != nullptr; }

    // Reset ring indices & re-arm all Rx descriptors (for Sleep/Wake & recovery)
    void resetRings();

    // Dynamically reallocate Rx buffers when switching between standard MTU and Jumbo Frame
    bool resizeRxBuffers(uint32_t mtu);

    // 64-bit IOMMU-mapped ring base addresses for hardware programming
    uint64_t getTxRingIova() const { return fTxRingIova; }
    uint64_t getRxRingIova() const { return fRxRingIova; }
    uint32_t getRxBufSize()  const { return fRxBufSize; }

    // Tx Data Path
    UInt32   transmitPacket(mbuf_t m,
                            const RTLHal &hal,
                            uint32_t csumDemand,
                            uint32_t tsoFlags,
                            uint32_t tsoMss,
                            bool hasVlan,
                            uint16_t vlanTag,
                            IONetworkStats *netStats);
    uint32_t reclaimTx();
    uint32_t reclaimTxLocked();
    uint32_t getTxFreeCount() const {
        const uint32_t busy = __atomic_load_n(&fTxBusyCount, __ATOMIC_ACQUIRE);
        return (busy < kTxDescCount - 1U) ? (kTxDescCount - 1U - busy) : 0U;
    }
    uint32_t getTxBusyCount() const { return __atomic_load_n(&fTxBusyCount, __ATOMIC_ACQUIRE); }
    uint64_t getTxReclaimSeq() const { return __atomic_load_n(&fTxReclaimSeq, __ATOMIC_ACQUIRE); }

    // Rx Data Path
    uint32_t pollRx(RTLWireDriver *driver,
                    IOEthernetInterface *netif,
                    IONetworkStats *netStats,
                    uint32_t budget = 128U);

private:
    struct DmaBuffer {
        IOBufferMemoryDescriptor *mem   { nullptr };
        IODMACommand             *cmd   { nullptr };
        uint8_t                  *virt  { nullptr };
        uint64_t                  iova  { 0 };
        uint32_t                  size  { 0 };
    };

    struct LargeTxBuffer {
        IOBufferMemoryDescriptor *mem     { nullptr };
        IODMACommand             *cmd     { nullptr };
        uint8_t                  *virt    { nullptr };
        IODMACommand::Segment64   segs[kMaxLargeSegs] {};
        uint32_t                  numSegs { 0 };
        bool                      inUse   { false };
    };

    struct TxSlotMeta {
        int8_t largeBufIndex { -1 };
        bool   isLastFrag    { false };
    };

    bool allocContiguousDmaBuffer(DmaBuffer &buf, uint32_t size, IODirection dir, uint32_t align);
    void freeDmaBuffer(DmaBuffer &buf);
    bool allocLargeTxPool();
    void freeLargeTxPool();
    bool allocRxPool(uint32_t bufSize);
    void freeRxPool();
    int8_t acquireLargeTxBuffer();
    uint32_t computeTransportOffset(const uint8_t *frame, uint32_t len, bool &isIPv6) const;

    // Descriptor Rings (256-byte aligned, IOMMU-mapped)
    DmaBuffer   fTxRingBuf   {};
    DmaBuffer   fRxRingBuf   {};
    RTLTxDesc  *fTxRing      { nullptr };
    RTLRxDesc  *fRxRing      { nullptr };
    uint64_t    fTxRingIova  { 0 };
    uint64_t    fRxRingIova  { 0 };

    // Packet Buffer Pools (all IOMMU-mapped via IODMACommand)
    DmaBuffer     fTxSlots[kTxDescCount]      {};
    TxSlotMeta    fTxMeta[kTxDescCount]       {};
    LargeTxBuffer fTxLarge[kTxLargePoolCount] {};
    DmaBuffer     fRxSlots[kRxDescCount]      {};

    // Ring Indices
    IOSimpleLock *fTxLock { nullptr };

    uint32_t fTxHead      { 0 }; // Next descriptor to submit
    uint32_t fTxTail      { 0 }; // Next descriptor to reclaim
    uint32_t fTxBusyCount  { 0 };
    uint64_t fTxReclaimSeq { 0 };
    uint32_t fRxIndex     { 0 };
    uint32_t fTxLargeNext { 0 };
    uint32_t fRxBufSize   { kRxStdBufSize };
    bool     fDebugLog    { false };
};

#endif /* RTLDmaRing_hpp */
