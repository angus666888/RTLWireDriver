//
//  RTLDmaRing.cpp
//  RTLWireDriver
//
//  AppleVTD (IOMMU)-safe Tx/Rx DMA ring engine implementation.
//

#include "RTLDmaRing.hpp"
#include "RTLWireDriver.hpp"

#include <libkern/OSByteOrder.h>

namespace {

static uint16_t rtlOnesCompChecksum(const uint8_t *data, uint32_t len, uint32_t initSum = 0) {
    uint32_t sum = initSum;
    while (len >= 2U) {
        sum += (static_cast<uint32_t>(data[0]) << 8) | static_cast<uint32_t>(data[1]);
        data += 2;
        len  -= 2U;
    }
    if (len == 1U) {
        sum += static_cast<uint32_t>(data[0]) << 8;
    }
    while ((sum >> 16) != 0) {
        sum = (sum & 0xFFFFU) + (sum >> 16);
    }
    return static_cast<uint16_t>(~sum & 0xFFFFU);
}

// Realtek 8168/8125 hardware checksum offload corrupts short frames (< 64 bytes)
// when padded to Ethernet minimum length (60 bytes). Compute IP/TCP/UDP checksums
// in software and clear hardware offload bits for these short frames.
static void rtlCompleteShortFrameChecksum(uint8_t *frame, uint32_t rawLen, uint32_t &csumDemand) {
    if (csumDemand == 0 || rawLen < 14U) {
        return;
    }

    uint32_t l2Len = 14U;
    uint16_t etherType = static_cast<uint16_t>((static_cast<uint16_t>(frame[12]) << 8) | frame[13]);
    if (etherType == 0x8100U && rawLen >= 18U) {
        l2Len = 18U;
        etherType = static_cast<uint16_t>((static_cast<uint16_t>(frame[16]) << 8) | frame[17]);
    }

    if (etherType == 0x0800U && rawLen >= l2Len + 20U) {
        uint8_t *ip = frame + l2Len;
        const uint32_t ihl = static_cast<uint32_t>(ip[0] & 0x0FU) * 4U;
        const uint32_t ipTotalLen = (static_cast<uint32_t>(ip[2]) << 8) | ip[3];
        if (ihl < 20U || l2Len + ihl > rawLen) {
            return;
        }

        if ((csumDemand & IONetworkController::kChecksumIP) != 0) {
            ip[10] = 0;
            ip[11] = 0;
            const uint16_t ipCsum = rtlOnesCompChecksum(ip, ihl);
            ip[10] = static_cast<uint8_t>(ipCsum >> 8);
            ip[11] = static_cast<uint8_t>(ipCsum & 0xFFU);
        }

        const uint8_t proto = ip[9];
        if (ipTotalLen > ihl && l2Len + ipTotalLen <= rawLen) {
            uint8_t *l4 = ip + ihl;
            const uint32_t l4Len = ipTotalLen - ihl;
            uint32_t pseudo = 0;
            pseudo += (static_cast<uint32_t>(ip[12]) << 8) | ip[13];
            pseudo += (static_cast<uint32_t>(ip[14]) << 8) | ip[15];
            pseudo += (static_cast<uint32_t>(ip[16]) << 8) | ip[17];
            pseudo += (static_cast<uint32_t>(ip[18]) << 8) | ip[19];
            pseudo += static_cast<uint32_t>(proto);
            pseudo += l4Len;

            if (proto == 17U && (csumDemand & IONetworkController::kChecksumUDP) != 0 && l4Len >= 8U) {
                l4[6] = 0;
                l4[7] = 0;
                uint16_t csum = rtlOnesCompChecksum(l4, l4Len, pseudo);
                if (csum == 0) {
                    csum = 0xFFFFU; // RFC 768
                }
                l4[6] = static_cast<uint8_t>(csum >> 8);
                l4[7] = static_cast<uint8_t>(csum & 0xFFU);
            } else if (proto == 6U && (csumDemand & IONetworkController::kChecksumTCP) != 0 && l4Len >= 20U) {
                l4[16] = 0;
                l4[17] = 0;
                const uint16_t csum = rtlOnesCompChecksum(l4, l4Len, pseudo);
                l4[16] = static_cast<uint8_t>(csum >> 8);
                l4[17] = static_cast<uint8_t>(csum & 0xFFU);
            }
        }
        csumDemand = 0;
    } else if (etherType == 0x86DDU && rawLen >= l2Len + 40U) {
        uint8_t *ip6 = frame + l2Len;
        const uint32_t payloadLen = (static_cast<uint32_t>(ip6[4]) << 8) | ip6[5];
        const uint8_t nextHdr = ip6[6];
        if (l2Len + 40U + payloadLen <= rawLen) {
            uint8_t *l4 = ip6 + 40U;
            uint32_t pseudo = 0;
            for (uint32_t i = 8U; i < 40U; i += 2U) {
                pseudo += (static_cast<uint32_t>(ip6[i]) << 8) | ip6[i + 1U];
            }
            pseudo += payloadLen + static_cast<uint32_t>(nextHdr);

            if (nextHdr == 17U && (csumDemand & IONetworkController::kChecksumUDPIPv6) != 0 && payloadLen >= 8U) {
                l4[6] = 0;
                l4[7] = 0;
                uint16_t csum = rtlOnesCompChecksum(l4, payloadLen, pseudo);
                if (csum == 0) {
                    csum = 0xFFFFU;
                }
                l4[6] = static_cast<uint8_t>(csum >> 8);
                l4[7] = static_cast<uint8_t>(csum & 0xFFU);
            } else if (nextHdr == 6U && (csumDemand & IONetworkController::kChecksumTCPIPv6) != 0 && payloadLen >= 20U) {
                l4[16] = 0;
                l4[17] = 0;
                const uint16_t csum = rtlOnesCompChecksum(l4, payloadLen, pseudo);
                l4[16] = static_cast<uint8_t>(csum >> 8);
                l4[17] = static_cast<uint8_t>(csum & 0xFFU);
            }
        }
        csumDemand = 0;
    }
}

} // anonymous namespace


RTLDmaRing::~RTLDmaRing() {
    cleanup();
}

// ============================================================================
// Allocation & Teardown (100% IOBufferMemoryDescriptor + IODMACommand)
// ============================================================================

bool RTLDmaRing::allocContiguousDmaBuffer(DmaBuffer &buf, uint32_t size, IODirection dir, uint32_t align) {
    freeDmaBuffer(buf);

    const mach_vm_address_t physMask = ~static_cast<mach_vm_address_t>(align - 1U);
    buf.mem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        dir | kIOMemoryPhysicallyContiguous,
        size,
        physMask);
    if (!buf.mem) {
        return false;
    }

    buf.cmd = IODMACommand::withSpecification(
        kIODMACommandOutputHost64,
        64,
        0,
        IODMACommand::kMapped,
        0,
        align);
    if (!buf.cmd) {
        freeDmaBuffer(buf);
        return false;
    }

    if (buf.cmd->setMemoryDescriptor(buf.mem, true) != kIOReturnSuccess) {
        freeDmaBuffer(buf);
        return false;
    }

    UInt64 offset = 0;
    IODMACommand::Segment64 seg {};
    UInt32 numSegs = 1;
    if (buf.cmd->gen64IOVMSegments(&offset, &seg, &numSegs) != kIOReturnSuccess || numSegs != 1) {
        freeDmaBuffer(buf);
        return false;
    }

    buf.virt = static_cast<uint8_t *>(buf.mem->getBytesNoCopy());
    buf.iova = seg.fIOVMAddr;
    buf.size = size;
    bzero(buf.virt, size);
    return true;
}

void RTLDmaRing::freeDmaBuffer(DmaBuffer &buf) {
    if (buf.cmd) {
        buf.cmd->clearMemoryDescriptor(true);
        OSSafeReleaseNULL(buf.cmd);
    }
    OSSafeReleaseNULL(buf.mem);
    buf.virt = nullptr;
    buf.iova = 0;
    buf.size = 0;
}

bool RTLDmaRing::allocLargeTxPool() {
    for (uint32_t i = 0; i < kTxLargePoolCount; ++i) {
        auto &slot = fTxLarge[i];
        slot.mem = IOBufferMemoryDescriptor::withOptions(kIODirectionOut, kTxLargeBufSize, 256);
        if (!slot.mem) {
            freeLargeTxPool();
            return false;
        }

        slot.cmd = IODMACommand::withSpecification(
            kIODMACommandOutputHost64,
            64,
            0,
            IODMACommand::kMapped,
            0,
            1);
        if (!slot.cmd || slot.cmd->setMemoryDescriptor(slot.mem, true) != kIOReturnSuccess) {
            freeLargeTxPool();
            return false;
        }

        UInt64 offset = 0;
        UInt32 numSegs = kMaxLargeSegs;
        if (slot.cmd->gen64IOVMSegments(&offset, slot.segs, &numSegs) != kIOReturnSuccess ||
            numSegs == 0 || offset < kTxLargeBufSize) {
            freeLargeTxPool();
            return false;
        }

        slot.virt    = static_cast<uint8_t *>(slot.mem->getBytesNoCopy());
        slot.numSegs = numSegs;
        slot.inUse   = false;
    }
    return true;
}

void RTLDmaRing::freeLargeTxPool() {
    for (uint32_t i = 0; i < kTxLargePoolCount; ++i) {
        auto &slot = fTxLarge[i];
        if (slot.cmd) {
            slot.cmd->clearMemoryDescriptor(true);
            OSSafeReleaseNULL(slot.cmd);
        }
        OSSafeReleaseNULL(slot.mem);
        slot.virt    = nullptr;
        slot.numSegs = 0;
        slot.inUse   = false;
    }
}

bool RTLDmaRing::allocRxPool(uint32_t bufSize) {
    freeRxPool();
    fRxBufSize = bufSize;

    for (uint32_t i = 0; i < kRxDescCount; ++i) {
        if (!allocContiguousDmaBuffer(fRxSlots[i], bufSize, kIODirectionIn, 256U)) {
            freeRxPool();
            return false;
        }
    }
    return true;
}

void RTLDmaRing::freeRxPool() {
    for (uint32_t i = 0; i < kRxDescCount; ++i) {
        freeDmaBuffer(fRxSlots[i]);
    }
}

bool RTLDmaRing::init(uint32_t mtu, bool debugLog) {
    cleanup();
    fDebugLog = debugLog;

    fTxLock = IOSimpleLockAlloc();
    if (!fTxLock) {
        RTL_ERR("Failed to allocate Tx spinlock");
        return false;
    }

    const uint32_t txRingBytes = kTxDescCount * static_cast<uint32_t>(sizeof(RTLTxDesc));
    const uint32_t rxRingBytes = kRxDescCount * static_cast<uint32_t>(sizeof(RTLRxDesc));

    if (!allocContiguousDmaBuffer(fTxRingBuf, txRingBytes, kIODirectionInOut, 256U) ||
        !allocContiguousDmaBuffer(fRxRingBuf, rxRingBytes, kIODirectionInOut, 256U)) {
        RTL_ERR("Failed to allocate IOMMU-mapped Tx/Rx descriptor rings");
        cleanup();
        return false;
    }

    fTxRing     = reinterpret_cast<RTLTxDesc *>(fTxRingBuf.virt);
    fRxRing     = reinterpret_cast<RTLRxDesc *>(fRxRingBuf.virt);
    fTxRingIova = fTxRingBuf.iova;
    fRxRingIova = fRxRingBuf.iova;

    for (uint32_t i = 0; i < kTxDescCount; ++i) {
        if (!allocContiguousDmaBuffer(fTxSlots[i], kTxNormalBufSize, kIODirectionOut, 256U)) {
            RTL_ERR("Failed to allocate Tx DMA buffer %u", i);
            cleanup();
            return false;
        }
    }

    if (!allocLargeTxPool()) {
        RTL_ERR("Failed to allocate Large/TSO Tx DMA buffer pool");
        cleanup();
        return false;
    }

    const uint32_t rxBufSize = (mtu > 1500U) ? kRxJumboBufSize : kRxStdBufSize;
    if (!allocRxPool(rxBufSize)) {
        RTL_ERR("Failed to allocate Rx DMA buffer pool (bufSize=%u)", rxBufSize);
        cleanup();
        return false;
    }

    resetRings();
    return true;
}

void RTLDmaRing::cleanup() {
    freeRxPool();
    freeLargeTxPool();
    for (uint32_t i = 0; i < kTxDescCount; ++i) {
        freeDmaBuffer(fTxSlots[i]);
        fTxMeta[i] = {};
    }
    freeDmaBuffer(fRxRingBuf);
    freeDmaBuffer(fTxRingBuf);

    fTxRing      = nullptr;
    fRxRing      = nullptr;
    fTxRingIova  = 0;
    fRxRingIova  = 0;
    fTxHead      = 0;
    fTxTail      = 0;
    fTxBusyCount = 0;
    fRxIndex     = 0;
    if (fTxLock) {
        IOSimpleLockFree(fTxLock);
        fTxLock = nullptr;
    }
}

bool RTLDmaRing::resizeRxBuffers(uint32_t mtu) {
    const uint32_t needed = (mtu > 1500U) ? kRxJumboBufSize : kRxStdBufSize;
    if (needed == fRxBufSize && fRxSlots[0].mem != nullptr) {
        return true;
    }

    if (!allocRxPool(needed)) {
        RTL_ERR("Failed to resize Rx buffers to %u bytes", needed);
        return false;
    }

    resetRings();
    return true;
}

void RTLDmaRing::resetRings() {
    if (!fTxRing || !fRxRing) {
        return;
    }

    const IOInterruptState state = fTxLock ? IOSimpleLockLockDisableInterrupt(fTxLock) : 0;

    bzero(fTxRing, kTxDescCount * sizeof(RTLTxDesc));
    fTxRing[kTxDescCount - 1U].opts1 = OSSwapHostToLittleInt32(RTLDescBits::RingEnd);

    for (uint32_t i = 0; i < kTxDescCount; ++i) {
        fTxMeta[i].largeBufIndex = -1;
        fTxMeta[i].isLastFrag    = false;
    }
    for (uint32_t i = 0; i < kTxLargePoolCount; ++i) {
        fTxLarge[i].inUse = false;
    }

    for (uint32_t i = 0; i < kRxDescCount; ++i) {
        uint32_t opts1 = RTLDescBits::DescOwn | fRxBufSize;
        if (i == kRxDescCount - 1U) {
            opts1 |= RTLDescBits::RingEnd;
        }
        fRxRing[i].opts2 = 0;
        fRxRing[i].addr  = OSSwapHostToLittleInt64(fRxSlots[i].iova);
        fRxRing[i].opts1 = OSSwapHostToLittleInt32(opts1);
    }

    __atomic_thread_fence(__ATOMIC_RELEASE);

    fTxHead      = 0;
    fTxTail      = 0;
    fTxBusyCount = 0;
    fRxIndex     = 0;

    if (fTxLock) {
        IOSimpleLockUnlockEnableInterrupt(fTxLock, state);
    }
}

// ============================================================================
// Tx Data Path (Checksum Offload v1/v2, TSO v2, VLAN, Scatter-Gather)
// ============================================================================

int8_t RTLDmaRing::acquireLargeTxBuffer() {
    for (uint32_t step = 0; step < kTxLargePoolCount; ++step) {
        const uint32_t idx = (fTxLargeNext + step) % kTxLargePoolCount;
        if (!fTxLarge[idx].inUse) {
            fTxLarge[idx].inUse = true;
            fTxLargeNext = (idx + 1U) % kTxLargePoolCount;
            return static_cast<int8_t>(idx);
        }
    }
    return -1;
}

uint32_t RTLDmaRing::computeTransportOffset(const uint8_t *frame, uint32_t len, bool &isIPv6) const {
    isIPv6 = false;
    if (len < 14U) {
        return 0;
    }

    uint32_t l2Len = 14U;
    uint16_t etherType = static_cast<uint16_t>((static_cast<uint16_t>(frame[12]) << 8) | frame[13]);
    if (etherType == 0x8100U && len >= 18U) {
        l2Len = 18U;
        etherType = static_cast<uint16_t>((static_cast<uint16_t>(frame[16]) << 8) | frame[17]);
    }

    if (etherType == 0x0800U && len >= l2Len + 20U) {
        const uint32_t ihl = static_cast<uint32_t>(frame[l2Len] & 0x0FU) * 4U;
        return l2Len + (ihl >= 20U ? ihl : 20U);
    }

    if (etherType == 0x86DDU && len >= l2Len + 40U) {
        isIPv6 = true;
        return l2Len + 40U;
    }

    return 0;
}

UInt32 RTLDmaRing::transmitPacket(mbuf_t m,
                                  const RTLHal &hal,
                                  uint32_t csumDemand,
                                  uint32_t tsoFlags,
                                  uint32_t tsoMss,
                                  bool hasVlan,
                                  uint16_t vlanTag,
                                  IONetworkStats *netStats) {
    if (!m || !fTxRing || !fTxLock) {
        return kIOReturnOutputDropped;
    }

    const uint32_t rawLen = static_cast<uint32_t>(mbuf_pkthdr_len(m));
    if (rawLen == 0 || rawLen > kTxLargeBufSize) {
        if (netStats) {
            netStats->outputErrors++;
        }
        return kIOReturnOutputDropped;
    }

    const uint32_t txLen = (rawLen < 60U) ? 60U : rawLen;
    const bool useLarge  = (txLen > kTxNormalBufSize);

    // Phase A (brief spinlock): reclaim completed descriptors & reserve slot(s)
    int8_t   largeIdx    = -1;
    uint32_t firstIdx    = 0;
    uint32_t neededDescs = 1U;
    uint8_t *dstVirt     = nullptr;

    {
        const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fTxLock);
        reclaimTxLocked();

        if (useLarge) {
            largeIdx = acquireLargeTxBuffer();
            if (largeIdx < 0) {
                IOSimpleLockUnlockEnableInterrupt(fTxLock, state);
                return kIOReturnOutputStall;
            }
            auto &lbuf = fTxLarge[static_cast<uint32_t>(largeIdx)];
            dstVirt = lbuf.virt;

            uint32_t remain = txLen;
            neededDescs = 0;
            for (uint32_t s = 0; s < lbuf.numSegs && remain > 0; ++s) {
                const uint32_t segLen = static_cast<uint32_t>(lbuf.segs[s].fLength);
                remain = (remain > segLen) ? (remain - segLen) : 0;
                ++neededDescs;
            }
        }

        if ((kTxDescCount - 1U - fTxBusyCount) < neededDescs) {
            if (largeIdx >= 0) {
                fTxLarge[static_cast<uint32_t>(largeIdx)].inUse = false;
            }
            IOSimpleLockUnlockEnableInterrupt(fTxLock, state);
            return kIOReturnOutputStall;
        }

        firstIdx = fTxHead;
        if (!useLarge) {
            dstVirt = fTxSlots[firstIdx].virt;
        }
        IOSimpleLockUnlockEnableInterrupt(fTxLock, state);
    }

    // Phase B (LOCK-FREE!): copy payload, short-frame SW checksum, and compute offload flags
    mbuf_copydata(m, 0, rawLen, dstVirt);

    if (rawLen < 64U && csumDemand != 0 && (tsoFlags == 0 || tsoMss == 0)) {
        rtlCompleteShortFrameChecksum(dstVirt, rawLen, csumDemand);
    }

    if (txLen > rawLen) {
        bzero(dstVirt + rawLen, txLen - rawLen);
    }

    uint32_t opts1Base = 0;
    uint32_t opts2Base = 0;

    if (hasVlan) {
        opts2Base |= RTLDescBits::TxVlanTag | static_cast<uint32_t>(OSSwapHostToBigInt16(vlanTag));
    }

    const bool useV2 = rtlUsesTxDescV2(hal.getMacVersion());
    bool isIPv6 = false;
    const uint32_t l4Offset = computeTransportOffset(dstVirt, txLen, isIPv6);

    if (useV2) {
        if ((tsoFlags & (MBUF_TSO_IPV4 | MBUF_TSO_IPV6)) != 0 && tsoMss > 0 &&
            l4Offset > 0 && l4Offset <= RTLDescBits::TD1_GTTCPHO_MAX) {
            const uint32_t mss = (tsoMss > RTLDescBits::TD_MSS_MAX) ? RTLDescBits::TD_MSS_MAX : tsoMss;
            if (tsoFlags & MBUF_TSO_IPV4) {
                opts1Base |= RTLDescBits::TD1_GTSENV4;
            } else {
                opts1Base |= RTLDescBits::TD1_GTSENV6;
            }
            opts1Base |= (l4Offset << RTLDescBits::TD1_GTTCPHO_SH);
            opts2Base |= (mss << RTLDescBits::TD1_MSS_SHIFT);
        } else if (csumDemand != 0) {
            if (csumDemand & (IONetworkController::kChecksumTCPIPv6 | IONetworkController::kChecksumUDPIPv6)) {
                if (l4Offset > 0 && l4Offset <= RTLDescBits::TD1_TCPHO_MAX) {
                    opts2Base |= RTLDescBits::TD1_IPv6_CS | (l4Offset << RTLDescBits::TD1_TCPHO_SH);
                    if (csumDemand & IONetworkController::kChecksumTCPIPv6) opts2Base |= RTLDescBits::TD1_TCP_CS;
                    if (csumDemand & IONetworkController::kChecksumUDPIPv6) opts2Base |= RTLDescBits::TD1_UDP_CS;
                }
            } else {
                if (csumDemand & IONetworkController::kChecksumIP)  opts2Base |= RTLDescBits::TD1_IPv4_CS;
                if (csumDemand & IONetworkController::kChecksumTCP) opts2Base |= RTLDescBits::TD1_TCP_CS;
                if (csumDemand & IONetworkController::kChecksumUDP) opts2Base |= RTLDescBits::TD1_UDP_CS;
            }
        }
    } else if (csumDemand != 0) {
        if (csumDemand & IONetworkController::kChecksumIP)  opts1Base |= RTLDescBits::TD0_IP_CS;
        if (csumDemand & IONetworkController::kChecksumTCP) opts1Base |= RTLDescBits::TD0_TCP_CS;
        if (csumDemand & IONetworkController::kChecksumUDP) opts1Base |= RTLDescBits::TD0_UDP_CS;
    }

    // Phase C (brief spinlock): publish hardware descriptor(s) & ring doorbell
    {
        const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fTxLock);

        if (!useLarge) {
            const uint32_t idx = firstIdx;
            uint32_t opts1 = opts1Base | RTLDescBits::DescOwn | RTLDescBits::FirstFrag | RTLDescBits::LastFrag | (txLen & RTLDescBits::TxLenMask);
            if (idx == kTxDescCount - 1U) {
                opts1 |= RTLDescBits::RingEnd;
            }

            fTxRing[idx].addr  = OSSwapHostToLittleInt64(fTxSlots[idx].iova);
            fTxRing[idx].opts2 = OSSwapHostToLittleInt32(opts2Base);
            __atomic_thread_fence(__ATOMIC_RELEASE);
            fTxRing[idx].opts1 = OSSwapHostToLittleInt32(opts1);

            fTxMeta[idx].largeBufIndex = -1;
            fTxMeta[idx].isLastFrag    = true;

            fTxHead = (idx + 1U) & kTxDescMask;
            __atomic_store_n(&fTxBusyCount, fTxBusyCount + 1U, __ATOMIC_RELEASE);
        } else {
            auto &lbuf = fTxLarge[static_cast<uint32_t>(largeIdx)];
            uint32_t firstOpts1 = 0;
            uint32_t remain = txLen;

            for (uint32_t s = 0; s < neededDescs; ++s) {
                const uint32_t idx = (firstIdx + s) & kTxDescMask;
                const uint32_t segMax = static_cast<uint32_t>(lbuf.segs[s].fLength);
                const uint32_t segLen = (remain < segMax) ? remain : segMax;
                remain -= segLen;

                uint32_t opts1 = opts1Base | (segLen & RTLDescBits::TxLenMask);
                if (idx == kTxDescCount - 1U) {
                    opts1 |= RTLDescBits::RingEnd;
                }
                if (s == 0) {
                    opts1 |= RTLDescBits::FirstFrag;
                }
                if (s == neededDescs - 1U) {
                    opts1 |= RTLDescBits::LastFrag;
                }

                fTxRing[idx].addr  = OSSwapHostToLittleInt64(lbuf.segs[s].fIOVMAddr);
                fTxRing[idx].opts2 = OSSwapHostToLittleInt32(opts2Base);

                fTxMeta[idx].largeBufIndex = (s == neededDescs - 1U) ? largeIdx : -1;
                fTxMeta[idx].isLastFrag    = (s == neededDescs - 1U);

                if (s == 0) {
                    firstOpts1 = opts1 | RTLDescBits::DescOwn;
                } else {
                    __atomic_thread_fence(__ATOMIC_RELEASE);
                    fTxRing[idx].opts1 = OSSwapHostToLittleInt32(opts1 | RTLDescBits::DescOwn);
                }
            }

            __atomic_thread_fence(__ATOMIC_RELEASE);
            fTxRing[firstIdx].opts1 = OSSwapHostToLittleInt32(firstOpts1);

            fTxHead = (firstIdx + neededDescs) & kTxDescMask;
            __atomic_store_n(&fTxBusyCount, fTxBusyCount + neededDescs, __ATOMIC_RELEASE);
        }

        hal.triggerTxPoll();
        IOSimpleLockUnlockEnableInterrupt(fTxLock, state);
    }

    if (netStats) {
        netStats->outputPackets++;
    }
    return kIOReturnOutputSuccess;
}

uint32_t RTLDmaRing::reclaimTxLocked() {
    uint32_t reclaimed = 0;
    while (fTxBusyCount > 0) {
        const uint32_t opts1 = OSSwapLittleToHostInt32(fTxRing[fTxTail].opts1);
        if ((opts1 & RTLDescBits::DescOwn) != 0) {
            break;
        }

        const int8_t largeIdx = fTxMeta[fTxTail].largeBufIndex;
        if (largeIdx >= 0 && static_cast<uint32_t>(largeIdx) < kTxLargePoolCount) {
            fTxLarge[static_cast<uint32_t>(largeIdx)].inUse = false;
        }
        fTxMeta[fTxTail].largeBufIndex = -1;
        fTxMeta[fTxTail].isLastFrag    = false;

        fTxTail = (fTxTail + 1U) & kTxDescMask;
        __atomic_store_n(&fTxBusyCount, fTxBusyCount - 1U, __ATOMIC_RELEASE);
        __atomic_store_n(&fTxReclaimSeq, fTxReclaimSeq + 1ULL, __ATOMIC_RELEASE);
        ++reclaimed;
    }
    return reclaimed;
}

uint32_t RTLDmaRing::reclaimTx() {
    if (!fTxLock) {
        return 0;
    }
    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fTxLock);
    const uint32_t reclaimed = reclaimTxLocked();
    IOSimpleLockUnlockEnableInterrupt(fTxLock, state);
    return reclaimed;
}

// ============================================================================
// Rx Data Path (Checksum Validation, VLAN Stripping, Immediate Re-Arm)
// ============================================================================

uint32_t RTLDmaRing::pollRx(RTLWireDriver *driver,
                            IOEthernetInterface *netif,
                            IONetworkStats *netStats,
                            uint32_t budget) {
    if (!driver || !netif || !fRxRing) {
        return 0;
    }

    uint32_t processed = 0;
    uint32_t queued    = 0;
    uint64_t rxBytes   = 0;
    uint64_t rxErrors  = 0;

    while (processed < budget) {
        const uint32_t idx = fRxIndex;
        const uint32_t opts1 = OSSwapLittleToHostInt32(fRxRing[idx].opts1);
        if ((opts1 & RTLDescBits::DescOwn) != 0) {
            break;
        }

        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint32_t opts2 = OSSwapLittleToHostInt32(fRxRing[idx].opts2);

        const bool hasErr = (opts1 & RTLDescBits::RxRes) != 0;
        const bool isComplete = ((opts1 & (RTLDescBits::FirstFrag | RTLDescBits::LastFrag)) ==
                                 (RTLDescBits::FirstFrag | RTLDescBits::LastFrag));
        uint32_t pktLen = opts1 & RTLDescBits::RxLengthMask;

        if (!hasErr && isComplete && pktLen > 4U && pktLen <= fRxBufSize) {
            pktLen -= 4U; // Strip 4-byte Ethernet FCS

            mbuf_t m = driver->allocRxPacket(pktLen);
            if (m) {
                bcopy(fRxSlots[idx].virt, mbuf_data(m), pktLen);

                // Hardware Rx Checksum Offload verification
                uint32_t validCsum = 0;
                const uint32_t proto = opts1 & (RTLDescBits::RxPID1 | RTLDescBits::RxPID0);
                if ((opts2 & RTLDescBits::RxV4F) != 0 && (opts1 & RTLDescBits::RxIPF) == 0) {
                    validCsum |= IONetworkController::kChecksumIP;
                    if (proto == RTLDescBits::RxPID0 && (opts1 & RTLDescBits::RxTCPF) == 0) {
                        validCsum |= IONetworkController::kChecksumTCP;
                    } else if (proto == RTLDescBits::RxPID1 && (opts1 & RTLDescBits::RxUDPF) == 0) {
                        validCsum |= IONetworkController::kChecksumUDP;
                    }
                } else if ((opts2 & RTLDescBits::RxV6F) != 0) {
                    if (proto == RTLDescBits::RxPID0 && (opts1 & RTLDescBits::RxTCPF) == 0) {
                        validCsum |= IONetworkController::kChecksumTCPIPv6;
                    } else if (proto == RTLDescBits::RxPID1 && (opts1 & RTLDescBits::RxUDPF) == 0) {
                        validCsum |= IONetworkController::kChecksumUDPIPv6;
                    }
                }

                if (validCsum != 0) {
                    driver->applyRxChecksum(m, validCsum);
                }

                // Hardware Rx 802.1Q VLAN tag extraction
                if ((opts2 & RTLDescBits::RxVlanTag) != 0) {
                    const uint16_t vlanTag = OSSwapBigToHostInt16(static_cast<uint16_t>(opts2 & RTLDescBits::RxVlanMask));
                    mbuf_set_vlan_tag(m, vlanTag);
                }

                netif->inputPacket(m, pktLen, IONetworkInterface::kInputOptionQueuePacket);
                ++queued;
                rxBytes += pktLen;
                if (netStats) {
                    netStats->inputPackets++;
                }
            } else {
                ++rxErrors;
                if (netStats) {
                    netStats->inputErrors++;
                }
            }
        } else {
            ++rxErrors;
            if (netStats) {
                netStats->inputErrors++;
            }
        }

        // Immediately re-arm Rx descriptor for hardware
        uint32_t newOpts1 = RTLDescBits::DescOwn | fRxBufSize;
        if (idx == kRxDescCount - 1U) {
            newOpts1 |= RTLDescBits::RingEnd;
        }
        fRxRing[idx].opts2 = 0;
        fRxRing[idx].addr  = OSSwapHostToLittleInt64(fRxSlots[idx].iova);
        __atomic_thread_fence(__ATOMIC_RELEASE);
        fRxRing[idx].opts1 = OSSwapHostToLittleInt32(newOpts1);

        fRxIndex = (idx + 1U) & kRxDescMask;
        ++processed;
    }

    if (queued > 0) {
        netif->flushInputQueue();
    }
    if (queued > 0 || rxErrors > 0) {
        driver->recordRxIfnetStats(queued, rxBytes, rxErrors);
    }

    return processed;
}
