//
//  RTLDmaRing.cpp
//  RTLWireDriver
//
//  AppleVTD (IOMMU)-safe Tx/Rx DMA ring engine implementation.
//

#include "RTLDmaRing.hpp"
#include "RTLWireDriver.hpp"

#include <libkern/OSByteOrder.h>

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
}

// ============================================================================
// Tx Data Path (Checksum Offload v1/v2, TSO v2, VLAN, Scatter-Gather)
// ============================================================================

int8_t RTLDmaRing::acquireLargeTxBuffer() {
    for (uint32_t i = 0; i < kTxLargePoolCount; ++i) {
        if (!fTxLarge[i].inUse) {
            fTxLarge[i].inUse = true;
            return static_cast<int8_t>(i);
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
    if (!m || !fTxRing) {
        return kIOReturnOutputDropped;
    }

    reclaimTx();

    const uint32_t rawLen = static_cast<uint32_t>(mbuf_pkthdr_len(m));
    if (rawLen == 0 || rawLen > kTxLargeBufSize) {
        if (netStats) {
            netStats->outputErrors++;
        }
        return kIOReturnOutputDropped;
    }

    // Pad short frames to 60 bytes to avoid Realtek hardware short-frame pad/csum errata
    const uint32_t txLen = (rawLen < 60U) ? 60U : rawLen;
    const bool useLarge  = (txLen > kTxNormalBufSize);

    int8_t largeIdx = -1;
    uint8_t *dstVirt = nullptr;
    uint32_t neededDescs = 1U;

    if (useLarge) {
        largeIdx = acquireLargeTxBuffer();
        if (largeIdx < 0) {
            return kIOReturnOutputStall;
        }
        auto &lbuf = fTxLarge[static_cast<uint32_t>(largeIdx)];
        dstVirt = lbuf.virt;

        // Calculate how many IOMMU/physical segments cover txLen
        uint32_t remain = txLen;
        neededDescs = 0;
        for (uint32_t s = 0; s < lbuf.numSegs && remain > 0; ++s) {
            const uint32_t segLen = static_cast<uint32_t>(lbuf.segs[s].fLength);
            remain = (remain > segLen) ? (remain - segLen) : 0;
            ++neededDescs;
        }
    }

    if (getTxFreeCount() < neededDescs) {
        if (largeIdx >= 0) {
            fTxLarge[static_cast<uint32_t>(largeIdx)].inUse = false;
        }
        return kIOReturnOutputStall;
    }

    if (!useLarge) {
        dstVirt = fTxSlots[fTxHead].virt;
    }

    // Linearize mbuf chain into IOMMU-mapped buffer (zero raw physical address usage)
    mbuf_copydata(m, 0, rawLen, dstVirt);
    if (txLen > rawLen) {
        bzero(dstVirt + rawLen, txLen - rawLen);
    }

    // Build hardware offload flags (opts1Base, opts2Base)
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
        // Legacy 8168B / 8101E (TD0)
        if (csumDemand & IONetworkController::kChecksumIP)  opts1Base |= RTLDescBits::TD0_IP_CS;
        if (csumDemand & IONetworkController::kChecksumTCP) opts1Base |= RTLDescBits::TD0_TCP_CS;
        if (csumDemand & IONetworkController::kChecksumUDP) opts1Base |= RTLDescBits::TD0_UDP_CS;
    }

    if (!useLarge) {
        const uint32_t idx = fTxHead;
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
        fTxBusyCount += 1U;
    } else {
        auto &lbuf = fTxLarge[static_cast<uint32_t>(largeIdx)];
        const uint32_t firstIdx = fTxHead;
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

        // Hand ownership of the first fragment to hardware LAST so all fragments are valid
        __atomic_thread_fence(__ATOMIC_RELEASE);
        fTxRing[firstIdx].opts1 = OSSwapHostToLittleInt32(firstOpts1);

        fTxHead = (firstIdx + neededDescs) & kTxDescMask;
        fTxBusyCount += neededDescs;
    }

    hal.triggerTxPoll();

    if (netStats) {
        netStats->outputPackets++;
    }
    return kIOReturnOutputSuccess;
}

uint32_t RTLDmaRing::reclaimTx() {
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
        --fTxBusyCount;
        ++reclaimed;
    }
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
                if (netStats) {
                    netStats->inputPackets++;
                }
            } else if (netStats) {
                netStats->inputErrors++;
            }
        } else if (netStats) {
            netStats->inputErrors++;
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

    return processed;
}
