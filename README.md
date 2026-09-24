# PA Power Pooling in RAN
Sector Power Pooling for RAN Node 5G/6G

# Sector Carrier Power Pooling: Technical Architecture & Design Specification

This specification defines the functional architecture, interface structures, and behavioral control loops required to implement dynamic **Sector-Carrier Power Pooling** across the Distributed Unit (**DU/L2**), Baseband Physical Layer (**BB L1**), and Radio Resource Management (**L3/RRM**).

---

## 1. Architectural Overview

Traditional Radio Access Networks (RAN) allocate fixed, static maximum power envelopes to individual sector carriers. During spatial or temporal traffic imbalances (e.g., peak demand in a single sector while adjacent sectors sit idle), fixed budgets cause premature scheduling throttling or dropped connections despite ample overall hardware capacity.

This system establishes a virtualized **PA Pool**, transitioning power distribution from fixed per-carrier constraints to a real-time, closed-loop sharing mechanism across co-located physical Power Amplifiers (PAs).

```
       +----------------------------------------------------+
       |            Layer 3 (RRM / Admission)               |
       +----------------------------------------------------+
              ^                                      |
              | [DU_L3_POWER_POOL_STATUS_REP]        | [L3_DU_POOL_RECONFIG_REQ]
              | (Asynchronous / Delta Triggers)      v (Runtime Policies)
       +----------------------------------------------------+
       |            Distributed Unit (DU L2)                |
       |  +----------------------------------------------+  |
       |  |             PA Pool Coordinator              |  |
       |  +----------------------------------------------+  |
       +----------------------------------------------------+
              ^                                      |
              | [L1_POWER_ESTIMATE_IND]              | [Downlink Scheduled Slices]
              | (Every 10ms - 80ms Window)           v (TTI Scheduler Boundary)
       +----------------------------------------------------+
       |            Baseband Layer 1 (BB L1)                |
       |  +----------------------------------------------+  |
       |  |                Power Estimator               |  |
       |  +----------------------------------------------+  |
       +----------------------------------------------------+
```

### Core Architecture Components

1. **BB L1 Power Estimator:** Calculates exact physical layer consumption metrics—including Energy Per Resource Element (EPRE), Peak-to-Average-Power-Ratio (PAPR), and physical resource block mappings—over a deterministic sliding window.
2. **DU PA Pool Coordinator:** Operates within the MAC/L2 scheduler context. It aggregates the physical metrics from L1, tracks structural borrowing headroom maps across active sectors, and enforces dynamic borrowing policies.
3. **L3 RRM Orchestrator:** Oversees high-level network topology, tracks admission control thresholds, and updates capacity configurations or priority weight parameters in real time.

---

## 2. High-Precision Technical Interface (`pa_pool_interface.h`)

This C/C++ header provides explicit structures designed for low-latency serialization, strict byte alignment boundaries, and packed byte representation for real-time inter-process communication (IPC) buses.

```cpp
/**
 * @file pa_pool_interface.h
 * @brief Structural interface layout for Sector-Carrier Power Pooling.
 * @version 1.2
 * @date 2026
 */

#ifndef PA_POOL_INTERFACE_H
#define PA_POOL_INTERFACE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/*                           Common Definitions                               */
/* ========================================================================== */

#define MAX_SECTORS_PER_POOL    4
#define MAX_CARRIERS_PER_SECTOR 3

/**
 * @brief Unique Message Identifiers for Inter-Layer Routing.
 */
typedef enum {
    MSG_ID_L1_POWER_ESTIMATE_IND        = 0x1001, /**< L1 -> DU: Periodic measurements */
    MSG_ID_DU_L3_POWER_POOL_STATUS_REP  = 0x2001, /**< DU -> L3: Aggregated pooling topology */
    MSG_ID_L3_DU_POOL_RECONFIG_REQ      = 0x3001, /**< L3 -> DU: Runtime policy configuration */
    MSG_ID_DU_L3_POOL_RECONFIG_CNF      = 0x3002  /**< DU -> L3: Reconfiguration acknowledgment */
} PoolMsgId_e;

/**
 * @brief Common Transaction Header prefixed to all inter-layer packets.
 */
typedef struct __attribute__((packed)) {
    uint16_t msgId;         /**< Message identifier tracking token */
    uint16_t length;        /**< Entire packet length including this header */
    uint32_t timestampSfn;  /**< Packed representation: Bits 0-9: SFN, Bits 10-23: Slot */
    uint32_t transactionId; /**< Sequence matching token for tracking requests */
} PoolMsgHeader_t;


/* ========================================================================== */
/*                    SFN & SLOT TIMING MACROS                                */
/* ========================================================================== */

#define PACK_SFN_SLOT(sfn, slot) \
    ((((uint32_t)(sfn) & 0x3FF)) | (((uint32_t)(slot) & 0x3FFF) << 10))

#define UNPACK_SFN(timestamp)  ((timestamp) & 0x3FF)
#define UNPACK_SLOT(timestamp) (((timestamp) >> 10) & 0x3FFF)


/* ========================================================================== */
/*                 LAYER 1 -> DISTRIBUTED UNIT (L1 -> DU)                     */
/* ========================================================================== */

typedef struct __attribute__((packed)) {
    uint8_t  carrierId;       
    uint8_t  reserved;
    uint16_t avgEpre;         /**< Scale: 0.01 dBm */
    uint16_t peakPapr;        /**< Scale: 0.1 dB */
    uint16_t allocatedReCount;/**< Active Physical Resource Elements within tracking window */
} L1CarrierMetrics_t;

typedef struct __attribute__((packed)) {
    uint8_t  sectorId;        
    uint8_t  numCarriers;     
    uint16_t totalSectorPower;/**< Unit: mW */
    L1CarrierMetrics_t carrierMetrics[MAX_CARRIERS_PER_SECTOR];
} L1SectorMetrics_t;

/**
 * @brief Periodic measurement indication generated from the BB L1 Power Estimator.
 */
typedef struct __attribute__((packed)) {
    PoolMsgHeader_t    header;
    uint8_t            numSectors; 
    uint8_t            padding;
    L1SectorMetrics_t  sectorMetrics[MAX_SECTORS_PER_POOL];
} L1PowerEstimateInd_t;


/* ========================================================================== */
/*                 DISTRIBUTED UNIT -> LAYER 3 (DU -> L3)                     */
/* ========================================================================== */

typedef struct __attribute__((packed)) {
    uint8_t  carrierId;
    uint8_t  congestionLevel;    /**< 0: Low, 1: Medium, 2: High, 3: Critical */
    uint16_t currentAllocatedMw; 
} DuCarrierStatus_t;

typedef struct __attribute__((packed)) {
    uint8_t           sectorId;
    uint8_t           numCarriers;
    uint16_t          availableHeadroomMw; 
    uint32_t          isBorrowingActive : 1; 
    uint32_t          reservedBitfield  : 31;
    DuCarrierStatus_t carrierStatus[MAX_CARRIERS_PER_SECTOR];
} DuSectorPoolStatus_t;

/**
 * @brief Aggregated telemetry status vector reported asynchronously by the DU to Layer 3.
 */
typedef struct __attribute__((packed)) {
    PoolMsgHeader_t      header;
    uint16_t             paPoolId;             
    uint16_t             totalPoolCapacityMw;  
    uint8_t              numActiveSectors;
    uint8_t              padding;
    DuSectorPoolStatus_t sectorPoolStatus[MAX_SECTORS_PER_POOL];
} DuL3PowerPoolStatusRep_t;


/* ========================================================================== */
/*             DYNAMIC RECONFIGURATION: LAYER 3 -> DU (L3 -> DU)              */
/* ========================================================================== */

typedef enum {
    CONFIG_MASK_POOL_CAPACITY   = (1 << 0), 
    CONFIG_MASK_REPORT_PERIOD   = (1 << 1), 
    CONFIG_MASK_SECTOR_PRIORITY = (1 << 2)  
} ReconfigMaskFlags_e;

typedef struct __attribute__((packed)) {
    uint8_t  sectorId;
    uint8_t  priorityWeight;       /**< 0: Best Effort, 255: Guaranteed Reserve */
    uint16_t maxBorrowLimitMw;     /**< Hard limit capping borrowed power (mW) */
} DuSectorRuntimeWeight_t;

/**
 * @brief Dynamic runtime policy configuration payload sent from L3 RRM to the DU.
 */
typedef struct __attribute__((packed)) {
    PoolMsgHeader_t         header;
    uint16_t                paPoolId;              
    uint16_t                configMask;            /**< Flag bits defined in ReconfigMaskFlags_e */
    uint32_t                newPoolCapacityMw;     
    uint16_t                reportingPeriodMs;     
    uint8_t                 numConfiguredSectors;  
    uint8_t                 padding;
    DuSectorRuntimeWeight_t sectorWeights[MAX_SECTORS_PER_POOL];
} L3DuPoolReconfigReq_t;

typedef struct __attribute__((packed)) {
    PoolMsgHeader_t header;
    uint16_t        paPoolId;
    uint8_t         statusResult;          /**< 0: Success, 1: Invalid Pool, 2: Out of HW Boundaries */
    uint8_t         padding;
} DuL3PoolReconfigCnf_t;

#ifdef __cplusplus
}
#endif

#endif /* PA_POOL_INTERFACE_H */
```

---

## 3. Algorithmic State Machine & Control Loops

### DU Control Block State Tracking Matrix
The DU coordinator maps execution logic using an internal tracking register layout to validate hardware constraints:

```cpp
#include <iostream>
#include <cstring>
#include <cmath>
#include "pa_pool_interface.h"

struct DuControlRegisters {
    uint16_t poolId;
    uint32_t maxCapacityLimitMw;
    uint16_t reportingIntervalMs;
    uint32_t lastReportedHeadroomMw;
    uint8_t  sectorPriority[MAX_SECTORS_PER_POOL];
};

static DuControlRegisters g_duDeviceContext = {1, 120000, 40, 0, {100, 100, 100, 100}};

/**
 * @brief Process incoming physical telemetry frames from BB L1.
 */
void processL1PowerEstimateInd(const uint8_t* buffer) {
    if (!buffer) return;
    const L1PowerEstimateInd_t* l1Ind = reinterpret_cast<const L1PowerEstimateInd_t*>(buffer);
    
    uint32_t combinedAllocatedPowerMw = 0;
    for (uint8_t s = 0; s < l1Ind->numSectors; ++s) {
        combinedAllocatedPowerMw += l1Ind->sectorMetrics[s].totalSectorPower;
    }

    uint32_t currentHeadroomMw = (g_duDeviceContext.maxCapacityLimitMw > combinedAllocatedPowerMw) ? 
                                 (g_duDeviceContext.maxCapacityLimitMw - combinedAllocatedPowerMw) : 0;

    // Trigger reporting upon detecting structural variance changes greater than 5W
    int32_t deltaVariance = static_cast<int32_t>(currentHeadroomMw - g_duDeviceContext.lastReportedHeadroomMw);
    if (std::abs(deltaVariance) > 5000) {
        std::cout << "[DU Tracker] Headroom variance exceeded trigger delta. Sending status update to L3 RRM.\n";
        g_duDeviceContext.lastReportedHeadroomMw = currentHeadroomMw;
    }
}

/**
 * @brief Process policy updates and runtime adjustments sent from Layer 3 RRM.
 */
void handleL3PoolReconfigReq(const uint8_t* msgBuffer) {
    if (!msgBuffer) return;
    const L3DuPoolReconfigReq_t* req = reinterpret_cast<const L3DuPoolReconfigReq_t*>(msgBuffer);
    
    uint16_t arrivalSfn  = UNPACK_SFN(req->header.timestampSfn);
    uint16_t arrivalSlot = UNPACK_SLOT(req->header.timestampSfn);

    std::cout << "[DU Config] Executing reconfig command at [SFN: " << arrivalSfn << ", Slot: " << arrivalSlot << "]\n";

    if (req->configMask & CONFIG_MASK_POOL_CAPACITY) {
        if (req->newPoolCapacityMw > 200000) { // Physical limits safety check
            std::cerr << "[DU Error] Requested capacity exceeds maximum physical amplifier limits.\n";
            return;
        }
        g_duDeviceContext.maxCapacityLimitMw = req->newPoolCapacityMw;
    }

    if (req->configMask & CONFIG_MASK_REPORT_PERIOD) {
        g_duDeviceContext.reportingIntervalMs = req->reportingPeriodMs;
    }
}
```

---

## 4. Operational Execution Sequence

```
  BB L1 Power Estimator             DU PA Pool Coordinator             L3 RRM Orchestrator
           |                                  |                                 |
           |---- L1_POWER_ESTIMATE_IND ------>|                                 |
           |     (Every 10-80ms interval)     |                                 |
           |                                  |-- Evaluate Power Variance --+   |
           |                                  |   If Delta > Threshold      |   |
           |                                  |<----------------------------+   |
           |                                  |                                 |
           |                                  |-- DU_L3_POWER_POOL_STATUS_REP ->|
           |                                  |                                 |
           |                                  |                                 |-- Analyze Network Load --+
           |                                  |                                 |   Update Power Priorities|
           |                                  |                                 |<-------------------------+
           |                                  |                                 |
           |                                  |<--- L3_DU_POOL_RECONFIG_REQ ----|
           |                                  |                                 |
           |                                  |-- Validate HW Limits --+        |
           |                                  |   Update Config Matrix |        |
           |                                  |<-----------------------+        |
           |                                  |                                 |
           |                                  |--- DU_L3_POOL_RECONFIG_CNF ---->|
```

---

## 5. Deployment Implementation Strategy

* **Task Context Partitioning:** Run the **L1 Power Estimator** inside a high-priority hardware interrupt handler context tied directly to the cell subframe/slot boundaries. Run the **DU Pool Coordinator** inside a non-blocking scheduler thread loop to prevent any timing delays from impacting slot allocations.
* **Telemetry Pacing Control:** Use the dynamic configurations supplied via `L3_DU_POOL_RECONFIG_REQ` to reduce reporting frequencies during low-traffic periods, conserving backhaul and baseband processing resources.
