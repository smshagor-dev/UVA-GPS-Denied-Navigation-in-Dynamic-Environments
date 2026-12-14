# Reviewer evidence matrix — working revision, 2026-11-28

Source of executed results: [GCC report](evidence/ADMISSION_GCC_0b6de97_RESULTS.md), [Clang report](evidence/ADMISSION_CLANG_0b6de97_RESULTS.md). The earlier reviewer-pinned vulnerable source is `d460ca640e2a4bb9b0f6051b4c02823478e0d087`; the original source was inspected, not independently executed in this session. Corrected test results refer to branch head `0b6de9795688e1ab6d73e8f0dd4545c1f8987471`, actual checkout `09de57cf82c1b6c5226b93aab72f8491fe3594c5`. Test names are exact identifiers, not newly invented outcomes.

| Comment | Evidence and correction | Remaining boundary/work |
|---|---|---|
| 1 — per-node keys and revocation | `PerNodeProvisioningRejectsReuseAndIsTransactional`, existing per-node and asymmetric verification tests | Receiver-held symmetric roots permit impersonation if compromised; no hardware key isolation or fleet-wide authenticated provisioning. Formal model must distinguish modes. |
| 2 — epoch keys and asynchronous transition | `EpochDerivedKeyMatchesIndependentKnownAnswer`, `BoundedPreviousEpochAdmissionCannotRollBackSenderLedger` | Startup configuration and trusted out-of-band rollout; not distributed key agreement or forward secrecy. |
| 3 — GPS-denied clock drift | `BoundedHoldoverRejectsExhaustionAndTimestampOverflow`, `HoldoverUncertaintyCannotWidenFreshnessWindow`, `SyntheticClockDriftSensitivity` | Modeled holdover, trusted initial time and oscillator bound; no physical synchronization or drift characterization. |
| 4 — metadata-first checks | `InProcessRejectionTimingCharacterization`, measured locally distinguishable timing | Justify bounded local filtering; cannot claim prevented information leakage. Review transport-visible diagnostics and external timing separately. |
| 5 — initialization/underflow/rollover | `SlidingWindowBoundsOldPacketsAndLargeJumps`, `EpochChangeResetsWindowButRollbackFails`, `OutboundSequenceExhaustionNeverWraps` | Outbound saturation and manual authorized epoch transition; no seamless rollover or persistent sender counter. |
| 6 — journal integrity and overhead | `AuthenticatedJournalRejectsWrongKeyAndModifiedRecord`, `InProcessLedgerAdmissionLatencySamples` | Valid-prefix rollback remains possible without external anchor; local filesystem measurements, not airborne flash endurance. |
| 7 — exact wire encoding and limits | [Source-derived wire specification](CBOR_WIRE_SPECIFICATION.md) | Payload numeric narrowing and raw ingress size validation require correction and tests; no strict UTF-8/canonical-wire guarantee. |
| 8 — four scenarios and burst loss | `peer_replay_native_parity`, `SyntheticBurstLossAndDelayedArrivalBeyondWindow` | Uncalibrated synthetic scenarios, not measured RF; four-family timed runs yielded no freshness rejection. |
| 9 — in-process timing | `InProcessComponentLatencySamples`, 10,000 samples/component; mean/p50/p95/p99 in GCC log | Bitmap decision excludes map/mutex overhead; machine-specific. |
| 10 — exact wire overhead | `SerializedAuthenticationOverheadByPacketType` | Four representative group-HMAC fixtures; not universal packet-size claim. |
| 11 — replay rejection diagnostics | Distinct receiver reason strings for duplicate and outside-window; both rejection cases exercised | Separate aggregate telemetry counters not established; distinguish malicious replay from benign excessive reordering. |
| 12 — Fsender/Fprofile | Startup-only authentication configuration and mode validation; per-node key map and revocation | Formal definitions and reconciliation of Eq. 7 / Section 7.1 remain manuscript work; file/OS trust assumptions explicit. |
| 13 — notation | Retained ledger state keyed by sender, epoch, highest accepted sequence, bitmap | Unify H_u and bitmap notation across Eqs. 6, 9, 13, 15 in manuscript. |
| 14–18 — related work suggestions | No new citation claims made | Verify bibliographic metadata, methods and relevance before citing; no unsupported literature comparison. |
| 19 — Fig. 2 | Corrected retained 64-position sliding window implemented and tested | Redraw actual algorithm and distinguish duplicate / unseen reordering / out-of-window. |
| 20 — table captions | Not edited | Number all seven tables and check cross-references in manuscript. |
| 21 — PQC placeholder | Existing unsupported-mode regression | Remove standalone generic roadmap subsection; label placeholder only, not PQC protection. |
| Capacity counterexample (additional reviewer) | `VolatileLedgerRefusesNewPeersAtCapacityWithoutEviction` passed (32 accepted first identities; 33rd refused; all admitted repeats rejected) | Lifetime distinct identity bound = capacity; explicitly discuss availability tradeoff. |
| Non-monotonic expiry counterexample | `VolatileLedgerSurvivesNonMonotonicTimestampExpiry` passed | Independent retained ledger does not expire security state based on presentation timestamp. Volatile restart remains excluded. |
| Complete admission and unchanged state/action | `WireAdmissionRejectionsPreservePeerAndConsensusState` passed; actual outputs in GCC report | Component harness, not actual socket or external action. |
| Reproducibility | CI raw outputs and source SHA archived; actual scenario JSON available as CI artifact | Supplementary ZIP layout, README, checksum manifest, exact source archive and supplementary PDF must still be produced and checked. |
| Mathematical claims and title | Evidence narrows contribution to authenticated admission and replay-state retention | Eq. 8 fresh forgery definition, Eq. 9 conditional retention, title/figures/conclusion must be revised; do not imply physical identity from group HMAC. |

This matrix is an engineering evidence tracker, not a claim that every reviewer request is resolved or the manuscript is ready to resubmit.

## Follow-up editor concerns — implementation and evidence gates

The following changes are proposed in the current revision branch; their status is
source implementation, not newly executed evidence. Preserve the earlier pinned
results separately.

| Concern | Implementation / required evidence |
|---|---|
| Metadata-first classification | Signed modes verify the authenticator before time, TTL, epoch and revocation policy; invalid MAC regression checks that metadata does not determine the result. Missing signatures, unknown keys, parsing and lookup costs can still differ. No claim of protocol constant time. |
| Production callback boundary | Actual decoded-message dispatch now gates the application callback on successful edge admission; new regression exercises this production function, not live UDP sockets. |
| Rejection diagnostics | Ingress reports an aggregate rejection result without per-packet rejection logs or rejected packet-specific serialization metrics. Aggregate traffic metrics and lower-layer timing remain observable. |
| Timing evidence | Focused CI exports all 60,000 rejection-timing observations in execution order; the package requires the CSV and validates counts and order. Compare against a separately executed baseline before reporting mitigation effects. |
| Reproducibility | Require named security regressions in full and focused JUnit and reject skipped, failed or duplicate tests. New results must refer to the final checkout. |
| Outstanding | Live transport experiment, timing statistics, independent archive verification, complete reviewer comments and version-specific DOI. |

### Linux UDP regression (pending execution)

`PeerPacketAuth.UdpLoopbackRejectsWithoutCallbacks` binds an ephemeral IPv4
loopback socket and invokes the production receive loop without multicast or
heartbeat traffic. Two valid signed packets are positive controls; duplicate,
invalid-MAC, unsigned and malformed-CBOR datagrams must not invoke application
or peer callbacks. The Linux evidence pack requires this named test to pass.
This is a receive-path correctness test, not remote timing or RF validation.
