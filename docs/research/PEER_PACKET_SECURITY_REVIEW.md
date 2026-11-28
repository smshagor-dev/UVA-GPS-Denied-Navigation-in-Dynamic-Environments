# Peer-packet security: reviewer-facing implementation evidence

This document records what can be reproduced in the current software and what still requires a separate experiment or protocol implementation. It is not a flight-test or hardware-security report.

## Receiver acceptance

For the legacy group-HMAC or opt-in per-node HMAC edge-swarm profile, a packet must satisfy all of the following:

- The packet parses as a complete, bounded CBOR message with representable integer fields and a positive TTL no greater than the receiver-configured `max_packet_ttl_ms` (default 5000 ms).
- Its sender timestamp is no more than `max_clock_skew_ms` (default 2000 ms) **ahead** of receiver time. The TTL does not increase this future bound.
- Its sender timestamp is no more than `ttl_ms + max_clock_skew_ms` **behind** receiver time. Subtraction-based comparisons avoid unsigned timestamp addition overflow.
- Its trust epoch exactly matches the locally configured trust epoch by default. The opt-in epoch-derived per-node HMAC profile can verify the immediate previous epoch until an explicit deadline; the retained ledger still rejects a sender's epoch rollback after that sender advances.
- Its canonical CBOR payload and packet metadata verify against a full HMAC-SHA256 tag using the configured group secret **or** the exact claimed sender's provisioned node key, depending on the selected mode; there is no cross-mode fallback.
- Its sequence number is not a duplicate and falls within a 64-sequence sliding replay window for the claimed peer (or advances the highest accepted sequence number).

In symbols, with receiver time `T`, sender time `t`, skew budget `delta`, packet lifetime `ttl`, and configured maximum lifetime `ttl_max`:

```text
0 < ttl <= ttl_max
-delta <= T - t <= ttl + delta
epoch == receiver_epoch
valid HMAC(configured group key OR claimed sender's node key,
           canonical_cbor(packet with cleared auth_hook))
sequence is new and within the 64-sequence replay window, or advances its watermark
```

All gates must pass. HMAC verification now precedes reporting a valid-looking packet as a replay. An unauthenticated packet with an old sequence should not be treated as verified replay evidence. The receiver reports distinct `invalid_ttl`, `future_timestamp`, `stale_timestamp`, `invalid_signature`, `stale_epoch`, and `replay_detected` outcomes. A packet that fails authentication does not reach the state cache or peer actions.

## Timestamp and clock assumptions

On-wire sender timestamps and the receiver's timestamp comparison now use `std::chrono::system_clock`, not separate nodes' `steady_clock` epochs. **This makes timestamps comparable in principle; it does not synchronize clocks.** Correct acceptance depends on the participating UAV operating-system clocks being synchronized within the configured skew bound. UTC clock synchronization, its source of trust, deliberate clock tampering, loss of synchronization, and time adjustments during flight have not been experimentally validated. The local peer-liveness timer continues to use `steady_clock`. A production deployment needs an authenticated or otherwise trusted time-synchronization strategy with drift monitoring and defined fail-closed behavior when the skew assumption fails.

## Experimental coverage from software tests

Relevant cases in `tests/test_edge_swarm.cpp` cover:

- HMAC-SHA256 known-answer digest and successful signing/verification;
- authenticated payload modification and sender-identifier tampering;
- acceptance and rejection at the *future* skew boundary, regardless of sender TTL;
- rejection of zero and oversized TTL, stale timestamp and zero-skew boundary;
- acceptance at the cache's TTL-plus-skew boundary, rejection beyond it, and persistence of the in-memory high-watermark across short peer expiry;
- verified duplicate/too-old rejection and acceptance of previously unseen reordered packets within the 64-sequence sliding window;
- verifying authenticity before classifying a packet as a replay;
- deterministic packet-delivery traces with adjacent reordering, sparse reordering, and synthetic packet loss; outputs include delivered count, sliding-window false rejection count, and observed out-of-order arrival rate; these **are not** radio-channel measurements;
- CBOR 64-bit header values that would otherwise narrow to 32 bits;
- non-wrapping timestamp expiry arithmetic;
- a **counterexample** to per-node attribution: a group-key holder can sign another sender ID;
- missing signatures, simulation profile exception and unsupported post-quantum modes.

`PeerPacketAuth.InProcessComponentLatencySamples` now specifies 10,000 in-process samples each of CBOR serialization, the **HMAC primitive**, full packet signing, full packet verification and the isolated production replay-bitmap decision. It reports nanosecond mean/p50/p95/p99 and sample count but enforces no machine-dependent speed threshold. Its results must be reported with CPU, OS, compiler, compiler flags, power state and toolchain, and treated as **software latency** until representative airborne hardware is measured. Benchmark logging does not constitute a demonstrated flight-control deadline or guaranteed real-time performance.

Reproduce the regression tests and collect the in-process measurements using a native CMake test build (the exact executable path is build-system dependent):

```sh
ctest --preset validation-linux-gcc --output-on-failure --no-tests=error -R '^(PeerPacketAuth|SwarmStateCache|EdgePeerProtocol)[.]'
./build/tests/test_edge_swarm --gtest_filter=PeerPacketAuth.InProcessComponentLatencySamples
```

The second command is an example and may require using the executable produced by your build preset. Archive raw stdout and machine metadata, not only summary tables.

## Claims not established by this change

1. **Group secret and node capture.** Legacy `hmac_sha256` remains supported and uses one shared group secret. The opt-in `hmac_sha256_per_node` mode accepts only sender-specific MACs from provisioned peer IDs and signs only with the matching local ID. A peer holding just its own signing secret cannot impersonate another peer whose key remains secret. **However, each verifying receiver holds other peers' symmetric keys**; compromising that receiver or its key database can therefore enable impersonation of those peers. This is not asymmetric physical-node identity, distributed enrollment, authenticated key provisioning, hardware-backed key isolation or fleet-wide authenticated revocation. A trust epoch integer does not distribute new secrets.
2. **Receiver restart and cache eviction.** Replay-window state can now be written to an opt-in append-only journal before a packet is admitted and recovered on process restart. If the journal is configured, missing, malformed or unwriteable state fails closed; cache clearing or expiry does not remove journal history. The default remains memory-only, but the independent, capacity-bounded ledger is retained across presentation-cache eviction, expiry and clear for the lifetime of the receiver object. Restart remains outside the volatile guarantee. The journal is **not** tamper-resistant: deletion, offline truncation, rollback, replacement, concurrent writers, or a compromised storage account are outside its security guarantees. No authenticated reboot handshake or trusted hardware counter is established.
3. **Reordering.** The receiver now uses a 64-sequence in-memory sliding bitmap and admits authenticated, unseen out-of-order packets within that bound. Duplicates and packets 64 or more positions behind the watermark remain rejected. An accepted reordered packet is delivered to downstream consumers, but does not overwrite the latest cached peer state. Out-of-window legitimate reordering can still be rejected, and the volatile ledger is retained across presentation-cache eviction and is not durable across process restart.
4. **Key and epoch changes.** An opt-in per-node HKDF profile supports an externally provisioned immediate-previous-epoch deadline and a monotonically advancing sender replay context. There is no synchronized distributed group-rekey handshake, authenticated policy distribution, external rollback anchor, or seamless 32-bit rollover. Outbound sequence exhaustion fails closed.
5. **Radio and flight experiments.** No physical FANET, RF packet-loss/reordering distribution, multi-UAV flight, GNSS-denied clock-sync characterization, or hardware side-channel measurement is established by repository software tests. The benchmark does not establish timing or power side-channel resistance.
6. **Authentication scope.** The changed admission gate applies to the edge peer packet path; it should not be generalized to every message or control channel without separately checking their call sites.

## How to use this evidence in the revised manuscript

- Update the timestamp predicate in Methods to the asymmetric condition above and disclose the trusted-clock/skew assumption.
- Describe CBOR field-length encoding, integer-overflow checks, authenticated bytes and validation order explicitly.
- Separate `INVALID_SIGNATURE` from the policy-based `REPLAY_DETECTED` classification in telemetry and threat discussion.
- Include a concrete packet-reordering example: if authenticated sequence 11 arrives before sequence 10, the later distinct sequence 10 is admitted when it remains in the 64-sequence window; a repeated sequence 10 is rejected. Avoid labeling out-of-window rejection proof of hostile intent.
- Describe legacy group HMAC as group-key possession. Distinguish opt-in sender-specific HMAC from asymmetric or hardware-rooted physical-node identity; receivers with all symmetric peer keys still have signing capability.
- Present the in-process component benchmark only after running it on documented hardware; do not reuse process-launch timing as primitive HMAC latency.
- Distinguish an explicitly configured durable journal from the default memory-only receiver, and preserve journal tampering, clock synchronization, per-node keys, rekey and hardware testing as limitations.
- Pin all reported results to one exact Git commit and archive corresponding source, inputs, configurations, test outputs, and reproducibility instructions in a DOI-assigning repository.

This evidence separates implemented mechanisms, software-observed behavior, assumptions, and proposed extensions. It does not replace the author's point-by-point response to all editor and reviewer comments.

## Optional durable replay journal

Set `PacketAuthConfig::replay_ledger_path` to a private, per-UAV local file path **before packet reception**. The parent directory must already exist, must be protected against access by untrusted local users, and must have only one receiving process writing to the journal. Set `initialize_new_replay_ledger = true` only during explicit first-time provisioning when that path does not exist; disable it for all subsequent starts. A missing file after provisioning must fail closed rather than start an empty replay history.

Each accepted peer-packet admission appends its sender ID, trust epoch, highest sequence and 64-bit replay bitmap, then flushes and synchronizes the file before the receiver updates state or dispatches the packet. Startup rejects malformed records and unterminated writes. Recovery reconstructs the last replay bitmap for each sender. Epochs are still externally configured and do **not** imply real key distribution.

This journal assumes a trusted local filesystem. The optional V2 authenticated record chain detects modified records, wrong keys and incompatible journal formats during recovery, but has no authenticated rollback proof against privileged disk modification, deletion followed by reprovisioning, or a copied older but syntactically valid journal. It does not implement file locking across processes or journal compaction. The file grows for every admitted packet; disk synchronization can add significant latency and flash wear. It is not yet tested for system power loss, filesystem durability, storage exhaustion, malicious file edits, or actual UAV-hardware timing. Do not state certified restart security in a paper on the basis of these software tests.

## Opt-in sender-specific HMAC

Select `AuthMode::PER_NODE_HMAC_SHA256` (text mode `hmac_sha256_per_node`). Each sending UAV must configure `PacketAuthConfig::local_node_id` equal to its actual V2X local ID and `local_signing_secret` with at least 32 bytes of independently generated secret material. Each receiver must provision `trusted_node_secrets` entries keyed by trusted sender ID, containing the corresponding 32-byte-or-longer secrets. **Do not use one secret for multiple UAVs.** Provision keys out of band and protect the receiver's complete key database.

The on-wire tag is `hmac_sha256_node:<64 hex chars>`, distinct from the legacy `hmac_sha256:` tag. Packet `sender_id`, epoch, sequence, timestamps, type and payload remain authenticated as part of canonical CBOR. Unknown IDs, insufficient keys, mismatched signatures, missing tags, and legacy group-HMAC tags in this mode fail closed; no shared-secret/environment fallback is permitted. An HMAC from sender A with its own key cannot validate as sender B unless B's secret is compromised or both were incorrectly provisioned with the same key.

This is **symmetric-key sender separation**, not Ed25519 signatures or a guarantee against receiver compromise. Any recipient with sender B's verification secret can also generate B's HMAC; the implementation lacks key attestation, authenticated remote provisioning/rotation, per-recipient key derivation, physical-UAV identity verification and compromise-resistant storage. The new startup loader validates local and peer root-key separation and revocation records; administrators must still secure and distribute the files out of band. Keep the original legacy group-key spoofing counterexample and report which mode each experiment used.

## Public-key peer authentication option

`AuthMode::MONOCYPHER_EDDSA_BLAKE2B` (text name `monocypher_eddsa_blake2b`) signs authenticated canonical CBOR using the existing embedded Monocypher EdDSA implementation (curve25519 with **BLAKE2b**, **not** RFC 8032 Ed25519/SHA-512). The wire tag is `monocypher_eddsa_blake2b:` followed by 64 signature bytes encoded as 128 hexadecimal characters. It never accepts a group-HMAC or per-node HMAC tag as a fallback.

A sending UAV needs its own independently random, securely provisioned 32-byte `local_eddsa_seed`, and `local_node_id` must equal the network's local UAV ID. Each verifier provisions only the sender-to-public-key map `trusted_node_public_keys`; it does **not** need or store remote sender private seeds. Public keys for out-of-band provisioning can be derived using `monocypherPublicKeyFromSeed`. Test fixtures use deterministic seeds solely to reproduce tests; production key generation, private seed storage and rotation need independent secure provisioning.

Authenticated metadata includes sender ID, trust epoch, sequence, TTL and canonical packet payload. Receiver rejects a sender with no provisioned public key, malformed signatures, identity changes and algorithm downgrades. The existing sliding replay policy still applies after signature verification.

This mode removes the need for receiver-held peer signing secrets but does not demonstrate trusted enrollment, fleet-wide revocation distribution, anti-cloning, compromise resistance, quantum-safe signatures or flight-test validity. **Do not label this implementation Ed25519** or claim interoperability with standard Ed25519 libraries; investigate interoperable RFC 8032 Ed25519 separately.

## Receiver-side sender revocation and deliberate key replacement

In the sender-specific HMAC and Monocypher public-key modes, a receiver can populate `PacketAuthConfig::revoked_sender_ids` with blocked sender identifiers. Even otherwise valid MACs or signatures from a revoked ID then fail with `untrusted_sender` before the replay window is updated. Revoke policies must be distributed and installed independently at **every** receiving UAV. The legacy shared-group-HMAC mode cannot securely revoke an individual sender, since holders of the group key can sign as an unblocked ID. An optional local signing check also blocks cooperative revocation but cannot stop a compromised device that ignores its settings.

A receiver can deliberately replace a sender's public key and move to a newly configured trust epoch. Tests show rejection of the previous epoch and of signatures produced with the previous private key for the new epoch, while signatures produced with the replacement key can validate. This is a **local policy and regression test**, not an implemented fleet-wide key rollout protocol. No consensus, authenticated policy distribution, proof against rollback of receiver trust configuration, or remote key attestation is implemented. Safely deploying key changes still requires a separate enrollment/rotation service with a verified root of trust and fail-closed configuration storage.


## Reviewer revision: retained replay ledger and configuration contract

The corrected receiver uses the replay ledger as the authoritative high-watermark/bitmap store in both volatile and durable modes. Presentation entries can expire or be cleared without deleting ledger records. The default `max_entries=32` now also bounds the total number of distinct sender identities admitted during the lifetime of a receiver object (or recovered journal). This is a conservative **fail-closed capacity policy**, not a dynamic membership/reclamation algorithm: when all slots are occupied, an authenticated new sender is rejected and no existing record is displaced. An already provisioned ledger sender can continue sending fresh unseen sequences. Expiry never frees a ledger slot; retention for the entire object lifetime is stronger than retention until the latest packet validity deadline and avoids backward-timestamp expiry and untrusted clock adjustment ambiguities. A restart of the volatile receiver still loses security state. A new receiver/epoch must be authorized and provisioned before reusing sequence values.

New source-level regression cases (execution must be verified before reporting results):

- `SwarmStateCache.VolatileLedgerRefusesNewPeersAtCapacityWithoutEviction`: 32 first admissions, refusal of sender 33, rejection of all 32 fresh repeats and acceptance of a next sequence from an existing sender.
- `SwarmStateCache.VolatileLedgerSurvivesNonMonotonicTimestampExpiry`: 2000 ms skew, 5000 ms TTL; sender timestamp 12000/sequence 1 then 8000/sequence 2 at receiver time 10000; expiry at 15001; signed sequence 1 remains fresh and must be rejected without restoring presentation state.
- `SwarmStateCache.VolatileClearDoesNotResetReplayLedger`: clearing presentation does not free capacity or replay history.
- `SwarmStateCache.AuthenticatedJournalRejectsWrongKeyAndModifiedRecord`: keyed V2 recovery, wrong-key rejection, refusal to downgrade to an unkeyed open, and modified-record rejection.
- `PeerPacketAuth.EpochDerivedKeyMatchesIndependentKnownAnswer`, `PeerPacketAuth.BoundedPreviousEpochAdmissionCannotRollBackSenderLedger`, `PeerPacketAuth.PerNodeProvisioningRejectsReuseAndIsTransactional`, `EdgePeerProtocol.OutboundSequenceExhaustionNeverWraps`.

### Per-node startup provisioning and epoch transition

Use mode `hmac_sha256_per_node` and provide an owner-protected regular file using `DRONE_EDGE_NODE_KEY_FILE`. On POSIX, the startup check rejects group/other permissions and symlinks; on Windows, the administrator must enforce equivalent ACLs. The file's parent directory and startup environment are trusted. Format:

```text
# Replace placeholders with independently generated 64-character hexadecimal roots.
local <local_sender_id> <local_32_byte_root_hex>
peer <other_sender_id> <peer_32_byte_root_hex>
revoke <blocked_sender_id>
```

The loader rejects malformed, duplicate or wrong-local-ID entries, all-zero roots, shared roots across identities, and local revocation; it updates configuration only when the full file is valid. Do not commit real provisioning files or keys. Each receiver stores other peers' symmetric root keys, so a compromised receiver can impersonate those peers; HKDF does not solve this fundamental symmetric-key limitation.

To opt in to the epoch-separated wire format, set `derive_per_node_epoch_keys: true` in the auth configuration. The packet-key epoch is the trusted configured `trust_epoch`, not a claim about hardware or firmware attestation. Derive a 32-byte key using RFC 5869 HKDF-SHA256 with salt bytes `uav-peer-auth/hkdf-sha256/v1`, input key material = independently provisioned node root, and info bytes `uav-peer-auth/epoch/v1` || sender ID (4-byte big endian) || epoch (8-byte big endian). Use tag prefix `hmac_sha256_node_epoch:`; no fallback to legacy tags. Root compromise affects all epochs derived from that root; revoke/replace the root out of band and advance the configured epoch.

The optional `previous_epoch_accept_until_ms` is an absolute receiver-clock deadline in milliseconds for only the immediate previous epoch. Sender signing uses the current epoch. Each sender's ledger may advance from previous to current exactly once; after advancement, old-epoch admission fails even during the overlap. This favors security over accepting cross-epoch reordered deliveries. Revocation applies to both epochs. Exact-epoch-only behavior remains the default. Deadline enforcement assumes a trustworthy receiver clock; no clock synchronization service or distributed epoch negotiation is supplied. Configuration is startup-only; lifecycle calls are externally serialized. For revocation/rotation, provision the new configuration on each receiver, stop/restart under an explicit trusted rollout policy, preserve journal state as appropriate, and never reuse a compromised root.

Outbound sequence allocation saturates at UINT32_MAX and refuses further transmissions rather than wrapping. Restart with an externally authorized higher epoch (and new root if compromised); this is a manual rollover procedure, not a distributed rollover protocol or persistent sender counter.

### Authenticated journal V2

Set `replay_ledger_path` in the startup configuration and supply a distinct, independently generated 64-character hexadecimal secret in `DRONE_EDGE_REPLAY_LEDGER_KEY` (the ASCII characters are the HMAC key). Use a new private per-receiver path and `initialize_new_replay_ledger: true` only for first provisioning; subsequent starts must disable initialization. V2 and legacy V1 journals are not interchangeable. No automatic migration or reset is authorized.

V2 authenticates the genesis header and each canonical record using HMAC-SHA256 over a domain separator, the previous 32-byte tag, and the record body. It fails closed on wrong keys, changed authenticated records, invalid format and torn records. The key must be independent of packet signing keys. It detects corruption/reordering during recovery under key secrecy but does not detect a valid-prefix truncation, deletion followed by authorized reprovisioning, copied old state or privileged rollback without an external trusted anchor. The single-writer private-filesystem assumption remains; flash durability and overhead must be measured separately.

### Evidence boundary

These are implementation and test-source changes, not recorded executed outcomes. Reproduce the targeted tests with the repository's `validation-linux-gcc` CMake preset and archive the complete native test stdout/JUnit, actual checkout SHA, toolchain, configuration and observed results before changing the manuscript claims. Physical-flight validation, synchronization/drift measurements, wire-level timing side channels, 10,000-iteration performance benchmarks and supplementary ZIP repair remain separate evidence tasks.


The reviewed baseline `d460ca640e2a4bb9b0f6051b4c02823478e0d087` was inspected directly: its volatile replay state falls back to the presentation entry; `trim_to_limit_locked` removes that entry, and `expire` ages it from `last_packet_timestamp_ms`. The corrective branch is based on `2cf654f0338656e59a75a1f23fb0df05c45bb358`, which already includes the sender-specific HMAC/public-key/revocation API and related test source. The baseline diagnostic has not been independently executed in this session. CI's Linux GCC validation job now records a separate focused verbose CTest log, JUnit XML and environment/source metadata alongside its full test reports; the exact checkout commit and its parent commits distinguish PR merge validation from branch-head-only results.


## Phase 1 executed evidence and Phase 2 experimental extensions

The archived [focused Linux GCC execution log](evidence/admission-77fadfa5-linux-gcc.log) is from Actions run 46175916803/job 141074446161, PR head `77fadfa5e1d9ad05b7eaafc1baf571912536d314`, actual merge checkout `6828eefb2528f1302d1ea278f0d10f58dd60807b`. It records 70/70 focused tests passing, including all eight new Phase 1 regressions. Linux GCC, Linux Clang, Windows MSVC and the Security workflow passed; the overall CI workflow failed on formatting and clang-tidy. Do not equate these test results with an overall green CI or with execution of subsequent commits.

New experimental source:

- `PeerPacketAuth.InProcessComponentLatencySamples`: 10,000 samples per component, using a monotonic timer. Bitmap decision is the same pure classifier called by the production cache; measurement includes timer overhead, not hash-map lookup or mutex acquisition.
- `SwarmStateCache.InProcessLedgerAdmissionLatencySamples`: 10,000 verified heartbeat admissions for each of volatile, journal V1 and journal V2. Time includes the real cache admission path and synchronous journal I/O, excludes signing and verification, and represents one test host/filesystem.
- `PeerPacketAuth.SerializedAuthenticationOverheadByPacketType`: exact CBOR size before authentication (empty auth field) and after group-HMAC signing for four representative payload fixtures, including hexadecimal tag and encoding overhead.
- `PeerPacketAuth.WireAdmissionRejectionsPreservePeerAndConsensusState`: component integration harness calls the actual CBOR parser, authentication, cache and consensus manager in receiver order; tests ten negative cases and a positive control. Does not exercise socket transport or external actuation.
- `PeerPacketAuth.SyntheticBurstLossAndDelayedArrivalBeyondWindow`: fixed synthetic trace with 128 transmissions, 69 missing and one first delivery delayed past the bitmap window, plus a repeated delivery. Counts are deterministic fixture characteristics, not estimates of radio performance.

The experimental changes above must be executed and archived at their own corrected source revision before manuscript results are updated. The earlier 70-test archive is not evidence that these newer experiments passed. Clock drift compensation/synchronization and side-channel evaluation remain separate tasks.


## Bounded receiver clock holdover and timed scenario extension

The default packet clock remains the OS wall clock. An opt-in startup-only holdover policy uses the externally synchronized local wall-clock anchor plus elapsed monotonic time for the packet send/receive path. This is not a GPS-independent time synchronization service. It assumes a trusted initial time, a justified oscillator bound and a monotonic clock that continues to measure elapsed time across the intended mission. Do not infer the error bound from untrusted peer timestamps or the existing localization offset monitor.

Configuration fields (illustrative, not measured hardware values):

| Field | Example | Meaning |
|---|---:|---|
| clock_holdover_max_elapsed_ms | 21600000 | Maximum elapsed holdover; 0 disables the optional policy |
| clock_holdover_initial_error_ms | 100 | Initial absolute time uncertainty, including anchor capture uncertainty |
| clock_holdover_bound_ppm | 100 | Configured worst-case oscillator error bound |
| clock_holdover_max_error_ms | 2000 | Maximum accumulated uncertainty, no greater than packet skew budget |

Let U(e) = U0 + ceil(e * ppm / 10^6), where e is elapsed monotonic milliseconds. The reading is unavailable when duration or uncertainty limits are exceeded or timestamp arithmetic cannot be represented. For an available reading T, authentication applies the original skew budget minus U(e), a conservative intersection of freshness acceptance over the receiver uncertainty interval. The previous-epoch deadline is checked at T + U(e). The policy never expands the original future/TTL window. On exhaustion, the edge-packet send/receive path refuses new packets and its presentation cache is invalidated on the expiry path; retained replay history is not cleared. This does not certify other network/control channels, physical flight safety, or safe autonomous resynchronization. Restart/resynchronization requires externally authorized time and preserved replay state or a new authorized epoch. The sender's own clock error must fit the remaining configured skew allowance. A conservative budget can reduce legitimate availability.

Native tests:
- `PeerPacketAuth.BoundedHoldoverRejectsExhaustionAndTimestampOverflow`: uncertainty limit, time limit and overflow boundaries.
- `PeerPacketAuth.HoldoverUncertaintyCannotWidenFreshnessWindow`: future/past exact boundaries and rejection outside them.
- `PeerPacketAuth.SyntheticClockDriftSensitivity`: six hours, one synthetic signed heartbeat per minute, 100 ms modeled delay, sender offsets -200/-100/0/+100/+200 ppm; prints attempted, nominal accepted, conservative accepted and unavailable counts. The receiver uncertainty is modeled, not measured.

The original sequence-only scenario adapter remains unchanged in scope: it fixes authentication timestamp and receiver time. Its new opt-in `--timed` mode takes sender_id, epoch, sequence, tx_ms and rx_ms, signs synthetic heartbeats, serializes and parses CBOR, expires presentation state as receiver time advances, verifies fixed TTL 1000 ms and skew 2000 ms, then invokes the retained replay cache. It reports authentication and admission decisions separately. The Python study compares each arrival against an independent freshness predicate and sequence model, and archives counts per seed and scenario. This validates a composed component path for valid generated HMAC packets, not malformed, adversarial or physical radio inputs; the negative component integration tests address a separate set of cases. The native CTest parity command remains the same and now exercises both modes. Keep these timed results separate from the original nine-transmission fixed fixture.

Metadata checks remain before MAC verification as bounded local rejection gates. The implementation reports diagnostic reasons locally; it does not prove that timing, logs, or other externally visible behavior are indistinguishable. A dedicated measurement of reject-path timing and a review of every transport callback/error response remain necessary before making any information-leakage claim. No new measured results are asserted in this section.

A separate native test, `PeerPacketAuth.InProcessRejectionTimingCharacterization`, now specifies 10,000 samples each for valid, invalid-MAC, wrong-epoch, stale-time, future-time and unsigned packets; the case order rotates per round. It reports mean and percentile timing for local verification calls and checks their expected diagnostic results. The benchmark is not an external attacker timing experiment, a constant-time guarantee, or evidence that the protocol leaks no metadata. Its results require execution at the corrected revision.
