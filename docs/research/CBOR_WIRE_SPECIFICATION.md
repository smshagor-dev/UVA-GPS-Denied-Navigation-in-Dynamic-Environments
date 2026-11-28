# Edge peer CBOR wire representation (source-derived specification)

Inspection basis: `src/swarm/EdgePeerProtocol.cpp` and `include/swarm/EdgePeerProtocol.hpp` at `0b6de9795688e1ab6d73e8f0dd4545c1f8987471`. This is a byte-level description of the current implementation, not a certification of full CBOR canonicality or every parser constraint.

Top-level encoding is a definite-length CBOR array of exactly 10 elements (initial byte 0x8a):

| Index | Field | Representation |
|---:|---|---|
| 0 | version | unsigned integer 1 |
| 1 | type | unsigned integer 0..7 |
| 2 | sender_id | uint32, nonzero at admission |
| 3 | timestamp_ms | uint64 |
| 4 | sequence_number | uint32 |
| 5 | trust_epoch | uint64 |
| 6 | source | CBOR text; normalized to real, simulation, playback or unavailable |
| 7 | ttl_ms | uint32; positive and at most receiver-configured maximum at verification |
| 8 | auth_hook | CBOR text; cleared to empty string for MAC input |
| 9 | payload | definite-length array, selected by type |

Integer and length encoder uses shortest widths (additional info 0..23, 24/25/26/27 for 1/2/4/8 following bytes), big-endian. Signed integers use major 0 or major 1 (-1-n); floating-point fields are binary64 (0xfb + 8 bytes, big-endian). Booleans are 0xf4/0xf5. Text uses major type 3, array uses type 4. Vector3 = array of exactly three binary64 values.

## Payload arrays (field order)

| Type | Payload fields |
|---:|---|
| 0 heartbeat | peer_count(int), stale_peer_count(int), battery_pct(double), motor_health(double), link_quality(double), emergency_fault(bool), edge_health_status(text), autonomy_state(text) |
| 1 pose_state | position(vec3), velocity(vec3), localization_confidence(double) |
| 2 edge_health | edge_health_status(text), autonomy_state(text), consensus_state(text), mesh_bandwidth_kbps(double), disconnected_operation(bool) |
| 3 obstacle_digest | local_obstacle_count(int), shared_obstacle_count(int), freshness_ms(uint32), digest_id(text) |
| 4 threat_digest | threat_level(text), summary(text), confidence(double) |
| 5 consensus_state | proposal_type(uint 0..4), consensus_state(text), consensus_epoch(uint64), quorum_count(int), local_safety_override(bool) |
| 6 emergency_corridor | center(vec3), radius_m(double), hold_ttl_ms(uint32), summary(text) |
| 7 peer_goodbye | reason(text) |

## Authentication encoding

MAC input is the deterministic reserialization of the decoded packet with normalized source and empty auth_hook, not the original received bytes. Group HMAC-SHA256 uses `hmac_sha256:` followed by 64 hex characters. Sender-specific mode uses `hmac_sha256_node:` or epoch-derived `hmac_sha256_node_epoch:`; asymmetric Monocypher mode is separate. Because decoder normalizes source and accepts some alternative integer encodings, this must not be called a guarantee of byte-for-byte wire identity. The security claim is about authenticated normalized packet semantics.

## Enforced and missing limits

- Reader enforces at most 512 bytes per text field and at most 64 items for any decoded array. Exact top-level and payload shapes, supported version/type, uint32 header ranges, truncated data, indefinite lengths, and trailing data are checked.
- The receiver verifies configured maximum TTL, epoch, authentication and freshness separately. Cache basic validation uses a 1400-byte maximum but, when no raw wire size is provided, estimates via JSON reserialization. The direct CBOR parser at this pinned revision does not independently enforce a total 1400-byte ingress cap before decoding.
- Source inspection found that signed payload counts are cast to int and two unsigned payload quantities are cast to uint32 without complete representability checks. This is an open parser-hardening item, not an established security guarantee. Positive major-0 signed-reader overflow also requires a guard.
- Strict UTF-8 validity, canonical received CBOR, comprehensive finite floating-point bounds, and a universal bounded raw-wire ingress gate are not established by this inspection. State these limitations or implement/test the missing gates before claiming them in the paper.

The specification describes existing bytes and constraints, and explicitly distinguishes intended payload types from actual parser enforcement.

## Parser-hardening revision (pending native revalidation)

The follow-up implementation adds a common 1400-byte raw payload limit at both decoder entry points and before outbound edge transmission. The mesh receiver forwards the observed wire size to cache validation; object-only callers still use the existing JSON-size fallback. CBOR signed payload counts are checked against the destination int range before conversion, unsigned payload freshness/hold quantities against uint32, and all decoded binary64 values must be finite. JSON header and integer payload fields use decimal-token conversion with from_chars, rejecting missing, fractional, negative unsigned, overflowing and exponent-form integers rather than converting through double. This preserves representable uint64 timestamps and epochs exactly. These changes do not replace the legacy regex-based JSON parser with a full standards-compliant parser, establish strict UTF-8 checking or prove byte-level canonical-wire identity. Regression source covers wire size boundaries, payload overflow, non-finite CBOR values and JSON numeric precision; results must be tied to the new tested checkout.
