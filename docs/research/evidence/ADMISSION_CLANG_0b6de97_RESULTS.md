# Executed software validation — 2026-11-28

## Provenance

- PR head: `0b6de9795688e1ab6d73e8f0dd4545c1f8987471`.
- Actual PR merge checkout: `09de57cf82c1b6c5226b93aab72f8491fe3594c5`.
- [Linux Clang Release job](https://github.com/smshagor-dev/UVA-GPS-Denied-Navigation-in-Dynamic-Environments/actions/runs/46178782928/job/141083477981).
- [Original CI artifact](https://github.com/smshagor-dev/UVA-GPS-Denied-Navigation-in-Dynamic-Environments/actions/runs/46178782928/artifacts/15276594388), `ctest-linux-clang-release-09de57cf82c1b6c5226b93aab72f8491fe3594c5`.
- ZIP SHA-256: `1cf76c432ff2cda37c5e1ec384287c98ff9ccc50261a05049363df8e318ee20f`.
- Uncompressed junit.xml SHA-256: `fafed14e0931bf169e3a311688b2e03a0cb8ca846476744011f91bd0b3b45ff4`.
- CTest preset: linux-clang-release; JUnit timestamp 2026-11-28T19:05:52, 335 tests, zero failures, zero skipped.
- [Filtered execution lines](admission-0b6de97-linux-clang-execution.log). Overall CI is not green: formatting failed; other jobs were still running when inspected.

The following numbers were extracted from the downloaded original JUnit artifact's system-out fields, not predicted from the fixture. CTest truncates successful stdout at 1024 bytes in this job. Missing fields are explicitly unavailable and must not be estimated. Results are one software host/toolchain, not airborne hardware. The Linux GCC verbose output and full scenario JSON are needed for complete results.

## Native in-process components (ns, 10000 samples per component)

| Component | Mean | p50 | p95 | p99 |
|---|---:|---:|---:|---:|
| CBOR serialization | 135.899 | 125 | 193 | 232 |
| HMAC-SHA256 primitive | 1308.95 | 1282 | 1347 | 1654 |
| Sign path | 2292.5 | 2242 | 2354 | 3258 |
| Verify path | 1606.74 | 1573 | 1680 | 2121 |
| Production bitmap decision | 23.687 | 23 | unavailable | unavailable |

Bitmap measurement includes timer overhead, not map/mutex costs.

## Ledger admission (ns, 10000 samples per mode)

| Mode | Mean | p50 | p95 | p99 |
|---|---:|---:|---:|---:|
| Volatile | 1660.84 | 1620 | 1720 | 2228 |
| V1 journal | 99827 | 103264 | 114260 | 152025 |
| V2 authenticated journal | 101146 | 104703 | 117289 | 179321 |

This includes cache admission and synchronous filesystem I/O, not signature generation or verification. It is not representative flash-wear or airborne latency evidence.

## Exact encoded CBOR sizes

| Packet | Empty auth field bytes | Signed bytes | Added bytes | eta_auth (fraction) |
|---|---:|---:|---:|---:|
| Heartbeat | 78 | 155 | 77 | 0.987179 |
| Obstacle digest | 39 | 116 | 77 | 1.97436 |
| Consensus state | 38 | 115 | 77 | 2.02632 |
| Emergency corridor | 89 | 166 | 77 | 0.865169 |

## Clock drift sensitivity (synthetic, 361 attempts each)

| Sender ppm | Nominal accepted | Holdover accepted | Holdover unavailable |
|---:|---:|---:|---:|
| -200 | 242 | 156 | 44 |
| -100 | 361 | 234 | 44 |
| 0 | 361 | 317 | 44 |
| 100 | 351 | 167 | 44 |
| 200 | 176 | 112 | unavailable |

These counts characterize the specified conservative bound, not real clock synchronization.

## Local verification timing (ns; 10000 samples per case)

| Case | Mean | p50 | p95 | p99 |
|---|---:|---:|---:|---:|
| Valid | 1604.58 | 1568 | 1668 | 1843 |
| Invalid MAC | 1584.21 | 1558 | 1653 | 1790 |
| Wrong epoch | 31.6927 | 30 | 32 | 35 |
| Stale | 35.1026 | 34 | 37 | 40 |
| Future | 34.9013 | 35 | 37 | 39 |
| Unsigned | unavailable | unavailable | unavailable | unavailable |

The substantial separation of local timings demonstrates that rejection paths are **not timing-indistinguishable**. This does not demonstrate a remote side channel, and no constant-time protocol-level claim is supported.

## Fixed burst trace

Observed: transmitted 128, missing 69, first delivered 59, first admitted 58, first rejected 1, duplicate admitted 0. These are counts of a constructed trace. The native timed four-family parity test also passed (7.22269 seconds), but complete scenario counts are not present in the truncated Clang XML; archive the full GCC scenario JSON before reporting those numbers.

## Compound admission evidence

`PeerPacketAuth.WireAdmissionRejectionsPreservePeerAndConsensusState` passed. The test asserts rejection, unchanged selected peer/cache and consensus fields, unchanged dispatch count and positive-control action. The component harness does not exercise live network sockets or external actuators.

Do not transfer these results to a later revision without testing it and recording its exact checkout. No claim is made that the overall PR is merge-ready.
