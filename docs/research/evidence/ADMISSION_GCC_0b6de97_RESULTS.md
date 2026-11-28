# Executed GCC and four-scenario results

## Evidence identity

- Branch head tested: `0b6de9795688e1ab6d73e8f0dd4545c1f8987471`.
- Actual PR merge checkout: `09de57cf82c1b6c5226b93aab72f8491fe3594c5`.
- [GCC native job](https://github.com/smshagor-dev/UVA-GPS-Denied-Navigation-in-Dynamic-Environments/actions/runs/46178782928/job/141083477946): 335/335 full tests and 78/78 focused tests passed.
- [Windows MSVC job](https://github.com/smshagor-dev/UVA-GPS-Denied-Navigation-in-Dynamic-Environments/actions/runs/46178782928/job/141083477989) passed; Linux Clang also passed (see companion report).
- [GCC raw artifact](https://github.com/smshagor-dev/UVA-GPS-Denied-Navigation-in-Dynamic-Environments/actions/runs/46178782928/artifacts/15276084895), ZIP SHA-256 `112f56fb7db54c9f5dd26a4adc8544b1288251440638914263865299b817e0d7`.
- [Scenario JSON artifact](https://github.com/smshagor-dev/UVA-GPS-Denied-Navigation-in-Dynamic-Environments/actions/runs/46178782928/artifacts/15276124958), ZIP SHA-256 `2d1a87899e806bb7ca68ad349dd2a95bdfd3c7add456051cf9f24b6022e7e7ee`; raw JSON SHA-256 `d23ce8e0ae16f8025f8b84cd775905da85e822ee2ab396eb29d8f1568302c586`.
- Raw artifact members: admission-environment.txt (SHA-256 `4dbbf0724f35ea37fbd21094226d2b3c13856dc448b497bcfad8b169fe09eb7d`), admission-junit.xml (`b4bdf6f26a2ec2361a3a25921f555c9a241bdc865d345810b8a7c4c2703bfd7e`), admission-execution.log (`8ef7a40fc2336bacb69a29658d2d8e768301b8debcc251980ba7560453d79f46`), junit.xml (`c1555305259e97648556f95ad9c990da0ce209e05eb1630c21dcf09ef9684f4f`).
- [Repository execution excerpt](admission-0b6de97-linux-gcc-execution.log); raw artifact retained separately. The checkout uses a shallow fetch, so its environment report has an empty parent-list line; branch-head association comes from the workflow run metadata.
- Environment: Linux Ubuntu runner, AMD EPYC 7763 virtualized four logical CPUs, GCC 13.3.0, CMake 3.31.6, `validation-linux-gcc`. No physical flight hardware, controlled power state or dedicated timing host is established.

## 10,000 in-process samples per measured component (ns)

| Component | Mean | p50 | p95 | p99 |
|---|---:|---:|---:|---:|
| CBOR serialization | 264.52 | 251 | 280 | 301 |
| HMAC-SHA256 primitive | 1690.71 | 1663 | 1673 | 1733 |
| Sign path | 3106.22 | 3075 | 3106 | 3256 |
| Verify path | 2198.16 | 2164 | 2204 | 2274 |
| Bitmap decision | 29.0174 | 30 | 31 | 31 |

The last row is the production bitmap decision including timer overhead, not hash-map lookup or mutex acquisition. The prior process-launch measurements must not be used as primitive cryptographic latency.

| Admission mode | Mean ns | p50 ns | p95 ns | p99 ns |
|---|---:|---:|---:|---:|
| Volatile | 2643.26 | 2595 | 2635 | 2826 |
| Journal V1 | 221913 | 204214 | 283803 | 449755 |
| Authenticated journal V2 | 223741 | 205325 | 290245 | 464042 |

10,000 admissions per mode. The measurement includes synchronous local filesystem I/O and cache work but excludes signing and verification. It establishes neither flash endurance nor airborne real-time guarantees.

## Wire bytes

Empty-auth field versus signed group-HMAC CBOR: heartbeat 78/155; obstacle digest 39/116; consensus state 38/115; emergency corridor 89/166. All four increased by 77 bytes, including text prefix, hex tag and additional CBOR length byte. Relative overhead fractions: 0.987179, 1.97436, 2.02632, 0.865169 respectively.

## Four synthetic scenario families

Six independent seeded runs per family, 180 transmissions per peer, total 24 runs. Means of per-seed fractions, not pooled rates; percentile cluster bootstrap intervals describe variability under the chosen uncalibrated generator, not measured radio behavior.

| Family | Loss mean | Reordering mean | Strict benign rejection mean | Window benign rejection mean | Paired window-minus-strict mean | Paired bootstrap 95% |
|---|---:|---:|---:|---:|---:|---|
| low_load | 0.0663580233 | 0.000993605 | 0.000993605 | 0 | -0.000993605 | [-0.0016697383, -0.0003261583] |
| mobile_links | 0.29525463 | 0.43181874 | 0.43181874 | 0 | -0.43181874 | [-0.4388650533, -0.424306185] |
| congested_mesh | 0.4035879633 | 0.6986637167 | 0.6986637167 | 0.0359928767 | -0.66267084 | [-0.6715331733, -0.6557786467] |
| intermittent_link | 0.5744444433 | 0.5331744867 | 0.5331744867 | 0.0012490017 | -0.531925485 | [-0.551575275, -0.508808585] |

| Family | Transmitted | Unique delivered | Duplicate arrivals | Timed arrivals | Freshness rejections | Sequence rejections | Timed admitted |
|---|---:|---:|---:|---:|---:|---:|---:|
| low_load | 3240 | 3025 | 8 | 3033 | 0 | 8 | 3025 |
| mobile_links | 8640 | 6089 | 105 | 6194 | 0 | 105 | 6089 |
| congested_mesh | 8640 | 5153 | 164 | 5317 | 0 | 349 | 4968 |
| intermittent_link | 5400 | 2298 | 52 | 2350 | 0 | 55 | 2295 |

All native per-arrival checks passed. Timed CBOR mode uses valid synthetic HMACs, epoch 1, TTL 1000 ms, skew 2000 ms and ledger capacity 32. The generated arrival delays happened to produce no freshness rejection; separate boundary tests establish rejection behavior. Sequence rejections combine duplicates and legitimate deliveries outside the 64-position window. Do not equate every rejection with an attack. Fixed burst trace: 128 transmissions, 69 missing, 59 unique arrivals, 58 admitted, one outside-window first reception rejected, no duplicate admitted.

## Clock and timing

| Sender ppm | Attempts | Nominal admitted | Holdover admitted | Holdover unavailable |
|---:|---:|---:|---:|---:|
| -200 | 361 | 242 | 156 | 44 |
| -100 | 361 | 361 | 234 | 44 |
| 0 | 361 | 361 | 317 | 44 |
| 100 | 361 | 351 | 167 | 44 |
| 200 | 361 | 176 | 112 | 44 |

Modeled six-hour drift sensitivity; the holdover bound reduces legitimate availability. This is not a GPS-denied hardware measurement.

| Verification case | Mean ns | p50 ns | p95 ns | p99 ns |
|---|---:|---:|---:|---:|
| Valid | 2257.2 | 2153 | 3155 | 3807 |
| Invalid MAC | 2243.65 | 2134 | 3086 | 3767 |
| Wrong epoch | 51.5316 | 50 | 60 | 70 |
| Stale | 42.9884 | 40 | 50 | 51 |
| Future | 43.1061 | 40 | 50 | 51 |
| Unsigned | 59.6651 | 60 | 80 | 90 |

10,000 samples per case. Metadata rejection is locally distinguishable in timing, so do not claim protocol-level constant time or proven absence of information leakage. No remote timing attack experiment or hardware side-channel test is established.

## Negative admission

The integration harness executed all ten cases: malformed CBOR, duplicate, unsigned, tampered sequence, wrong epoch, future skew, stale time, TTL cap, outside-window and ledger capacity. All were rejected; logged dispatch count stayed 1 after the positive initial heartbeat. Assertions checked selected cached peer state, replay bitmap, watermark and consensus fields; a subsequent valid positive control was admitted. It is not a socket/actuator integration test.

These results apply to the pinned tested checkout, not later formatting or parser changes. The complete CI required gate has not been declared green.
