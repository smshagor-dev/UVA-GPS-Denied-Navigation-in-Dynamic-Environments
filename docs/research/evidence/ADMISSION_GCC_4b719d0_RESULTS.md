# Executed parser-hardening validation and source-pinned evidence

- PR head tested: `4b719d0afd8020834020ce530c87994483bbd386`.
- Actual merge checkout: `5a95cfbc9fddbe4e73124be09244156d9e345b85`.
- [Linux GCC job](https://github.com/smshagor-dev/UVA-GPS-Denied-Navigation-in-Dynamic-Environments/actions/runs/46180387623/job/141088508649): **339/339 full tests, 82/82 focused tests**, zero failures and zero skipped.
- [Original CI-generated evidence artifact](https://github.com/smshagor-dev/UVA-GPS-Denied-Navigation-in-Dynamic-Environments/actions/runs/46180387623/artifacts/15277722540), outer ZIP SHA-256 `078ab7a18e8f7ced04ef1792a922ea79ba45bac62e18c65f89a42cd3d939a87a`.
- Downloaded and verified all 19 original SHA-256 manifest entries and nested source ZIP integrity. It contains original JUnit, verbose execution, environment report, raw scenario JSON, complete tracked source archive, scripts and tests. The source archive is the tested merge checkout, not a later branch head.
- GCC 13.3.0, CMake 3.31.6, Intel Xeon 6975P-C (4 exposed logical CPUs), Ubuntu x86_64 runner. Different host from earlier GCC run; do not infer relative implementation speedup from host-to-host variation.

## Executed new regressions

| Test | Result |
|---|---|
| EdgePeerProtocol.RawWireLimitIsEnforcedBeforeDecode | Passed |
| EdgePeerProtocol.CborPayloadIntegerOverflowIsRejected | Passed |
| EdgePeerProtocol.CborNonFinitePayloadIsRejected | Passed |
| EdgePeerProtocol.JsonIntegerParsingIsExactAndRangeChecked | Passed |
| peer_replay_native_parity (four families, six seeds each) | Passed |

## Native benchmark samples

10,000 observations per component or mode; timings in ns.

| Component/mode | Mean | p50 | p95 | p99 |
|---|---:|---:|---:|---:|
| CBOR serialization | 202.199 | 188 | 262 | 295 |
| HMAC-SHA256 primitive | 1306.22 | 1289 | 1337 | 1380 |
| Sign path | 2348.87 | 2298 | 2430 | 2970 |
| Verify path | 1667.13 | 1631 | 1758 | 1934 |
| Bitmap decision | 22.7283 | 22 | 24 | 31 |
| Volatile admission | 1725.11 | 1665 | 1799 | 2374 |
| V1 journal admission | 98771.2 | 103139 | 116585 | 144370 |
| V2 journal admission | 100620 | 105431 | 118610 | 145700 |

The fixed scenario counts and timed parity remain separate from any physical validation. All 24 timed synthetic runs report native parity. The rejection-path measurements continue to show distinct metadata and full-verification timing. No timing indistinguishability, physical flight safety, full JSON standards compliance or strict canonical received-byte identity claim is supported.

The prior formatting job failed and emitted an exact clang-format/Black patch. This patch is applied in the follow-up revision, which must be validated independently. No claim is made that the overall PR is green. The journal supplement PDF was generated separately from this checked artifact; the original CI artifact is unchanged.
