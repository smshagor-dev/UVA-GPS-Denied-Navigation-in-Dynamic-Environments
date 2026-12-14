#!/usr/bin/env python3
"""Build a source-pinned software evidence bundle after successful native tests.

The bundle is an evidence supplement, not the journal's final manuscript or
proof of physical UAV validation. It never substitutes planned results for data.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import io
import json
import os
import subprocess
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

REQUIRED_REPORTS = (
    "admission-environment.txt",
    "admission-execution.log",
    "admission-junit.xml",
    "junit.xml",
)
SOURCE_FILES = (
    "scripts/peer_replay_scenario_study.py",
    "scripts/peer_replay_trace_analysis.py",
    "scripts/package_admission_evidence.py",
    "tests/test_edge_swarm.cpp",
    "tests/test_swarm_security.cpp",
    "tests/test_package_admission_evidence.py",
    "tests/peer_replay_cache_cli.cpp",
    "tests/test_peer_replay_scenario_study.py",
    "tests/test_peer_replay_trace_analysis.py",
    "docs/research/CBOR_WIRE_SPECIFICATION.md",
    "docs/research/REVIEWER_EVIDENCE_MATRIX.md",
    "docs/research/MANUSCRIPT_SECURITY_MODEL_REVISION.md",
)


def git(*args: str) -> bytes:
    return subprocess.check_output(["git", *args])


REQUIRED_REGRESSIONS = {
    "PeerPacketAuth.ProductionDispatchRejectsBeforeApplicationCallback",
    "PeerPacketAuth.UdpLoopbackRejectsWithoutCallbacks",
    "PeerPacketAuth.InvalidMacDoesNotClassifyReceiverPolicy",
    "PeerPacketAuth.InProcessRejectionTimingCharacterization",
    "PeerPacketAuth.WireAdmissionRejectionsPreservePeerAndConsensusState",
    "SwarmStateCache.VolatileLedgerRefusesNewPeersAtCapacityWithoutEviction",
    "SwarmStateCache.VolatileLedgerSurvivesNonMonotonicTimestampExpiry",
}

TIMING_CASES = (
    "valid",
    "invalid_mac",
    "wrong_epoch",
    "stale",
    "future",
    "unsigned",
)
TIMING_ROUNDS = 10_000


def successful_junit(data: bytes) -> dict[str, int]:
    root = ET.fromstring(data)
    cases = list(root.iter("testcase"))
    if not cases or any(
        case.find("failure") is not None or case.find("error") is not None
        for case in cases
    ):
        raise ValueError("JUnit must contain executed tests with no failures or errors")
    skipped = sum(case.find("skipped") is not None for case in cases)
    if skipped:
        raise ValueError("JUnit contains skipped tests")
    names = {case.attrib.get("name", "") for case in cases}
    missing = REQUIRED_REGRESSIONS - names
    if missing:
        raise ValueError(f"JUnit missing required regressions: {sorted(missing)}")
    if len(names) != len(cases):
        raise ValueError("JUnit contains duplicate test names")
    return {"tests": len(cases), "skipped": skipped}


def validated_timing(data: bytes) -> dict[str, int]:
    rows = csv.DictReader(io.StringIO(data.decode("utf-8")))
    if rows.fieldnames != ["round", "position", "case", "elapsed_ns"]:
        raise ValueError("unexpected raw timing columns")
    counts = dict.fromkeys(TIMING_CASES, 0)
    for index, row in enumerate(rows):
        sample, position = divmod(index, len(TIMING_CASES))
        case = TIMING_CASES[(position + sample) % len(TIMING_CASES)]
        if (
            sample >= TIMING_ROUNDS
            or int(row["round"]) != sample
            or int(row["position"]) != position
            or row["case"] != case
            or int(row["elapsed_ns"]) < 0
            or None in row
        ):
            raise ValueError("invalid raw timing observation")
        counts[case] += 1
    if any(count != TIMING_ROUNDS for count in counts.values()):
        raise ValueError("incomplete raw timing observations")
    return counts


def validated_scenarios(data: bytes) -> dict[str, int]:
    report = json.loads(data)
    if not report.get("native_cpp_per_arrival_verified"):
        raise ValueError("native parity not established")
    expected = {"low_load", "mobile_links", "congested_mesh", "intermittent_link"}
    if set(report["scenarios"]) != expected:
        raise ValueError("four scenario families are required")
    counts = {}
    for family, result in report["scenarios"].items():
        runs = result["runs"]
        if len(runs) != report["seed_count_per_scenario"] or len(runs) < 2:
            raise ValueError("scenario seed count mismatch")
        if len({run["seed"] for run in runs}) != len(runs):
            raise ValueError("duplicate scenario seed")
        for run in runs:
            timed = run["timed_native"]
            if timed["native_verified"] is not True:
                raise ValueError("timed native parity not established")
            if (
                timed["arrivals"]
                != timed["admitted"]
                + timed["freshness_rejections"]
                + timed["sequence_rejections_after_freshness"]
            ):
                raise ValueError("arrival accounting mismatch")
        counts[family] = len(runs)
    return counts


def build(reports: Path, scenario: Path, output: Path) -> None:
    revision = git("rev-parse", "HEAD").decode().strip()
    if os.environ.get("GITHUB_SHA", revision) != revision:
        raise ValueError("CI revision differs from checkout")
    files = {
        f"results/{name}": (reports / name).read_bytes() for name in REQUIRED_REPORTS
    }
    environment = files["results/admission-environment.txt"].decode()
    if not environment.splitlines() or environment.splitlines()[0] != revision:
        raise ValueError("native evidence checkout does not match package source")
    focused = successful_junit(files["results/admission-junit.xml"])
    full = successful_junit(files["results/junit.xml"])
    # CTest runs the focused test in the build tree's tests directory.
    timing_path = scenario.parent / "tests" / "peer-auth-rejection-timing.csv"
    timing_bytes = timing_path.read_bytes()
    timing = validated_timing(timing_bytes)
    files["results/peer-auth-rejection-timing.csv"] = timing_bytes
    scenario_bytes = scenario.read_bytes()
    counts = validated_scenarios(scenario_bytes)
    files["data/peer_replay_native_results.json"] = scenario_bytes
    files["source_revision.txt"] = (revision + "\n").encode()
    metadata = {
        "checkout": revision,
        "run_id": os.environ.get("GITHUB_RUN_ID"),
        "run_attempt": os.environ.get("GITHUB_RUN_ATTEMPT"),
        "full_junit": full,
        "focused_junit": focused,
        "raw_timing_samples": timing,
        "scenario_runs": counts,
        "classification": "software-only synthetic validation",
    }
    event_path = os.environ.get("GITHUB_EVENT_PATH")
    if event_path:
        pull = json.loads(Path(event_path).read_text(encoding="utf-8")).get(
            "pull_request", {}
        )
        metadata["pr_head"] = pull.get("head", {}).get("sha")
        metadata["pr_base"] = pull.get("base", {}).get("sha")
    files["environment.json"] = (json.dumps(metadata, indent=2) + "\n").encode()
    for path in SOURCE_FILES:
        files[path] = git("show", f"{revision}:{path}")
    files[f"source/source-{revision}.zip"] = git("archive", "--format=zip", revision)
    files["README.md"] = (
        "# Authenticated packet admission: software evidence\n\n"
        f"Exact tested Git checkout: {revision}\n\n"
        "The nested source ZIP is the complete tracked source tree for this checkout. "
        "Extract it, install the documented CMake dependencies and run:\n\n"
        "    cmake --preset validation-linux-gcc\n"
        "    cmake --build --preset validation-linux-gcc\n"
        "    ctest --preset validation-linux-gcc --output-on-failure\n"
        "    ctest --preset validation-linux-gcc -V "
        "-R '^(PeerPacketAuth|SwarmStateCache|EdgePeerProtocol)[.]'\n\n"
        "The full native suite includes four-family sequence and timed CBOR parity. "
        "The data directory holds its actual seeded result JSON. Results contains "
        "original JUnit, verbose stdout, raw rejection timing CSV and environment metadata. "
        "The methods and reviewer mapping are working documentation. "
        "This archive does not include physical flight measurements, an external "
        "rollback anchor, a final journal response letter or a supplementary PDF. "
        "The timing results are host-dependent, and the scenarios are uncalibrated. "
        "Do not infer overall CI status from this GCC job alone.\n\n"
        "Validate file integrity after extraction: sha256sum -c SHA256SUMS.txt\n"
    ).encode()
    files["SHA256SUMS.txt"] = "".join(
        f"{hashlib.sha256(data).hexdigest()}  {name}\n"
        for name, data in sorted(files.items())
    ).encode()
    output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(output, "w", compression=zipfile.ZIP_DEFLATED) as archive:
        for name, data in sorted(files.items()):
            archive.writestr(name, data)
    with zipfile.ZipFile(output) as archive:
        if archive.testzip() is not None:
            raise ValueError("corrupt evidence archive")
        with zipfile.ZipFile(
            io.BytesIO(archive.read(f"source/source-{revision}.zip"))
        ) as source:
            if source.testzip() is not None:
                raise ValueError("corrupt source archive")
    print(f"Evidence bundle: {output} ({revision})")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reports", type=Path, required=True)
    parser.add_argument("--scenario", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    build(args.reports, args.scenario, args.output)


if __name__ == "__main__":
    main()
