"""Regression checks for the admission evidence gate."""

import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

from scripts import package_admission_evidence as evidence


def junit(names, skipped=False):
    suite = ET.Element("testsuite")
    for name in sorted(names):
        case = ET.SubElement(suite, "testcase", name=name)
        if skipped:
            ET.SubElement(case, "skipped")
    return ET.tostring(suite)


class EvidenceGateTests(unittest.TestCase):
    def test_junit_requires_executed_named_regressions(self):
        names = evidence.REQUIRED_REGRESSIONS
        self.assertEqual(evidence.successful_junit(junit(names))["tests"], len(names))
        with self.assertRaises(ValueError):
            evidence.successful_junit(junit(names, skipped=True))
        with self.assertRaises(ValueError):
            evidence.successful_junit(junit(set(sorted(names)[1:])))

    def test_timing_requires_complete_ordered_samples(self):
        with patch.object(evidence, "TIMING_ROUNDS", 2):
            lines = ["round,position,case,elapsed_ns"]
            for sample in range(2):
                for position in range(len(evidence.TIMING_CASES)):
                    case = evidence.TIMING_CASES[
                        (position + sample) % len(evidence.TIMING_CASES)
                    ]
                    lines.append(f"{sample},{position},{case},12")
            valid = ("\n".join(lines) + "\n").encode()
            self.assertEqual(
                evidence.validated_timing(valid),
                dict.fromkeys(evidence.TIMING_CASES, 2),
            )
            with self.assertRaises(ValueError):
                evidence.validated_timing("\n".join(lines[:-1]).encode())
            lines[1], lines[2] = lines[2], lines[1]
            with self.assertRaises(ValueError):
                evidence.validated_timing("\n".join(lines).encode())


if __name__ == "__main__":
    unittest.main()
