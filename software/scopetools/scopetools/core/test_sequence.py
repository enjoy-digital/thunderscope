#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time
import json
import os
from dataclasses import dataclass, field

# Automated Test Sequences -------------------------------------------------------------------------

@dataclass
class TestStep:
    """A single test step with pass/fail criteria."""
    name:        str
    channel:     int    = 0
    measurement: str    = "Vpp"      # Measurement type (from waveform.measure()).
    min_value:   float  = None       # Minimum acceptable value (None = no min).
    max_value:   float  = None       # Maximum acceptable value (None = no max).
    unit:        str    = "V"        # Display unit.

    # Results (filled after running).
    measured:    float  = None
    passed:      bool   = None
    error:       str    = ""

    def check(self, value):
        """Check if a measured value passes this test step."""
        self.measured = value
        if self.min_value is not None and value < self.min_value:
            self.passed = False
            self.error = f"{value:.4f} < {self.min_value:.4f} {self.unit}"
            return False
        if self.max_value is not None and value > self.max_value:
            self.passed = False
            self.error = f"{value:.4f} > {self.max_value:.4f} {self.unit}"
            return False
        self.passed = True
        self.error = ""
        return True


@dataclass
class TestResult:
    """Results of a complete test sequence run."""
    name:       str
    timestamp:  float
    steps:      list   = field(default_factory=list)
    total:      int    = 0
    passed:     int    = 0
    failed:     int    = 0
    duration_s: float  = 0.0

    @property
    def all_passed(self):
        return self.failed == 0 and self.total > 0

    def __repr__(self):
        status = "PASS" if self.all_passed else "FAIL"
        return f"TestResult({self.name}: {status} {self.passed}/{self.total} in {self.duration_s:.1f}s)"


class TestSequence:
    """Automated test sequence engine.

    Define a list of test steps with pass/fail criteria, run them
    against captured waveforms, and generate reports.
    """
    def __init__(self, name="Test"):
        self.name = name
        self.steps = []

    def add_step(self, name, channel=0, measurement="Vpp",
                 min_value=None, max_value=None, unit="V"):
        """Add a test step."""
        self.steps.append(TestStep(
            name=name, channel=channel, measurement=measurement,
            min_value=min_value, max_value=max_value, unit=unit))

    def run(self, waveform):
        """Run all test steps against a waveform.

        Returns:
            TestResult with pass/fail for each step.
        """
        start_time = time.time()
        result = TestResult(name=self.name, timestamp=start_time)

        for step in self.steps:
            if step.channel not in waveform.raw_data:
                step.measured = None
                step.passed = False
                step.error = f"CH{step.channel} not captured"
            else:
                measurements = waveform.measure(step.channel)
                value = measurements.get(step.measurement, 0)
                step.check(value)

            result.steps.append(step)
            result.total += 1
            if step.passed:
                result.passed += 1
            else:
                result.failed += 1

        result.duration_s = time.time() - start_time
        return result

    def generate_html_report(self, result, filename="test_report.html"):
        """Generate an HTML test report."""
        t = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(result.timestamp))
        status_color = "#4CAF50" if result.all_passed else "#f44336"
        status_text = "PASS" if result.all_passed else "FAIL"

        rows = ""
        for step in result.steps:
            color = "#4CAF50" if step.passed else "#f44336"
            measured = f"{step.measured:.6f}" if step.measured is not None else "N/A"
            min_v = f"{step.min_value}" if step.min_value is not None else "-"
            max_v = f"{step.max_value}" if step.max_value is not None else "-"
            rows += f"""
            <tr>
                <td>{step.name}</td>
                <td>CH{step.channel}</td>
                <td>{step.measurement}</td>
                <td>{measured} {step.unit}</td>
                <td>{min_v}</td>
                <td>{max_v}</td>
                <td style="color:{color};font-weight:bold">{"PASS" if step.passed else "FAIL"}</td>
                <td>{step.error}</td>
            </tr>"""

        html = f"""<!DOCTYPE html>
<html><head><meta charset="utf-8">
<title>360nosc0pe Test Report - {result.name}</title>
<style>
    body {{ font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
           background: #1a1a2e; color: #e0e0e0; padding: 20px; }}
    h1 {{ color: #5090ff; }}
    .status {{ font-size: 2em; color: {status_color}; font-weight: bold; }}
    table {{ border-collapse: collapse; width: 100%; margin: 20px 0; }}
    th, td {{ border: 1px solid #333; padding: 8px 12px; text-align: left; }}
    th {{ background: #16213e; color: #5090ff; }}
    tr:nth-child(even) {{ background: #0f1529; }}
    .summary {{ background: #16213e; padding: 15px; border-radius: 8px; margin: 15px 0; }}
</style></head><body>
<h1>360nosc0pe Test Report</h1>
<div class="summary">
    <p><strong>Test:</strong> {result.name}</p>
    <p><strong>Date:</strong> {t}</p>
    <p><strong>Result:</strong> <span class="status">{status_text}</span></p>
    <p><strong>Score:</strong> {result.passed}/{result.total} passed ({result.duration_s:.2f}s)</p>
</div>
<table>
    <tr><th>Step</th><th>Channel</th><th>Measurement</th><th>Measured</th>
        <th>Min</th><th>Max</th><th>Result</th><th>Error</th></tr>
    {rows}
</table>
<p style="color:#555">Generated by 360nosc0pe scopetools</p>
</body></html>"""

        with open(filename, "w") as f:
            f.write(html)
        print(f"Test report saved to {filename}")
        return filename

    def save(self, path):
        """Save test sequence definition to JSON."""
        data = {
            "name": self.name,
            "steps": [{
                "name": s.name, "channel": s.channel,
                "measurement": s.measurement,
                "min_value": s.min_value, "max_value": s.max_value,
                "unit": s.unit,
            } for s in self.steps]
        }
        with open(path, "w") as f:
            json.dump(data, f, indent=2)

    @classmethod
    def load(cls, path):
        """Load test sequence from JSON."""
        with open(path) as f:
            data = json.load(f)
        seq = cls(name=data["name"])
        for s in data["steps"]:
            seq.add_step(**s)
        return seq
