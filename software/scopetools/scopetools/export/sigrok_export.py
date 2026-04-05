#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import zipfile
import struct
import io

# Sigrok Export ------------------------------------------------------------------------------------

def export_sigrok(waveform, path):
    """Export waveform data to Sigrok session (.sr) format.

    Creates a ZIP archive compatible with PulseView containing:
        - metadata: Session metadata (sample rate, channel names).
        - analog-1-<ch>-1: Float32 analog data per channel.

    Use PulseView to open: `pulseview -i capture.sr`
    """
    channels = waveform.channel_list

    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as zf:
        # Version file.
        zf.writestr("version", "2")

        # Metadata.
        meta_lines = [
            "[global]",
            f"sigrok version=0.5.2",
            "",
            "[device 1]",
            f"samplerate={int(waveform.sample_rate)} Hz",
            f"total analog={len(channels)}",
            f"capturefile=analog-1",
            f"unitsize=4",  # float32
            f"total probes={len(channels)}",
        ]
        for i, ch in enumerate(channels):
            meta_lines.append(f"analog{i + 1}=CH{ch}")
        meta_lines.append("")
        zf.writestr("metadata", "\n".join(meta_lines))

        # Analog data files.
        for i, ch in enumerate(channels):
            voltage = waveform.voltage(ch).astype("<f4")  # Little-endian float32.
            buf = io.BytesIO()
            buf.write(voltage.tobytes())
            zf.writestr(f"analog-1-{i + 1}-1", buf.getvalue())

    print(f"Sigrok exported to {path} ({waveform.n_samples} samples, {len(channels)} channels)")
