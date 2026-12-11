#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from scopetools.export.csv_export import export_csv
from scopetools.export.vcd_export import export_vcd
from scopetools.export.sigrok_export import export_sigrok
from scopetools.export.numpy_export import export_numpy
from scopetools.export.wav_export import export_wav
from scopetools.export.numpy_import import load_numpy

def export(waveform, path, format=None):
    """Export a Waveform to a file. Format is auto-detected from extension if not specified."""
    if format is None:
        ext = path.rsplit(".", 1)[-1].lower()
        format = ext
    exporters = {
        "csv":  export_csv,
        "vcd":  export_vcd,
        "sr":   export_sigrok,
        "npy":  export_numpy,
        "npz":  export_numpy,
        "wav":  export_wav,
    }
    exporter = exporters.get(format)
    if exporter is None:
        raise ValueError(f"Unknown export format: {format!r}. Supported: {', '.join(exporters)}")
    exporter(waveform, path)

def load(path):
    """Load a Waveform from a previously exported file.

    Currently supports: .npz (NumPy archive).
    """
    ext = path.rsplit(".", 1)[-1].lower()
    if ext in ("npz", "npy"):
        return load_numpy(path)
    else:
        raise ValueError(f"Cannot load format: {ext!r}. Supported: npz")
