#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from setuptools import setup, find_packages

setup(
    name="scopetools",
    version="0.1",
    description="360nosc0pe - Open-Source FPGA Oscilloscope Tools",
    author="360nosc0pe contributors",
    url="https://github.com/360nosc0pe/scope",
    license="BSD-2-Clause",
    packages=find_packages(),
    install_requires=[
        "numpy",
    ],
    extras_require={
        "gui":  ["dearpygui"],
        "plot": ["matplotlib"],
        "full": ["dearpygui", "matplotlib"],
    },
    entry_points={
        "console_scripts": [
            "scope=scopetools.cli.main:main",
        ],
    },
    python_requires=">=3.8",
)
