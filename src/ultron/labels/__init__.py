"""Ladder label reader: find the type label and the Prüfplakette, zoom in, read them, fill Page 1.

Stages: `locate` (vision model boxes per photo) -> `zoom` (padded, upscaled, contrast-enhanced
crops, view ranking) -> `barcode` (zxing-cpp, deterministic) -> `read` (vision model on the
best crops) -> `fuse` (rules only: barcode cross-check, Prüfplakette status, Page 1 JSON).

The output is evidence for a qualified person, never a safe-to-use verdict. Model output is
data and has no authority over the robot.
"""
