"""Decode the mmWave radar lines the `passive` firmware forwards.

The Waveshare HMMD sensor (S3KM1110, 24 GHz) hangs off the ESP32's UART2, and
the firmware (`_components/mmwave_component.h`) prints each complete radar
frame verbatim as

    MMWAVE,<esp_timer_us>,<frame hex>

interleaved with the CSI_DATA rows on the same serial port. `csi_pipeline`
ignores these lines; this module reads them.

Report frame (Waveshare wiki, "Report Mode"), little-endian:
    F4 F3 F2 F1 | len u16 | present u8 | distance u16 | energy u16 x 16 | F8 F7 F6 F5

`distance` is passed through raw: the wiki does not state its unit. Measure it
against a tape before quoting it in centimetres.

Why this exists: the radar sees a *still* person (micro-motion), which CSI on
this link cannot (DATA.md section 7). It is an independent label for every CSI
capture, not ground truth -- it has its own false triggers (fans, curtains).
To check the radar on hardware, ``har/mesh_record.py`` prints radar counts per port.
"""

from __future__ import annotations

import dataclasses
import re
import struct

REPORT_HEAD = bytes.fromhex("F4F3F2F1")
REPORT_TAIL = bytes.fromhex("F8F7F6F5")
_MAC_RE = re.compile(r"^[0-9A-Fa-f]{2}(:[0-9A-Fa-f]{2}){5}$")


@dataclasses.dataclass(frozen=True)
class Reading:
    t_us: int            # esp_timer of the board that printed the line
    present: bool
    distance: int        # raw, unit unverified
    energy: tuple        # one value per 0.7 m distance gate
    source: str | None = None   # mesh MAC of the radar node, when relayed over ESP-NOW


def parse_line(line: str) -> Reading | None:
    """A Reading for a report-frame line; None for ACKs, CSI rows, or junk.

    Two forms: ``MMWAVE,<us>,<hex>`` printed by the radar node itself, and
    ``MMWAVE,<us>,<hex>,<source mac>`` printed by a peer that received the
    report inside the radar node's ESP-NOW broadcast.
    """
    if not line.startswith("MMWAVE,"):
        return None
    parts = line.strip().split(",")
    if len(parts) not in (3, 4):
        return None
    source = parts[3] if len(parts) == 4 else None
    if source is not None and not _MAC_RE.match(source):
        return None
    try:
        t_us = int(parts[1])
        frame = bytes.fromhex(parts[2])
    except ValueError:
        return None
    if frame[:4] != REPORT_HEAD or frame[-4:] != REPORT_TAIL or len(frame) < 13:
        return None
    (length,) = struct.unpack_from("<H", frame, 4)
    body = frame[6:-4]
    if length != len(body) or length < 3 or (length - 3) % 2:
        return None
    present, distance = struct.unpack_from("<BH", body, 0)
    energy = struct.unpack_from(f"<{(length - 3) // 2}H", body, 3)
    return Reading(t_us, bool(present), distance, energy, source)
