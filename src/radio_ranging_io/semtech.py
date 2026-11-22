"""Semtech ranging correction for SF6 / BW 1625 kHz, as applied by the LoRa firmware.

The correction table and the short-range polynomial are taken from the Semtech SX1280 driver
(SX1280Lib, RangingCorrection: rangingCorrectionSF6BW1600.h and RangingCorrection.cpp).
Copyright (c) Semtech S.A., Revised BSD License; full license text in
LICENSES/Semtech-BSD.txt. The table was derived on Semtech dev kits; whether it fits other
SX1280 modules has not been verified.
"""
from __future__ import annotations

BW_KHZ = 1625.0
M_PER_RAW = 150.0 / (4.096 * BW_KHZ)

CORR_SF6BW1600 = (
    5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897,
    5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897,
    5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897,
    5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897,
    5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897, 5.1897,
    3.4159, 1.6420, 3.2900, 2.5232, 2.3516, 2.7178, 2.2829, 2.3630,
    2.4202, 2.6949, 2.5576, 2.5347, 2.3516, 2.1456, 2.0769, 2.0311,
    2.3058, 2.0769, 2.0540, 2.2142, 2.1227, 2.1913, 2.0769, 2.0998,
    2.0998, 2.0998, 2.1227, 2.1227, 2.0540, 2.0998, 2.1456, 2.1341,
    2.0998, 2.1913, 2.5118, 2.5576, 2.2829, 2.1913, 2.2371, 2.3287,
    2.3516, 3.7706, 4.3199, 4.2284, 4.6633, 3.8393, 6.1968, 4.0453,
    4.7319, 5.4186, 6.1052, 6.8071, 7.5090, 8.2109, 9.7673, 10.4311,
    8.4227, 6.4142, 6.1739, 6.7919, 7.0665, 7.2725, 7.4327, 7.2954,
    7.4556, 7.3870, 7.2954, 7.3870, 7.8905, 7.8218, 7.7990, 7.9821,
    8.0965, 8.5085, 8.7145, 9.4927, 10.2709, 10.3138, 10.3567, 10.3996,
    10.4425, 10.4855, 10.5284, 10.5713, 10.6142, 9.0578, 9.4240, 9.9047,
    9.2752, 9.1951, 9.1722, 9.0578, 9.1036, 9.0120, 9.0807, 8.5772,
    8.5772, 8.5772, 8.5772, 8.5772, 8.5772, 8.5772, 8.5772, 8.5772,
    8.5772, 8.5772, 8.5772, 8.5772, 8.5772, 8.5772, 8.5772, 8.5772,
    8.5772, 8.5772, 8.5772, 8.5772, 8.5772, 8.5772, 8.5772, 8.5772,
)
assert len(CORR_SF6BW1600) == 160

POLY_SF6BW1600 = (-4.0868e-11, -3.4304e-08, 8.0824e-06, -4.6919e-04, 4.1892e-03, 1.0182,
                  0.63995)


def raw_to_m(raw: int) -> float:
    return raw * M_PER_RAW


def level_corr(rrssi: int) -> float:
    return CORR_SF6BW1600[min(max(rrssi, 0), 159)]


def poly(median_m: float) -> float:
    """Short-range polynomial; applied only below 100 m, otherwise returns the input unchanged."""
    if median_m >= 100.0:
        return median_m
    y = 0.0
    for c in POLY_SF6BW1600:
        y = y * median_m + c
    return y


def median(v: list[float]) -> float:
    s = sorted(v)
    n = len(s)
    return s[n // 2] if n & 1 else 0.5 * (s[n // 2 - 1] + s[n // 2])
