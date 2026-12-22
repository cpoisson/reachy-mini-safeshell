"""Signed head/shell clearance of a geometry profile (GJK distance, EPA penetration depth, in Rust)."""

from __future__ import annotations

from typing import NamedTuple

import numpy as np

from .frames import world_to_body
from .geometry import GeometryProfile, get_profile


class Contact(NamedTuple):
    """Result of a clearance query.

    signed_mm     : signed distance [mm]; negative = penetration depth (EPA).
    witness_head  : closest (or deepest) point on the head, body frame [m].
    witness_shell : closest point on the shell piece, body frame [m].
    normal        : unit vector, body frame, pointing from the shell toward the head.
    piece         : name of the shell piece that realises the minimum.
    """

    signed_mm: float
    witness_head: np.ndarray
    witness_shell: np.ndarray
    normal: np.ndarray
    piece: str


class Envelope:
    """Head/shell clearance for a geometry profile. ``clearance(pose, body_yaw)`` takes the SDK world head pose (as
    given to ``set_target``) and the body yaw the kinematics use; ``clearance_body(T_body)`` takes the pose in the
    rotating body frame."""

    def __init__(self, geometry: str | GeometryProfile = "pollen-fine", expect_pin: dict | None = None):
        self.profile = get_profile(geometry)
        if expect_pin is not None:
            pin = self.profile.pin
            for k, v in expect_pin.items():
                if v is not None and pin.get(k) != v:
                    raise ValueError(f"geometry pin mismatch on {k}: expected {v!r}, got {pin.get(k)!r}")
        self._g = self.profile.native()
        self._names = self.profile.piece_names
        self.backend = "native"

    @property
    def pin(self) -> dict:
        return self.profile.pin

    def _contact(self, c) -> Contact:
        mm, wh, ws, n, i = c
        return Contact(float(mm), np.asarray(wh), np.asarray(ws), np.asarray(n), self._names[i] if i >= 0 else "")

    def clearance_body(self, T_body, witness: bool = True) -> Contact | float:
        T = np.ascontiguousarray(T_body, float)
        if not witness:
            return float(self._g.distance_body(T))
        return self._contact(self._g.contact_body(T))

    def contacts_body(self, T_body, within_mm: float) -> list[Contact]:
        """Contacts with every shell piece within ``within_mm`` of the minimum, sorted by distance."""
        return [self._contact(c) for c in self._g.contacts_body(np.ascontiguousarray(T_body, float), float(within_mm))]

    def clearance(self, pose, body_yaw: float = 0.0) -> Contact:
        return self.clearance_body(world_to_body(np.asarray(pose, float), body_yaw))

    def distance_mm(self, pose, body_yaw: float = 0.0) -> float:
        return self.clearance_body(world_to_body(np.asarray(pose, float), body_yaw), witness=False)
