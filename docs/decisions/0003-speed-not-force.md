---
type: decision
status: accepted
date: 2026-12-23
issue: "#44"
---

# 0003 SafeShell limits speed, motor control limits force

## Context

The head can load the shell in two ways: by arriving or sliding too fast (an impact, a rub), or by pressing on it
without moving (a strong static press). A gentle contact is wanted: some moves rest on the shell by design.

## Decision

- **SafeShell handles speed**: impacts and rubbing. A slow contact and a resting head are let through, to keep the
  move expressive.
- **A strong static press is handled first by motor control**, as the safety net. SafeShell is best effort there: it
  adds no limit on depth or force for it. *(A change is proposed: [0004](0004-slow-contact-depth.md) adds a limit on depth.)*

## Evidence

SafeShell sees positions, not forces. When `waiting` simply rests on the shell, the collision model already reads
about 6 mm of overlap, so it cannot tell a light press from a strong one.

## Consequences

- The rule that replaces the list of resting moves (#44) depends on speed. Until it is built, the list stays.
- Not verified: whether the daemon or the motors limit a sustained press today. If they do not, nothing known stops a
  slow, strong press. The integration guide must say so when #44 ships.
