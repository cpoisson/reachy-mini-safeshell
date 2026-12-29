---
type: decision
status: accepted
date: 2026-12-29
issue: "#92"
---

# 0004 A slow contact has a depth limit, and only a slow approach may touch

This decision replaces one part of [0003](0003-speed-not-force.md): "it adds no limit on depth". The rest of 0003 does not
change. The owner accepted it on 2026-12-29, after a test on one robot.

## Context

With 0003, the head follows a slow target as deep as the target asks. Live, it also went down to a target that had come
fast, once that target had been still for 2 s.

- On the robot, the target went quickly to "look up" and stayed there. The head waited, then went down to the target. The
  target was at -15.8 mm in the model. The head was measured at -2.4 mm. Thus the motors probably pressed on the shell. The force
  is not known.
- Ordinary moves also reach this case (#92): `boredom1` with the head 35° up asked for -11.3 mm, and got -11.1 mm.

## Decision

1. **No contact by waiting.** Only an approach that is slow all the way through the 6 mm band may touch. After a fast approach,
   the head keeps its margins until the target leaves the band, however long that takes. A target first seen in the band
   was not seen to come slowly: it keeps the margins too.
2. **No slow contact at the front.** When the nearest contact of the target is between -45° and 45° (0° = front, 90° = left), the
   head keeps the normal margins, with their prediction. The values are in `slow_none_deg`.
3. **A depth limit for each side.** A slow contact goes down to `slow_depth_mm`, then holds or slides along the shell. The
   limit applies live and in `adjust`.

| Side (azimuth of the contact, 0° = front, 90° = left) | Limit | Source |
|---|---|---|
| 45°, 90°, 225°, 270°, 315° | -6.5 mm | The resting moves ask for -5.0 to -6.2 mm there. `waiting`, measured on one robot: -4.0 to -6.3 mm |
| 0° (front), as a second contact of a head that rests on its sides | -2.3 mm | `mini-deep-sleep` asks for -1.9 mm at -8° |
| 180° (back) | -2.0 mm | Provisional: the one reading above, on one robot |
| 135° | -2.0 mm | No measurement: the careful value |

Between two sides, the limit changes linearly over 15°. The values are gaps in the collision model, not real depths.

The resting moves also touch the front, but they rest on the sides. Their nearest contact is never closer to the front than 52°.
Their front contact is at -36° to -24° and 28° to 36°, down to -3.0 mm (`mini-deep-sleep`, at -30°). Thus rule 2 does not change
them.

Measured at the front on one robot, settled (build of #96):

| Pose sent | Gap of the pose sent | Measured gap |
|---|---|---|
| Turned to -60°, 56° and 49°, at the margins | 3.3 to 3.4 mm | -0.5 to 1.0 mm |
| Turned to 60°, slow contact | 3.0 mm | 0.8 to 1.1 mm |
| Leaning forward 32°, at the margins | 6.0 mm | 1.4 mm |
| Leaning forward 40°, slow contact | -4.4 mm | -2.9 to -3.4 mm |

When the pose sent is clear of the front, the head ends 2 to 5 mm closer than it. Thus the head can still touch there at the
normal margins. This decision does not change the margins: #98 does.

## Consequences

- `adjust` gives the same copies of the 107 library moves as before.
- Live, a move that starts on the shell (`waiting`, `mini-deep-sleep`, `toc-toc-toc`, `wake-mini-up`) rests only if the head is
  measured near its first pose when the filter starts. From elsewhere, the head stays clear.
- `grid_snap` starts 0.1 mm from the front of the shell. Live, with the head measured there, 43 of its 422 frames change (1.7 mm at
  most).
- A limit on depth is not a limit on force. SafeShell still does not know the force.
- On the way out, a contact can come to a side with a shallower limit. The head may then be beyond that limit for a moment, but
  only while it lifts: no contact beyond its limit goes deeper. Without this, the head could stay on the shell for good.
- The head can stay held at the margins although neutral is clear (`blocked`). This was seen in 7 of 15,607 simulated slow
  presses, with the head 3.8 mm or more from the shell. Before this decision, there was no such case: the head went down to the
  target, and lifted off with it.
