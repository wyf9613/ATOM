# Known Issues

## Project blockers

| ID | Issue | Impact | Next evidence/action |
|---|---|---|---|
| P-001 | Purchased arm is unconfirmed. | Blocks driver, URDF, MoveIt and mount selection. | Obtain purchase order/model/controller details. |
| P-002 | ROS 2 and Ubuntu versions are unconfirmed. | Blocks reproducible development environment. | Reconcile vendor and mobile-base support matrices. |
| P-003 | Firmware, ROS code, wiring and raw data are absent. | Cannot reproduce inherited control behaviour. | Request complete handover and archive it unchanged. |
| P-004 | Real workflow and instrument access are unconfirmed. | Test fixtures and precision requirements may be wrong. | Agree acceptance test with Chemical Engineering. |
| P-005 | Mobile-base interface is absent. | 2027 mechanical/electrical/software integration risk. | Freeze an interface-control document during 2026 S2. |

## Gripper risks

| ID | Issue | Impact |
|---|---|---|
| G-001 | No timeout or maximum travel limit. | Empty grasp and unnecessary loading. |
| G-002 | No calibrated force measurement. | FR2 (< 5 N per the previous requirement) remains unverified. |
| G-003 | Silicone adhesion on release. | Placement failures; tape workaround is not production-ready. |
| G-004 | Quick-disconnect wear. | TCP and mounting repeatability can degrade. |
| G-005 | Low-mounted STM32 holder. | Collision/clearance risk. |
| G-006 | Bonded pads and magnets. | Durability and sensor alignment risk. |
| G-007 | Software-only reported emergency behaviour. | Does not satisfy a system-level hardware emergency stop. |
| G-008 | Conflicting final speed (180 in text, 200 in table). | Configuration cannot be trusted without firmware. |

## Evidence limitations

- The 49/50 result used fixed manually tuned waypoints and simulated holders.
- Placement accuracy on the real DynaPro and workspace integration with real instruments were only partially verified.
- The one failure was attributed to manual setup, but the system also lacked autonomous detection/recovery for that misplacement.
- Long-term pad wear, quick-release repeatability and varying object geometries were not evaluated.


## 2026-12-14 · G1 absolute alignment

The original four-slot approach preserves the measured starting pitch. A small change in tilt does not establish a horizontal tool or optical centering. The two observed initial pitches were both negative. Separate feedback-based absolute pitch from the image residual before evaluating the blind advance. The lighter camera recorder still needs a complete run under continuous host uptime. See [Gazebo evidence](GAZEBO_G1_REVIEW.md).

## 2026-12-15 · Four-slot recording recovered

The lighter spectator setup completed a full capture in g1_1215_morning. Absolute pitch remained −4.886° at the second lock. Separate planned pre-observation endpoint orientation from actual tracking before attributing the error to either source. A single offline JPEG miss at sim time 38.8 s occurred with ID 1 still in frame. [Review](GAZEBO_G1_REVIEW.md)
