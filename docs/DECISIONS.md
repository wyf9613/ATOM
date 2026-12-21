# Decision Log

## D-001 - Preserve raw handover assets

- Date: 2026-08-09
- Status: Accepted
- Decision: Keep the received context file, PDF and F3Z at their current paths and unchanged during repository initialization.
- Reason: Maintain provenance and avoid breaking the existing Obsidian workspace before the team agrees on migration.

## D-002 - Use modular robot descriptions

- Date: 2026-08-09
- Status: Accepted
- Decision: Compose vendor arm, custom gripper and future mobile base through top-level Xacro mounting transforms.
- Reason: Allows hardware substitution and mobile-base integration without rebuilding a monolithic model.

## D-003 - Establish the deterministic baseline first

- Date: 2026-08-09
- Status: Accepted
- Decision: Prioritise URDF/Xacro, TF, MoveIt 2, perception-guided pose updates and explicit state machines before learned control.
- Reason: These address the measured integration gaps and provide a reproducible comparison baseline.

## D-004 - Defer platform-specific ROS scaffolding

- Date: 2026-08-09
- Status: Accepted
- Decision: Create the ROS 2 workspace but no vendor/distro-specific packages until the arm and ROS 2 distribution are confirmed.
- Reason: Avoid committing to incompatible drivers, package formats or dependencies.

## D-005 - Track binary engineering assets with Git LFS

- Date: 2026-08-09
- Status: Accepted
- Decision: Use Git LFS for Fusion archives/models, neutral CAD meshes and PDFs.
- Reason: These binary files do not benefit from normal Git deltas and are expected to grow.

## D-006 - Replace the inherited STM32 controller with ESP32

- Date: 2026-10-07
- Status: User-confirmed hardware choice; integration unverified
- Decision: Use ESP32 in place of the inherited STM32. The user identifies the current board provisionally as a DevKit with a VIN pin.
- Evidence: User confirmation in the 2026-10-07 wiring discussion and the ESP32 bracket in `hardware/end effector/ATOM_three_parts_20261005.zip`.
- Limits: Exact DevKit variant, VIN specification, firmware, UART pin mapping and operation without computer USB remain unverified. The previous report describes the inherited STM32 configuration, not the current ESP32 implementation.

## 2026-12-14 · Inspect the destination before committing to the V2 approach

- Scope is limited to the offline parked V2 experiment. Keep both wrist Tag observations after withdrawal, add an elevated offset view to test the destination, and retain the close guide alignment check. A missing, ambiguous or expired inspection blocks placement.
- Motivation and evidence are in [the occupancy trials](REOBSERVATION.md#slot-inspection). An outline alone does not establish that a hole is empty. Neither the synthetic tube color nor the background test is approved for hardware.

## 2026-12-14 · User correction supersedes the destination inspection experiment

The reference tool stays level and normal to the upright tube. Align the wrist optical axis to the front Tag centre and freeze the remaining straight feed from the last accepted Tag observation. After pickup, lift, withdraw and observe the destination Tag again. No slot recognition or downward tool pitch in the reference process. Keep the earlier inspection results as historical experiments only. Model interference is an unresolved geometry issue. See [level test](REOBSERVATION.md#level-tag).

## 2026-12-14 · Keep motion and acceptance in the original Gazebo stack

- The user confirmed a horizontal, Tag-only workflow and asked to evaluate the alternatives separately while the physical rack is undecided. Keep the existing ROS 2, MoveIt 2 and Gazebo workflow in offline Mac Docker. Preserve independent tool, camera, arm and mobile-base descriptions. MuJoCo runs remain historical records and do not count toward acceptance.
- Evidence includes the original two-stage approach in 156d28b, the mount and five-hole review designs in 7877811, and the user's corrections. No change to ROS distribution, operating system, driver, MoveIt settings, physical mount or fixture is selected here. See [horizontal tool review](HORIZONTAL_TAG_DESIGN.md).

## 2026-12-14 · Button probe fabrication constraint

Use 3D printing and readily sourced standard hardware and sensors for the button bench. No custom machining or tapping. [V1S/V2S](BUTTON_SIMPLE.md) are trial designs under this constraint. They share a lever switch and spring and omit the old V2 detent. The original packages remain historical. No procurement or hardware qualification implied.

## 2026-12-14 · Button probe trigger definition

User selected an internal axial force threshold for the click event. Use the snap switch transition as an electrical event, calibrating the spring and switch position together against measured tip force. This event alone cannot establish instrument actuation. Evaluate a replaceable coin cell and BLE without a charging port. Board, battery and force setpoint remain open. Existing USB BP1 is bench instrumentation only.

## 2026-12-14 · Wireless W1 trial architecture

[W1 guide](BUTTON_W1.md) uses JDY-23 V2.1 factory BLE input queries, a replaceable wired CR2032 and a straight lever D2F-01FL for the prototype. Internal spring load is calibrated against switch travel. Two rod diameters share the same cover and tail. This trial choice avoids custom firmware on the tool, a charger, machining and tapped holes. The earlier USB BP1 fixture stays separate. No purchasing or robot deployment decision.
