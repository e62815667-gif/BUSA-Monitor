# GUITION approved home implementation plan

> Execute with superpowers:executing-plans in the isolated working tree.

Goal is the owner-approved 480×272 home composition with one decimal digit.
The source checkpoint is bb1d8b04922121821ff432eba33670fc2ab34e59.
The approved visual is the chat image dated 30 November 2026.

## Scope and constraints

- Change GUITION home layout, illustration, animation coordinates and presentation.
- Retain live data, units, unavailable values, sound-state semantics and navigation.
- Keep MAIN firmware logic, UART 1152000, pins, storage and dependencies intact.
- Android is excluded by the owner's current instruction.
- Use the existing dual-board workflow once after local checks.
- Installed firmware reports the same version family, but has no source SHA.
- Graphify indexes 51fcbbd, so use direct source and test analysis for this revision.

## Verification focus

- Temperature extremes and unavailable readings fit the physical 480×272 screen.
- Volume/rate units and long readings fit the stacked side columns.
- Art and animated particles stay outside the header, side text and navigation.
- Alarm indication, loss of connection and modal layering retain their behavior.
- All other pages and existing keyboard/touch actions remain within their bounds.

## Tasks

- [x] Pin approved layout and image geometry with meaningful failing checks.
- [x] Prepare transparent art, keep its high-resolution master and native RGB565A.
- [x] Implement home stacks, aligned header, larger date and one-decimal values.
- [x] Align existing animation with the new tube and vessel geometry.
- [x] Exercise production LVGL layout/fonts and capture its actual rendered frame.
- [x] Review exact diff and run applicable regression checks.
- [ ] Build both boards through existing CI and verify four USB/OTA BIN files.
- [ ] Report sizes, hashes, source/run links and remaining physical acceptance.

## Evidence

Record commands, CI identifiers and package verification in the task checkpoint.
Source-identification uncertainty and absent hardware testing remain explicit.

Local evidence: approved-home, HQ/fixed layout, key navigation and asset regression checks pass.
Native LVGL 8.4 with production fonts passes for all three themes, including
complete home, long/missing readings and alarm bounds. Render saved as a local
480×272 frame. Review caught label line-height overlaps, corrected before CI.
Header pill positions apply to all pages; larger clock font applies to home only.
Displayed upper sensor label is now Верх; alarm overlay retains its own indication.
Measured home side metrics use 14px text with 12px fallback for long values;
temperatures use 20px. Source algorithms and MAIN remain unchanged.
