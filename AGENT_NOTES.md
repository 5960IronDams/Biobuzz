# Agent Notes & Change Log

Centralized log for AI coding agents working on **Biobuzz-5960**.
Keep historical change notes, debugging post-mortems, tuning history, and multi-session context **here** instead of inside `.java` source files (see `AGENTS.md`).

---

## Format for New Entries
```markdown
## YYYY-MM-DD — Short Summary
- **Files touched:** ...
- **Context / Why:** ...
- **Notes for future sessions:** ...
```

---

## Existing Reference Logs
- `TURRET_PORTING_NOTES.md` — Detailed porting & bench-tuning log for `TurretPivot`, OctoQuad CRT boot, shoot-readiness triggers, and gate/transfer chatter fixes.
- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Subsystems/Vision/VisionFusion-Tuning.md` — Vision Kalman fusion tuning notes.

---

## 2026-12-09 — Purple Strobe RGB Warning During Auton Init
- **Files touched:** `HardwareHealth.java`, `Autos/AutoOpModeBase.java`.
- **Context / Why:**
  - Added `HardwareHealth.hasFault(systemName)` and `HardwareHealth.hasFaultContaining(systemName, text)` so callers can query active faults after `evaluate()`.
  - Updated `AutoOpModeBase.init()` and `init_loop()` (via `updateInitWarningLights()` after `robot.flushTelemetry()`) to switch `robot.lights` to `Scene.STROBE` with `Color.PURPLE` whenever `"TURRET"` has `CRT_AMBIGUOUS` or `"LIMELIGHT"` has any active fault (`no data`, `no new frames ... stale`, or `absent at init` on CompBot).
  - Automatically restores `RgbLights.INIT_SCENE` (`POLICE`) if the warning clears during init (e.g., once Limelight finishes booting and sends fresh frames) or when `start()` is pressed.

---

## 2026-12-09 — CRT Boot Offset Centering & Ambiguity Warning (`230535`)
- **Files touched:** `Subsystems/turret/TurretCrt.java`, `Subsystems/turret/TurretPivot.java`.
- **Capture findings (`panels-capture-20261209-230535.json`, cross-checked with `213700` & `224019` across 230 settled stops):**
  - `230535` booted at true turret `+6.20°` (`b = 76 us`, `a = 1007 us` vs tracked `+6.20°` -> implied `0°` offset A `= 991.1 us`), but `TurretCrt` solved `+71.65°` (`k = 1`, `+65.45°` = 1 B-pinion revolution off).
  - With 31T (A) and 32T (B) on the 176T ring, adjacent candidates differ on A by `1/31 = 0.03226 enc-revs` (`33.03 us`), so half-spacing before jumping to `k ± 1` is `±0.01613 enc-revs` (`±16.51 us` ≈ `±1.02°` of turret play).
  - Combined pinion/ring play (`a_us` vs `b_us`) spans `985.0..1019.0 us` (`34 us` peak-to-peak, centered at `~1002 us`). Old `CRT_ZERO_OFFSET_A_REV = 1011.0 / 1024.0` sat `+9 us` high (one-sided backlash bias), causing `88/230` (`38.3%`) of stops to fail—including `230535` (`991.1 us` was `18.9 us` / `0.0184 enc-revs` from `1011`, losing to `k=1` at `0.0138`).
  - Centering `CRT_ZERO_OFFSET_A_REV` at `1002.0 / 1024.0` cuts wrong-candidate stops from `38.3%` down to `1.7%` (`4/230`, worst `17.0 us`) and solves `230535` to `+6.20°`.
- **Code changes:**
  - Centered `TurretCrt.CRT_ZERO_OFFSET_A_REV = 1002.0 / 1024.0` (kept `CRT_ZERO_OFFSET_B_REV = 76.0 / 1024.0`) and documented averaging CW and CCW approaches during bench zeroing.
  - Added `@Configurable` ambiguity thresholds `CRT_AMBIGUOUS_DIFF_ENC_REVS = 0.011` and `CRT_AMBIGUOUS_MARGIN_ENC_REVS = 0.008`, plus `secondBestDiffEncRevs` and `ambiguous` on `TurretCrt.SolveResult`.
  - Updated `TurretPivot.bootZero()` to set `faultCrtAmbiguous`, format `"SOLVED AMBIGUOUS ..."` on `Turret CRT boot`, report `CRT_AMBIGUOUS` in `faultString()`, and immediately push `HardwareHealth.get().report("TURRET", ...)` at the end of `bootZero()` so the DS shows the warning during `init_loop()` before Start (`reZeroAtForward()` clears it).
- **Notes for future sessions:**
  - Because `TurretCrt` is `@Configurable`, update/reset Panels stored `TurretCrt.CRT_ZERO_OFFSET_A_REV` (`1002/1024 ≈ 0.9785`) if Panels overrides class defaults.
  - Physical backlash/eccentricity across the 31T/32T pinions spans the full `34 us` (`±17 us` vs `±16.51 us` half-spacing); if `CRT_AMBIGUOUS` fires on the DS during Init, re-init slightly moved or run `reZeroAtForward` until gear mesh/backlash is tightened.

---

## 2026-12-09 — Capture Analysis (`224019`) & Close Gate While Auto-Shoot Waits
- **Files touched:** `Commands/CommandFactory.java`, `TeleOp/KeyBindings.java`.
- **Capture findings (`panels-capture-20261209-224019.json`, 68.0 s / 1,346 entries, `Flywheel PIDF: kF=30.50 kP=500.0`):**
  - **Flywheel & Transfer:** During `FEEDING` (`n=368`), flywheel error tightened to `-19.1 RPM` median (`std=24.2 RPM`, worst dip `-85.9 RPM`, zero `-100 RPM` unlatches during steady bursts). Transfer held `494.5 RPM` median vs `500` target.
  - **SOTM readiness by speed (`n=924` `FireAtGoal` frames):** `0–2 in/s`: `73.5%` (`278/378`), `2–10 in/s`: `59.9%` (`82/137`, up from `19.7%` in `213700`), `10–20 in/s`: `13.3%` (`16/120`), `20–40 in/s`: `1.8%` (`4/224`), `40+ in/s`: `0.0%` (`0/65`).
  - **Remaining SOTM blocker (`2–20 in/s` translating `|yaw| < 25 dps` reached `52.7%` ready; `|yaw| >= 25 dps` dropped to `2.7%`):** `TURRET POS` (`TurretPivot.atSetpoint()`, requiring `3.5°` + `15 dps` vel match + `45 ms` dwell) blocked `410` frames total; `122` (`29.8%`) of those had all 7 other checks (`flywheel`, `aim`, `gate`, `translation`, `rotation`, `clear`, `hood`) `OK`, and `63.6%` (`91/143`) of `2–20 in/s` `TURRET POS` blocks already had `ok:aim == OK`.
- **Code change (`FireAtGoal` gate & loading):**
  - Changed `FireAtGoal()` `initialize()` and `!r.shooterReady` (`else`) branch to call `closeGate()` (`PosServ.goA()`) instead of leaving the gate open while waiting.
  - While `!r.shooterReady` (or `fireSuppressedByDriver`), if the driver holds intake (`manualIntakeHeld`, updated in `KeyBindings.update()` with `RT && !A`) and the gate is closed and settled (`PosServ.isClosed() && PosServ.isAtPosition()`), `FireAtGoal()` runs `transfer.runForward()` (`FeedState.LOADING`) so the intake loads the hopper against the closed gate.
  - Once `r.shooterReady` passes, `FireAtGoal()` calls `openGate()`, pauses transfer briefly (~`0.13 s` at `SLEW=1.5`) until `r.gate` (`PosServ.isOpen()`) is true, and then feeds (`FeedState.FEEDING`).
- **Notes for future sessions:**
  - Verify on-bot that brief `1–2` loop readiness dips during firing do not pinch balls when `closeGate()` triggers (most `WAIT` intervals in `224019` were `0.30–5.26 s`, with only 3 dips of `0.05–0.10 s`). If pinch/delay occurs on micro-dips, add a small `~0.15 s` close-delay debounce before closing the gate.

---

## 2026-12-09 — Capture Analysis (`213700`) Follow-ups: Loop Order, Flywheel PIDF & Auton Vision/Foresight
- **Files touched:** `Commands/CommandFactory.java`, `Subsystems/Flywheel.java`.
- **Auton Foresight vs. Vision finding (`213700.json`, `R_ShootPark` at `t=4.90..21.94s`):**
  - `Toshoot` (`t=8.59..9.85s`) and `ToPark` (`t=16.02..19.46s` -> `HOLD` at `(13.69, 98.4, 89.8°)` with `0.0 in/s` in the no-vision zone) decelerated and settled smoothly—Pedro `ForesightConfig` (`0.50` / `0.185`, `headingFeedback = 2.86`) did **not** oscillate on its own.
  - The apparent wobble during the stationary 6 s shoot `HOLD` (`t=9.85..16.02s`, `pinY` wandering `26.18 -> 22.23 -> 25.84 in`, `fusedY` jumping `24.82..28.94 in` 30 times) was caused by **VisionFusion** accepting alternating `USE_MT1_XY` solves flipping between `mt1Y ≈ 34–36 in` (`z ≈ -0.13..-0.15 m`, `pitch ≈ -7°..-9°`) and `mt1Y ≈ 18–20 in` (`z ≈ +0.11..+0.15 m`, `pitch ≈ +7°..+11°`) just under the `12°` `TipSanityFilter` tilt gate; each `±6.6..9.5 in` `dxy` snapped `fusedY` `±2–3 in` and Foresight drove the chassis back to hold target.
- **CommandFactory execution order fix:**
  - Replaced `ParallelCommandGroup` (`HashMap`, non-deterministic iteration order) in `TrackTarget()`, `buildAutoShoot()`, and `buildManualShoot()` with an internal `OrderedParallelCommand` (`LinkedHashMap`), guaranteeing `AimAtClosestGoal()` -> `rpmManagerCommand()` -> `hoodManagerCommand()` -> `FireAtGoal()` (and `manualRpmCommand()` -> `FireManualAtGoal()`) run strictly in order every loop so readiness never reads 1-loop-stale `aim` or `commandedRpm`.
- **Flywheel PIDF defaults (`213700.json`):**
  - Updated `Flywheel.kF` (`23.0 -> 30.5`) and `Flywheel.kP` (`300.0 -> 500.0`) based on steady-state effective `kF` across `1600–2000 RPM` (`kF_needed ≈ 30.3–31.5`) and the `t=609..621.8s` `kP=500/600/1000` test. Also widened `adjustKp()` upper clamp from `120.0` to `1500.0` so operator Dpad nudges do not snap `kP` down to `120.0`.
- **Notes for future sessions:**
  - Because `Flywheel` is `@Configurable`, reset/update saved Panels `Flywheel` values (`kF=30.5`, `kP=500.0`) if Panels overrides class defaults.
  - If stationary vision wobble during `RedFront` `HOLD` persists, inspect camera pitch/height or cluster tag geometry causing the `±8 in` bimodal MT1 `Y`/`pitch`/`Z` flip around `Y=26.5 in` (or tighten `MAX_BOT_PITCH_DEG` / `CAM_Z_MIN_M` carefully after checking upright tag `pitch`/`Z`).

---

## 2026-12-09 — Capture Analysis (`213700`) & Transfer-While-Intaking
- **Files touched:** `Subsystems/Transfer.java`, `TeleOp/KeyBindings.java`.
- **Capture findings (`panels-capture-20261209-213700.json`, 883.6 s / 17,466 entries):**
  - **General health:** Loop time steady at `42.1 ms` median (`60.1 ms` p95); only >150 ms spikes were init/start gaps (`t=8.59s`, `t=26.14s`). `HW health: OK` for 98.7% of frames (`TURRET OUT_OF_SCOPE` 8 brief wrap-edge overshoots to `±203°..220°`, 0 `STUCK` faults, `CRT |crosscheck|` median `0.82°`). Hood `|err|` median `0.00°` (`max 1.50°`).
  - **`RPM_SMOOTH_TAU_S = 0.00`:** Turned off live at `t=633.0 s` (`Flywheel smoothed RPM == actual RPM` afterward); `Flywheel Ready` had 0 spurious flips while shooting because `CommandFactory` hysteresis (`on=65, off=100`) absorbs the `42.9 RPM` single-tick quantization step.
  - **Transfer RPM (`500` target):** Steady `FEEDING` (`dt >= 0.35s`) holds `med=502.7, mean=500.3, std=33.2 RPM` (`1 tick / 50 ms = 8.24 RPM`); ball-impact dips (`med=494.5, mean=492.6`) vs steady feeding (`med=502.7, mean=497.9`) show no sustained bog-down with gate open. Early `-642.9` samples were 1–2 loop spin-downs immediately after reversing.
  - **Wild-shot causes:** (1) `Flywheel` (`kF=23.0, kP=300.0, kI=0`) sits `-50 to -108 RPM` below target (`1600–1900 RPM` idle and `-49` to `-58 RPM` median during `FEEDING`, dipping to `-164.7 RPM`; temporary `kP=500..1000` at `t=609..622s` reduced `FEEDING` droop to `-15.3 RPM`). (2) `FireAtGoal` executes before `TrackTarget` inside SolversLib `ParallelCommandGroup`, evaluating readiness 1 loop stale (`t=101.63s` `aimErr=-12.35°`, `t=208.95s` `aimErr=+24.11°`, `t=742.07s` vision step `aimErr=-5.17°`) and keeping `FEEDING` active for 1 extra loop when SOTM/vision jumps occur.
- **Code change:** Updated `Transfer.holdCmd()` to stop the motor in `end(interrupted)` and updated `KeyBindings` so forward transfer (`whileActiveOnce`) runs whenever `!isShooting() && !B` and either `RB` is held or `RT` (intake, without `A` reverse) is held with the shoot gate closed and settled (`PosServ.isClosed() && PosServ.isAtPosition()`). Using `whileActiveOnce` + `end() -> stop()` avoids scheduling `stopCmd()` on `whenInactive`, which would steal `transfer` from `autoShoot`/`manualShoot` if `LT`/`Op RT` is toggled while intaking.
- **Notes for future sessions:**
  - Watch for ball jamming against the closed gate (`Pos_A = 0.55`) when intaking for extended periods; if desired in Auto as well, add `robot.transfer.runCmd()` / `stopCmd()` alongside `robot.intake` in `R_Shoot_Flower_LShoot` / `L_Shoot_Flower_LShoot`.

## 2026-12-09 — Turret Simple PID + kV Tune & Auto-Shoot Intake (`panels-capture-20261209-195946.json`)
- **Files touched:** `Subsystems/turret/TurretPivot.java`, `Commands/CommandFactory.java`.
- **Context / Why:**
  - **TurretPivot (`panels-capture-20261209-195946.json`, `dt ≈ 39.0 ms`):**
    - Capture showed `kP = 0.022`, `kI = 0.01`, `kD = 0.002`, `kS = 0.085` (`KS_RAMP_DEG = 2.5`) stalling `0.5°–2.3°` off target for multiple seconds (`t=31.2–32.3s`, `t=68.5–71.0s`, `t=98.2–105.1s`) and braking early on slews (`t=4.96s`, `t=67.80s`, `t=129.65s`).
    - Root causes: `kD = 0.002` vs `kP = 0.022` (`kD/kP = 0.091 s`) braked ~30° early at 450–540 deg/s, and inside `2.5°` the tapered `kS` faded toward `0`, leaving `P + kS` (`~0.06–0.13`) below the ~0.13–0.16 breakaway friction threshold while `kI = 0.01` took 3–6 s to wind up.
    - Simplified `TurretPivot.driveOutput()` to a clean PID + `kV` velocity feedforward (removed `kS`, `KS_RAMP_DEG`, `KS_ENGAGE_DEG`, `PROFILE_LITE_*`, and `IN_BAND_HOLD`), with `kP = 0.042`, `kI = 0.10` (`I_ZONE_DEG = 5.0`, `I_MAX = 0.25`), `kD = 0.0013`, `kV = 0.0021`.
    - Also observed physical bind/stall events around `+93°..+107°` (`t=112.5–115.0s` at `3.56 A`, `t=142.4–143.4s` at `8.75 A`, `pwr = -1.0`, `vel = 0`) — check turret hardware/cable clearance at ~`+100°`.
  - **CommandFactory (`FireAtGoal` auto-fire intake):**
    - Replaced `holdManualIntakeOutOfTheWay()` / `restoreManualIntakeWhenFree()` with `runAutoFireIntake()` / `stopAutoFireIntakeIfOwned()` (`intakeStartedByFire`), so whenever `FireAtGoal()` is cleared to feed (`!fireSuppressedByDriver && r.shooterReady && r.gate`), it runs `intake.runIntake()` alongside `transfer.runForward()` without adding `intake` to command requirements (preserving TeleOp `KeyBindings` triggers). Stops `intake` when feeding pauses or ends unless `manualIntakeHeld` is true.
- **Notes for future sessions:**
  - Because `TurretPivot` constants are `@Configurable`, verify/reset Panels `TurretPivot` values after deploying if old values (`kP=0.022`, `kD=0.002`, etc.) were saved in Panels storage.

## 2026-12-09 — TurretPivot, Intake & Transfer PIDF Tune (`panels-capture-20261209-181856.json`)
- **Files touched:** `Subsystems/turret/TurretPivot.java`, `Subsystems/Intake.java`, `Subsystems/Transfer.java`.
- **Context / Why:**
  - **TurretPivot (`dt ≈ 38.5 ms`):**
    - Fast chassis turns (`|yaw| > 40 dps`) showed `+7.0°` mean / `+18.6°` max tracking lag (`t=16.7–17.4s`, `t=25.4–26.4s`) because `dTerm = -kD * velocityDegPerSec` subtracted `-0.0015 * vel` directly out of `ff = kV * desiredVelocityDps` (`+0.0020 * vel`), leaving only `0.0005 * vel` net feedforward against a measured plant requirement of `pwr ≈ 0.12 + 0.0020 * vel`. Changed `dTerm` to `kD * (desiredVelocityDps - velocityDegPerSec)` and tuned `kV` (`0.0020 -> 0.0021`), `kP` (`0.030 -> 0.035`), and `kD` (`0.0015 -> 0.0018`).
    - Stationary holding stalled (`vel = 0`) at `1.1°–3.1°` error (`Seg 3` stuck at `-2.4°` for 2+ s) because turret stiction held up to `|pwr| = 0.12–0.14` while `kS = 0.060` ramped over `4.0°` with `kI = 0`. Raised `kS` (`0.060 -> 0.085`), tightened `KS_RAMP_DEG` (`4.0 -> 2.5`), and enabled `kI = 0.030` (with zero-crossing reset inside `I_ZONE_DEG`).
    - Note: `anchorAtRest()` also produced occasional `2–4°` single-frame position jumps (`Seg 1–4`, matching the port-7 32T encoder backlash noted earlier).
  - **Intake (`450 RPM` / `2157.8 tps`):**
    - Unloaded segments overshot to `563 RPM` and cruised `+5 to +22 RPM` above target (`est_kF ≈ 11.2–12.4`, proving `kF = 13.0` was too high), while loaded/match-voltage segments drooped `-20 to -28 RPM` (`423–430 RPM`) with `kP = 20, kI = 0`. Tuned to `kP = 35.0`, `kI = 2.5`, `kD = 0.0`, `kF = 12.2`.
  - **Transfer (`600 RPM` / `1456.0 tps`):**
    - Open-gate feeding segments (`TrSeg 2, 12, 16`) drooped `-56 to -75 RPM` (`525–544 RPM`, unsaturated) because conveyor drag on the 5.2:1 motor needs `kF ≈ 17.5` (back-EMF `11.7` + friction offset) rather than `12.5`, while startup spiked to `692–733 RPM`. Tuned to `kP = 30.0`, `kI = 3.0`, `kD = 0.0`, `kF = 17.5`.
    - Closed-gate segments (`TrSeg 9, 14, 15, 20`, `Pos c0 = 0.550`) hit `94–100%` motor saturation at `300–355 RPM` due to mechanical load against the closed gate (not a PID gain limit).
- **Notes for future sessions:**
  - If `TurretPivot` leads slightly ahead during fast spins on a fresh battery, nudge `kV` down `0.0021 -> 0.00195`; if it buzzes at rest, raise `KS_ENGAGE_DEG` (`0.25 -> 0.40`) or trim `kS` (`0.085 -> 0.075`).

---

## 2026-12-09 — Intake (13.7:1 + 80T:60T) & Transfer (5.2:1) Gear Ratio Update
- **Files touched:** `Subsystems/Intake.java`, `Subsystems/Transfer.java`.
- **Context / Why:**
  - Switched `Intake` from 19.2:1 direct (`537.6` TPR, `290` RPM) to a 13.7:1 motor driving an 80T -> 60T gear stage (`13.7 * 60 / 80 = 10.275:1` overall, `TICKS_PER_REV = 287.7`, `~580` RPM no-load at the 60T roller) with `INTAKE_RPM = 450.0` (`~2158` tps).
  - Switched `Transfer` from 19.2:1 (`537.6` TPR, `200` RPM) back to 5.2:1 (`TICKS_PER_REV = 145.6`, `1150` RPM no-load) with `TRANSFER_RPM = 600.0` (`1456` tps, matching the earlier 5.2:1 setpoint).
- **Notes for future sessions:**
  - Verify `Intake.MOTOR_REVERSED` on the robot (an 80T -> 60T spur gear stage flips shaft direction if it replaced a direct/belt drive) and re-check `kP`/`kF` and target RPMs live in Panels under ball load.

---

## 2026-12-09 — CompBot Turret OctoQuad Channel & CRT Offset Swap (`panels-capture-20261209-172535.json`)
- **Files touched:** `Subsystems/turret/OctoQuadAbsoluteSource.java`, `Subsystems/turret/TurretCrt.java`.
- **Context / Why:**
  - Capture `panels-capture-20261209-172535.json` showed `Turret CRT crosscheck` drifting from `+12.18°` down to `+4.91°` across a `96°` sweep (`CRT_CROSSCHECK` latched) because OctoQuad ports `6` and `7` were swapped relative to the 31T/32T pinions: port `6` turned `5.63` enc-revs/turret-rev (`176/31 = 5.677`, 31T = Encoder A) while port `7` turned `5.46` enc-revs/turret-rev (`176/32 = 5.500`, 32T = Encoder B). Both direction flags (`ENCODER_REVERSED = true`, `ENCODER_A_REVERSED = true`) were already correct.
  - Swapped channels in code (`TURRET_OCTOQUAD_CHANNEL = 7`, `CRT_ENCODER_A_OCTOQUAD_CHANNEL = 6`) and swapped the CompBot bench zero offsets (`CRT_ZERO_OFFSET_A_REV = 170.0 / 1024.0`, `CRT_ZERO_OFFSET_B_REV = 610.0 / 1024.0`; previous Oldbot reference was `A = 250.0 / 1024.0`, `B = 963.0 / 1024.0`). Offline replay over the capture confirms `CRT crosscheck` stays within `-0.99°..+0.73°`.
- **Notes for future sessions:**
  - Port `7` (32T) also showed ~`3°` turret deadband/frozen raw `us` during starts and reversals (`594 us` then `184 us`) even while the motor and port `6` moved—watch mechanical shaft/coupler/gear mesh play on that encoder if `CRT_CROSSCHECK` or backlash persists.
  - On the first boot after changing `TURRET_OCTOQUAD_CHANNEL` / `CRT_ENCODER_A_OCTOQUAD_CHANNEL`, `OctoQuadAbsoluteSource` re-writes flash (`resetEverything()` + `saveParametersToFlash()`), so restart the OpMode once more if the first init flags `ABS_BOOT_UNSTABLE`.

---

## 2026-12-09 — CompBot Pedro `ForesightConfig` Fix (`panels-capture-20261209-164345.json`)
- **Files touched:** `Subsystems/pedro/Constants.java`.
- **Context / Why:**
  - Capture `panels-capture-20261209-164345.json` (`R_ShootPark` at ~45 ms loop time) showed three coupled symptoms on CompBot: slow curved acceleration (`9.05–11.8s` at ~12–15 in/s), `+8.33 in` Y overshoot at `ToPark` end (`13.25–13.76s`), and continuous `5–8 in/s` forward-axis limit-cycle oscillation during `HOLD` (`2.83–9.00s` at `90°` heading).
  - **Root cause 1 (Corrupted `ForwardTranslational` fit):** `primaryTranslationalForward` (`11.8136`) and `secondaryTranslationalForward` (`4.3648`) corresponded to an impossible `tau = 7.10 s` system-ID regression (`kV = 0.015987`, `K = 62.55 in/s`). That made even `0.15–0.25 in` forward error command `0.65–1.0` power, causing 45 ms discrete-time limit cycling in `HOLD` and saturating `ForesightPowerAllocator` `translationalVector` ahead of `driveVector` on curved paths. Replaced with `0.50` / `0.185` (matching `tau ≈ 0.30 s` with `ALPHA_LARGE = 10.2`, `ALPHA_SMALL = 6.2`, `kV = 0.015987`, consistent with `TestBot`'s `0.512` / `0.189` at `tau = 0.332 s`).
  - **Root cause 2 (Missing deceleration/braking settings):** CompBot omitted `maxDecelerationScale` (default `NONE`, so `coast()` never tapered velocity before endpoints), `maxBrakingPower` (default `0.2`, starving reverse braking on fast stops), and `brakeAggression` (default `1.0`). Added `maxDecelerationScale = 0.9`, `maxBrakingPower = 0.6`, and `brakeAggression = 0.8` matching the tuned `TestBot` block.
- **Notes for future sessions:**
  - If CompBot still slightly overshoots or feels too soft in forward settling (< 2.5 in), nudge `secondaryTranslationalForward` between `0.15` and `0.22` and `primaryTranslationalForward` between `0.42` and `0.55`, or raise `maxBrakingPower` (`0.6 -> 0.7`) if long fast paths overshoot.

---

## 2026-12-07 — Auto Hive-Tip Check (`isHiveTipped` & `autoShootIfNotTipped`)
- **Files touched:** `Subsystems/Vision/VisionFusion.java`, `Autos/AutoOpModeBase.java`.
- **Context / Why:**
  - Added `VisionFusion.isHiveTipped(boolean shootIfNoSolve)` (plus no-arg `isHiveTipped()` defaulting `shootIfNoSolve = true`) and `VisionFusion.resetTipCheck()` to let Auto routines check whether the visible hive cluster is tipped before shooting.
  - Because `VisionFusion.correct()` runs every loop (~20–50 Hz) while Limelight updates at ~10 Hz (only deduplicated within `SAME_FRAME_MAX_NS = 10 ms`), `recordTipSample()` deduplicates repeated cached packets and records unique, non-stale `clusterOnly` MT1 attitude solves into a 16-slot ring buffer with back-dated capture timestamps (`nowNs - stalenessMs`), ignoring MT2-only frames (whose Z/pitch/roll are 0).
  - Recording happens right after packet dedup/staleness check so tipped solves that project into `NoVisionZones` or trigger `reject-seed` are still captured as tipped evidence without affecting Kalman fusion or `TipSanityFilter` teleport history.
  - `isHiveTipped(shootIfNoSolve)` evaluates unique samples within `TIP_CHECK_WINDOW_MS` (default `500 ms`) captured after `resetTipCheck()`, requiring `tippedCount >= TIP_MIN_REJECT_FRAMES` (`2`) and `tippedCount >= uprightCount` to report `true` (tipped), and returning `!shootIfNoSolve` when zero valid solves arrive.
  - Added `AutoOpModeBase.autoShootIfNotTipped(...)` composite helper (`resetTipCheck()` -> `WaitCommand(400)` -> `ConditionalCommand` on `isHiveTipped(shootIfNoSolve)`).
- **Notes for future sessions:**
  - Tunable in Panels under `VisionFusion`: `TIP_CHECK_WINDOW_MS` (`500.0`), `TIP_MIN_REJECT_FRAMES` (`2`). Tilt/height thresholds continue to come from `TipSanityFilter` (`MAX_BOT_PITCH_DEG`, `MAX_BOT_ROLL_DEG`, `CAM_Z_MIN_M`, `CAM_Z_MAX_M`).

---

## 2026-11-24 — Turret Deadzone Removal
- **Files touched:** `Subsystems/turret/TurretPivot.java`, `Commands/AimAtGoal.java`.
- **Context / Why:**
  - Disabled `TurretPivot.IN_BAND_HOLD` (`true -> false`) and zeroed `AimAtGoal.YAW_FF_DEADBAND_DPS` (`5.0 -> 0.0`).
  - Previously, slow drift rates (`< 5 deg/s`) got zeroed out by `YAW_FF_DEADBAND_DPS`, causing `IN_BAND_HOLD` to cut motor power inside `±3.5°` (`POSITION_TOLERANCE_DEG`) and let the turret lag behind slow SOTM/drifting targets. Disabling both keeps continuous PID + `kV` tracking active all the way to `0°` (`KS_ENGAGE_DEG = 0.25°` still suppresses `kS` micro-chatter at rest).

---

## 2026-11-24 — Ballistics Solver 52 in Goal, LUT Port & TOF Update
- **Files touched:** `WattageLib/Ballistics/ballistics_solver.py`, `Commands/CommandFactory.java`.
- **Context / Why:**
  - Updated `ballistics_solver.py` `TARGET_HEIGHT_IN` (`48.0 -> 52.0` in) and ported `CommandFactory`'s empirically tuned `LUT_DISTANCES_IN`, `LUT_RPMS` (`DEFAULT_BASELINE_RPMS`), and `LUT_HOOD_DEGS` (`DEFAULT_BASELINE_HOOD_DEGS`) into the generator.
  - Added `--mode lut_tof` (`calibrate_exit_ratio()` + `evaluate_lut_point()`) and `LUT_TOF_S` output in `format_java_code()`. Fitting the ported LUTs against the 52 in goal yielded `EXIT_SPEED_PER_WHEEL_SURFACE = 0.6897` (replacing the pre-rebuild `0.35` value) and `LUT_TOF_S = {0.100, 0.540, 0.596, 0.471, 0.440, 0.569}`, which was written back into `CommandFactory.java`.

---

## 2026-11-23 — Post-Turn Settle Speedup (`st2` Follow-up)
- **Files touched:** `Subsystems/turret/TurretPivot.java`, `Subsystems/turret/TurretTracker.java`, `Commands/AimAtGoal.java`.
- **Context / Why (from `st2` capture analysis):**
  - `st2` confirmed `0` `GATE`/`HOOD` blockers and `0` readiness/telemetry mismatches, with clean post-turn rest-to-fire delays of `0.30–0.35 s`.
  - Frame-by-frame inspection showed that `0.30–0.35 s` came from two tunable sources: `~150–180 ms` of end-of-turn `±3°` turret overshoot/ringing (`t=7.59–7.94s`, `t=51.59–51.85s`) and `100–140 ms` from `POSITION_DWELL_S = 0.10 s` forcing 3–4 loops at `~39.5 ms` loop time (`t=27.05–27.25s`).
  - Reduced `TurretPivot.POSITION_DWELL_S` (`0.10 -> 0.045 s`, still 2 consecutive settled loops alongside the `SETTLE_VEL_DPS = 15 deg/s` gate), raised `TurretPivot.kD` (`0.0014 -> 0.0019`) to damp end-of-turn bounce, set `TurretTracker.VELOCITY_EMA_ALPHA = 1.0` (was `0.7`) to remove 1-loop velocity lag in hybrid motor-encoder mode, and raised `AimAtGoal.YAW_RATE_EMA_ALPHA` (`0.65 -> 0.85`) so chassis-stop feedforward decays faster.

---

## 2026-11-23 — Session-Level ShootGate, Turret/Hood Hysteresis & Same-Tick Readiness Fixes
- **Files touched:** `Commands/CommandFactory.java`, `Subsystems/turret/TurretPivot.java`, `RobotMain.java`, `TeleOp/KeyBindings.java`, `TeleOp/JowByTeleOp.java`, `Autos/AutoOpModeBase.java`.
- **Context / Why (from `lv` vs `st` capture comparison):**
  - **Session-level shoot gate (`CommandFactory`):** `FireAtGoal()` and `FireManualAtGoal()` now open the gate immediately in `initialize()` and keep it open throughout the active shooting session, only closing on `end()` (deactivation) or manual reverse (`B`). Moment-to-moment readiness pauses stop/resume `Transfer` only, eliminating the `~0.40 s` gate close/reopen penalty after every turn or brief readiness dip.
  - **Turret settle hysteresis & state preservation (`TurretPivot`):** Added `POSITION_HYST_EXIT_MARGIN_DEG = 2.0` (`3.5°` entry -> `5.5°` exit), required settled tracking velocity (`|vel - desiredVelocityDps| <= SETTLE_VEL_DPS`) before entering `INPOSITION` (prevents premature `INPOSITION` during fast overshoots), and stopped `GotoPositionDeg()` from unconditionally resetting `State = MOVINGTOPOSITION` every loop while already settled. Prevents `anchorAtRest()` `~0.6°` snaps from bouncing readiness.
  - **Hood SOTM hysteresis (`CommandFactory`):** Added `HOOD_HYST_EXIT_MARGIN_DEG = 1.5` (`1.0°` entry -> `2.5°` exit via `hoodAtAngleHyst()`) so single-tick `1.4°–1.7°` hood LUT steps during SOTM do not drop readiness for one loop before `Hood.periodic()` slews.
  - **Same-tick readiness & telemetry ordering (`RobotMain`, `CommandFactory`, `KeyBindings`, `JowByTeleOp`, `AutoOpModeBase`):** Moved `CommandFactory.updateMotionAndTimers()` before `CommandScheduler.run()` and `readinessPeriodic()` right after `CommandScheduler.run()`, evaluated readiness fresh inside `FireAtGoal()` / `FireManualAtGoal()` after `TrackTarget()` and subsystem `periodic()` run, and moved `KeyBindings.reportTelemetry()` into `JowByTeleOp.UpdateTelemetry()` (post-scheduler). Eliminates the 1-loop (~40 ms) stale readiness/latch lag.

---

## 2026-11-20 — Pre-State Championship Optimization, Gate Latch Fix & Cleanup
- **Files touched:** `RobotMain.java`, `TeleOp/JowByTeleOp.java`, `TeleOp/KeyBindings.java`, `Commands/AimAtGoal.java`, `Commands/CommandFactory.java`, `Subsystems/Flywheel.java`, `Subsystems/Intake.java`, `Subsystems/Transfer.java`, `Subsystems/Hood.java`, `Subsystems/Ramp.java`, `Subsystems/ShootGateServo.java`, `Subsystems/turret/TurretPivot.java`, `Subsystems/turret/OctoQuadAbsoluteSource.java`, `Subsystems/Vision/Vision.java`, `Subsystems/Vision/VisionFusion.java`, `Subsystems/Vision/FusionTune.java`, `Subsystems/pedro/Tuning.java`, `Autos/AutoRegistrar.java`, `WattageLib/Ballistics/NoFireZones.java`, `WattageLib/lib/CommandGamepad.java`, `AGENTS.md`.
- **Files deleted:** `HiveCellMonitor.java`, `TipCompensator.java`, `ContinuousServo.java`, `CommandXboxController.java`, 7 unused legacy autos (`RightAuto`, `TwoTipSingle`, `TwoPointFiveTipAuto`, `TwoPointFiveTipUnderneathAuto`, `ShootAndParkFlowerSide`, `L_ShootLFlowerShootL`, `R_ShootR_Garden_ShootR_Park`), and 5 unused Pedro tuners (`OTOSTuner`, `OctoQuadTuner`, `TwoWheelTuner`, `ThreeWheelTuner`, `ThreeWheelIMUTuner`).
- **Context / Why:**
  - **Loop ordering & single-evaluation readiness:** `JowByTeleOp.loop()` now runs `keys.update()` before `robot.RobotRunPeriodic()` so manual intents, `readinessPeriodic()`, and drive powers take effect in the same tick. `CommandFactory` now evaluates manual shoot readiness once per loop alongside auto readiness (`lastManualFlywheelReady`, `lastManualGateOpen`, `lastManualReady`) and replaces `READY_DEBOUNCE_S` / `FallingEdgeDebounce` with the per-loop snapshot.
  - **ShootGateServo open-wait latch:** Removed `IMPLEMENTED` flags/guards from `Hood`, `Ramp`, `ShootGateServo`, and `CommandFactory` (hardware is mounted). Added `ShootGateServo.isOpen()`, switched `gateOk()` to `PosServ.isOpen()`, separated `Readiness.shooterReady` from `gate`, moved `"GATE (opening)"` to the end of `firstBlocker()`, and updated `FireAtGoal()` / `FireManualAtGoal()` to open the gate when `shooterReady` passes and start transfer feeding once `PosServ.isOpen()` is true.
  - **Shared mutable `AimAtGoal` state:** Active `AimAtGoal` instances publish directly to `CommandFactory.aim`'s public `active*` fields (`activeAiming`, `activeTargetPose`, `activeTargetName`, `activeEffectiveTarget`, `activeDistanceIn`, `activeRawDistanceIn`, `activeHeadingErrorDeg`, `activeToleranceDeg`), and `updateIdleSnapshot()` refreshes them once per loop when idle. Replaced per-loop `Pose[]` array allocations in `alliancePoints()` with a cached `ArrayList`.
  - **I2C/CAN/CPU/GC reductions:** Gated Panels telemetry and `TelemetryFileLogger` creation behind `RobotMain.DASHBOARD` / `RobotMain.TELEMETRY_IO`; cached redundant motor/servo writes (`Intake`, `Transfer`, `Flywheel`); shared one `limelight.getLatestResult()` per loop in `Vision` (`polledThisLoop`) and cached `mt1Pedro`/`mt2Pedro`; guarded `OctoQuadAbsoluteSource` `resetEverything()` + `saveParametersToFlash()` behind channel-config equality; switched `CommandFactory` LUT filtering from fixed alpha to `dt / (LUT_FILTER_TAU_S + dt)`; fixed `Intake.java` `TICKS_PER_REV` comment to `19.2:1 = 537.6`; deduplicated `deadReckoning` reflection via `VisionFusion.getDeadReckoning()`.
- **Notes for future sessions:**
  - `RobotMain.DASHBOARD` defaults to `false` for lean competition loops; set `DASHBOARD = true` in Panels or code when debugging field/shoot telemetry.

---

## 2026-11-20 — Shoot-On-The-Move (SOTM) Virtual Target Lead
- **Files touched:** `Commands/CommandFactory.java`, `Commands/AimAtGoal.java`, `Subsystems/turret/TurretPivot.java`, `WattageLib/lib/PanelsFieldRenderer.java`, `RobotMain.java`.
- **Context / Why:**
  - Implemented virtual-target velocity lead (`correctedTarget = target - shooterVel * TOF * MOVING_LEAD_SCALAR`, clamped to `SOTM_MAX_LEAD_IN = 36.0`, two-pass TOF lookup via `CommandFactory.LUT_TOF_S` / `lutTofSec()`).
  - Applied the same SOTM-compensated target across `AimAtGoal.commandTurretTo()`, `liveDistanceInches()`, `liveHeadingErrorDeg()`, `isLiveOnTarget()`, and `liveEffectiveTarget()`.
  - Added purple aim-target dot (`PanelsFieldRenderer.drawAimTargetDot()` called from `RobotMain.drawField()`) so the Panels Field widget shows the raw goal when stationary and the shifted virtual aim point while moving.
  - Raised `CommandFactory.MAX_TRANSLATION_SPEED_IN_S` (`2.0 -> 40.0`), `MAX_ROTATION_SPEED_DPS` (`60.0 -> 80.0`), lowered `LUT_DISTANCE_DEADBAND_IN` (`1.5 -> 0.5`), and updated `readinessPeriodic()` to prefer `follower.velocity()` over raw 1-loop pose deltas so vision corrections do not falsely block shooting.
  - Updated `TurretPivot.GotoPositionDeg()` to only reset `inToleranceSinceNs` on inactive-to-active transitions or steps `> 5.0°` (was `> 0.05°`, which prevented `atSetpoint()` from holding true while tracking a moving target).
- **Notes for future sessions:**
  - `CommandFactory.LUT_TOF_S` values `{0.35, 0.45, 0.52, 0.60, 0.70, 0.85}` are initial estimates and should be calibrated from video frame counts at each LUT distance; tune `AimAtGoal.MOVING_LEAD_SCALAR` (default `1.0`) down to `0.5–0.8` if shots over-lead while strafing.

---

## 2026-11-18 — Flywheel Simplification & Snappier Speed Confirmation
- **Files touched:** `Subsystems/Flywheel.java`, `Commands/CommandFactory.java`, `TeleOp/KeyBindings.java`, `TeleOp/JowByTeleOp.java`.
- **Context / Why:**
  - Flywheel encoder (`TICKS_PER_REV = 28`) quantizes velocity in `42.9 RPM/tick` steps at 20 Hz, so `FLYWHEEL_READY_ON_RPM = 55.0` (~1.28 ticks) + `FLYWHEEL_SETTLE_DWELL_S = 0.10` caused repeated dwell-timer resets on 1–2 tick quantization bounces and delayed confirmation up to ~1 s after turning/stopping.
  - Fixed a bug in `CommandFactory.rpmManagerCommand()` where `lutRpm(d)` was evaluated *before* `d` was clamped by `LUT_DISTANCE_DEADBAND_IN`, making the deadband a no-op for flywheel RPM; raised `LUT_DISTANCE_DEADBAND_IN` (`1.0 -> 1.5` in) and `LUT_RPM_FILTER_ALPHA` (`0.25 -> 0.50`).
  - Added time-aware EMA smoothing (`Flywheel.RPM_SMOOTH_TAU_S = 0.06` s) so `getSmoothedRpm()` filters single-tick encoder jitter while tracking slow movement without dwell lag.
  - Updated `CommandFactory` defaults (`FLYWHEEL_READY_ON_RPM = 85.0`, `FLYWHEEL_SETTLE_DWELL_S = 0.0`, `FLYWHEEL_READY_OFF_RPM = 175.0`) and `Flywheel.AT_SPEED_TOLERANCE_RPM = 85.0`.
  - Simplified `Flywheel.java` by removing the unused `AutotuneState` machine and `periodicAutoTrim` (which was reset every loop by `rpmManagerCommand()` calling `setTargetRpm()`), and collapsing `Mode` to `STOPPED`, `HOLDING`, `COASTING_TO_IDLE`.

---

## 2026-11-18 — Turret Simplification, Hybrid False-Demotion Fix & Full Motion Feedforward
- **Files touched:** `Subsystems/turret/TurretTracker.java`, `Subsystems/turret/TurretPivot.java`, `Commands/AimAtGoal.java`.
- **Context / Why:**
  - **Mid-match PWM fallback bug (`TurretTracker`):** `anchorWhileMoving()` compared ~10 Hz stale OctoQuad PWM intervals against `motNetSinceFresh` (which also got zeroed whenever `anchorAtRest()` ran at low speed). Quick direction reversals or stop/start transitions within one 100 ms PWM window caused false `MOTOR_ENC` / `MOTOR_ENC_DIR` latches (`MOTOR_ENC_STREAK_LIMIT = 2`), locking the turret into `PWM_ONLY_MAX_POWER = 0.15` for the rest of the match even though all sensors were healthy.
  - **Removed `WATCH` mode & motor direction confirmation:** Hardware direction (`MOTOR_ENC_POLARITY`) is fixed by hardware setup; starting directly in `ACTIVE` eliminates the 0.15-power startup crawl and removes `watchDeadStreak` / `bootDirMot*` / `faultMotorEncDir`. `anchorAtRest()` now also requires PWM readings to be settled (`MOTOR_ENC_REST_SETTLE_S = 0.12 s` since last change) so stale ~10 Hz PWM doesn't snap position backward right as the turret decelerates into rest.
  - **`IN_BAND_HOLD` vs. feedforward (`TurretPivot`):** `IN_BAND_HOLD` previously cut `out = 0` inside `±3.5°` even while spinning/moving, discarding `kV * desiredVelocityDps` until error grew past `3.5°`. Now `IN_BAND_HOLD` only cuts power when `|desiredVelocityDps| < 2.0`.
  - **Responsiveness & full motion FF:** Raised `TurretPivot.kP` (`0.022 -> 0.042`), `kD` (`0.0009 -> 0.0014`), shrunk `EDGE_SLOW_ZONE_DEG` (`30 -> 12`), and updated `AimAtGoal` to read `follower.velocity()` (`vx`, `vy`, `omega` with `YAW_RATE_EMA_ALPHA = 0.65`) and add translational bearing-rate FF (`(dy*vx_s - dx*vy_s)/dist^2`, scaled by `TRANS_FF_SCALE = 1.0`) alongside `-yawRateDps`.
- **Notes for future sessions:**
  - Do not reintroduce mid-match PWM-vs-motor direction demotions using ~10 Hz PWM intervals unless staleness/buffering is explicitly time-aligned; hub quadrature read exceptions (`MOTOR_ENC_READ_FAIL_LIMIT`) + `STUCK` watchdog + Encoder-A cross-check already cover hardware failures.

---

## 2026-11-17 — Codebase Comment Cleanup & Centralized Technical Context
- **Files touched:** Core (`RobotMain`, `HardwareHealth`, `IronConstants`), `Autos/AutoOpModeBase`, `TeleOp/` (`JowByTeleOp`, `KeyBindings`), `Commands/` (`AimAtGoal`, `CommandFactory`), `Subsystems/` (`Flywheel`, `Ramp`, `ShootGateServo`, `Hood`), `Subsystems/turret/*`, `Subsystems/Vision/*`, and `WattageLib/` (`NoFireZones`, `ContinuousServo`, `TelemetryFileLogger`, `PanelsFieldRenderer`, `CommandXboxController`).
- **Context / Why:** Per `AGENTS.md`, removed multi-session change logs, tuning histories, and debugging post-mortems from `.java` source files so students see only concise variable-effect and method-usage comments. Preserved critical root-cause invariants below for future agent sessions.

### Key Invariants & Historical Findings (Do Not Regress)

1. **Turret (`TurretPivot`, `TurretTracker`, `OctoQuadAbsoluteSource`, `TurretCrt`):**
   - **Profile stability invariant:** `kP * |err| + kS * ramp` must stay below `cap(|err|) = PROFILE_MIN_POWER + PROFILE_GAIN_PER_DEG * |err|`, or the turret enters a ~4 Hz relay limit cycle (observed in capture `20261028-012540` with `kP=0.12`, `PROFILE_MIN_POWER=0.22`). Safe tuned baseline: `kP=0.022`, `kS=0.060`, `KS_RAMP_DEG=4.0`, `PROFILE_GAIN_PER_DEG=0.040`, `PROFILE_MIN_POWER=0.120`.
   - **PWM-only speed cap (`PWM_ONLY_MAX_POWER = 0.15`):** Encoder B PWM refreshes at ~7.9 Hz (`32.7 deg` half-wrap / `126.6 ms` ≈ `259 deg/s` max safe unwrap). Higher power (`0.40` in capture `20261028-013546`) folded wraps and caused runaway; `0.15` (~90 deg/s) keeps ~3× margin.
   - **Tracker continuity guard (`CONTINUITY_MAX_DPS = 1200`):** Replaced fixed `crosscheckDiffDeg` threshold because modulo-A wrap errors (~63.4 deg) can mask whole-wrap divergence. `OctoQuadAbsoluteSource` tracks PWM freshness age (~10 Hz refresh).
   - **Nudge & brake:** `TurretPivot.NudgeDeg` reads `getPosition()` when `!setpointActive`; `BRAKE()` switches motor to `FLOAT` + `0` power on release.

2. **Aiming, Readiness & Ballistics (`AimAtGoal`, `CommandFactory`, `ShootGateServo`, `NoFireZones`):**
   - **Yaw feedforward units (`AimAtGoal.YAW_FF_SCALE = 1.0`):** `ffDeg = -yawRateDps * loopDtSec * YAW_FF_SCALE` applies one loop of lead instead of adding velocity directly as a position offset (which thrashed ±30–60 deg in `20261023-025055`). `TOLERANCE_DEG` / `AIM_TOL_MIN_DEG` (`4.0`) >= `TurretPivot.POSITION_TOLERANCE_DEG` (`3.5`) prevents settled-hold deadlock.
   - **AimPoints mirroring:** `AimPoints.pp.json` stores both alliances explicitly; load with `PoseFactory.degrees()` (do not Blue-mirror).
   - **Gate & flywheel hysteresis:** `gateOk()` checks `isClosed()` rather than `isAtPosition()` to avoid ~5 Hz oscillation when opening (capture `20261025-010811`). Flywheel's 28-tick encoder quantizes ~42.9 RPM/tick at 20 Hz, so `CommandFactory` uses hysteresis + dwell (`FLYWHEEL_READY_ON_RPM=55`, `FLYWHEEL_SETTLE_DWELL_S=0.10`, `FLYWHEEL_READY_OFF_RPM=150`), `LUT_DISTANCE_DEADBAND_IN=1.0`, and a single-per-loop `Readiness` snapshot (fixes `20261025-005022` telemetry mismatch).
   - **Command tree reuse:** `AutoShootAtGoal()` must always build a fresh command tree; TeleOp `toggleWhenActive()` uses the single latched instance from `getAutoShootCommand()`.
   - **NoFireZones:** Ported from FRC `ballistics.NoFireZones` (original used a Java 16 `record`; FTC builds at source level 8 so `NoFireZone` is a final class).

3. **Ramp (`Ramp`):**
   - **`tryCreate(OpMode)` ordering:** Resolves servos *before* calling `super()`, because `SubsystemBase` registers with `CommandScheduler` in `super()` and throwing after registration left null/half-init state in Match-0.
   - **Servo direction (`§13.1`, `20261029-012050`):** Never call `Servo.setDirection()` inside `periodic()` alongside `output()` value mirroring (`1.0 - target`), which double-negated and overrode RC config direction.

4. **Vision & Localization (`Vision`, `VisionFusion`, `TipSanityFilter`, `TipCompensator`):**
   - **Split solver:** MT2 supplies gyro-conditioned XY (seed-echo yaw is never fused to avoid gyro feedback loops); MT1 supplies independent 6DOF yaw (plus attitude/Z when `ATTITUDE_FROM_MT1=true`; MT2 always reports 0/0/0 attitude) and optional XY (`USE_MT1_XY=true` after `02-47` MT2 depth-collapse runs).
   - **Frame calibration (`2026-09-29`, `fiducials(4).fmap`):** `LL_SWAP_XY=true`, `LL_YAW_OFFSET_DEG=180` (round-trips through `seedYaw()` and `toPedroPose()`). Camera lever-arm geometry lives in the Limelight Web UI (REST `/api/configset` does not exist); do not re-add code-side camera offsets or they will double-apply.
   - **Matrix inversion NaN safety (`FusionLocalizer 3.0.1`):** R diagonal in `VisionFusion.fuse()` MUST stay finite even when yaw is NaN-masked, otherwise `S = P + R` inversion propagates NaNs into XY.
   - **Dummy pose guards:** `Vision.poll()` rejects `tagCount <= 0` and `(0, 0, 0)` poses (which map to Pedro `(72, 72)`). `VisionFusion` computes MT2 seed agreement early so stationary-gate rejections still log `seedAgrDeg`.
   - **Tip filtering:** `.fmap` stores the 30° hive-cell rest tilt, so a good solve reports flat (`pitch ≈ 0, roll ≈ 0`). `TipSanityFilter` (Stage 1, active) drops off-rest/underground/teleport solves; `TipCompensator` (Stage 2) remains disabled pending field validation.

5. **Utilities (`CommandXboxController`, `PanelsFieldRenderer`, `TelemetryFileLogger`):**
   - **Xbox axis quirk:** On Android/FTC DS, Xbox HID/BLE swaps triggers (`-1` rest) with right-stick lanes; `CommandXboxController` remaps `XBOX_360` pads (leaving F310 untouched) and merges Panels browser gamepad input via `refreshPad()`.
   - **Panels Field widget:** Uses `PEDRO_PATHING` preset (`0..144`, `0 rad = +X`); robot nose tick is `(cos h, sin h)` (field-frame `(-sin h, cos h)` is +90° off).
   - **Android 7 FUSE workaround:** `TelemetryFileLogger` writes to `.log.open` and renames to `.log` on `close()` so `adb pull` gets fresh file sizes instead of stale FUSE attributes (observed `2026-09-29`).
