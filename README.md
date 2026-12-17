# Shogun-Biobuzz

THIS IS SHOGUN's FTC repo
with Kotlin enabled

---

[![Android CI](https://github.com/chimbiwide/Shogun-BioBuzz/actions/workflows/android.yml/badge.svg)](https://github.com/chimbiwide/Shogun-BioBuzz/actions/workflows/android.yml)
[![Commitlint](https://github.com/chimbiwide/Shogun-BioBuzz/actions/workflows/commitlint.yml/badge.svg)](https://github.com/chimbiwide/Shogun-BioBuzz/actions/workflows/commitlint.yml)

---

> [!IMPORTANT]
> **TODO: Revert back to the MLP shot model once more shot data is collected.**
> The MLP is currently disabled (`RobotConstants.USE_SHOT_MODEL = false`), and TeleOp (`QualTele`) starts at `2000 RPM` with manual flywheel RPM adjustment (+/- 50 RPM via Gamepad 1 dpad up/down) and the hood locked at `0.44`.
> Once more shot data is collected and `model_weights.json` is retrained:
> 1. Set `USE_SHOT_MODEL = true` in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RobotConstants.kt`.
> 2. Set `LOCKED_HOOD_POSITION = null` in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleOp/QualTele.kt` so the MLP controls both RPM and hood again.

---

Controls:

**Gamepad1**:
    - joysticks: drive
    - left trigger: outtake
    - square: turn on flywheel
    - cross: shoot,like actually shoot
    - circle: intake (toggle)
    - triangle: flower servo
    - dpad up: manually increase flywheel speed
    - dpad down: manually decrease flywheel speed
    

**Gamepad2**:
    - Option: reset robot position
    - dpad up: increase hood angle
    - dpad down: decrease hood angle
    - dpad left: aim for LEFT hive
    - dpad right: aim for RIGHT hive
    - shoulder right: turret turns right
    - shoudler left:  turret turns left
    - square: turn on flywheel
    - cross: shoot
    - triangle: flower servo
    - circle: toggle between auto and manual aim (will rumble)

---

Shot Collector Controls:

**Gamepad1**:
    - joysticks: drive
    - shoulder right: slow mode (hold)
    - shoulder left: center turret range (hold)
    - left trigger: outtake
    - square: turn on flywheel
    - cross: shoot 4-ball burst (snapshots data)
    - circle: intake (toggle)
    - dpad up: manually increase flywheel speed (+50)
    - dpad down: manually decrease flywheel speed (-50)
    - dpad left: aim for LEFT hive
    - dpad right: aim for RIGHT hive

**Gamepad2**:
    - Option: reset robot position
    - left trigger: outtake
    - left stick up/down: increase / decrease flywheel speed (+/- 50)
    - right stick up/down: increase / decrease hood angle (+/- 0.01)
    - shoulder right: turret turns right (hold)
    - shoulder left: turret turns left (hold)
    - square: turn on flywheel
    - cross: shoot 4-ball burst (snapshots data)
    - dpad down: log 0/4 made
    - dpad left: log 1/4 made
    - dpad up: log 2/4 made
    - dpad right: log 3/4 made
    - triangle: log 4/4 made
    - circle: discard pending burst (do not log)


Positions:

RED: Left Cell (59.1, 90.9) Right Cell (58.2, 52.4)

Blue: Right cell (84.8, 94.2) Left Cell (84.5, 52.5)