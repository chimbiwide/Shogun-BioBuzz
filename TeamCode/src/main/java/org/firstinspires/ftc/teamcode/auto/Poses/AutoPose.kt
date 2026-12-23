package org.firstinspires.ftc.teamcode.auto.Poses

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.auto.AutoStep

/**
 * Defines a complete autonomous route (start pose, steps, and optional settings).
 *
 * To add a new autonomous:
 * 1. Create a new `object MyPose : AutoPose` in `teamcode/auto/Poses/` with `startPose` and `steps`.
 * 2. Create Red/Blue OpModes passing it to `QualAuto`:
 *    ```kotlin
 *    @Autonomous(name = "My Auto Red", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Red")
 *    class MyAutoRed : QualAuto(Alliance.RED, MyPose)
 *
 *    @Autonomous(name = "My Auto Blue", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Blue")
 *    class MyAutoBlue : QualAuto(Alliance.BLUE, MyPose)
 *    ```
 */
interface AutoPose {
    /** Where the robot starts on the field (written for RED unless [flipForAlliance] is false). */
    val startPose: Pose

    /** Ordered list of steps the robot drives through and runs. */
    val steps: List<AutoStep>

    /** False = point the turret straight forward (0 deg); true = auto-aim at the HIVE using odometry. */
    val useAutoAim: Boolean
        get() = false

    /** Hood position commanded as soon as autonomous initializes (if no SHOOT step overrides it). */
    val initHoodPosition: Double
        get() = DEFAULT_INIT_HOOD_POSITION

    /** True to flip RED coordinates to BLUE via Field.forAlliance(); false to use coordinates as-is. */
    val flipForAlliance: Boolean
        get() = true

    companion object {
        const val DEFAULT_INIT_HOOD_POSITION: Double = 0.44
    }
}
