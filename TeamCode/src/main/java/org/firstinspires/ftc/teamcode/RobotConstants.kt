package org.firstinspires.ftc.teamcode

import org.firstinspires.ftc.teamcode.tools.Hood
import org.firstinspires.ftc.teamcode.tools.ShotSetting

object RobotConstants {

    // OpMode names
    const val TELEOP_RED = "TeleOp Red"
    const val TELEOP_BLUE = "TeleOp Blue"

    // Panels (keep false at competitions - R704.D)
    const val USE_PANELS = false

    // Hardware names
    const val INTAKE_MOTOR = "intake"
    const val TRANSFER_MOTOR = "transfer"
    const val FLYWHEEL_MOTOR_1 = "flywheel1"
    const val FLYWHEEL_MOTOR_2 = "flywheel2"
    const val HOOD_SERVO = "hood"
    const val FLOWER_SERVO = "flower"
    const val TURRET_SERVO_1 = "turret1"
    const val TURRET_SERVO_2 = "turret2"
    const val LIMELIGHT = "limelight"
    const val WEBCAM = "webcam"

    // Robot size
    const val CENTER_TO_FRONT_INCHES = 8.6
    const val CENTER_TO_BACK_INCHES = 7.8
    const val CENTER_TO_SIDE_INCHES = 7.5

    // Driving
    const val SLOW_MODE_SPEED = 0.4
    const val AIM_TURN_GAIN = 1.0
    const val POLLEN_TURN_GAIN = 1.0
    const val POLLEN_MAX_TURN = 0.5

    // Intake and transfer
    const val INTAKE_POWER = 1.0
    const val EJECT_POWER = -0.8
    const val TRANSFER_FEED_POWER = 1.0
    const val TRANSFER_AUTO_FEED_POWER = 1.0
    const val TRANSFER_REVERSE_POWER = -0.6
    const val TRANSFER_POWER_WHILE_INTAKING = 0.0

    // Flywheel (dual 6000 RPM bare motors on one shaft, RUN_WITHOUT_ENCODER)
    // Run "Flywheel SysId Tuner" on the robot and paste its fitted FLYWHEEL_KS & FLYWHEEL_KV here.
    const val FLYWHEEL_REVERSED = true
    const val FLYWHEEL_TICKS_PER_REV = 28.0
    const val FLYWHEEL_RPM_TOLERANCE = 100.0
    const val FLYWHEEL_NOMINAL_VOLTAGE = 12.0
    const val FLYWHEEL_KS = 0.045
    const val FLYWHEEL_KV = 0.00036
    const val FLYWHEEL_P = 0.0018
    const val FLYWHEEL_I = 0.0
    const val FLYWHEEL_MAX_I_OUTPUT = 0.15
    const val FLYWHEEL_BANG_BANG_RPM = 120.0
    const val FLYWHEEL_DROP_ARM_RPM = 60.0
    const val FLYWHEEL_DROP_TRIGGER_RPM = 80.0
    const val FLYWHEEL_DROP_RELEASE_RPM = 45.0
    const val FLYWHEEL_DROP_MAX_HOLD_SECONDS = 0.30

    // Hardware write caching & loop timing
    const val MOTOR_WRITE_CACHE_DELTA = 0.005
    const val FLYWHEEL_WRITE_CACHE_DELTA = 0.002
    const val SERVO_WRITE_CACHE_DELTA = 0.0015
    const val BATTERY_POLL_SECONDS = 0.10
    const val TELEOP_TELEMETRY_INTERVAL_SECONDS = 0.10
    const val AUTO_TELEMETRY_INTERVAL_SECONDS = 0.15

    // Hood
    val HOOD_MIN_POSITION = minOf(Hood.START_POSITION, Hood.END_POSITION)
    val HOOD_MAX_POSITION = maxOf(Hood.START_POSITION, Hood.END_POSITION)
    const val HOOD_DEGREES_AT_MIN_POSITION = Double.NaN
    const val HOOD_DEGREES_AT_MAX_POSITION = Double.NaN

    // Flower
    const val FLOWER_INIT_POSITION = 0.32
    const val FLOWER_END_POSITION = 0.94

    // Turret (0 deg = straight forward, positive = left)
    const val TURRET_POSITION_AT_0_DEGREES = 0.270
    const val TURRET_POSITION_AT_CALIBRATION = 0.77
    const val TURRET_CALIBRATION_DEGREES = -180.0
    const val TURRET_WRAP_MARGIN_DEGREES = 5.0
    const val TURRET_SERVO_2_REVERSED = false
    const val TURRET_DEGREES_PER_SECOND = 135.0
    const val TURRET_SPEED_SCALE = 0.85
    const val TURRET_LOOKAHEAD_SECONDS = 0.1
    const val TURRET_FORWARD_INCHES = -2.2

    // Shooting
    // TODO: Revert to true once more shot data is collected (see README.md).
    const val USE_SHOT_MODEL = false
    const val SHOOTER_RPM_DEADBAND = 25.0
    const val SHOOTER_HOOD_DEADBAND = 0.01
    val SHOT_TABLE = listOf(
        ShotSetting(24.0, 1780.0, 0.90),
        ShotSetting(28.0, 1830.0, 0.84),
        ShotSetting(32.0, 1900.0, 0.73),
        ShotSetting(36.0, 1980.0, 0.58),
        ShotSetting(42.0, 2000.0, 0.53),
        ShotSetting(48.0, 2030.0, 0.48),
        ShotSetting(60.0, 2080.0, 0.46),
        ShotSetting(72.0, 2150.0, 0.44),
        ShotSetting(96.0, 2350.0, 0.40),
        ShotSetting(120.0, 2600.0, 0.36),
    )
    const val MANUAL_DISTANCE_INCHES = 48.0
    const val FEED_SECONDS = 2.0
    const val SPIN_UP_TIMEOUT_SECONDS = 2.5
    const val FEED_TIMEOUT_SECONDS = 5.0

    // Shooting while moving
    const val BALL_FLIGHT_SECONDS = 0.65
    const val USE_LEAD_IN_TELEOP = false

    // Webcam (AprilTags under HIVE CELLS)
    const val USE_WEBCAM = true
    const val WEBCAM_FORWARD_INCHES = 5.4
    const val WEBCAM_LEFT_INCHES = 3.0
    const val WEBCAM_HEIGHT_INCHES = 10.5
    const val WEBCAM_PITCH_DEGREES = 45.0
    const val WEBCAM_YAW_DEGREES = 0.0
    const val WEBCAM_EXPOSURE_MS = 6L
    const val WEBCAM_GAIN = 250
    const val WEBCAM_DECIMATION = 2.0f
    const val USE_CAMERA_TO_FIND_UP_CELL = false
    const val UP_CELL_MIN_TAG_HEIGHT_INCHES = 42.7
    const val CAMERA_CONFIRM_SECONDS = 0.4

    // Odometry correction with webcam
    const val USE_TAGS_TO_FIX_POSITION = false
    const val TAG_FIX_GAIN = 0.3
    const val TAG_FIX_MAX_SPEED = 10.0
    const val TAG_FIX_MAX_TURN_DEGREES = 10.0
    const val TAG_FIX_MAX_RANGE_INCHES = 100.0
    const val TAG_FIX_MAX_JUMP_INCHES = 24.0
    const val TAG_FIX_MIN_PERCENT = 50

    // Limelight
    const val LIMELIGHT_PIPELINE = 0
    const val LIMELIGHT_FORWARD_INCHES = 5.4
    const val LIMELIGHT_LEFT_INCHES = 0.0
    const val LIMELIGHT_HEIGHT_INCHES = 8.5
    const val LIMELIGHT_PITCH_DEGREES = -25.0
    const val LIMELIGHT_YAW_DEGREES = 0.0
    const val POLLEN_MIN_CONFIDENCE = 0.5
    const val POLLEN_MAX_DISTANCE_INCHES = 72.0

    // Teleop
    const val TELEOP_SECONDS = 120.0
    const val PARK_WARNING_SECONDS = 100.0
    const val USE_PACED_FEEDER_IN_TELEOP = true

    // Shot data logging
    const val SHOOTER_CONFIG_TAG = "v1"
    const val LOG_SHOTS_IN_TELEOP = false
    const val SHOT_LOG_TRACE = false
    const val SHOT_DIP_RPM = 120.0
    const val SHOT_DIP_WINDOW_SECONDS = 0.12
    const val SHOT_FEED_GRACE_SECONDS = 0.4
    const val SHOT_REARM_RPM = 40.0
    const val SHOT_MIN_GAP_SECONDS = 0.08
    const val SHOT_LABEL_TIMEOUT_SECONDS = 10.0
    const val COLLECTOR_FEED_TIMEOUT_SECONDS = 1.0
    val SWEEP_RPM_OFFSETS = listOf(-150.0, -100.0, -50.0, 0.0, 50.0, 100.0, 150.0)
    val SWEEP_HOOD_OFFSETS = listOf(-0.01, 0.0, 0.01)
    const val SET_RPM_STEP = 50.0
    const val SET_HOOD_STEP = 0.01
    const val SET_MAX_RPM = 6000.0

    // Autonomous
    const val AUTO_SLOW_SPEED = 0.3
    const val AUTO_PATH_TIMEOUT_SECONDS = 4.0
    const val AUTO_SLOW_PATH_TIMEOUT_SECONDS = 6.0
    const val AUTO_GARDEN_INTAKE_SECONDS = 1.5
    const val AUTO_SHOOT_BALLS = 4
    const val AUTO_SHOT_FEED_TIMEOUT_SECONDS = 2.0
    const val AUTO_SHOT_REVERSE_PULSE_SECONDS = 0.13
    const val AUTO_SHOT_MIN_RECOVERY_SECONDS = 0.5
    const val AUTO_SHOT_RECOVERY_TIMEOUT_SECONDS = 2.5
    const val AUTO_SHOT_AT_SPEED_SETTLE_SECONDS = 0.35
}
