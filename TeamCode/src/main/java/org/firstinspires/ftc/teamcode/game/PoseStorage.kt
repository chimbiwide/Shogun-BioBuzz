package org.firstinspires.ftc.teamcode.game

import com.pedropathing.math.Pose

/**
 * Hands robot pose and Hive state from autonomous to TeleOp.
 *
 * Mirrors into both static Kotlin memory and FTC SDK `OpMode.blackboard` (BioHORS / 23641 pattern)
 * so TeleOp reliably starts from where autonomous ended, expiring automatically after 60 seconds.
 */
object PoseStorage {
    private const val KEY_X = "shogun.pose.x"
    private const val KEY_Y = "shogun.pose.y"
    private const val KEY_HEADING = "shogun.pose.heading"
    private const val KEY_CELL = "shogun.pose.upCell"
    private const val KEY_SAVED_MS = "shogun.pose.savedAtMillis"
    private const val MAX_AGE_MILLIS = 60_000L

    data class Handoff(val pose: Pose, val upCell: HiveCell?)

    var pose: Pose? = null
    var upCell: HiveCell? = null
    private var savedAtMillis = 0L

    fun save(
        robotPose: Pose,
        cell: HiveCell,
        blackboard: MutableMap<String, Any>? = null,
        nowMillis: Long = System.currentTimeMillis(),
    ) {
        pose = robotPose
        upCell = cell
        savedAtMillis = nowMillis
        if (blackboard != null) {
            blackboard[KEY_X] = robotPose.x()
            blackboard[KEY_Y] = robotPose.y()
            blackboard[KEY_HEADING] = robotPose.heading()
            blackboard[KEY_CELL] = cell.name
            blackboard[KEY_SAVED_MS] = nowMillis
        }
    }

    /**
     * True if a position was saved less than a minute ago.
     * An older position is from a different match or practice run, and the robot has moved since.
     */
    fun isFresh(nowMillis: Long = System.currentTimeMillis()): Boolean {
        if (pose == null) return false
        return nowMillis - savedAtMillis in 0 until MAX_AGE_MILLIS
    }

    /**
     * Restores the most recent fresh handoff from [blackboard] (preferred) or in-memory fields.
     * Returns null if nothing fresh is stored.
     */
    fun restore(
        blackboard: Map<String, Any>? = null,
        nowMillis: Long = System.currentTimeMillis(),
    ): Handoff? {
        if (blackboard != null) {
            val savedMs = (blackboard[KEY_SAVED_MS] as? Number)?.toLong()
            val x = (blackboard[KEY_X] as? Number)?.toDouble()
            val y = (blackboard[KEY_Y] as? Number)?.toDouble()
            val heading = (blackboard[KEY_HEADING] as? Number)?.toDouble()
            if (savedMs != null && x != null && y != null && heading != null &&
                (nowMillis - savedMs) in 0 until MAX_AGE_MILLIS
            ) {
                val cellName = blackboard[KEY_CELL] as? String
                val cell = cellName?.let { runCatching { HiveCell.valueOf(it) }.getOrNull() }
                return Handoff(Pose(x, y, heading), cell)
            }
        }
        val cachedPose = pose
        if (cachedPose != null && isFresh(nowMillis)) {
            return Handoff(cachedPose, upCell)
        }
        return null
    }

    fun clear(blackboard: MutableMap<String, Any>? = null) {
        pose = null
        upCell = null
        savedAtMillis = 0L
        blackboard?.remove(KEY_X)
        blackboard?.remove(KEY_Y)
        blackboard?.remove(KEY_HEADING)
        blackboard?.remove(KEY_CELL)
        blackboard?.remove(KEY_SAVED_MS)
    }
}
