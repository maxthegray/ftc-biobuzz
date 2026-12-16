package org.firstinspires.ftc.teamcode.opmodes

import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.opmodes.diagnostics.BallDips
import org.firstinspires.ftc.teamcode.opmodes.diagnostics.ShotTuningConfig
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Before
import org.junit.Test

class BallDipsTest {
    private val savedConfig = ConfigSnapshot(ShotTuningConfig)

    @Before
    fun setUp() {
        ShotTuningConfig.dropRpm = 150.0
        ShotTuningConfig.rearmRpm = 50.0
    }

    @After
    fun tearDown() = savedConfig.restore()

    private fun run(vararg rpms: Double): List<BallDips.Ball> {
        val dips = BallDips()
        return rpms.toList().mapIndexedNotNull { i, rpm -> dips.update(rpm, i.toDouble()) }
    }

    @Test
    fun eachDipIsOneBallAtThePeakBeforeIt() {
        val balls = run(
            3000.0, 3010.0, 3005.0, 2900.0, 2750.0, 2700.0, 2760.0, 2850.0, 2990.0,
            3000.0, 2980.0, 2820.0, 2700.0, 2800.0, 2950.0,
        )
        assertEquals(listOf(3010.0, 3000.0), balls.map { it.rpm })
        assertEquals(listOf(1.0, 9.0), balls.map { it.aimErrorDeg })
    }

    @Test
    fun noiseUnderTheDropIsNotABall() {
        assertEquals(emptyList<BallDips.Ball>(), run(3000.0, 2920.0, 3010.0, 2890.0, 3000.0))
    }

    @Test
    fun aDipThatKeepsFallingCountsOnce() {
        assertEquals(1, run(3000.0, 2800.0, 2600.0, 2400.0, 2300.0).size)
    }

    @Test
    fun aBallBeforeFullRecoveryStillCountsAfterSomeRise() {
        val balls = run(3000.0, 2800.0, 2700.0, 2800.0, 2900.0, 2700.0)
        assertEquals(listOf(3000.0, 2900.0), balls.map { it.rpm })
    }
}
