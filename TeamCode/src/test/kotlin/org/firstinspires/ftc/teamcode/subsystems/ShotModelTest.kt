package org.firstinspires.ftc.teamcode.subsystems

import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Before
import org.junit.Test

class ShotModelTest {
    @Before
    fun setUp() = ShotModel.table.clear()

    @After
    fun tearDown() = ShotModel.table.clear()

    private fun twoPoints() {
        ShotModel.table += ShotPoint(40.0, 2800.0, 0.10)
        ShotModel.table += ShotPoint(80.0, 3600.0, 0.20)
    }

    @Test
    fun anEmptyTableHasNoShot() {
        assertNull(ShotModel.shotFor(60.0))
    }

    @Test
    fun interpolatesBetweenPoints() {
        twoPoints()
        val shot = ShotModel.shotFor(60.0)!!
        assertEquals(3200.0, shot.rpm, 1e-9)
        assertEquals(0.15, shot.hood, 1e-9)
    }

    @Test
    fun exactPointsAndUnsortedTables() {
        ShotModel.table += ShotPoint(80.0, 3600.0, 0.20)
        ShotModel.table += ShotPoint(40.0, 2800.0, 0.10)
        assertEquals(Shot(2800.0, 0.10), ShotModel.shotFor(40.0))
        assertEquals(Shot(3600.0, 0.20), ShotModel.shotFor(80.0))
    }

    @Test
    fun outsideTheTableIsNull() {
        twoPoints()
        assertNull(ShotModel.shotFor(39.9))
        assertNull(ShotModel.shotFor(80.1))
        assertNull(ShotModel.shotFor(Double.NaN))
    }
}
