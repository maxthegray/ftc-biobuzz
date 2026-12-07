package org.firstinspires.ftc.teamcode.core.logging

import java.io.ByteArrayOutputStream
import org.firstinspires.ftc.teamcode.core.logging.WpiStruct.FIELD_CENTRE_INCHES
import org.firstinspires.ftc.teamcode.core.logging.WpiStruct.POSE2D_SIZE
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * The struct wire format AdvantageScope decodes. Every assertion here is a
 * property of *its* decoder rather than a choice of ours, so a "harmless"
 * rename or reorder that breaks the 2D Field tab fails a test instead of
 * silently drawing an empty field.
 */
class WpiStructTest {

    @Test
    fun poseEncodesAsFieldCentredMetresTurnedAQuarterTurn() {
        // Red wall on the audience's left: Pedro's origin corner lands at FTC
        // (+X, -Y) with Pedro's +X heading pointing along FTC +Y.
        val half = FIELD_CENTRE_INCHES * 0.0254
        assertArrayEquals(doubleArrayOf(half, -half, Math.PI / 2), encode(0.0, 0.0, 0.0), 1e-12)

        // FTC x = -(Pedro y - centre); FTC y = Pedro x - centre.
        val ftcX = -(60.0 - FIELD_CENTRE_INCHES) * 0.0254
        val ftcY = (96.0 - FIELD_CENTRE_INCHES) * 0.0254
        assertArrayEquals(doubleArrayOf(ftcX, ftcY, 1.25 + Math.PI / 2), encode(96.0, 60.0, 1.25), 1e-12)
    }

    @Test
    fun turnedHeadingStaysInPedrosRange() {
        assertEquals(Math.PI / 2 - 0.1, WpiStruct.toFieldHeading(2 * Math.PI - 0.1), 1e-12)
        assertEquals(0.0, WpiStruct.toFieldHeading(1.5 * Math.PI), 1e-12)
    }

    @Test
    fun fieldCentreIsTheOrigin() {
        // The turn must not make the centre a negative zero, which the viewer
        // would print as -0.00.
        val centre = encode(FIELD_CENTRE_INCHES, FIELD_CENTRE_INCHES, 0.0)
        assertEquals(Double.POSITIVE_INFINITY, 1.0 / centre[0], 0.0)
        assertEquals(Double.POSITIVE_INFINITY, 1.0 / centre[1], 0.0)
    }

    @Test
    fun nonFiniteCoordinatesCollapseToTheCentreInsteadOfPoisoningTheViewer() {
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), encode(Double.NaN, Double.POSITIVE_INFINITY, Double.NaN), 0.0)
    }

    private fun encode(x: Double, y: Double, heading: Double): DoubleArray {
        val buffer = ByteArray(POSE2D_SIZE)
        WpiStruct.encodePose2d(buffer, x, y, heading)
        return doublesOf(buffer)
    }

    @Test
    fun schemasCoverPose2dAndBothNestedTypesWithWpilibsFieldNames() {
        val log = writeLog { WpiStruct.declareSchemas(it) }

        // The decoder keys off this exact entry-name prefix, and resolves the
        // nested types by the names used inside the Pose2d schema.
        assertEquals(
            "double x;double y;",
            schema(log, "/.schema/struct:Translation2d"),
        )
        assertEquals(
            "double value;",
            schema(log, "/.schema/struct:Rotation2d"),
        )
        assertEquals(
            "Translation2d translation;Rotation2d rotation;",
            schema(log, "/.schema/struct:Pose2d"),
        )
        assertEquals("structschema", log.type("/.schema/struct:Pose2d"))
    }

    @Test
    fun nestedSchemasAreDeclaredBeforeTheTypeThatReferencesThem() {
        val log = writeLog { WpiStruct.declareSchemas(it) }
        val ids = log.entries.values.associate { it.name to it.id }

        val pose2d = ids.getValue("/.schema/struct:Pose2d")
        assertEquals(true, ids.getValue("/.schema/struct:Translation2d") < pose2d)
        assertEquals(true, ids.getValue("/.schema/struct:Rotation2d") < pose2d)
    }

    private fun schema(log: WpiLog, name: String): String =
        String(log.raws(name).single().second, Charsets.UTF_8)

    private fun writeLog(block: (WpiLogWriter) -> Unit): WpiLog {
        val bytes = ByteArrayOutputStream()
        WpiLogWriter(bytes).use(block)
        return WpiLog.read(bytes.toByteArray())
    }

    private fun doublesOf(buffer: ByteArray): DoubleArray {
        var bits = 0L
        return DoubleArray(buffer.size / 8) { i ->
            bits = 0L
            for (b in 7 downTo 0) {
                bits = (bits shl 8) or (buffer[i * 8 + b].toLong() and 0xff)
            }
            Double.fromBits(bits)
        }
    }
}
