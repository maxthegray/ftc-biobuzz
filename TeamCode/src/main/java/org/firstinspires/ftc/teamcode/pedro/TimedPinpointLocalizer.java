package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Pedro's Pinpoint localizer, timing each I²C read: {@code Follower.update()} reads it
 * and writes the motors in one call, so nothing outside can tell the two apart.
 */
public class TimedPinpointLocalizer extends PinpointLocalizer {

    private long readNanos;

    public TimedPinpointLocalizer(HardwareMap hardwareMap, PinpointConfig config) {
        super(hardwareMap, config);
    }

    /** How long the last read took. */
    public long readNanos() {
        return readNanos;
    }

    @Override
    public void update() {
        long start = System.nanoTime();
        super.update();
        readNanos = System.nanoTime() - start;
    }
}
