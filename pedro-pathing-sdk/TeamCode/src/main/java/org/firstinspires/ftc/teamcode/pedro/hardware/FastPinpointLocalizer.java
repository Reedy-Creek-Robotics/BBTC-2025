package org.firstinspires.ftc.teamcode.pedro.hardware;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/**
 * Control-Hub-optimized goBILDA Pinpoint localizer for Pedro Pathing v3.
 *
 * <p>Improvements over stock {@link PinpointLocalizer}:
 * <ul>
 *   <li>Skips the unconditional 500 ms {@code Thread.sleep} when {@link PinpointLocalizer.ResetMode#NONE}
 *       is configured, enabling instant TeleOp startups and rapid restarts.</li>
 *   <li>Guards against occasional I2C {@code NaN} / non-finite Pinpoint frames by retaining the
 *       last valid {@link MotionState} instead of feeding {@code NaN} into Foresight.</li>
 *   <li>Performs strictly one {@code pinpoint.update()} bulk I2C read per {@link #update()} call
 *       and exposes cached pose/velocity for other subsystems without extra bus reads.</li>
 * </ul>
 */
public class FastPinpointLocalizer implements Localizer {
    private static final long RECALIBRATION_WAIT_MS = 500L;

    private final GoBildaPinpointDriver pinpoint;
    private final DistanceUnit globalDistanceUnit;
    private final PinpointLocalizer.ResetMode resetMode;

    private MotionState motionState = MotionState.ofVelocity(Pose.zero(), Velocity.zero());
    private long invalidReadCount = 0L;

    public FastPinpointLocalizer(HardwareMap hardwareMap, PinpointConfig config) {
        this(hardwareMap, config, config.resetMode.get());
    }

    public FastPinpointLocalizer(
            HardwareMap hardwareMap,
            PinpointConfig config,
            PinpointLocalizer.ResetMode resetModeOverride
    ) {
        this.globalDistanceUnit = config.globalDistanceUnit.get();
        this.resetMode = resetModeOverride;

        this.pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        this.pinpoint.setOffsets(config.xPodOffset.get(), config.yPodOffset.get(), config.offsetUnits.get());

        if (config.ticksPerUnit.get().isPresent()) {
            this.pinpoint.setEncoderResolution(
                    config.ticksPerUnit.get().getAsDouble(),
                    config.encoderResolutionUnit.get()
            );
        } else {
            this.pinpoint.setEncoderResolution(config.podType.get());
        }

        this.pinpoint.setEncoderDirections(
                config.xPodDirection.get(),
                config.yPodDirection.get()
        );

        reset();
        update();
    }

    @Override
    public void setPose(Pose pose) {
        pinpoint.setPosition(
                new Pose2D(
                        globalDistanceUnit,
                        pose.x(),
                        pose.y(),
                        AngleUnit.RADIANS,
                        pose.heading()
                )
        );
        motionState = motionState.withPose(pose);
    }

    @Override
    public void update() {
        pinpoint.update();

        double x = pinpoint.getPosX(globalDistanceUnit);
        double y = pinpoint.getPosY(globalDistanceUnit);
        double heading = pinpoint.getHeading(AngleUnit.RADIANS);
        double vx = pinpoint.getVelX(globalDistanceUnit);
        double vy = pinpoint.getVelY(globalDistanceUnit);
        double omega = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);

        if (Double.isFinite(x)
                && Double.isFinite(y)
                && Double.isFinite(heading)
                && Double.isFinite(vx)
                && Double.isFinite(vy)
                && Double.isFinite(omega)) {
            motionState = MotionState.ofVelocity(
                    new Pose(x, y, heading),
                    new Velocity(vx, vy, omega)
            );
        } else {
            invalidReadCount++;
        }
    }

    @Override
    public MotionState state() {
        return motionState;
    }

    @Override
    public void reset() {
        if (resetMode == PinpointLocalizer.ResetMode.NONE) {
            return;
        }
        if (resetMode == PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU) {
            pinpoint.resetPosAndIMU();
        } else if (resetMode == PinpointLocalizer.ResetMode.RECALIBRATE_IMU) {
            pinpoint.recalibrateIMU();
        }

        try {
            Thread.sleep(RECALIBRATION_WAIT_MS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** Number of non-finite Pinpoint frames safely ignored since initialization. */
    public long getInvalidReadCount() {
        return invalidReadCount;
    }
}
