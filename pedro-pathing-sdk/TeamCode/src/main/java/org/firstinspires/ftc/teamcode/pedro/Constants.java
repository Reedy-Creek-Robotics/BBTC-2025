package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.config.Modifier;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.hardware.FastMecanum;
import org.firstinspires.ftc.teamcode.pedro.hardware.FastPinpointLocalizer;

/**
 * Team 15707 BIOBUZZ (2026-2027) Pedro Pathing v3 configuration.
 *
 * <p>Pre-configured for our REV Control Hub, 4-motor Mecanum drivetrain, and goBILDA Pinpoint
 * Swingarm odometry pods (Nov 13 geometry). Run AutoTune ({@code http://192.168.43.1:10158})
 * with {@code ForesightTuner} on the competition robot and replace the starter Foresight
 * braking/feedback values below with the measured output.
 */
public class Constants {

    /**
     * Enables throttled (250 ms) battery voltage compensation in {@link FastMecanum} so
     * {@code Flywheel} spin-up voltage sag does not slow autonomous transit or shift braking.
     */
    public static boolean VOLTAGE_COMPENSATION_ENABLED = true;

    // 1. Mecanum Drivetrain Config (verified Team 15707 hardware names & directions)
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeftMotor");
        c.backLeftName.set("backLeftMotor");
        c.frontRightName.set("frontRightMotor");
        c.backRightName.set("backRightMotor");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

        c.manualBrakeMode.set(true);
        // Slightly wider deadband than stock 0.01 cuts redundant Lynx motor writes during cruises
        // while FastMecanum still flushes 0.0 and sign flips immediately.
        c.powerThreshold.set(0.015);
    });

    // 2. goBILDA Pinpoint Localizer Config (Nov 13 Swingarm pod geometry)
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);

        // Pedro 2 forwardPodY (1.5 in) -> Pedro 3 xPodOffset
        // Pedro 2 strafePodX  (2.0 in) -> Pedro 3 yPodOffset
        c.xPodOffset.set(1.5);
        c.yPodOffset.set(2.0);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.globalDistanceUnit.set(DistanceUnit.INCH);

        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.resetMode.set(PinpointLocalizer.ResetMode.RECALIBRATE_IMU);
    });

    // 3. Foresight Algorithm Config (seeded with Nov 13 kinematics; refine via AutoTune ForesightTuner)
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // Starter estimates — replace with AutoTune ForesightTuner output on the robot.
        Controller primaryTranslationalForward = Controller.proportional(0.12);
        Controller secondaryTranslationalForward = Controller.proportional(0.08);
        Controller primaryTranslationalLateral = Controller.proportional(0.12);
        Controller secondaryTranslationalLateral = Controller.proportional(0.08);

        c.forwardTranslational.set(
                Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward)
        );
        c.strafeTranslational.set(
                Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral)
        );

        c.coast.set(Controller.proportionalFeedforward(0.0175));
        c.brake.set(Controller.proportionalFeedforward(0.0175));

        c.headingFeedback.set(Controller.proportional(0.5));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05, 0.01));

        c.linearBrakeCoefficients.set(Matrix.diag(0.05, 0.05));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.005, 0.006));

        // Measured Nov 13 chassis velocities & natural deceleration magnitudes (positive in Pedro 3).
        c.maxAchievableForwardVelocity.set(57.175);
        c.maxAchievableStrafeVelocity.set(48.527);
        c.naturalForwardDeceleration.set(85.0);
        c.naturalStrafeDeceleration.set(65.0);

        // Point-A-to-Point-B efficiency tuning:
        // - Keep top speed unconstrained on transit legs.
        // - Allow pathSkip so chained segments carry momentum instead of dead-stopping.
        // - Use practical settling constraints instead of stock 0.1 in / 0.4 deg / 0.1 in/s
        //   to eliminate 0.3-0.8 s of slow creep at every stop.
        c.maxPathSpeed.set(ForesightConfig.Constraint.NONE);
        c.maxBrakingPower.set(0.2);
        c.pathSkip.set(true);
        c.brakeAtEnd.set(true);
        c.translationalConstraint.set(0.5);
        c.headingConstraint.set(Math.toRadians(1.5));
        c.velocityConstraint.set(1.0);
        c.timeoutConstraint.set(75.0);
    });

    /**
     * Per-segment modifiers for fast pass-through or Pollen intake sweep legs where coming to a
     * dead stop would waste autonomous time.
     */
    public static Modifier[] fastTransitModifiers() {
        return new Modifier[]{
                foresightConfig.brakeAtEnd.at(false),
                foresightConfig.translationalConstraint.at(1.0),
                foresightConfig.headingConstraint.at(Math.toRadians(3.0)),
                foresightConfig.velocityConstraint.at(2.0),
                foresightConfig.timeoutConstraint.at(40.0)
        };
    }

    /**
     * Per-segment modifiers for precision BIOBUZZ Hive scoring stops where repeatable pose and
     * heading matter for flywheel shots.
     */
    public static Modifier[] precisionScoreModifiers() {
        return new Modifier[]{
                foresightConfig.brakeAtEnd.at(true),
                foresightConfig.translationalConstraint.at(0.25),
                foresightConfig.headingConstraint.at(Math.toRadians(1.0)),
                foresightConfig.velocityConstraint.at(0.5),
                foresightConfig.timeoutConstraint.at(100.0)
        };
    }

    public static Drivetrain createDrivetrain(HardwareMap h) {
        return new FastMecanum(h, drivetrainConfig, VOLTAGE_COMPENSATION_ENABLED);
    }

    public static Localizer createLocalizer(HardwareMap h) {
        return new FastPinpointLocalizer(h, localizerConfig);
    }

    public static Localizer createLocalizer(HardwareMap h, PinpointLocalizer.ResetMode resetMode) {
        return new FastPinpointLocalizer(h, localizerConfig, resetMode);
    }

    public static Algorithm createAlgorithm() {
        return new Foresight(foresightConfig);
    }

    /** Standard autonomous factory (recalibrates Pinpoint IMU on init). */
    public static Follower create(HardwareMap h) {
        return new Follower(createLocalizer(h), createDrivetrain(h), createAlgorithm());
    }

    /**
     * Fast-start factory for TeleOp handoffs or quick restarts using
     * {@link PinpointLocalizer.ResetMode#NONE} (zero 500 ms sleep).
     */
    public static Follower createFast(HardwareMap h, PinpointLocalizer.ResetMode resetMode) {
        return new Follower(createLocalizer(h, resetMode), createDrivetrain(h), createAlgorithm());
    }
}
