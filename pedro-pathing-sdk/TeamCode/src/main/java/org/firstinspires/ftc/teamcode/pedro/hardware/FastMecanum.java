package org.firstinspires.ftc.teamcode.pedro.hardware;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.utils.Utils;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.HashMap;
import java.util.Map;

/**
 * Control-Hub-optimized Mecanum drivetrain for Pedro Pathing v3.
 *
 * <p>Optimizations over stock {@code com.pedropathing.revhub.drivetrains.Mecanum}:
 * <ul>
 *   <li>Explicitly forces {@link DcMotor.RunMode#RUN_WITHOUT_ENCODER} on all four drive motors so
 *       REV Hub internal velocity PID loops never cap RPM or fight Foresight braking.</li>
 *   <li>Reuses pre-allocated {@code double[4]} scratch arrays to avoid per-loop heap allocations
 *       in {@link #applyDrive(DrivePowers)} and {@link #maxScaling(DrivePowers, DrivePowers)}.</li>
 *   <li>Caches motor power writes with a configurable deadband while always flushing {@code 0.0}
 *       and sign flips immediately for crisp braking and stopping.</li>
 *   <li>Optional throttled battery voltage compensation (read once every 250 ms) so flywheel
 *       spin-up voltage sag during BIOBUZZ matches does not slow autonomous transit.</li>
 * </ul>
 */
public class FastMecanum implements Drivetrain {
    private static final int FL = 0;
    private static final int FR = 1;
    private static final int BL = 2;
    private static final int BR = 3;

    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final long VOLTAGE_REFRESH_NANOS = 250_000_000L; // 250 ms
    private static final double MIN_VOLTAGE_SCALE = 0.80;
    private static final double MAX_VOLTAGE_SCALE = 1.25;

    public final MecanumConfig config;

    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final double[] lastWrittenPower = new double[4];
    private final double[] wheelPowers = new double[4];
    private final double[] currentScratch = new double[4];
    private final double[] deltaScratch = new double[4];

    private final double powerThreshold;
    private final boolean voltageCompensationEnabled;
    private final VoltageSensor voltageSensor;

    private DcMotor.ZeroPowerBehavior cachedZeroPowerBehavior = null;
    private double lastVoltage = NOMINAL_VOLTAGE;
    private double voltageScale = 1.0;
    private long lastVoltageSampleNanos = 0L;

    private double powerScale = 1.0;
    private DrivePowers drivePowers = DrivePowers.zero();

    public FastMecanum(HardwareMap map, MecanumConfig config) {
        this(map, config, true);
    }

    public FastMecanum(HardwareMap map, MecanumConfig config, boolean enableVoltageCompensation) {
        this.config = config;
        this.powerThreshold = config.powerThreshold.get();
        this.voltageCompensationEnabled = enableVoltageCompensation;

        motors[FL] = map.get(DcMotorEx.class, config.frontLeftName.get());
        motors[FR] = map.get(DcMotorEx.class, config.frontRightName.get());
        motors[BL] = map.get(DcMotorEx.class, config.backLeftName.get());
        motors[BR] = map.get(DcMotorEx.class, config.backRightName.get());

        motors[FL].setDirection(config.frontLeftDirection.get());
        motors[FR].setDirection(config.frontRightDirection.get());
        motors[BL].setDirection(config.backLeftDirection.get());
        motors[BR].setDirection(config.backRightDirection.get());

        for (int i = 0; i < 4; i++) {
            // Pedro Pathing controls power directly via odometry feedback; leaving motors in
            // RUN_USING_ENCODER adds REV firmware PID overhead and caps top speed.
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motors[i].setPower(0.0);
            lastWrittenPower[i] = 0.0;
        }

        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        VoltageSensor found = null;
        if (enableVoltageCompensation) {
            for (VoltageSensor sensor : map.voltageSensor) {
                found = sensor;
                break;
            }
        }
        this.voltageSensor = found;
        refreshVoltageIfNeeded(System.nanoTime());
    }

    private void refreshVoltageIfNeeded(long nowNanos) {
        if (!voltageCompensationEnabled || voltageSensor == null) {
            voltageScale = 1.0;
            return;
        }
        if (lastVoltageSampleNanos != 0L && (nowNanos - lastVoltageSampleNanos) < VOLTAGE_REFRESH_NANOS) {
            return;
        }
        lastVoltageSampleNanos = nowNanos;
        double measured = voltageSensor.getVoltage();
        if (Double.isFinite(measured) && measured > 6.0 && measured < 16.0) {
            lastVoltage = measured;
            voltageScale = Utils.clamp(NOMINAL_VOLTAGE / measured, MIN_VOLTAGE_SCALE, MAX_VOLTAGE_SCALE);
        }
    }

    public double getLastVoltage() {
        return lastVoltage;
    }

    public double getVoltageScale() {
        return voltageScale;
    }

    private void writeMotorPower(int index, double rawPower) {
        if (!Double.isFinite(rawPower)) {
            return;
        }
        double desired = Utils.clamp(rawPower, -1.0, 1.0);
        double previous = lastWrittenPower[index];

        boolean stopping = desired == 0.0 && previous != 0.0;
        boolean switchesSign = Math.signum(previous) != Math.signum(desired);
        boolean exceedsThreshold = Math.abs(previous - desired) >= powerThreshold;

        if (stopping || switchesSign || exceedsThreshold) {
            lastWrittenPower[index] = desired;
            motors[index].setPower(desired);
        }
    }

    private static void computeWheelPowersUnnormalized(DrivePowers powers, double[] out) {
        double forward = powers.forward();
        double strafe = powers.strafe();
        double turn = powers.turn();

        out[FL] = forward - strafe - turn;
        out[FR] = forward + strafe + turn;
        out[BL] = forward + strafe - turn;
        out[BR] = forward - strafe + turn;
    }

    public void applyDrive(DrivePowers powers) {
        drivePowers = powers;
        refreshVoltageIfNeeded(System.nanoTime());

        computeWheelPowersUnnormalized(powers, wheelPowers);

        double maxPower = 1.0;
        for (int i = 0; i < 4; i++) {
            double abs = Math.abs(wheelPowers[i]);
            if (abs > maxPower) {
                maxPower = abs;
            }
        }

        powerScale = 1.0 / maxPower;
        double combinedScale = powerScale * voltageScale;

        // Re-normalize if voltage scaling pushes any wheel above 1.0 so heading/strafe ratio holds.
        double postVoltageMax = 1.0;
        for (int i = 0; i < 4; i++) {
            double scaled = wheelPowers[i] * combinedScale;
            wheelPowers[i] = scaled;
            double abs = Math.abs(scaled);
            if (abs > postVoltageMax) {
                postVoltageMax = abs;
            }
        }
        if (postVoltageMax > 1.0) {
            double inv = 1.0 / postVoltageMax;
            for (int i = 0; i < 4; i++) {
                wheelPowers[i] *= inv;
            }
        }

        for (int i = 0; i < 4; i++) {
            writeMotorPower(i, wheelPowers[i]);
        }
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        double lambda = 1.0;

        computeWheelPowersUnnormalized(current, currentScratch);
        computeWheelPowersUnnormalized(delta, deltaScratch);

        for (int i = 0; i < 4; i++) {
            double a = currentScratch[i];
            double b = deltaScratch[i];

            if (Math.abs(b) < 1e-9) {
                continue;
            }

            double t1 = (1.0 - a) / b;
            double t2 = (-1.0 - a) / b;

            if (t1 >= 0.0 && t1 < lambda) {
                lambda = t1;
            }
            if (t2 >= 0.0 && t2 < lambda) {
                lambda = t2;
            }
        }

        return Utils.clamp(lambda, 0.0, 1.0);
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        if (manual && config.manualBrakeMode.get()) {
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } else {
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        applyDrive(powers);
    }

    @Override
    public void stop() {
        stop(config.manualBrakeMode.get());
    }

    @Override
    public void stop(boolean brake) {
        setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        for (int i = 0; i < 4; i++) {
            wheelPowers[i] = 0.0;
            writeMotorPower(i, 0.0);
        }
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        if (cachedZeroPowerBehavior != behavior) {
            cachedZeroPowerBehavior = behavior;
            for (int i = 0; i < 4; i++) {
                motors[i].setZeroPowerBehavior(behavior);
            }
        }
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = new HashMap<>(10);
        map.put("forward", drivePowers.forward());
        map.put("strafe", drivePowers.strafe());
        map.put("turn", drivePowers.turn());
        map.put("powerScale", powerScale);
        map.put("voltage", lastVoltage);
        map.put("voltageScale", voltageScale);
        map.put("leftFrontWheelPower", wheelPowers[FL]);
        map.put("rightFrontWheelPower", wheelPowers[FR]);
        map.put("leftBackWheelPower", wheelPowers[BL]);
        map.put("rightBackWheelPower", wheelPowers[BR]);
        return map;
    }

    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        return 1.0 / (Math.abs(Math.cos(theta)) / xRadius + Math.abs(Math.sin(theta)) / yRadius);
    }
}
