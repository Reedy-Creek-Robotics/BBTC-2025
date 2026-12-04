package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.hardware.BulkReadManager;
import org.firstinspires.ftc.teamcode.pedro.hardware.ThrottledTelemetry;

/**
 * High-efficiency point-A-to-point-B Autonomous template for Team 15707 BIOBUZZ.
 *
 * <p>Key performance practices built in:
 * <ul>
 *   <li>All {@link Path} objects are pre-built in {@link #init()}, never inside {@link #loop()}.</li>
 *   <li>Straight A->B legs use {@code line(...)} (O(1) projection + shortest distance); curves
 *       are only used where routing around a BIOBUZZ field structure.</li>
 *   <li>Multi-leg transit uses {@link Constants#fastTransitModifiers()} ({@code brakeAtEnd=false})
 *       and Hive shooting stops use {@link Constants#precisionScoreModifiers()}.</li>
 *   <li>Uses {@link BulkReadManager} ({@code MANUAL} caching) and 10 Hz {@link ThrottledTelemetry}
 *       with zero {@code Follower.withLogger(...)} overhead in competition.</li>
 *   <li>Mechanisms ({@code Flywheel}, {@code Intake}, {@code ShootingServo}) are looked up with
 *       {@code tryGet} so the routine also runs safely on a bare drive chassis during testing.</li>
 * </ul>
 */
@Autonomous(name = "BIOBUZZ: Pedro Point-to-Point Auto (Template)", group = "BIOBUZZ")
public class BioBuzzPointToPointAuto extends OpMode {

    private static final PoseFactory P = PoseFactory.degrees();

    // Update these coordinates for your measured BIOBUZZ field start, Pollen pickup, and Hive shot.
    private static final Pose START_POSE = P.of(56.0, 8.0, 90.0);
    private static final Pose HIVE_SHOT_POSE = P.of(56.0, 44.0, 90.0);
    private static final Pose POLLEN_APPROACH_POSE = P.of(34.0, 44.0, 180.0);
    private static final Pose POLLEN_PICKUP_POSE = P.of(24.0, 44.0, 180.0);

    private static final double FLYWHEEL_TARGET_TPS = 1000.0;
    private static final double SHOOT_DURATION_SECONDS = 0.8;
    private static final double LEG_TIMEOUT_SECONDS = 5.0;

    private enum State {
        DRIVE_TO_HIVE_PRELOAD,
        SHOOT_PRELOAD,
        DRIVE_TO_POLLEN,
        RETURN_TO_HIVE,
        SHOOT_CYCLE,
        DONE
    }

    private BulkReadManager bulkReads;
    private Follower follower;
    private ThrottledTelemetry perf;

    private DcMotorEx flywheel;
    private DcMotorEx intake;
    private CRServo shootingServo;

    private Path toHivePreload;
    private Path toPollenChain;
    private Path returnToHive;

    private State state = State.DRIVE_TO_HIVE_PRELOAD;
    private final ElapsedTime stateTimer = new ElapsedTime();

    @Override
    public void init() {
        bulkReads = new BulkReadManager(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);
        perf = new ThrottledTelemetry(100L);

        // Optional BIOBUZZ scoring mechanisms (safe if running on a drive-only test chassis).
        flywheel = hardwareMap.tryGet(DcMotorEx.class, "Flywheel");
        if (flywheel != null) {
            flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setVelocityPIDFCoefficients(37.0, 0.0, 0.01, 12.0);
        }
        intake = hardwareMap.tryGet(DcMotorEx.class, "Intake");
        if (intake != null) {
            intake.setDirection(DcMotorSimple.Direction.FORWARD);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        shootingServo = hardwareMap.tryGet(CRServo.class, "ShootingServo");
        if (shootingServo != null) {
            shootingServo.setDirection(DcMotorSimple.Direction.REVERSE);
        }

        // Pre-build all paths once in init():
        // 1. Straight O(1) line from start to Hive shooting pose with precision stop.
        toHivePreload = line(START_POSE, HIVE_SHOT_POSE)
                .constant(HIVE_SHOT_POSE)
                .with(Constants.precisionScoreModifiers());

        // 2. Continuous two-leg chain: fast transit to approach waypoint, then straight into Pollen.
        Path approachLeg = line(HIVE_SHOT_POSE, POLLEN_APPROACH_POSE)
                .linear(HIVE_SHOT_POSE, POLLEN_APPROACH_POSE)
                .with(Constants.fastTransitModifiers());
        Path pickupLeg = line(POLLEN_APPROACH_POSE, POLLEN_PICKUP_POSE)
                .constant(POLLEN_PICKUP_POSE);
        toPollenChain = path(approachLeg, pickupLeg);

        // 3. Smooth 3-point curve back to Hive shot pose (only curve where obstacle clearance helps).
        returnToHive = curve(
                POLLEN_PICKUP_POSE,
                P.of(40.0, 52.0, 135.0),
                HIVE_SHOT_POSE
        ).linear(POLLEN_PICKUP_POSE, HIVE_SHOT_POSE)
                .with(Constants.precisionScoreModifiers());

        telemetry.addData("Status", "BIOBUZZ Pedro Auto Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        state = State.DRIVE_TO_HIVE_PRELOAD;
        stateTimer.reset();
        setFlywheelVelocity(FLYWHEEL_TARGET_TPS); // Spin up while driving!
        follower.follow(toHivePreload);
    }

    @Override
    public void loop() {
        bulkReads.clearAll();
        perf.recordLoop();

        follower.update();
        updateStateMachine();

        if (perf.shouldUpdate()) {
            Pose pose = follower.pose();
            telemetry.addData("State", state);
            telemetry.addData("Loop", "%.1f Hz (%.2f ms)", perf.getLoopHz(), perf.getAvgLoopMs());
            telemetry.addData("Pose", "X=%.1f Y=%.1f H=%.1f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.update();
        }
    }

    private void updateStateMachine() {
        switch (state) {
            case DRIVE_TO_HIVE_PRELOAD:
                if (!follower.isBusy() || stateTimer.seconds() > LEG_TIMEOUT_SECONDS) {
                    setFeederPower(1.0);
                    stateTimer.reset();
                    state = State.SHOOT_PRELOAD;
                }
                break;

            case SHOOT_PRELOAD:
                if (stateTimer.seconds() >= SHOOT_DURATION_SECONDS) {
                    setFeederPower(0.0);
                    setIntakePower(1.0);
                    stateTimer.reset();
                    follower.follow(toPollenChain);
                    state = State.DRIVE_TO_POLLEN;
                }
                break;

            case DRIVE_TO_POLLEN:
                if (!follower.isBusy() || stateTimer.seconds() > LEG_TIMEOUT_SECONDS) {
                    setIntakePower(0.0);
                    setFlywheelVelocity(FLYWHEEL_TARGET_TPS);
                    stateTimer.reset();
                    follower.follow(returnToHive);
                    state = State.RETURN_TO_HIVE;
                }
                break;

            case RETURN_TO_HIVE:
                if (!follower.isBusy() || stateTimer.seconds() > LEG_TIMEOUT_SECONDS) {
                    setFeederPower(1.0);
                    stateTimer.reset();
                    state = State.SHOOT_CYCLE;
                }
                break;

            case SHOOT_CYCLE:
                if (stateTimer.seconds() >= SHOOT_DURATION_SECONDS) {
                    stopMechanisms();
                    follower.stop();
                    state = State.DONE;
                }
                break;

            case DONE:
                break;
        }
    }

    private void setFlywheelVelocity(double tps) {
        if (flywheel != null) {
            flywheel.setVelocity(tps);
        }
    }

    private void setIntakePower(double power) {
        if (intake != null) {
            intake.setPower(power);
        }
    }

    private void setFeederPower(double power) {
        if (shootingServo != null) {
            shootingServo.setPower(power);
        }
    }

    private void stopMechanisms() {
        setFeederPower(0.0);
        setIntakePower(0.0);
        setFlywheelVelocity(0.0);
    }

    @Override
    public void stop() {
        stopMechanisms();
        if (follower != null) {
            follower.stop();
        }
        if (bulkReads != null) {
            bulkReads.restoreAuto();
        }
    }
}
