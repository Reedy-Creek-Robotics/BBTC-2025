package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.hardware.BulkReadManager;
import org.firstinspires.ftc.teamcode.pedro.hardware.FastMecanum;
import org.firstinspires.ftc.teamcode.pedro.hardware.FastPinpointLocalizer;
import org.firstinspires.ftc.teamcode.pedro.hardware.ThrottledTelemetry;

/**
 * Diagnostic OpMode for measuring real Control Hub loop speed (ms/loop and Hz) with our
 * optimized Pedro Pathing v3 stack ({@link BulkReadManager} + {@link FastPinpointLocalizer}
 * + {@link FastMecanum} + {@link ThrottledTelemetry}).
 *
 * <p>Controls:
 * <ul>
 *   <li>Left stick: forward / strafe; Right stick X: turn.</li>
 *   <li>Press {@code A} after ~2 seconds of JIT warm-up to reset peak loop time.</li>
 * </ul>
 */
@TeleOp(name = "Pedro: Loop Speed Benchmark", group = "Pedro Diagnostics")
public class LoopSpeedBenchmark extends OpMode {
    private BulkReadManager bulkReads;
    private Follower follower;
    private FastMecanum drivetrain;
    private FastPinpointLocalizer localizer;
    private ThrottledTelemetry perf;

    private boolean lastA = false;

    @Override
    public void init() {
        bulkReads = new BulkReadManager(hardwareMap);

        localizer = new FastPinpointLocalizer(
                hardwareMap,
                Constants.localizerConfig,
                PinpointLocalizer.ResetMode.NONE
        );
        drivetrain = new FastMecanum(
                hardwareMap,
                Constants.drivetrainConfig,
                Constants.VOLTAGE_COMPENSATION_ENABLED
        );
        follower = new Follower(localizer, drivetrain, Constants.createAlgorithm());
        follower.setPose(Pose.zero());

        perf = new ThrottledTelemetry(100L); // 10 Hz Driver Station updates

        telemetry.addData("Status", "Ready (Hubs: %d)", bulkReads.getHubCount());
        telemetry.addData("Hint", "Press A after warm-up to reset peak ms");
        telemetry.update();
    }

    @Override
    public void loop() {
        bulkReads.clearAll();
        perf.recordLoop();

        boolean currentA = gamepad1.a;
        if (currentA && !lastA) {
            perf.resetPeak();
        }
        lastA = currentA;

        // Manual drive uses Pedro's coordinate conventions (+forward, +left strafe, +CCW turn).
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        follower.update();

        if (perf.shouldUpdate()) {
            Pose pose = follower.pose();
            telemetry.addData("Loop Rate", "%.1f Hz (avg %.2f ms | max %.2f ms)",
                    perf.getLoopHz(), perf.getAvgLoopMs(), perf.getMaxLoopMs());
            telemetry.addData("Battery", "%.2f V (scale %.3f)",
                    drivetrain.getLastVoltage(), drivetrain.getVoltageScale());
            telemetry.addData("Pose (in, deg)", "X=%.2f Y=%.2f H=%.1f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Dropped Pinpoint Reads", localizer.getInvalidReadCount());
            telemetry.update();
        }
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
        }
        if (bulkReads != null) {
            bulkReads.restoreAuto();
        }
    }
}
