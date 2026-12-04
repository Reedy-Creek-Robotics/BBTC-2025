package org.firstinspires.ftc.teamcode.pedro.hardware;

/**
 * Throttles Driver Station telemetry updates (e.g., 10 Hz) while tracking rolling control-loop
 * latency ({@code ms} and {@code Hz}) with zero heap allocations.
 */
public final class ThrottledTelemetry {
    private static final double EMA_ALPHA = 0.1;

    private final long updateIntervalNanos;
    private long lastUpdateNanos = 0L;
    private long lastLoopNanos = 0L;

    private double avgLoopMs = 0.0;
    private double maxLoopMs = 0.0;
    private double lastLoopMs = 0.0;
    private long loopCount = 0L;

    public ThrottledTelemetry(long updateIntervalMs) {
        this.updateIntervalNanos = Math.max(1L, updateIntervalMs) * 1_000_000L;
    }

    /** Call once per loop to update rolling latency statistics. */
    public void recordLoop() {
        long now = System.nanoTime();
        if (lastLoopNanos != 0L) {
            lastLoopMs = (now - lastLoopNanos) / 1_000_000.0;
            if (avgLoopMs == 0.0) {
                avgLoopMs = lastLoopMs;
            } else {
                avgLoopMs = avgLoopMs + EMA_ALPHA * (lastLoopMs - avgLoopMs);
            }
            if (lastLoopMs > maxLoopMs) {
                maxLoopMs = lastLoopMs;
            }
        }
        lastLoopNanos = now;
        loopCount++;
    }

    /** Returns {@code true} at most once per configured interval so telemetry does not throttle loops. */
    public boolean shouldUpdate() {
        long now = System.nanoTime();
        if (lastUpdateNanos == 0L || (now - lastUpdateNanos) >= updateIntervalNanos) {
            lastUpdateNanos = now;
            return true;
        }
        return false;
    }

    /** Clears peak loop time (useful after initial JIT warm-up). */
    public void resetPeak() {
        maxLoopMs = 0.0;
    }

    public double getLastLoopMs() {
        return lastLoopMs;
    }

    public double getAvgLoopMs() {
        return avgLoopMs;
    }

    public double getMaxLoopMs() {
        return maxLoopMs;
    }

    public double getLoopHz() {
        return avgLoopMs > 1e-6 ? (1000.0 / avgLoopMs) : 0.0;
    }

    public long getLoopCount() {
        return loopCount;
    }
}
