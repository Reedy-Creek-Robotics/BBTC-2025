package org.firstinspires.ftc.teamcode.pedro.hardware;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

/**
 * Enables {@link LynxModule.BulkCachingMode#MANUAL} on every REV Control Hub / Expansion Hub so
 * all encoder, velocity, and digital/analog reads in a loop share one bulk USB/RS485 transaction.
 *
 * <p>Call {@link #clearAll()} exactly once at the top of each control loop iteration.
 */
public final class BulkReadManager {
    private final List<LynxModule> hubs;

    public BulkReadManager(HardwareMap hardwareMap) {
        this.hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            hub.clearBulkCache();
        }
    }

    /** Clears bulk read caches on all hubs so the next read fetches fresh hardware state. */
    public void clearAll() {
        for (int i = 0; i < hubs.size(); i++) {
            hubs.get(i).clearBulkCache();
        }
    }

    /** Restores {@link LynxModule.BulkCachingMode#AUTO} on OpMode stop for compatibility with legacy OpModes. */
    public void restoreAuto() {
        for (int i = 0; i < hubs.size(); i++) {
            hubs.get(i).setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }

    public int getHubCount() {
        return hubs.size();
    }
}
