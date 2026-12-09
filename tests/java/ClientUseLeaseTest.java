import com.mc2p.actions.ClientUseLease;
import java.util.concurrent.atomic.AtomicInteger;

public class ClientUseLeaseTest {
    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    public static void main(String[] args) {
        renewOneTickLease();
        abortOnHotbarSwitch();
        var lease = new ClientUseLease<String>();
        var releases = new AtomicInteger();
        check(lease.install("off", 1, 100, 50, 2, releases::incrementAndGet), "initial hold");
        lease.endTick();
        check(!lease.install("main", 2, 101, 80, 20, releases::incrementAndGet), "hand conflict");
        check("off".equals(lease.hand()) && lease.owner() == 1, "conflict preserves incumbent");
        lease.expire(102, true);
        check(lease.install("off", 3, 102, 50, 2, releases::incrementAndGet), "same-hand renewal");
        check(!lease.cancel(1) && releases.get() == 0, "renewal transfers ownership without a release");
        lease.endTick();
        lease.expire(103, true);
        check(lease.hand() != null && releases.get() == 0, "renewed second tick");
        for (int tick = 104; tick <= 106; tick++) {
            lease.endTick();
            lease.expire(tick, true);
            check(lease.hand() != null && releases.get() == 0, "renewal grace keeps the hold");
        }
        lease.endTick();
        lease.expire(107, true);
        check(lease.hand() == null && releases.get() == 1, "tick expiry releases once");

        lease.install("main", 4, 105, 10, 20, releases::incrementAndGet);
        lease.expire(115, true);
        check(lease.hand() == null && releases.get() == 2, "wall deadline releases");

        lease.install("off", 5, 116, 50, 2, releases::incrementAndGet);
        check(!lease.cancel(4) && lease.cancel(5), "cancel must match the active request");
        check(lease.hand() == null && releases.get() == 3, "cancel stops using immediately");

        lease.install("off", 6, 117, 50, 2, releases::incrementAndGet);
        lease.stop();
        lease.stop();
        check(lease.hand() == null && releases.get() == 4, "explicit release is idempotent");

        lease.install("off", 7, 118, 50, 2, releases::incrementAndGet);
        lease.expire(119, false);
        check(lease.hand() == null && releases.get() == 4, "ended vanilla use drops the lease without a release");
    }

    private static void abortOnHotbarSwitch() {
        var lease = new ClientUseLease<String>();
        var releases = new AtomicInteger();
        var clears = new AtomicInteger();
        lease.install("main", 1, 100, 50, 20, releases::incrementAndGet);
        lease.abortOnSlotChange("main", 2, 2, clears::incrementAndGet);
        check("main".equals(lease.hand()) && clears.get() == 0, "same slot preserves the draw");
        lease.abortOnSlotChange("main", 2, 3, clears::incrementAndGet);
        lease.expire(200, false);
        check(!lease.cancel(1), "abort removed the draw owner");
        lease.stop();
        check(lease.hand() == null && clears.get() == 1 && releases.get() == 0,
                "switch uses clearActiveItem once, with no release on switch or cleanup");

        lease.install("off", 2, 201, 50, 20, releases::incrementAndGet);
        lease.abortOnSlotChange("main", 3, 4, clears::incrementAndGet);
        check("off".equals(lease.hand()) && clears.get() == 1, "switch preserves offhand use");
        lease.stop();
        check(releases.get() == 1, "explicit stop still releases active use");
    }

    private static void renewOneTickLease() {
        var lease = new ClientUseLease<String>();
        var releases = new AtomicInteger();
        int starts = 0;
        for (int frame = 0; frame < 15; frame++) {
            lease.expire(frame, true); // START_CLIENT_TICK, before requests drain.
            if (lease.hand() == null) starts++; // ClientBehaviorExecutor calls interactItem here.
            check(lease.install("off", frame, frame, 100, 1, releases::incrementAndGet), "renew hold");
            lease.endTick();
        }
        check(starts == 1 && releases.get() == 0, "15 one-tick frames must share one vanilla use");
        // Two missed controller frames still keep the same vanilla use.
        for (int frame = 15; frame < 15 + ClientUseLease.RENEWAL_GRACE_TICKS; frame++) {
            lease.expire(frame, true);
            check(lease.hand() != null && releases.get() == 0, "grace covers late renewals");
            lease.endTick();
        }
        lease.expire(15 + ClientUseLease.RENEWAL_GRACE_TICKS, true);
        check(lease.hand() == null && releases.get() == 1, "release after duration plus grace");
    }
}
