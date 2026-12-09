import com.mc2p.actions.ClientBehaviorInput;
import com.mc2p.actions.ClientRequestGate;
import com.mc2p.actions.ClientTimingSchedule;
import java.util.ArrayList;

/** Drives the real prepare/Input.tick boundary with a controllable clock. */
public final class ClientDefaultParentSamplingTest {
    private static final long MS = 1_000_000L;
    private static void yes(boolean value, String message) {
        if (!value) throw new AssertionError(message);
    }
    private static final class Harness {
        long now = 1_000 * MS;
        boolean allowed = true;
        boolean activation = true;
        int activations;
        final ClientRequestGate gate = new ClientRequestGate();
        final ClientBehaviorInput input = new ClientBehaviorInput(gate, () -> now, () -> allowed,
                () -> now, () -> {}, payload -> { activations++; return activation; }, sample -> {});
        final ArrayList<ClientTimingSchedule.Event> events = new ArrayList<>();
        void install(boolean windowed, int k, String mode) {
            if (windowed) {
                yes(gate.admitPending("ep", 1, 0, 0, 3_000 * MS, 1) == null, "admit window");
                long tick = mode.equals("window_missed") ? 0 : 1;
                input.stageWindowed("ep", 1, 0, tick, tick, now + 3_000 * MS,
                        1, 1, 0, true, false, true, "parent",
                        new ClientTimingSchedule.DefaultPlan(mode.equals("activation_mismatch") ? 3 : 2,
                                new ClientTimingSchedule.Movement(1, 0, false, false, true), k, k * 50 * MS));
            } else {
                yes(gate.admit("ep", 1, 0, 0, 3_000 * MS, 1, now) == null, "admit ordinary");
                input.bindAcceptedRequest("ep", 1);
                input.set(1, 0, true, false, true);
                input.armDefault("ep", 1, 2, 1, 0, false, false, true, k, k * 50 * MS);
            }
        }
        ClientBehaviorInput.Sample sample(boolean prepare) {
            if (prepare) { input.expireOnClientTick(); input.prepareForPlayerTick(); }
            input.tick(false, 1);
            events.addAll(input.drainTimingEvents());
            now += 50 * MS;
            return input.lastSample();
        }
        long events(String status) {
            return events.stream().filter(e -> e.status().equals(status) && e.requestSequenceId() == 1).count();
        }
    }

    public static void main(String[] args) {
        permissionRestorationAcceptsFreshLease();
        preparedWindowWithoutDefaultExpires();
        for (boolean windowed : new boolean[] {false, true}) {
            changedIdentityDoesNotAuthorizeOldDefault(windowed);
            revocationAtTailSampleCannotReviveDefault(windowed);
            for (boolean tail : new boolean[] {false, true}) revokedPreparationCannotReviveDefault(windowed, tail);
        }
        for (int k : new int[] {1, 11, 20}) {
            for (boolean windowed : new boolean[] {false, true}) {
                normal(windowed, k);
                for (String mode : new String[] {"expired_before_prepare", "expired_after_prepare",
                        "permission_before_prepare", "permission_after_prepare", "permission_client_tick",
                        "cancel_before_prepare", "cancel_after_prepare", "identity_after_prepare"}) {
                    if (windowed && mode.equals("cancel_before_prepare")) continue; // A pending request has no lease to cancel yet.
                    unsampled(windowed, k, mode);
                }
            }
            for (String mode : new String[] {"window_missed", "activation_mismatch", "activation_failed",
                    "gate_identity_changed"}) unsampled(true, k, mode);
        }
        System.out.println("CLIENT_DEFAULT_PARENT_SAMPLING_OK");
    }

    private static void normal(boolean windowed, int k) {
        Harness h = new Harness(); h.install(windowed, k, "normal");
        h.input.prepareForPlayerTick();
        h.input.prepareForPlayerTick();
        yes(h.activations == (windowed ? 1 : 0), "repeated preparation activates a window once");
        yes(h.input.drainTimingEvents().stream().noneMatch(e -> e.status().equals("window_applied")
                || e.status().equals("fallback_armed")), "preparation must not report sampling");
        var parent = h.sample(false);
        yes(parent.jump() && parent.forward() == 1 && parent.sprint(), "parent at S");
        yes(h.events("window_applied") == (windowed ? 1 : 0), "window applied at parent sample");
        for (int j = 1; j <= k; j++) {
            if (j == 2) h.now += 31_000 * MS; // The declared wall budget never truncates execution.
            var tail = h.sample(true);
            yes(tail.state().equals("default_active") && tail.forward() == 1 && tail.sprint()
                    && !tail.jump() && !h.input.jumping, "exact tail tick " + j);
        }
        var end = h.sample(true);
        yes(end.forward() == 0 && !end.jump() && !end.sprint(), "released at S+K+1");
        yes(h.events("window_applied") == (windowed ? 1 : 0), "window report occurs once");
    }

    private static void permissionRestorationAcceptsFreshLease() {
        Harness h = new Harness();
        h.allowed = false; h.input.prepareForPlayerTick();
        h.allowed = true;
        yes(h.gate.admit("ep", 1, 0, 0, 3_000 * MS, 1, h.now) == null, "fresh lease after permission returns");
        h.input.bindAcceptedRequest("ep", 1); h.input.set(1, 0, false, false, false);
        h.input.prepareForPlayerTick(); h.input.prepareForPlayerTick();
        h.input.tick(true, .6f);
        yes(h.input.movementForward == .6f && !h.input.sneaking,
                "permission false must not cache neutral over a fresh lease in the same movement tick");
    }

    private static void revokedPreparationCannotReviveDefault(boolean windowed, boolean tail) {
        Harness h = new Harness(); h.install(windowed, 3, "normal");
        if (tail) h.sample(true);
        h.input.prepareForPlayerTick();
        h.allowed = false; h.input.prepareForPlayerTick();
        h.allowed = true; h.input.prepareForPlayerTick();
        for (int j = 0; j < 5; j++) {
            var s = h.sample(j != 0);
            yes(s.forward() == 0 && !s.jump() && !s.sprint() && !s.state().equals("default_active"),
                    "revoked preparation must not revive its default: window=" + windowed + " tail=" + tail);
        }
        yes(!h.input.timingOwns(1), "revocation clears default ownership");
    }

    private static void changedIdentityDoesNotAuthorizeOldDefault(boolean windowed) {
        Harness h = new Harness(); h.install(windowed, 3, "normal");
        h.input.prepareForPlayerTick();
        h.input.bindAcceptedRequest("ep", 2); // Keep nonzero desired keys; identity alone is not old-parent sampling.
        var replacement = h.sample(false);
        yes(replacement.requestSequenceId() == 2 && replacement.forward() == 1, "replacement sample identity");
        for (int j = 0; j < 5; j++) {
            var s = h.sample(true);
            yes(s.forward() == 0 && !s.jump() && !s.state().equals("default_active"), "old default stays discarded");
        }
        yes(h.events("not_applied") == 1 && h.events("window_applied") == 0, "old identity is never reported applied");
    }

    private static void revocationAtTailSampleCannotReviveDefault(boolean windowed) {
        Harness h = new Harness(); h.install(windowed, 3, "normal");
        h.sample(true); // Authorize the default by actually sampling its parent.
        h.input.prepareForPlayerTick();
        h.allowed = false;
        var revoked = h.sample(false); // No second prepare hook: Input.tick itself must revoke cached selection.
        yes(revoked.forward() == 0 && !revoked.jump(), "permission at sample wins over prepared default");
        h.allowed = true;
        for (int j = 0; j < 5; j++) {
            var s = h.sample(true);
            yes(s.forward() == 0 && !s.state().equals("default_active"), "sample-revoked default must not revive");
        }
        yes(!h.input.timingOwns(1), "sample revocation clears authorized default ownership");
    }

    private static void preparedWindowWithoutDefaultExpires() {
        Harness h = new Harness();
        yes(h.gate.admitPending("ep", 1, 0, 0, 3_000 * MS, 1) == null, "admit window without default");
        h.input.stageWindowed("ep", 1, 0, 1, 1, h.now + 3_000 * MS,
                1, 1, 0, true, false, true, "parent", null);
        h.input.prepareForPlayerTick(); h.now += 3_000 * MS;
        var s = h.sample(false);
        yes(s.forward() == 0 && !s.jump(), "expired window without default stays neutral");
        yes(h.events("window_missed") == 1 && h.events("window_applied") == 0, "unsampled window is missed");
    }

    private static void unsampled(boolean windowed, int k, String mode) {
        Harness h = new Harness(); h.install(windowed, k, mode);
        boolean prepared = mode.endsWith("after_prepare");
        if (prepared) h.input.prepareForPlayerTick();
        if (mode.startsWith("expired")) h.now += 3_000 * MS;
        if (mode.startsWith("permission")) h.allowed = false;
        if (mode.equals("permission_client_tick")) {
            h.input.expireOnClientTick(); h.allowed = true;
        }
        if (mode.startsWith("cancel")) h.gate.cancel(1);
        if (mode.equals("identity_after_prepare")) {
            h.input.beginSnapshot(); h.input.bindAcceptedRequest("ep", 2);
        }
        if (mode.equals("activation_failed")) h.activation = false;
        if (mode.equals("gate_identity_changed"))
            yes(h.gate.admitPending("ep", 2, 0, 0, 3_000 * MS, 1) == null, "change identity");
        for (int j = 0; j < k + 3; j++) {
            var s = h.sample(j != 0 || !prepared);
            yes(!s.state().equals("default_active") && !s.jump() && !s.sprint() && s.forward() == 0,
                    "unsampled parent must never run: window=" + windowed + " mode=" + mode + " tick=" + j);
            h.allowed = true;
        }
        yes(h.events("not_applied") == 1, "typed parent discard once: " + mode);
        yes(h.events("window_applied") == 0 && h.events("fallback_armed") == 0, "no false parent reports");
        yes(h.events("window_missed") == (windowed ? 1 : 0), "missed window: " + mode);
        yes(h.input.timingResponseReady() && !h.input.timingOwns(1), "discard releases timing ownership");
    }
}
