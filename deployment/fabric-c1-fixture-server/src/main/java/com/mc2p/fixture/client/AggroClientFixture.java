package com.mc2p.fixture.client;

import com.mc2p.fixture.AggroFixtureEvidence;
import net.fabricmc.api.ClientModInitializer;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientTickEvents;
import net.minecraft.client.MinecraftClient;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;

/** Independent client test component; never part of the formal observation probe. */
public final class AggroClientFixture implements ClientModInitializer {
    private static final AggroStreamGate STREAM = new AggroStreamGate();
    @Override public void onInitializeClient() {
        ClientTickEvents.END_CLIENT_TICK.register(client -> {
            if (Boolean.getBoolean("mc2p.aggroFixture.helper")) {
                String stop = System.getProperty("mc2p.aggroFixture.helperStopFile");
                if (stop != null && Files.exists(Path.of(stop))) client.scheduleStop();
            }
        });
    }

    private static Path controlPath() {
        return MinecraftClient.getInstance().runDirectory.toPath().resolve("server-aggro-stream-control.json");
    }

    private static Path evidencePath() {
        String override = System.getProperty("mc2p.aggroFixture.clientEvidencePath");
        return override == null ? MinecraftClient.getInstance().runDirectory.toPath().resolve("server-aggro-client-events.jsonl")
            : Path.of(override);
    }

    /** Called at the collector return, on the same client thread that accepts packets. */
    public static void collected(Object collection) {
        Path control = controlPath();
        if (!Files.exists(control)) return;
        byte[] payload = (byte[]) AggroFixtureEvidence.read(collection, "payload");
        var captured = STREAM.collected(payload, control);
        if (captured != null) AggroFixtureEvidence.append(evidencePath(), AggroFixtureEvidence.map(
            "schema_version", "mc2p.server-aggro-client-fixture.v1", "event", "stream_sample_latched",
            "control_token", STREAM.token(), "head", captured, "recorded_at_epoch_ms", System.currentTimeMillis()));
    }

    /** Suppression is test-only; held packets never enter the production cache. */
    public static boolean beforeReceive(Object snapshot, long receivedAtNs) {
        if (!STREAM.holdIncoming(controlPath())) return false;
        AggroFixtureEvidence.append(evidencePath(), AggroFixtureEvidence.map(
            "schema_version", "mc2p.server-aggro-client-fixture.v1", "event", "held_after_observation",
            "control_token", STREAM.token(), "held_snapshot", AggroFixtureEvidence.snapshot(snapshot),
            "received_at_client_monotonic_ns", receivedAtNs, "recorded_at_epoch_ms", System.currentTimeMillis()));
        return true;
    }

    public static void received(Object snapshot, long receivedAtNs) {
        // Also protects evidence if a mixin implementation visits RETURN after HEAD cancellation.
        if (STREAM.isHolding()) return;
        Map<String, Object> diagnostic;
        try {
            Class<?> networking = Class.forName("com.mc2p.observation.ClientServerAggroNetworking");
            Object cache = networking.getMethod("cache").invoke(null);
            @SuppressWarnings("unchecked") Map<String, Object> data = (Map<String, Object>)
                cache.getClass().getMethod("diagnosticSnapshot").invoke(cache);
            diagnostic = data;
        } catch (ReflectiveOperationException e) { throw new IllegalStateException("client aggro fixture API mismatch", e); }
        var row = AggroFixtureEvidence.map("schema_version", "mc2p.server-aggro-client-fixture.v1",
            "event", "receive", "snapshot", AggroFixtureEvidence.snapshot(snapshot), "cache", diagnostic,
            "received_at_client_monotonic_ns", receivedAtNs, "received_at_epoch_ms", System.currentTimeMillis(),
            "encoded_bytes", AggroFixtureEvidence.encodedBytes(snapshot));
        AggroFixtureEvidence.append(evidencePath(), row);
    }
}
