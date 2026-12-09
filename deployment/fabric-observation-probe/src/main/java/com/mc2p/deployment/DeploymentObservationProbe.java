package com.mc2p.deployment;

import com.google.gson.JsonObject;
import com.mc2p.actions.ClientActionRequest;
import com.mc2p.actions.ClientBehaviorExecutor;
import com.mc2p.actions.ClientBehaviorInput;
import com.mc2p.observation.ClientObservationCollector;
import com.mc2p.observation.ClientObservationRequestV3;
import com.mc2p.diagnostics.ClientTimeDiagnostics;
import com.mc2p.surface.SurfacePerception;
import java.net.InetSocketAddress;
import net.fabricmc.api.ClientModInitializer;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientTickEvents;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientLifecycleEvents;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.gui.screen.DeathScreen;
import net.minecraft.client.gui.screen.DownloadingTerrainScreen;
import net.minecraft.registry.RegistryKey;
import net.minecraft.world.World;

/** Deployment-only lifecycle bridge. Shared actor logic cannot access the transport or server. */
public final class DeploymentObservationProbe implements ClientModInitializer {
    private static ClientBehaviorExecutor executor;
    private ProbeTransport transport;
    private String token, episode, observationSchemaVersion, actionSchemaVersion, remoteAddress, bootstrapPhase;
    private int serverPort;
    private long generation, deadline;
    private Object world, player, connection;
    private RegistryKey<World> dimensionKey;
    private boolean ready, pending, failed;
    private boolean allowRespawn, playerRespawned, respawnRequested;
    private ClientObservationRequestV3 observationRequest = ClientObservationRequestV3.navigation();

    public static void keyboardCallback() { if (executor != null) executor.keyboardCallback(); }
    public static void mouseCallback() { if (executor != null) executor.mouseCallback(); }
    public static void guiAttempt() {
        DeploymentDiagnostics.guiAttempts++;
        if (executor != null) executor.handledScreenRenderAttempt();
    }
    public static void guiCompletion() {
        DeploymentDiagnostics.guiCompletions++;
        if (executor != null) executor.handledScreenRenderCompletion();
    }

    @Override public void onInitializeClient() {
        ServerAggroClientBridge.install();
        SurfacePerception.install();
        ClientTimeDiagnostics.initialize();
        token = System.getenv("MC2P_SESSION_TOKEN");
        allowRespawn = "1".equals(System.getenv("MC2P_ALLOW_RESPAWN"));
        if (token == null || !token.matches("[0-9a-f]{64}")) throw new IllegalArgumentException("missing session credential");
        serverPort = port("MC2P_SERVER_PORT");
        transport = new ProbeTransport(port("MC2P_IPC_PORT"), 30000);
        executor = new ClientBehaviorExecutor();
        deadline = Math.addExact(
                System.nanoTime(),
                durationMillis("MC2P_SESSION_TIMEOUT_MILLIS"));
        transport.start();
        ClientTickEvents.START_CLIENT_TICK.register(this::startTick);
        ClientTickEvents.END_CLIENT_TICK.register(this::endTick);
        ClientLifecycleEvents.CLIENT_STOPPING.register(client -> {
            ClientTimeDiagnostics.closeAfter(() -> {
                transport.requestStop();
                try { executor.reset(client); }
                finally { observationRequest = ClientObservationRequestV3.navigation(); }
            });
        });
    }

    private static int port(String name) {
        String text = System.getenv(name);
        if (text == null || !text.matches("[0-9]{1,5}")) throw new IllegalArgumentException("invalid loopback port");
        int value = Integer.parseInt(text);
        if (value < 1 || value > 65535) throw new IllegalArgumentException("invalid loopback port");
        return value;
    }

    private static long durationMillis(String name) {
        String text = System.getenv(name);
        if (text == null || !text.matches("[0-9]{6,7}"))
            throw new IllegalArgumentException("invalid session timeout");
        long value = Long.parseLong(text);
        if (value < 120_000L || value > 3_600_000L)
            throw new IllegalArgumentException("invalid session timeout");
        return Math.multiplyExact(value, 1_000_000L);
    }

    private void startTick(MinecraftClient client) {
        DeploymentDiagnostics.clientTicks++;
        if (failed) return;
        try {
            if (System.nanoTime() >= deadline) throw new IllegalStateException("session deadline exceeded");
            Throwable transportFailure = transport.failure();
            if (transportFailure != null) throw ProbeFailureDiagnostics.transportFailure(transportFailure);
            if (episode == null) {
                byte[] frame = transport.poll();
                if (frame == null) { bootstrap("waiting_session"); return; }
                DeploymentSession session = DeploymentSession.decode(frame, token);
                episode = session.episode();
                observationSchemaVersion = session.observationSchemaVersion();
                actionSchemaVersion = session.actionSchemaVersion();
                executor.configureActionSchema(client, actionSchemaVersion);
                observationRequest = ClientObservationRequestV3.navigation();
                token = null;
            }
            if (!ready) {
                if (client.world == null || client.player == null || client.getNetworkHandler() == null) {
                    bootstrap("waiting_world"); return;
                }
                dismissHeadlessTerrainScreen(client);
                if (client.currentScreen != null) {
                    bootstrap("waiting_screen:" + client.currentScreen.getClass().getSimpleName()); return;
                }
                if (client.player.age == 0) { bootstrap("waiting_player_tick"); return; }
                var address = client.getNetworkHandler().getConnection().getAddress();
                if (!(address instanceof InetSocketAddress remote) || !remote.getAddress().isLoopbackAddress()
                        || remote.getPort() != serverPort || client.getServer() != null)
                    throw new IllegalStateException("not the configured independent loopback server");
                remoteAddress = remote.getAddress().getHostAddress() + ":" + remote.getPort();
                world = client.world; player = client.player; connection = client.getNetworkHandler();
                dimensionKey = client.world.getRegistryKey();
                ready = true; pending = true;
                executor.enableMining(client);
                bootstrap("ready");
                return;
            }
            requireWorld(client);
            executor.tick(client);
            if (!playerAvailable(client)) return;
            // A coupled attack may wait until the next actual player-input sample.
            // Keep the current request exclusive until that sample has happened.
            if (pending && !executor.receiptReady()) {
                executor.advance(client);
                return;
            }
            byte[] frame = transport.poll();
            if (frame != null) {
                byte[] actionPayload;
                ClientActionRequest action;
                ClientObservationRequestV3 nextRequest = ClientObservationRequestV3.navigation();
                DeploymentStepV3 step = DeploymentStepV3.decode(frame, actionSchemaVersion);
                actionPayload = step.actionPayload();
                action = step.action();
                nextRequest = step.observationRequest();
                if (!action.episode().equals(episode))
                    throw new IllegalArgumentException("wrong deployment episode");
                executor.execute(client, actionPayload, playerRespawned);
                observationRequest = nextRequest;
                generation = Math.incrementExact(generation);
                pending = true;
            }
            executor.advance(client);
        } catch (RuntimeException error) { fail(client, error); }
    }

    private void bootstrap(String phase) {
        if (!phase.equals(bootstrapPhase)) {
            bootstrapPhase = phase;
            // Read-only lifecycle diagnostics, never actor observations or screen contents.
            System.out.println("MC2P_DEPLOYMENT_BOOTSTRAP:" + phase);
        }
    }

    private void requireWorld(MinecraftClient client) {
        if (client.getNetworkHandler() != connection || client.world == null || client.player == null)
            throw new IllegalStateException("deployment world/player/connection changed");
        if (client.world != world || client.player != player) {
            if (!allowRespawn || !client.world.getRegistryKey().equals(dimensionKey))
                throw new IllegalStateException("deployment world/player/connection changed");
            world = client.world; player = client.player;
            executor.onPlayerRespawn(client);
            playerRespawned = true;
            respawnRequested = false;
        }
    }

    private boolean playerAvailable(MinecraftClient client) {
        if (!allowRespawn) return true;
        if (!client.player.isAlive()) {
            // The formal Runtime ends the episode on a death observation. Wait for the new body.
            if (!respawnRequested && client.currentScreen instanceof DeathScreen) {
                respawnRequested = true;
                client.player.requestRespawn();
            }
            return false;
        }
        if (playerRespawned) dismissHeadlessTerrainScreen(client);
        return !playerRespawned || client.currentScreen == null;
    }

    private void dismissHeadlessTerrainScreen(MinecraftClient client) {
        if (allowRespawn
                && client.currentScreen instanceof DownloadingTerrainScreen
                && client.world != null
                && client.player != null
                && client.player.isAlive()
                && client.world.isChunkLoaded(client.player.getChunkPos().x, client.player.getChunkPos().z)) {
            // A headless client may never signal renderer readiness for the loaded chunk.
            client.setScreen(null);
        }
    }

    private void endTick(MinecraftClient client) {
        if (failed || !pending) return;
        try {
            requireWorld(client);
            if (!playerAvailable(client)) return;
            if (playerRespawned && generation != 0
                    && (!(client.player.input instanceof ClientBehaviorInput input) || input.lastSample() == null
                        || "disallowed".equals(input.lastSample().state())))
                return;
            if (!executor.receiptReady()) return;
            ClientObservationRequestV3 request = observationRequest;
            observationRequest = ClientObservationRequestV3.navigation();
            var sampleStarted = ClientObservationCollector.diagnosticSampleClock();
            var collected = ClientObservationCollector.collectV3Diagnostic(
                    client, generation, request);
            var sampleCompleted = ClientObservationCollector.diagnosticSampleClock();
            byte[] payload = collected.payload();
            ClientTimeDiagnostics.observation(client, generation);
            var receipt = executor.observe(client, generation);
            if (playerRespawned && generation != 0) {
                if (!"cancelled".equals(receipt.get("status").getAsString()))
                    receipt.addProperty("status", "pending_confirmation");
                receipt.addProperty("reason", "player_respawned");
            }
            var pipeline = new JsonObject();
            pipeline.addProperty("schema_version", "mc2p.jvm-observation-pipeline.v2");
            pipeline.addProperty("observation_state_build_ns", collected.stateBuildNs());
            pipeline.addProperty("json_build_ns", collected.jsonBuildNs());
            pipeline.addProperty("observation_payload_bytes", payload.length);
            var surface = SurfacePerception.diagnostics();
            if (surface == null) throw new IllegalStateException("surface diagnostics unavailable");
            pipeline.addProperty("block_read_ns", surface.block_read_ns());
            pipeline.addProperty("surface_pack_ns", surface.surface_pack_ns());
            pipeline.addProperty("surface_compute_ns", surface.surface_compute_ns());
            pipeline.addProperty("air_query_ns", surface.air_query_ns());
            pipeline.addProperty("block_read_count", surface.block_read_count());
            pipeline.addProperty("store_record_count", surface.store_record_count());
            pipeline.addProperty("packed_block_count", surface.packed_block_count());
            pipeline.addProperty("packed_box_count", surface.packed_box_count());
            pipeline.addProperty("culled_block_count", surface.culled_block_count());
            pipeline.addProperty("halo_read_count", surface.halo_read_count());
            pipeline.addProperty("cache_rebuilt", surface.cache_rebuilt());
            pipeline.addProperty("visibility_reused", surface.visibility_reused());
            pipeline.addProperty("air_candidate_count", surface.air_candidate_count());
            pipeline.addProperty("visible_air_count", surface.visible_air_count());
            pipeline.addProperty("delta_air_count", surface.delta_air_count());
            pipeline.addProperty("visibility_compute_ns", surface.visibility_compute_ns());
            pipeline.addProperty("air_limit_hit", surface.air_limit_hit());
            pipeline.addProperty("air_deferred_count", surface.air_deferred_count());
            pipeline.addProperty("air_preoccluded_count", surface.air_preoccluded_count());
            pipeline.addProperty("air_exact_count", surface.air_exact_count());
            pipeline.addProperty("air_real_surface_excluded_count", surface.air_real_surface_excluded_count());
            pipeline.addProperty("air_precheck_build_ns", surface.air_precheck_build_ns());
            pipeline.addProperty("air_precheck_query_ns", surface.air_precheck_query_ns());
            pipeline.addProperty("air_exact_auto_ns", surface.air_exact_auto_ns());
            pipeline.addProperty("air_explicit_ns", surface.air_explicit_ns());
            pipeline.addProperty("skipped_yaw_min_degrees", surface.skipped_yaw_min_degrees());
            pipeline.addProperty("skipped_yaw_max_degrees", surface.skipped_yaw_max_degrees());
            pipeline.addProperty("skipped_abs_yaw_min_degrees", surface.skipped_abs_yaw_min_degrees());
            pipeline.addProperty("skipped_abs_yaw_max_degrees", surface.skipped_abs_yaw_max_degrees());
            pipeline.addProperty("air_first_frame_unlimited", surface.air_first_frame_unlimited());
            pipeline.addProperty("air_automatic_budget", surface.air_automatic_budget());
            pipeline.addProperty("air_a1_java_ns", surface.air_a1_java_ns());
            pipeline.addProperty("air_a1_native_ns", surface.air_a1_native_ns());
            pipeline.addProperty("air_work_ns", surface.air_work_ns());
            pipeline.addProperty("air_a1_input_count", surface.air_a1_input_count());
            pipeline.addProperty("air_a1_removed_count", surface.air_a1_removed_count());
            pipeline.addProperty("air_a1_reachable_count", surface.air_a1_reachable_count());
            pipeline.addProperty("air_a1_reused", surface.air_a1_reused());
            var frameTelemetry = DeploymentFrameTelemetry.sample(
                    sampleStarted.clockId(), sampleStarted.sampledAtMonotonicNs(),
                    sampleCompleted.sampledAtMonotonicNs(),
                    ClientObservationCollector.diagnosticSampleClock().sampledAtMonotonicNs());
            if (frameTelemetry != null) pipeline.add("frame_telemetry", frameTelemetry);
            var diagnostics = DeploymentDiagnostics.sample(client, remoteAddress, pipeline);
            transport.offer(DeploymentSampleEncoder.encode(
                    episode, payload, receipt, diagnostics));
            pending = false;
            playerRespawned = false;
        } catch (RuntimeException error) { fail(client, error); }
    }

    private void fail(MinecraftClient client, RuntimeException error) {
        failed = true;
        transport.requestStop();
        // No payload, credential or potentially parser-supplied message is printed.
        System.err.println("MC2P_DEPLOYMENT_SESSION_FAILED:" + ProbeFailureDiagnostics.format(error));
        try { executor.reset(client); }
        finally {
            observationRequest = ClientObservationRequestV3.navigation();
            try { client.disconnect(); }
            finally { client.scheduleStop(); }
        }
    }
}
