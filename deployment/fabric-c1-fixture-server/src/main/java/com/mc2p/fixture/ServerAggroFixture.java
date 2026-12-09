package com.mc2p.fixture;

import com.mojang.brigadier.arguments.LongArgumentType;
import com.mojang.brigadier.arguments.StringArgumentType;
import net.fabricmc.fabric.api.command.v2.CommandRegistrationCallback;
import net.fabricmc.fabric.api.event.lifecycle.v1.ServerTickEvents;
import net.minecraft.entity.Entity;
import net.minecraft.entity.mob.MobEntity;
import net.minecraft.entity.mob.ZombieEntity;
import net.minecraft.network.packet.CustomPayload;
import net.minecraft.server.MinecraftServer;
import net.minecraft.server.command.CommandManager;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.util.math.Vec3d;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.UUID;

/** Commands and evidence for D146. This class is absent from the formal server component. */
public final class ServerAggroFixture {
    private static final Set<String> SCENARIOS = Set.of("controlled-two", "natural-two", "unseen", "untracked",
        "switch-controlled", "switch-natural", "stream", "dedup-reload", "server-unload", "far", "scaled",
        "bbox", "path-open", "path-wall");
    static AggroFixtureScene active;
    private static final AggroPathEvidence PATHS = new AggroPathEvidence();
    private ServerAggroFixture() {}

    public static void initialize() {
        CommandRegistrationCallback.EVENT.register((dispatcher, access, environment) -> {
            var command = CommandManager.literal("mc2p_aggro_fixture").requires(s -> s.hasPermissionLevel(4));
            command.then(CommandManager.literal("start")
                .then(CommandManager.argument("scenario", StringArgumentType.word())
                .then(CommandManager.argument("observer", StringArgumentType.word())
                .then(CommandManager.argument("seed", LongArgumentType.longArg())
                .executes(c -> start(c.getSource().getServer(), StringArgumentType.getString(c, "scenario"),
                    StringArgumentType.getString(c, "observer"), LongArgumentType.getLong(c, "seed")))))));
            command.then(CommandManager.literal("other").then(CommandManager.argument("player", StringArgumentType.word())
                .executes(c -> other(c.getSource().getServer(), StringArgumentType.getString(c, "player")))));
            command.then(CommandManager.literal("action").then(CommandManager.argument("action", StringArgumentType.word())
                .executes(c -> action(c.getSource().getServer(), StringArgumentType.getString(c, "action")))));
            command.then(CommandManager.literal("observed")
                .then(CommandManager.argument("head", StringArgumentType.greedyString())
                .executes(c -> observed(c.getSource().getServer(), StringArgumentType.getString(c, "head")))));
            command.then(CommandManager.literal("stop").executes(c -> stop(c.getSource().getServer())));
            dispatcher.register(command);
        });
        ServerTickEvents.START_SERVER_TICK.register(server -> {
            if (active != null) {
                active.phaseTick++;
                // Evidence before the AI/world update, paired with the exact outbound sample below.
                event(server, "before_tick", Map.of("entities", active.entities()));
            }
        });
        ServerTickEvents.END_SERVER_TICK.register(server -> {
            if (active != null) {
                PATHS.tick(server, active);
                event(server, "after_tick", Map.of("entities", active.entities()));
            }
        });
    }

    private static int start(MinecraftServer server, String scenario, String observerName, long seed) {
        if (!SCENARIOS.contains(scenario)) throw new IllegalArgumentException("unknown aggro scenario");
        if (active != null) throw new IllegalStateException("stop active aggro scenario first");
        ServerPlayerEntity observer = server.getPlayerManager().getPlayer(observerName);
        if (observer == null) throw new IllegalStateException("observer must be online");
        active = new AggroFixtureScene(server, scenario, observer, seed);
        PATHS.reset();
        event(server, "scenario_started", AggroFixtureEvidence.map("seed", seed,
            "path_recording", Boolean.getBoolean("mc2p.aggroFixture.recordPaths"),
            "entities", active.entities(), "anchor", AggroFixtureEvidence.vector(active.anchor)));
        return 1;
    }

    private static int other(MinecraftServer server, String name) {
        requireActive();
        ServerPlayerEntity player = server.getPlayerManager().getPlayer(name);
        if (player == null || player == active.observer) throw new IllegalStateException("a second online player is required");
        active.other = player;
        // Keep the helper away until a controlled/natural transfer explicitly needs it.
        active.prepareOther(player);
        event(server, "other_player", Map.of("other_uuid", player.getUuidAsString()));
        return 1;
    }

    private static int action(MinecraftServer server, String action) {
        requireActive();
        event(server, "before_action", Map.of("action", action, "entities", active.entities()));
        active.apply(action);
        active.phase = action;
        active.phaseTick = 0;
        event(server, "after_action", Map.of("action", action, "entities", active.entities()));
        return 1;
    }

    private static int observed(MinecraftServer server, String head) {
        requireActive();
        List<String> fields = List.of(head.split(" "));
        if (fields.size() != 6 || !active.acknowledge(fields))
            throw new IllegalArgumentException("observed head does not match pending population change");
        event(server, "population_change_observed", Map.of("observed_head", fields));
        return 1;
    }

    private static int stop(MinecraftServer server) {
        requireActive();
        event(server, "scenario_stopped", Map.of("entities", active.entities()));
        active.close();
        active = null;
        PATHS.reset();
        return 1;
    }

    private static void requireActive() {
        if (active == null) throw new IllegalStateException("no active aggro fixture scenario");
    }

    /** Called only by the test mixin, immediately before the actual network send. */
    public static boolean beforeSend(UUID recipient, CustomPayload payload) {
        if (active == null || !active.observer.getUuid().equals(recipient)
                || !"mc2p:server_aggro_v1".equals(payload.getId().id().toString())) return false;
        Object snapshot = AggroFixtureEvidence.read(payload, "snapshot");
        Map<String, Object> wire = AggroFixtureEvidence.snapshot(snapshot);
        boolean held = active.holdAfterPopulationChange(wire);
        boolean timedSample = wire.get("server_tick").equals(active.sampleTick);
        List<Object> expected = new ArrayList<>();
        for (ZombieEntity zombie : active.zombies) {
            if (!zombie.isBaby() && zombie.isAlive() && !zombie.isRemoved()
                    && zombie.getTarget() == active.observer && zombie.getWorld() == active.observer.getWorld()
                    && active.world.getEntity(zombie.getUuid()) == zombie) {
                expected.add(AggroFixtureEvidence.entity(zombie));
            }
        }
        Map<String, Object> evidence = AggroFixtureEvidence.map("snapshot", wire,
            "expected_entities", expected, "all_entities", active.entities(),
            "observer_position", AggroFixtureEvidence.vector(active.observer.getPos()),
            "sampled_at_epoch_ms", timedSample ? active.sampleStartedMs : null,
            "sample_started_at_epoch_ms", timedSample ? active.sampleStartedMs : null,
            "sample_completed_at_epoch_ms", timedSample && active.sampleCompletedMs >= 0 ? active.sampleCompletedMs : null,
            "send_started_at_epoch_ms", System.currentTimeMillis(),
            "encoded_bytes", AggroFixtureEvidence.encodedBytes(snapshot), "dropped", active.drop, "held_for_observation", held);
        for (String key : List.of("server_session_id", "subscription_id", "observer_uuid", "dimension", "sequence", "server_tick")) {
            evidence.put(key, wire.get(key));
        }
        event(active.server, "sample", evidence);
        if (active.drop) event(active.server, "dropped", evidence);
        if (held) event(active.server, "held_for_observation", evidence);
        return active.drop || held;
    }

    /** Test-only timing around the actual production scan, before any entities are read. */
    public static void sampleStarted(Object world, Set<?> recipients) {
        if (active == null || active.world != world || !recipients.contains(active.observer.getUuid())) return;
        active.sampleStartedMs = System.currentTimeMillis();
        active.sampleCompletedMs = -1;
        try {
            active.sampleTick = (long) Class.forName("com.mc2p.serverobservation.ServerObservationMod")
                .getMethod("currentTick").invoke(null);
        } catch (ReflectiveOperationException e) { throw new IllegalStateException("aggro component timing API mismatch", e); }
        event(active.server, "sample_started", Map.of("sample_started_at_epoch_ms", active.sampleStartedMs));
    }

    public static void sampleCompleted(Object world, Set<?> recipients) {
        if (active == null || active.world != world || !recipients.contains(active.observer.getUuid())) return;
        active.sampleCompletedMs = System.currentTimeMillis();
        event(active.server, "sample_completed", Map.of("sample_completed_at_epoch_ms", active.sampleCompletedMs));
    }

    public static void attack(MobEntity mob, Entity target, boolean success) {
        if (active == null || !active.contains(mob)) return;
        event(active.server, "attack", AggroFixtureEvidence.map("attacker_uuid", mob.getUuidAsString(),
            "target_uuid", target.getUuidAsString(), "success", success,
            "attacker_position", AggroFixtureEvidence.vector(mob.getPos()),
            "target_position", AggroFixtureEvidence.vector(target.getPos())));
    }

    public static void damage(Entity victim, Entity attacker, float amount, boolean accepted, float before, float after) {
        if (active == null || attacker == null || !(active.contains(attacker) || active.contains(victim))) return;
        event(active.server, "damage", AggroFixtureEvidence.map("attacker_uuid", attacker.getUuidAsString(),
            "target_uuid", victim.getUuidAsString(), "requested_amount", amount, "accepted", accepted,
            "health_before", before, "health_after", after, "actual_health_loss", before - after));
    }

    static void event(MinecraftServer server, String kind, Map<String, Object> details) {
        if (active == null) return;
        var row = AggroFixtureEvidence.map("schema_version", "mc2p.server-aggro-fixture.v1", "event", kind,
            "scenario_id", active.scenario, "phase", active.phase,
            "phase_tick", active.phaseTick, "wall_verified", active.wallVerified, "evidence_kind", active.natural ? "natural" : "controlled",
            "observer_uuid", active.observer.getUuidAsString(), "dimension", active.world.getRegistryKey().getValue().toString(),
            "world_tick", active.world.getTime(), "recorded_at_epoch_ms", System.currentTimeMillis());
        // These fields describe the component's clock, never the daylight/world clock.
        try {
            Class<?> mod = Class.forName("com.mc2p.serverobservation.ServerObservationMod");
            row.put("server_session_id", mod.getMethod("currentSessionId").invoke(null));
            row.put("server_tick", mod.getMethod("currentTick").invoke(null));
        } catch (ReflectiveOperationException e) { throw new IllegalStateException("formal aggro component required by this fixture", e); }
        row.putAll(details);
        AggroFixtureEvidence.append(server, row);
    }
}
