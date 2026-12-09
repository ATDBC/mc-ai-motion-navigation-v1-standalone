package com.mc2p.fixture;

import net.minecraft.block.Blocks;
import net.minecraft.entity.Entity;
import net.minecraft.entity.EntityType;
import net.minecraft.entity.attribute.EntityAttributes;
import net.minecraft.entity.mob.ZombieEntity;
import net.minecraft.server.MinecraftServer;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.server.world.ChunkTicketType;
import net.minecraft.server.world.ServerWorld;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.ChunkPos;
import net.minecraft.util.math.Vec3d;
import net.minecraft.world.GameMode;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Map;

/** Only creates isolated local acceptance arenas and entities. */
final class AggroFixtureScene {
    private static final ChunkTicketType<Long> TICKET = ChunkTicketType.create("mc2p_aggro_fixture", Comparator.<Long>naturalOrder());
    final MinecraftServer server;
    final ServerWorld world;
    final String scenario;
    final ServerPlayerEntity observer;
    final Vec3d anchor;
    final List<ZombieEntity> zombies = new ArrayList<>();
    final List<ChunkPos> tickets = new ArrayList<>();
    final boolean natural;
    ServerPlayerEntity other;
    String phase = "initial";
    long phaseTick;
    boolean drop;
    boolean wallVerified;
    List<String> awaitingPopulationHead;
    boolean populationAcknowledged;
    long sampleTick = -1, sampleStartedMs = -1, sampleCompletedMs = -1;

    AggroFixtureScene(MinecraftServer server, String scenario, ServerPlayerEntity observer, long seed) {
        this.server = server;
        this.world = observer.getServerWorld();
        this.scenario = scenario;
        this.observer = observer;
        natural = scenario.equals("natural-two") || scenario.equals("switch-natural") || scenario.startsWith("path-");
        anchor = new Vec3d(0.5, 100, 0.5);
        resetPlayer(observer);
        world.setTimeOfDay(18000);
        platform(anchor, 20);
        observer.teleport(world, anchor.x, anchor.y, anchor.z, 0, 0);
        // Start on the zombie side of the already planned wall so natural AI has line of sight.
        if (scenario.equals("path-wall")) teleport(observer, anchor.add(6, 0, 0));
        int count = scenario.endsWith("two") || scenario.startsWith("switch-") || scenario.equals("scaled") ? 2 : 1;
        for (int i = 0; i < count; i++) {
            Vec3d position = anchor.add(8 + i * 2, 0, count == 2 ? (i == 0 ? -3 : 3) : 0);
            if (scenario.equals("far")) position = anchor.add(40, 0, 0);
            if (scenario.equals("untracked") || scenario.equals("server-unload")) position = anchor.add(384, 0, 0);
            if (scenario.equals("unseen")) position = anchor.add(0, 0, -8);
            hold(position);
            platform(position, 5);
            ZombieEntity zombie = EntityType.ZOMBIE.create(world);
            if (zombie == null) throw new IllegalStateException("zombie creation failed");
            zombie.setBaby(scenario.equals("scaled") && i == 1);
            zombie.setPersistent();
            zombie.setAiDisabled(true);
            zombie.getRandom().setSeed(seed + i);
            if (scenario.equals("scaled")) zombie.getAttributeInstance(EntityAttributes.GENERIC_SCALE).setBaseValue(i == 0 ? 0.5 : 2.0);
            if (scenario.equals("far") || scenario.equals("untracked") || scenario.equals("server-unload")) {
                zombie.getAttributeInstance(EntityAttributes.GENERIC_FOLLOW_RANGE).setBaseValue(512);
            }
            zombie.refreshPositionAndAngles(position.x, position.y, position.z, 0, 0);
            zombie.addCommandTag("mc2p-aggro-fixture-" + scenario);
            if (!world.spawnEntity(zombie)) throw new IllegalStateException("zombie spawn rejected");
            if (!natural) zombie.setTarget(observer);
            zombies.add(zombie);
        }
        if (scenario.equals("unseen")) {
            for (int x = -3; x <= 3; x++) for (int y = 0; y < 4; y++) {
                world.setBlockState(BlockPos.ofFloored(anchor.add(x, y, -4)), Blocks.STONE.getDefaultState());
            }
        }
        prepareNaturalTargets();
    }

    void prepareNaturalTargets() {
        if (scenario.equals("path-wall")) {
            // Every platform has already been cleared; no later platform write may erase this wall.
            for (int z = -3; z <= 3; z++) for (int y = 0; y < 3; y++) {
                world.setBlockState(BlockPos.ofFloored(anchor.add(4, y, z)), Blocks.STONE.getDefaultState());
            }
            verifyWall();
        }
        if (natural || scenario.equals("path-wall")) for (ZombieEntity zombie : zombies) zombie.setAiDisabled(false);
    }

    private void verifyWall() {
        wallVerified = false;
        for (int z = -3; z <= 3; z++) for (int y = 0; y < 3; y++) {
            if (!world.getBlockState(BlockPos.ofFloored(anchor.add(4, y, z))).isOf(Blocks.STONE))
                throw new IllegalStateException("path wall missing before natural targeting");
        }
        wallVerified = true;
    }

    static List<String> evidenceHead(Map<String, Object> snapshot) {
        return List.of("server_session_id", "subscription_id", "observer_uuid", "dimension", "sequence", "server_tick")
            .stream().map(key -> snapshot.get(key).toString()).toList();
    }

    /** Keep the genuine one-tick packet in the production client cache until Python acknowledges it. */
    boolean holdAfterPopulationChange(Map<String, Object> snapshot) {
        if (!scenario.equals("server-unload") || !phase.equals("unload") || populationAcknowledged) return false;
        if (awaitingPopulationHead != null) return true;
        if ("server_population_changed".equals(snapshot.get("reason_code")))
            awaitingPopulationHead = evidenceHead(snapshot);
        return false;
    }

    boolean acknowledge(List<String> observedHead) {
        if (awaitingPopulationHead == null || !awaitingPopulationHead.equals(observedHead)) return false;
        awaitingPopulationHead = null;
        populationAcknowledged = true;
        return true;
    }

    void apply(String action) {
        ZombieEntity first = zombies.getFirst();
        switch (action) {
            case "clear" -> { for (ZombieEntity zombie : zombies) { zombie.setTarget(null); zombie.discard(); } }
            case "target-other" -> { requireOther(); first.setTarget(other); }
            case "target-observer" -> first.setTarget(observer);
            case "scale" -> first.getAttributeInstance(EntityAttributes.GENERIC_SCALE).setBaseValue(1.5);
            case "drop-on" -> drop = true;
            case "drop-off" -> drop = false;
            case "untrack" -> {
                if (scenario.equals("dedup-reload")) {
                    // Keep the entity's tracked spawn position stable while the client unloads it.
                    platform(anchor.add(384, 0, 32), 5);
                    teleport(observer, anchor.add(384, 0, 32));
                } else move(first, anchor.add(384, 0, 0));
            }
            case "reload" -> {
                if (scenario.equals("dedup-reload")) observer.teleport(world, anchor.x, anchor.y, anchor.z, -90, 0);
                else move(first, anchor.add(8, 0, 0));
            }
            case "unload" -> {
                if (first.squaredDistanceTo(observer) < 256 * 256) move(first, anchor.add(384, 0, 0));
                releaseTickets();
                // Natural chunk unloading must be observed, not substituted with entity death/discard.
            }
            case "natural-transfer" -> {
                if (!natural) throw new IllegalStateException("natural-transfer requires natural scenario");
                requireOther();
                platform(anchor.add(384, 0, 32), 5);
                teleport(observer, anchor.add(384, 0, 32));
                teleport(other, anchor.add(2, 0, 0));
            }
            case "bot-near" -> observer.teleport(world, anchor.x, anchor.y, anchor.z, -90, 0);
            case "bot-far" -> { platform(anchor.add(384, 0, 32), 5); teleport(observer, anchor.add(384, 0, 32)); }
            case "other-far" -> { requireOther(); teleport(other, anchor.add(-384, 0, 32)); }
            case "wall" -> {
                verifyWall();
                // The wall precedes natural target acquisition. Move the existing target behind it.
                teleport(observer, anchor);
            }
            default -> throw new IllegalArgumentException("unknown aggro fixture action: " + action);
        }
    }

    private void requireOther() { if (other == null || other.isDisconnected()) throw new IllegalStateException("second online player required"); }
    private void move(ZombieEntity zombie, Vec3d pos) { hold(pos); platform(pos, 5); zombie.refreshPositionAndAngles(pos.x, pos.y, pos.z, 0, 0); }

    void teleport(ServerPlayerEntity player, Vec3d pos) {
        player.teleport(world, pos.x, pos.y, pos.z, player.getYaw(), player.getPitch());
    }

    void prepareOther(ServerPlayerEntity player) {
        resetPlayer(player);
        Vec3d position = anchor.add(-384, 0, 32);
        platform(position, 5);
        teleport(player, position);
    }

    private static void resetPlayer(ServerPlayerEntity player) {
        player.changeGameMode(GameMode.SURVIVAL);
        player.clearStatusEffects();
        player.setHealth(player.getMaxHealth());
        player.setFireTicks(0);
        player.getHungerManager().setFoodLevel(20);
        player.getHungerManager().setSaturationLevel(20);
    }

    private void hold(Vec3d pos) {
        ChunkPos chunk = new ChunkPos(BlockPos.ofFloored(pos));
        if (!tickets.contains(chunk)) {
            world.getChunkManager().addTicket(TICKET, chunk, 2, chunk.toLong());
            tickets.add(chunk);
        }
        world.getChunk(chunk.x, chunk.z);
    }

    private void platform(Vec3d center, int radius) {
        BlockPos base = BlockPos.ofFloored(center);
        for (int x = -radius; x <= radius; x++) for (int z = -radius; z <= radius; z++) {
            world.setBlockState(base.add(x, -1, z), Blocks.STONE.getDefaultState());
            for (int y = 0; y < 5; y++) world.setBlockState(base.add(x, y, z), Blocks.AIR.getDefaultState());
        }
    }

    List<Object> entities() {
        List<Object> result = new ArrayList<>();
        for (ZombieEntity zombie : zombies) result.add(AggroFixtureEvidence.entity(zombie));
        return result;
    }

    boolean contains(Entity entity) { return zombies.contains(entity); }
    private void releaseTickets() {
        for (ChunkPos chunk : tickets) world.getChunkManager().removeTicket(TICKET, chunk, 2, chunk.toLong());
        tickets.clear();
    }
    void close() {
        for (ZombieEntity zombie : zombies) {
            Entity loaded = world.getEntity(zombie.getUuid());
            if (loaded != null) loaded.discard();
        }
        releaseTickets();
    }
}
