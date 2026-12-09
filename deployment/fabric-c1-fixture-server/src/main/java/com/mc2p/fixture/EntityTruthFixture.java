package com.mc2p.fixture;

import com.mc2p.fixture.mixin.CreeperFuseAccessor;
import net.fabricmc.fabric.api.entity.event.v1.ServerLivingEntityEvents;
import net.fabricmc.fabric.api.event.lifecycle.v1.ServerEntityEvents;
import net.fabricmc.fabric.api.event.lifecycle.v1.ServerTickEvents;
import net.minecraft.entity.Entity;
import net.minecraft.entity.LivingEntity;
import net.minecraft.entity.damage.DamageSource;
import net.minecraft.entity.mob.CreeperEntity;
import net.minecraft.entity.mob.SkeletonEntity;
import net.minecraft.entity.mob.ZombieEntity;
import net.minecraft.entity.projectile.ArrowEntity;
import net.minecraft.entity.projectile.PersistentProjectileEntity;
import net.minecraft.entity.projectile.SpectralArrowEntity;
import net.minecraft.item.Items;
import net.minecraft.registry.Registries;
import net.minecraft.registry.tag.DamageTypeTags;
import net.minecraft.server.MinecraftServer;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.server.world.ServerWorld;
import net.minecraft.util.Hand;
import net.minecraft.util.math.Vec3d;
import net.minecraft.world.explosion.Explosion;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.regex.Pattern;

/**
 * Fixture-only per-tick server entity truth log (TEST_ORACLE / metrics evidence only).
 *
 * Activated strictly by server JVM property {@code -Dmc2p.fixtureTruth.player=<name>}.
 * Sends no network packets and is completely isolated from formal client/server observation.
 */
public final class EntityTruthFixture {
    private static final Pattern SAFE_FILENAME = Pattern.compile("[A-Za-z0-9._-]{1,120}");
    private static final String DEFAULT_FILE = "fixture-entity-truth.jsonl";
    private static final String RANGED_MEASURE = "mc2p_d178_measure";
    private static final String RANGED_TARGET = "mc2p_d178_target";
    private static final String CROSSING_LEADER = "mc2p_d178_crossing_leader";
    // Populated only when the truth logger is enabled. All callbacks run on the server thread.
    private static String robotName;
    private static final List<Map<String, Object>> robotDamage = new ArrayList<>();
    private static final List<Map<String, Object>> robotImpacts = new ArrayList<>();
    private static final List<Map<String, Object>> explosions = new ArrayList<>();
    private static final Map<String, Map<String, Object>> creeperDeaths = new TreeMap<>();
    private static final Map<String, Map<String, Object>> skeletonDeaths = new TreeMap<>();
    private static final Map<String, ArrowTruth> arrows = new TreeMap<>();
    private static final Map<String, Float> rangedHealth = new TreeMap<>();
    private static final Map<String, Boolean> rangedDeaths = new TreeMap<>();
    private static boolean leaderCrossed;
    private static int robotSwings;
    private static CreeperEntity armedRearCreeper;
    private static long rearArmedTick;

    private EntityTruthFixture() {}

    private static final class ArrowTruth {
        final PersistentProjectileEntity arrow;
        final long spawnTick;
        final String ownerUuid;
        final boolean rangedPlayerArrow;
        String victimUuid;
        String victimType;
        String firstVictimUuid;
        Long firstHitTick;
        Long lastHitTick;
        boolean hitRobot;
        boolean blockedByShield;

        ArrowTruth(PersistentProjectileEntity arrow, long spawnTick, ServerPlayerEntity robot) {
            this.arrow = arrow;
            this.spawnTick = spawnTick;
            Entity owner = arrow.getOwner();
            ownerUuid = owner == null ? null : owner.getUuidAsString();
            rangedPlayerArrow = owner == robot && robot.getCommandTags().contains(RANGED_MEASURE);
        }

        Map<String, Object> entry() {
            Map<String, Object> entry = AggroFixtureEvidence.map(
                "uuid", arrow.getUuidAsString(),
                "spawn_tick", spawnTick,
                "owner_uuid", ownerUuid,
                "victim_uuid", victimUuid,
                "victim_type", victimType,
                "pos", AggroFixtureEvidence.vector(arrow.getPos()),
                "hit_robot", hitRobot,
                "blocked_by_shield", blockedByShield
            );
            if (rangedPlayerArrow) {
                entry.put("first_hit_tick", firstHitTick);
                entry.put("first_victim_uuid", firstVictimUuid);
                entry.put("last_hit_tick", lastHitTick);
            }
            return entry;
        }
    }

    public static void initialize() {
        String playerName = System.getProperty("mc2p.fixtureTruth.player", "").trim();
        if (playerName.isEmpty()) {
            return;
        }
        String fileName = System.getProperty("mc2p.fixtureTruth.file", DEFAULT_FILE).trim();
        if (!SAFE_FILENAME.matcher(fileName).matches() || fileName.contains("..")) {
            throw new IllegalArgumentException("invalid fixture truth filename: " + fileName);
        }
        robotName = playerName;
        ServerEntityEvents.ENTITY_LOAD.register((entity, world) -> {
            ServerPlayerEntity robot = robotIn(world);
            if ((entity instanceof ArrowEntity || entity instanceof SpectralArrowEntity)
                    && robot != null) {
                arrows.putIfAbsent(entity.getUuidAsString(),
                    new ArrowTruth((PersistentProjectileEntity) entity, world.getTime(), robot));
            }
        });
        ServerLivingEntityEvents.AFTER_DEATH.register((entity, source) -> {
            if (!(entity.getWorld() instanceof ServerWorld world) || robotIn(world) == null) {
                return;
            }
            if (entity.getCommandTags().contains(RANGED_TARGET)) {
                rangedDeaths.put(entity.getUuidAsString(), source.getAttacker() == robotIn(world));
            }
            if (entity instanceof CreeperEntity creeper) {
                Map<String, Object> entry = creeperEntry(creeper);
                entry.put("death_damage_type", damageType(source));
                creeperDeaths.put(creeper.getUuidAsString(), entry);
            } else if (entity instanceof SkeletonEntity skeleton) {
                Map<String, Object> entry = skeletonEntry(skeleton);
                entry.put("death_damage_type", damageType(source));
                skeletonDeaths.put(skeleton.getUuidAsString(), entry);
            }
        });
        ServerTickEvents.END_SERVER_TICK.register(server -> recordTick(server, playerName, fileName));
    }

    public static void recordDamage(LivingEntity entity, DamageSource source, float amount, float blockedAmount) {
        if (robotName == null || !(entity instanceof ServerPlayerEntity player)
                || !robotName.equals(player.getGameProfile().getName())) {
            return;
        }
        float healthLost = Math.min(player.getHealth(), Math.max(0, amount - player.getAbsorptionAmount()));
        Map<String, Object> hit = AggroFixtureEvidence.map(
            "damage_type", damageType(source),
            "amount", amount,
            "health_lost", healthLost,
            "blocked_by_shield", blockedAmount > 0,
            "blocked_amount", blockedAmount
        );
        Entity directSource = source.getSource();
        ArrowTruth arrow = directSource == null ? null : arrows.get(directSource.getUuidAsString());
        if (arrow != null) {
            hit.put("source_uuid", directSource.getUuidAsString());
            arrow.blockedByShield |= blockedAmount > 0;
        } else {
            recordImpact(player, source);
        }
        Entity attacker = directSource;
        if (!(attacker instanceof CreeperEntity)) {
            attacker = source.getAttacker();
        }
        if (attacker instanceof CreeperEntity) {
            hit.put("source_uuid", attacker.getUuidAsString());
        }
        robotDamage.add(hit);
    }

    public static void recordArrowHit(Entity target, DamageSource source) {
        Entity directSource = source.getSource();
        ArrowTruth arrow = directSource == null ? null : arrows.get(directSource.getUuidAsString());
        if (arrow != null) {
            arrow.victimUuid = target.getUuidAsString();
            arrow.victimType = Registries.ENTITY_TYPE.getId(target.getType()).toString();
            if (arrow.rangedPlayerArrow) {
                arrow.lastHitTick = target.getWorld().getTime();
                if (arrow.firstHitTick == null) {
                    arrow.firstHitTick = arrow.lastHitTick;
                    arrow.firstVictimUuid = arrow.victimUuid;
                }
            }
            if (target instanceof ServerPlayerEntity player && player == robotIn(player.getServerWorld())) {
                arrow.hitRobot = true;
                recordImpact(player, source);
            }
        }
    }

    private static boolean shieldRaised(ServerPlayerEntity player) {
        return player.isUsingItem() && player.getActiveHand() == Hand.OFF_HAND
            && player.getActiveItem().isOf(Items.SHIELD);
    }

    private static void recordImpact(ServerPlayerEntity player, DamageSource source) {
        boolean raised = shieldRaised(player);
        Entity directSource = source.getSource();
        boolean blockable = source.getPosition() != null && !source.isIn(DamageTypeTags.BYPASSES_SHIELD)
            && (!(directSource instanceof PersistentProjectileEntity projectile) || projectile.getPierceLevel() <= 0);
        robotImpacts.add(AggroFixtureEvidence.map(
            "damage_type", damageType(source),
            "shield_blockable", blockable,
            "shield_raised", raised,
            "shield_use_ticks", raised ? player.getItemUseTime() : 0,
            "shield_effective", raised && player.blockedByShield(source)
        ));
    }

    public static void recordSwing(ServerPlayerEntity player, Hand hand) {
        if (hand == Hand.MAIN_HAND && player == robotIn(player.getServerWorld())) {
            robotSwings++;
        }
    }

    public static void recordExplosion(ServerWorld world, Entity source, Vec3d pos, Explosion explosion) {
        ServerPlayerEntity robot = robotIn(world);
        if (robot == null) {
            return;
        }
        Vec3d knockback = explosion.getAffectedPlayers().get(robot);
        explosions.add(AggroFixtureEvidence.map(
            "source_uuid", source == null ? null : source.getUuidAsString(),
            "source_type", source == null ? null : Registries.ENTITY_TYPE.getId(source.getType()).toString(),
            "pos", AggroFixtureEvidence.vector(pos),
            "power", explosion.getPower(),
            "distance_to_robot", pos.distanceTo(robot.getPos()),
            "robot_knockback", knockback == null ? null : AggroFixtureEvidence.vector(knockback)
        ));
    }

    private static ServerPlayerEntity robotIn(ServerWorld world) {
        if (robotName == null) {
            return null;
        }
        ServerPlayerEntity robot = world.getServer().getPlayerManager().getPlayer(robotName);
        return robot != null && robot.getServerWorld() == world ? robot : null;
    }

    private static String damageType(DamageSource source) {
        return source.getTypeRegistryEntry().getKey().orElseThrow().getValue().toString();
    }

    private static Map<String, Object> skeletonEntry(SkeletonEntity skeleton) {
        boolean usingItem = skeleton.isUsingItem();
        return AggroFixtureEvidence.map(
            "uuid", skeleton.getUuidAsString(),
            "pos", AggroFixtureEvidence.vector(skeleton.getPos()),
            "alive", skeleton.isAlive() && !skeleton.isRemoved(),
            "health", skeleton.getHealth(),
            "using_item", usingItem,
            "draw_ticks", usingItem && skeleton.getActiveItem().isOf(Items.BOW) ? skeleton.getItemUseTime() : 0
        );
    }

    private static Map<String, Object> creeperEntry(CreeperEntity creeper) {
        CreeperFuseAccessor fuse = (CreeperFuseAccessor) creeper;
        boolean alive = creeper.isAlive() && !creeper.isRemoved();
        Map<String, Object> entry = AggroFixtureEvidence.map(
            "uuid", creeper.getUuidAsString(),
            "pos", AggroFixtureEvidence.vector(creeper.getPos()),
            "alive", alive,
            "health", creeper.getHealth(),
            "fuse_speed", creeper.getFuseSpeed(),
            "fuse_progress", fuse.mc2p$getCurrentFuseTime()
        );
        if (alive && fuse.mc2p$getLastFuseTime() == 0 && fuse.mc2p$getCurrentFuseTime() == 1) {
            entry.put("fuse_start_tick", creeper.getWorld().getTime());
        }
        if (creeper.getCommandTags().contains("mc2p_d176_front")) {
            entry.put("role", "A");
        } else if (creeper.getCommandTags().contains("mc2p_d176_rear")) {
            entry.put("role", "B");
        }
        return entry;
    }

    static String approachTrigger(long armedTicks, double frontDistanceSquared, boolean frontEngaged) {
        if (!frontEngaged && frontDistanceSquared <= 25.0) {
            return "approach_within_5_blocks";
        }
        return armedTicks >= 80 ? "fallback_80_ticks" : null;
    }

    private static Map<String, Object> advanceRearCreeper(
            CreeperEntity rear, CreeperEntity front, boolean frontHit, ServerPlayerEntity robot, long tick) {
        if (rear != armedRearCreeper) {
            armedRearCreeper = rear;
            rearArmedTick = tick;
        }
        if (rear == null) {
            return null;
        }
        String triggerReason = null;
        if (rear.getCommandTags().contains("mc2p_d176_approach")) {
            double distanceSquared = front != null && front.isAlive()
                ? front.getPos().squaredDistanceTo(robot.getPos()) : Double.POSITIVE_INFINITY;
            boolean frontEngaged = frontHit || (front != null
                && ((CreeperFuseAccessor) front).mc2p$getCurrentFuseTime() > 0);
            triggerReason = approachTrigger(tick - rearArmedTick, distanceSquared, frontEngaged);
            if (triggerReason == null) {
                return null;
            }
        } else {
            boolean silent = rear.getCommandTags().contains("mc2p_d176_silent");
            if (silent && rear.isIgnited()) {
                if (((CreeperFuseAccessor) rear).mc2p$getCurrentFuseTime() < 10) {
                    return null;
                }
            } else {
                if (!frontHit && tick - rearArmedTick < 80) {
                    return null;
                }
                if (silent) {
                    rear.ignite();
                    return null;
                }
            }
        }

        Vec3d robotPos = robot.getPos();
        float yaw = robot.getYaw();
        double angle = Math.toRadians(yaw);
        rear.requestTeleport(robotPos.x + 2.5 * Math.sin(angle), 100,
                             robotPos.z - 2.5 * Math.cos(angle));
        rear.setVelocity(Vec3d.ZERO);
        rear.setTarget(robot);
        // Vanilla consumes fuse speed before ticking the goals. Starting its first
        // increment here guarantees the hiss, and the normal goal owns later defuse.
        rear.setFuseSpeed(1);
        rear.removeCommandTag("mc2p_d176_armed");
        Map<String, Object> entry = creeperEntry(rear);
        entry.put("teleport_tick", tick);
        if (triggerReason != null) {
            entry.put("teleport_trigger_reason", triggerReason);
        }
        entry.put("teleport_robot_yaw", yaw);
        entry.put("teleport_robot_pos", AggroFixtureEvidence.vector(robotPos));
        return entry;
    }

    private static Map<String, Object> rangedTargetEntry(
            LivingEntity target, ServerPlayerEntity robot) {
        String uuid = target.getUuidAsString();
        float health = target.getHealth();
        Float previous = rangedHealth.put(uuid, health);
        Boolean death = rangedDeaths.remove(uuid);
        DamageSource recent = target.getRecentDamageSource();
        boolean byRobot = death != null ? death : recent != null && recent.getAttacker() == robot;
        return AggroFixtureEvidence.map(
            "uuid", uuid,
            "health", health,
            "damage_from_robot", byRobot && previous != null ? Math.max(0, previous - health) : 0,
            "killed_by_robot", Boolean.TRUE.equals(death)
        );
    }

    private static void crossLeaderOnDraw(MinecraftServer server, ServerWorld world, int drawTicks) {
        // Force the abort to occur after the vanilla launch threshold.
        if (leaderCrossed || drawTicks < 5) {
            return;
        }
        ServerPlayerEntity leader = world.getPlayers().stream()
            .filter(player -> player.getCommandTags().contains(CROSSING_LEADER)).findFirst().orElse(null);
        if (leader == null) {
            return;
        }
        String name = leader.getGameProfile().getName();
        var source = server.getCommandSource().withSilent();
        var commands = server.getCommandManager();
        // Execute on the same server tick as the draw observation, without a client round trip.
        commands.executeWithPrefix(source, "execute at " + robotName
            + " anchored eyes positioned ^ ^ ^2.5 run tp " + name + " ~ ~-0.9 ~");
        commands.executeWithPrefix(source, "gamemode survival " + name);
        commands.executeWithPrefix(source, "effect give " + name + " minecraft:slow_falling 5 0 true");
        leaderCrossed = true;
    }

    private static void recordTick(MinecraftServer server, String playerName, String fileName) {
        ServerPlayerEntity robot = server.getPlayerManager().getPlayer(playerName);
        if (robot == null) {
            armedRearCreeper = null;
            arrows.clear();
            rangedHealth.clear();
            leaderCrossed = false;
            clearEvents();
            return;
        }
        ServerWorld world = robot.getServerWorld();
        boolean ranged = robot.getCommandTags().contains(RANGED_MEASURE);
        Map<String, Map<String, Object>> rangedTargets = new TreeMap<>();
        List<ZombieEntity> zombies = new ArrayList<>();
        Map<String, Map<String, Object>> creepers = new TreeMap<>();
        Map<String, Map<String, Object>> skeletons = new TreeMap<>();
        CreeperEntity rear = null;
        CreeperEntity front = null;
        boolean frontHit = false;
        for (Entity entity : world.iterateEntities()) {
            if (ranged && entity.getCommandTags().contains(RANGED_TARGET) && entity instanceof LivingEntity target) {
                rangedTargets.put(entity.getUuidAsString(), rangedTargetEntry(target, robot));
            }
            if (entity instanceof ZombieEntity zombie) {
                zombies.add(zombie);
            } else if (entity instanceof SkeletonEntity skeleton) {
                skeletons.put(skeleton.getUuidAsString(), skeletonEntry(skeleton));
            } else if (entity instanceof CreeperEntity creeper) {
                creepers.put(creeper.getUuidAsString(), creeperEntry(creeper));
                if (creeper.getCommandTags().contains("mc2p_d176_front")) {
                    // The robot is the only attacker while B is still in its box.
                    front = creeper;
                    frontHit |= creeper.getHealth() < creeper.getMaxHealth();
                }
                if (creeper.isAlive() && creeper.getCommandTags().contains("mc2p_d176_armed")) {
                    rear = creeper;
                }
            }
        }
        creepers.putAll(creeperDeaths);
        skeletons.putAll(skeletonDeaths);
        Map<String, Object> teleported = advanceRearCreeper(rear, front, frontHit, robot, world.getTime());
        if (teleported != null) {
            creepers.put(rear.getUuidAsString(), teleported);
        }
        zombies.sort(Comparator.comparing(Entity::getUuidAsString));
        List<Map<String, Object>> zombieEntries = new ArrayList<>(zombies.size());
        for (ZombieEntity zombie : zombies) {
            Entity target = zombie.getTarget();
            zombieEntries.add(AggroFixtureEvidence.map(
                "uuid", zombie.getUuidAsString(),
                "pos", AggroFixtureEvidence.vector(zombie.getPos()),
                "alive", zombie.isAlive() && !zombie.isRemoved(),
                "baby", zombie.isBaby(),
                "health", zombie.getHealth(),
                "target_uuid", target == null ? null : target.getUuidAsString()
            ));
        }
        Map<String, Object> robotEntry = AggroFixtureEvidence.map(
            "uuid", robot.getUuidAsString(),
            "pos", AggroFixtureEvidence.vector(robot.getPos()),
            "alive", robot.isAlive() && !robot.isRemoved(),
            "health", robot.getHealth(),
            "shield_raised", shieldRaised(robot)
        );
        List<Map<String, Object>> arrowEntries = new ArrayList<>();
        for (ArrowTruth arrow : arrows.values()) {
            if (arrow.arrow.getWorld() == world) {
                // Emit even if damage discarded the arrow earlier in this tick.
                arrowEntries.add(arrow.entry());
            }
        }
        arrows.values().removeIf(arrow -> arrow.arrow.isRemoved() || arrow.arrow.getWorld() != world);
        Map<String, Object> row = AggroFixtureEvidence.map(
            "schema_version", "mc2p.fixture-entity-truth.v1",
            "world_tick", world.getTime(),
            "dimension", world.getRegistryKey().getValue().toString(),
            "robot", robotEntry,
            "zombies", zombieEntries,
            "creepers", new ArrayList<>(creepers.values()),
            "skeletons", new ArrayList<>(skeletons.values()),
            "arrows", arrowEntries,
            "robot_damage", robotDamage,
            "robot_impacts", robotImpacts,
            "robot_swings", robotSwings,
            "explosions", explosions,
            "robot_on_ground", robot.isOnGround()
        );
        if (ranged) {
            // Death and removal can both occur before iterateEntities runs.
            rangedDeaths.forEach((uuid, byRobot) -> rangedTargets.put(uuid, AggroFixtureEvidence.map(
                "uuid", uuid, "health", 0, "damage_from_robot", byRobot ? rangedHealth.getOrDefault(uuid, 0f) : 0,
                "killed_by_robot", byRobot
            )));
            int drawTicks = robot.isUsingItem() && robot.getActiveItem().isOf(Items.BOW)
                ? robot.getItemUseTime() : 0;
            crossLeaderOnDraw(server, world, drawTicks);
            row.put("ranged_shot", AggroFixtureEvidence.map(
                "targets", new ArrayList<>(rangedTargets.values()),
                "bow_draw_ticks", drawTicks,
                "selected_slot", robot.getInventory().selectedSlot,
                "leader_crossed", leaderCrossed
            ));
        } else {
            rangedHealth.clear();
            leaderCrossed = false;
        }
        Path target = server.getRunDirectory().resolve(fileName);
        AggroFixtureEvidence.append(target, row);
        clearEvents();
    }

    private static void clearEvents() {
        robotSwings = 0;
        robotDamage.clear();
        robotImpacts.clear();
        explosions.clear();
        creeperDeaths.clear();
        skeletonDeaths.clear();
        rangedDeaths.clear();
    }
}
