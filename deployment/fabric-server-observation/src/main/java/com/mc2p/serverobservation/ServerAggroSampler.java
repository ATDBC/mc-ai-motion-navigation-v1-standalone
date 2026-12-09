package com.mc2p.serverobservation;

import com.mc2p.aggro.AggroProtocol;
import java.util.Map;
import java.util.Set;
import java.util.UUID;
import net.minecraft.entity.Entity;
import net.minecraft.entity.EntityType;
import net.minecraft.entity.mob.MobEntity;
import net.minecraft.entity.mob.ZombieEntity;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.server.world.ServerWorld;

public final class ServerAggroSampler {
    private static final Map<EntityType<?>, String> ENTITY_TYPES = Map.of(
            EntityType.ZOMBIE, "minecraft:zombie",
            EntityType.CREEPER, "minecraft:creeper",
            EntityType.SKELETON, "minecraft:skeleton");

    private ServerAggroSampler() {}
    public static UUID recipientTarget(Entity entity, ServerWorld world) {
        MobEntity mob = eligibleMob(entity);
        if (mob == null || !mob.isAlive() || mob.isRemoved()) return null;
        return recipientPlayer(mob, world);
    }
    /** ENTITY_UNLOAD can run after setRemoved; removal alone does not confirm death. */
    public static UUID recipientTargetAtUnload(Entity entity, ServerWorld world) {
        MobEntity mob = eligibleMob(entity);
        if (mob == null || mob.isDead() || mob.getRemovalReason() == Entity.RemovalReason.KILLED) return null;
        return recipientPlayer(mob, world);
    }

    private static MobEntity eligibleMob(Entity entity) {
        if (!(entity instanceof MobEntity mob) || !ENTITY_TYPES.containsKey(entity.getType())) return null;
        if (entity.getType() == EntityType.ZOMBIE && (!(mob instanceof ZombieEntity zombie) || zombie.isBaby())) return null;
        return mob;
    }

    private static UUID recipientPlayer(MobEntity mob, ServerWorld world) {
        if (!(mob.getTarget() instanceof ServerPlayerEntity player)
                || !player.isAlive() || player.isRemoved() || player.getServerWorld() != world) return null;
        return player.getUuid();
    }
    public static Map<UUID, ServerAggroScan.Group> sample(ServerWorld world, Set<UUID> recipients) {
        return ServerAggroScan.scan(world.iterateEntities(), recipients, new ServerAggroScan.Reader<Entity>() {
            @Override public UUID target(Entity entity) { return recipientTarget(entity, world); }
            @Override public AggroProtocol.EntitySample sample(Entity entity) {
                var pos = entity.getPos(); var velocity = entity.getVelocity(); var box = entity.getBoundingBox();
                return new AggroProtocol.EntitySample(entity.getUuidAsString(), entity.getId(), ENTITY_TYPES.get(entity.getType()),
                    new AggroProtocol.Vec3(pos.x, pos.y, pos.z),
                    new AggroProtocol.Vec3(velocity.x, velocity.y, velocity.z),
                    new AggroProtocol.Box(box.minX, box.minY, box.minZ, box.maxX, box.maxY, box.maxZ));
            }
        });
    }
}
