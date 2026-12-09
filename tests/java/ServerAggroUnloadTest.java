import com.mc2p.aggro.AggroProtocol;
import com.mc2p.serverobservation.ServerAggroSampler;
import com.mc2p.serverobservation.ServerObservationRecipients;
import java.util.Set;
import java.util.UUID;
import net.minecraft.entity.Entity;
import net.minecraft.entity.EntityType;
import net.minecraft.entity.mob.MobEntity;
import net.minecraft.entity.mob.ZombieEntity;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.server.world.ServerWorld;

/** Exercises production sampler against callback-time states, not a Minecraft event integration run. */
public final class ServerAggroUnloadTest {
    static void check(boolean condition, String text) { if (!condition) throw new AssertionError(text); }
    static ZombieEntity zombie(ServerPlayerEntity target, Entity.RemovalReason reason) {
        var entity = new ZombieEntity(); entity.target = target;
        if (reason != null) entity.setRemoved(reason);
        return entity;
    }
    public static void main(String[] args) {
        var world = new ServerWorld();
        var observer = new ServerPlayerEntity(world);
        var recipients = new ServerObservationRecipients(Set.of(observer.getUuid()));
        var subscription = recipients.probe(observer.getUuid(), "minecraft:overworld",
            new AggroProtocol.Probe(1, UUID.randomUUID().toString(), 0));
        for (var reason : new Entity.RemovalReason[] {null, Entity.RemovalReason.UNLOADED_TO_CHUNK,
                Entity.RemovalReason.UNLOADED_WITH_PLAYER, Entity.RemovalReason.DISCARDED,
                Entity.RemovalReason.CHANGED_DIMENSION}) {
            var entity = zombie(observer, reason);
            if (reason != null) {
                check(entity.isRemoved() && !entity.isAlive(), "removal state must already be set at callback");
                check(ServerAggroSampler.recipientTarget(entity, world) == null, "ordinary sampler excludes removed entity");
            }
            UUID recipient = ServerAggroSampler.recipientTargetAtUnload(entity, world);
            check(observer.getUuid().equals(recipient), "unconfirmed disappearance must invalidate one sample: " + reason);
            recipients.populationChanged(recipient, "minecraft:overworld");
            check(subscription.consumePopulationChanged() && !subscription.consumePopulationChanged(), "exactly one uncertain sample");
        }
        var killed = zombie(observer, Entity.RemovalReason.KILLED);
        check(killed.health > 0 && ServerAggroSampler.recipientTargetAtUnload(killed, world) == null, "KILLED confirms death independently of health");
        var zeroHealth = zombie(observer, Entity.RemovalReason.UNLOADED_TO_CHUNK); zeroHealth.health = 0;
        check(ServerAggroSampler.recipientTargetAtUnload(zeroHealth, world) == null, "health zero confirms death independently of reason");
        var baby = zombie(observer, Entity.RemovalReason.UNLOADED_TO_CHUNK); baby.baby = true;
        check(ServerAggroSampler.recipientTargetAtUnload(baby, world) == null, "baby excluded");
        var otherType = zombie(observer, Entity.RemovalReason.UNLOADED_TO_CHUNK); otherType.type = EntityType.OTHER;
        check(ServerAggroSampler.recipientTargetAtUnload(otherType, world) == null, "exact entity type required");
        var wrongWorld = zombie(new ServerPlayerEntity(new ServerWorld()), Entity.RemovalReason.UNLOADED_TO_CHUNK);
        check(ServerAggroSampler.recipientTargetAtUnload(wrongWorld, world) == null, "target must remain in current dimension");
        var noTarget = zombie(null, Entity.RemovalReason.UNLOADED_TO_CHUNK);
        check(ServerAggroSampler.recipientTargetAtUnload(noTarget, world) == null, "no target excluded");
        var nonPlayer = zombie(null, Entity.RemovalReason.UNLOADED_TO_CHUNK); nonPlayer.target = new Entity();
        check(ServerAggroSampler.recipientTargetAtUnload(nonPlayer, world) == null, "non-player target excluded");
        for (var entry : java.util.Map.of(EntityType.CREEPER, "minecraft:creeper",
                EntityType.SKELETON, "minecraft:skeleton").entrySet()) {
            var mob = new MobEntity();
            mob.type = entry.getKey();
            mob.target = observer;
            world.entities.add(mob);
            var sample = ServerAggroSampler.sample(world, Set.of(observer.getUuid())).get(observer.getUuid());
            check(sample.totalMatchingCount() == 1 && sample.entities().getFirst().entityType().equals(entry.getValue()),
                "new mob type projected with its own registry ID");
            mob.setRemoved(Entity.RemovalReason.UNLOADED_TO_CHUNK);
            check(ServerAggroSampler.recipientTarget(mob, world) == null, "removed mob excluded");
            check(observer.getUuid().equals(ServerAggroSampler.recipientTargetAtUnload(mob, world)),
                "unconfirmed mob unload invalidates the sample");
            mob.health = 0;
            check(ServerAggroSampler.recipientTargetAtUnload(mob, world) == null, "dead mob excluded");
            world.entities.clear();
        }
        for (var type : java.util.List.of(EntityType.STRAY, EntityType.WITHER_SKELETON)) {
            var mob = new MobEntity();
            mob.type = type;
            mob.target = observer;
            check(ServerAggroSampler.recipientTarget(mob, world) == null, "skeleton variant excluded");
        }
        observer.setRemoved(Entity.RemovalReason.KILLED);
        check(ServerAggroSampler.recipientTargetAtUnload(zombie(observer, Entity.RemovalReason.UNLOADED_TO_CHUNK), world) == null,
            "removed recipient remains excluded");
        System.out.println("SERVER_AGGRO_UNLOAD_OK");
    }
}
