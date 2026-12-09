package com.mc2p.fixture;

import net.minecraft.entity.ai.pathing.Path;
import net.minecraft.entity.ai.pathing.PathNode;
import net.minecraft.entity.mob.ZombieEntity;
import net.minecraft.server.MinecraftServer;
import net.minecraft.util.math.BlockPos;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.UUID;

/** Optional raw AI-path recorder. No prediction or analysis is performed here. */
final class AggroPathEvidence {
    private record Seen(Path path, String geometry, long reference) {}
    private final Map<UUID, Seen> paths = new HashMap<>();
    private long nextReference;

    void reset() { paths.clear(); nextReference = 0; }

    void tick(MinecraftServer server, AggroFixtureScene scene) {
        if (!Boolean.getBoolean("mc2p.aggroFixture.recordPaths")) return;
        for (ZombieEntity zombie : scene.zombies) {
            Path path = zombie.getNavigation().getCurrentPath();
            Seen previous = paths.get(zombie.getUuid());
            List<Object> nodes = new ArrayList<>();
            if (path != null) for (int i = 0; i < path.getLength(); i++) {
                PathNode node = path.getNode(i);
                nodes.add(List.of(node.x, node.y, node.z));
            }
            BlockPos target = path == null ? null : path.getTarget();
            PathNode end = path == null ? null : path.getEnd();
            var geometry = AggroFixtureEvidence.map("nodes", nodes,
                "target", target == null ? null : List.of(target.getX(), target.getY(), target.getZ()),
                "end", end == null ? null : List.of(end.x, end.y, end.z),
                "reaches_target", path == null ? null : path.reachesTarget());
            String signature = AggroFixtureEvidence.JSON.toJson(geometry);
            if (previous == null || previous.path() != path || !previous.geometry().equals(signature)) {
                previous = new Seen(path, signature, nextReference++);
                paths.put(zombie.getUuid(), previous);
                var full = AggroFixtureEvidence.map("entity_uuid", zombie.getUuidAsString(),
                    "path_ref", path == null ? null : previous.reference(), "path_present", path != null);
                full.putAll(geometry);
                full.put("current_node_index", path == null ? null : path.getCurrentNodeIndex());
                ServerAggroFixture.event(server, "path_changed", full);
            }
            ServerAggroFixture.event(server, "path_tick", AggroFixtureEvidence.map(
                "entity_uuid", zombie.getUuidAsString(), "network_entity_id", zombie.getId(),
                "path_ref", path == null ? null : previous.reference(),
                "current_node_index", path == null ? null : path.getCurrentNodeIndex(),
                "entity_position", AggroFixtureEvidence.vector(zombie.getPos()),
                "observer_position", AggroFixtureEvidence.vector(scene.observer.getPos()),
                "current_target_uuid", zombie.getTarget() == null ? null : zombie.getTarget().getUuidAsString()));
        }
    }
}
