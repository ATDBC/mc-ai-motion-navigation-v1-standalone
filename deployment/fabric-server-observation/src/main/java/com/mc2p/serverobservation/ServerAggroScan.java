package com.mc2p.serverobservation;

import com.mc2p.aggro.AggroProtocol;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.UUID;

/** The actual one-pass grouping algorithm, also exercised by the standalone benchmark. */
public final class ServerAggroScan {
    private ServerAggroScan() {}
    public interface Reader<E> {
        /** null excludes unsupported, baby, dead, removed, or non-recipient targets. */
        UUID target(E entity);
        AggroProtocol.EntitySample sample(E entity);
    }
    public record Group(int totalMatchingCount, List<AggroProtocol.EntitySample> entities) {
        public Group { entities = List.copyOf(entities); }
        public boolean truncated() { return totalMatchingCount > AggroProtocol.MAX_ENTITIES; }
    }
    public static <E> Map<UUID, Group> scan(Iterable<E> entities, Set<UUID> recipients, Reader<E> reader) {
        var counts = new HashMap<UUID, Integer>();
        var samples = new HashMap<UUID, ArrayList<AggroProtocol.EntitySample>>();
        for (UUID uuid : recipients) { counts.put(uuid, 0); samples.put(uuid, new ArrayList<>()); }
        for (E entity : entities) {
            UUID target = reader.target(entity);
            if (target == null || !recipients.contains(target)) continue;
            int count = counts.merge(target, 1, Integer::sum);
            var selected = samples.get(target);
            if (count <= AggroProtocol.MAX_ENTITIES) selected.add(reader.sample(entity));
            else if (count == AggroProtocol.MAX_ENTITIES + 1) selected.clear();
        }
        var result = new HashMap<UUID, Group>();
        for (UUID uuid : recipients) {
            samples.get(uuid).sort(Comparator.comparing(AggroProtocol.EntitySample::entityUuid));
            result.put(uuid, new Group(counts.get(uuid), samples.get(uuid)));
        }
        return Map.copyOf(result);
    }
}
