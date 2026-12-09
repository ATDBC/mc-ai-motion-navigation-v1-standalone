package com.mc2p.serverobservation;

import com.mc2p.aggro.AggroProtocol;
import java.util.HashMap;
import java.util.Map;
import java.util.Set;
import java.util.UUID;

/** Server-thread-owned subscriptions; caller identity always comes from the connection. */
public final class ServerObservationRecipients {
    private final Set<UUID> authorized;
    private final Map<UUID, Subscription> connections = new HashMap<>();

    public ServerObservationRecipients(Set<UUID> authorized) { this.authorized = Set.copyOf(authorized); }
    public static Set<UUID> parseAuthorized(String setting) {
        var result = new java.util.HashSet<UUID>();
        if (!setting.isBlank()) for (String item : setting.split(",", -1)) {
            String value = item.trim();
            AggroProtocol.uuid(value);
            result.add(UUID.fromString(value));
        }
        return Set.copyOf(result);
    }
    public boolean authorized(UUID player) { return authorized.contains(player); }
    public Subscription probe(UUID connectionPlayer, String dimension, AggroProtocol.Probe probe) {
        var state = connections.computeIfAbsent(connectionPlayer, ignored -> new Subscription());
        if (!probe.subscriptionId().equals(state.subscriptionId) || !dimension.equals(state.dimension)) {
            state.subscriptionId = probe.subscriptionId();
            state.dimension = dimension;
            state.probeSequence = probe.probeSequence();
            state.lastSnapshot = null;
            state.populationChanged = false;
        } else if (probe.probeSequence() > state.probeSequence) {
            state.probeSequence = probe.probeSequence();
        }
        return state;
    }
    public Map<UUID, Subscription> connections() { return Map.copyOf(connections); }
    public void disconnect(UUID player) { connections.remove(player); }
    public void clear() { connections.clear(); }
    public AggroProtocol.Snapshot lastSnapshot(UUID player) {
        var state = connections.get(player);
        return state == null ? null : state.lastSnapshot;
    }
    public void populationChanged(UUID player, String dimension) {
        var state = connections.get(player);
        if (authorized(player) && state != null && dimension.equals(state.dimension)) state.populationChanged = true;
    }
    public static final class Subscription {
        private String subscriptionId;
        private String dimension;
        private long probeSequence;
        private long sequence;
        private boolean populationChanged;
        private AggroProtocol.Snapshot lastSnapshot;
        public String subscriptionId() { return subscriptionId; }
        public String dimension() { return dimension; }
        public long probeSequence() { return probeSequence; }
        public long nextSequence() { return sequence++; }
        public boolean consumePopulationChanged() {
            boolean result = populationChanged; populationChanged = false; return result;
        }
        public void sent(AggroProtocol.Snapshot snapshot) { lastSnapshot = snapshot; }
    }
}
