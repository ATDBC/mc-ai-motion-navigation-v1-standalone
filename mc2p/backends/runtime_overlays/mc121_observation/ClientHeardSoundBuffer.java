package com.mc2p.observation;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** Bounded, thread-safe playback facts, grouped between observation generations. */
final class ClientHeardSoundBuffer {
    static final int MAX_EVENTS = 32;

    private final Map<Key, Event> pending = new LinkedHashMap<>();
    private Object world;
    private Object player;
    private long lastGeneration = -1L;
    private Snapshot delivered;
    private int droppedCount;

    synchronized void record(Object currentWorld, Object currentPlayer, String subtitleKey,
                             HeardSoundQuantization.Bands bands, long tick, float yaw) {
        bind(currentWorld, currentPlayer);
        Key key = new Key(subtitleKey, bands.direction(), bands.loudness());
        Event previous = pending.get(key);
        if (previous != null) {
            boolean earlier = tick < previous.heardMovementTick();
            pending.put(key, new Event(key, earlier ? tick : previous.heardMovementTick(),
                    earlier ? yaw : previous.listenerYaw(), previous.count() + 1));
        } else if (pending.size() < MAX_EVENTS) {
            pending.put(key, new Event(key, tick, yaw, 1));
        } else {
            droppedCount++;
        }
    }

    synchronized Snapshot snapshot(Object currentWorld, Object currentPlayer, long generation) {
        bind(currentWorld, currentPlayer);
        if (generation < lastGeneration) resetWindow();
        if (generation != lastGeneration) {
            delivered = new Snapshot(List.copyOf(pending.values()), droppedCount);
            pending.clear();
            lastGeneration = generation;
        }
        return delivered;
    }

    synchronized void clear() {
        world = null;
        player = null;
        resetWindow();
    }

    private void bind(Object currentWorld, Object currentPlayer) {
        if (world != currentWorld || player != currentPlayer) {
            resetWindow();
            world = currentWorld;
            player = currentPlayer;
        }
    }

    private void resetWindow() {
        pending.clear();
        lastGeneration = -1L;
        delivered = null;
        droppedCount = 0;
    }

    record Key(String subtitleKey, String direction, String loudness) {}
    record Event(Key key, long heardMovementTick, float listenerYaw, int count) {}
    record Snapshot(List<Event> events, int droppedCount) {}
}
