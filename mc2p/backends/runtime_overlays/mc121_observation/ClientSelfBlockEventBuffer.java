package com.mc2p.observation;

import java.util.ArrayDeque;
import java.util.List;

/** Client-thread facts retained for repeated collection of the same generation. */
final class ClientSelfBlockEventBuffer {
    private static final int MAX_EVENTS = 64;
    private final ArrayDeque<Event> pending = new ArrayDeque<>();
    private Object player;
    private long sequence;
    private long lastGeneration = -1L;
    private long deliveredSequence;

    void record(Object currentPlayer, Long movementTickId) {
        bindPlayer(currentPlayer);
        if (pending.size() == MAX_EVENTS) pending.removeFirst();
        pending.addLast(new Event(++sequence, movementTickId));
    }

    List<Event> snapshot(Object currentPlayer, long generation) {
        bindPlayer(currentPlayer);
        if (generation < lastGeneration) {
            clearPending();
        } else if (generation > lastGeneration) {
            while (!pending.isEmpty() && pending.peekFirst().eventSequenceId() <= deliveredSequence) {
                pending.removeFirst();
            }
        }
        lastGeneration = generation;
        if (!pending.isEmpty()) deliveredSequence = pending.peekLast().eventSequenceId();
        return List.copyOf(pending);
    }

    void bindPlayer(Object currentPlayer) {
        if (player != currentPlayer) {
            clearPending();
            player = currentPlayer;
        }
    }

    private void clearPending() {
        pending.clear();
        lastGeneration = -1L;
        deliveredSequence = 0L;
    }

    record Event(long eventSequenceId, Long movementTickId) {}
}
