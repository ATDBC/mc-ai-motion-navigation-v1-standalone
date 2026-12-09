package com.mc2p.observation;

public final class ClientSelfBlockEventBufferTest {
    private static void require(boolean condition, String reason) {
        if (!condition) throw new AssertionError(reason);
    }

    public static void main(String[] args) {
        var events = new ClientSelfBlockEventBuffer();
        var player = new Object();
        events.record(player, 41L);
        events.record(player, 41L);
        var first = events.snapshot(player, 8);
        require(first.size() == 2, "two blocks in the same movement tick are distinct");
        require(first.getFirst().movementTickId() == 41L, "movement tick must be retained");
        require(first.getFirst().eventSequenceId() < first.getLast().eventSequenceId(), "event order");
        require(first.equals(events.snapshot(player, 8)), "retry must replay the same facts");

        events.record(player, null);
        var next = events.snapshot(player, 9);
        require(next.size() == 1 && next.getFirst().movementTickId() == null,
                "next generation acknowledges delivered blocks and retains new ones");
        events.record(player, 42L);
        require(events.snapshot(new Object(), 10).isEmpty(), "a new player cannot inherit blocks");
        for (long tick = 1; tick <= 65; tick++) events.record(player, tick);
        var bounded = events.snapshot(player, 11);
        require(bounded.size() == 64 && bounded.getFirst().movementTickId() == 2L,
                "bounded queue must keep the latest events");
        System.out.println("CLIENT_SELF_BLOCK_EVENT_BUFFER_OK");
    }
}
