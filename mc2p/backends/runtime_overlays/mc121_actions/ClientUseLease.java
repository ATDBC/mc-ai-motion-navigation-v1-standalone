package com.mc2p.actions;

/** Owner-thread item hold, independent of subsequent movement or look snapshots. */
public final class ClientUseLease<H> {
    public static final int RENEWAL_GRACE_TICKS = 3;
    private H hand;
    private long sequence;
    private long startedAt;
    private long budget;
    private int ticks;
    private Runnable release;

    public H hand() { return hand; }
    public long owner() { return sequence; }

    /** The caller starts vanilla use once before installing the first lease. */
    public boolean install(H requestedHand, long request, long now, long budgetNs,
                           int duration, Runnable stopUsing) {
        if (hand != null && !hand.equals(requestedHand)) return false;
        hand = requestedHand;
        sequence = request;
        startedAt = now;
        budget = budgetNs;
        // START_CLIENT_TICK checks expiry before the next request can renew, and a
        // controller frame can arrive a tick or two late (Fabric T415/D177 frames).
        // A restart costs the shield its 5-tick warm-up; holding two ticks longer costs nothing.
        ticks = duration + RENEWAL_GRACE_TICKS;
        release = stopUsing;
        return true;
    }

    public void expire(long now, boolean stillUsing) {
        if (hand == null) return;
        if (!stillUsing) clear();
        else if (ticks == 0 || now - startedAt >= budget) stop();
    }

    public void abortOnSlotChange(H mainHand, int previousSlot, int selectedSlot, Runnable clearActiveItem) {
        if (!mainHand.equals(hand) || previousSlot == selectedSlot) return;
        clear();
        clearActiveItem.run();
    }

    public void endTick() {
        if (ticks > 0) ticks--;
    }

    public boolean cancel(long request) {
        if (hand == null || sequence != request) return false;
        stop();
        return true;
    }

    public void stop() {
        if (hand == null) return;
        Runnable previous = release;
        clear();
        previous.run();
    }

    private void clear() {
        hand = null;
        release = null;
        ticks = 0;
    }
}
