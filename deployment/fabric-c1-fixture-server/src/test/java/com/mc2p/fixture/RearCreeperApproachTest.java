package com.mc2p.fixture;

import java.util.Objects;

public final class RearCreeperApproachTest {
    public static void main(String[] args) {
        expect(null, EntityTruthFixture.approachTrigger(1, 25.01, false));
        expect("approach_within_5_blocks", EntityTruthFixture.approachTrigger(2, 25.0, false));
        expect(null, EntityTruthFixture.approachTrigger(79, 16.0, true));
        expect(null, EntityTruthFixture.approachTrigger(79, Double.POSITIVE_INFINITY, false));
        expect("fallback_80_ticks", EntityTruthFixture.approachTrigger(80, 64.0, false));
        expect("fallback_80_ticks", EntityTruthFixture.approachTrigger(80, 16.0, true));
        expect("approach_within_5_blocks", EntityTruthFixture.approachTrigger(80, 16.0, false));
    }

    private static void expect(String expected, String actual) {
        if (!Objects.equals(expected, actual)) {
            throw new AssertionError("expected " + expected + ", got " + actual);
        }
    }
}
