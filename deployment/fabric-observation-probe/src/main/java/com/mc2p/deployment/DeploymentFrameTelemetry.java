package com.mc2p.deployment;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;

/** Exploration-only timings in the formal ClientSampleClock domain. */
public final class DeploymentFrameTelemetry {
    private static final boolean ENABLED = "1".equals(System.getenv("MC2P_EXPLORATION_PROBE"));
    private static JsonArray movements = new JsonArray();
    private static long previousSampleNs = -1, previousTick = -1;

    private DeploymentFrameTelemetry() {}

    public static void inputSampled(long tick, long sampledAtJvmNs, long requestSequence) {
        if (!ENABLED) return;
        var row = new JsonObject();
        row.addProperty("movement_tick", tick);
        row.addProperty("sampled_at_jvm_ns", sampledAtJvmNs);
        row.addProperty("request_sequence", requestSequence);
        if (previousSampleNs >= 0) {
            row.addProperty("interval_ns", sampledAtJvmNs - previousSampleNs);
            row.addProperty("tick_delta", tick - previousTick);
        }
        movements.add(row);
        previousSampleNs = sampledAtJvmNs;
        previousTick = tick;
    }

    public static JsonObject sample(String clockId, long startedNs, long completedNs, long dispatchStartedNs) {
        if (!ENABLED) return null;
        var result = new JsonObject();
        result.addProperty("clock_id", clockId);
        result.addProperty("sample_started_at_jvm_ns", startedNs);
        result.addProperty("sample_completed_at_jvm_ns", completedNs);
        result.addProperty("dispatch_started_at_jvm_ns", dispatchStartedNs);
        result.add("movement_samples", movements);
        movements = new JsonArray();
        return result;
    }
}
