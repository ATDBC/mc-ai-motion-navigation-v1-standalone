package com.mc2p.observation;

import com.mc2p.aggro.AggroProtocol;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;
import java.util.UUID;

/** Client-thread owner of one subscription and its original packet/probe times. */
public final class ClientServerAggroCache {
    public static final long SERVER_AGGRO_PROBE_INTERVAL_NS = 100_000_000L;
    public static final long SERVER_AGGRO_MAX_AGE_NS = 500_000_000L;
    private static final int PROBE_HISTORY_SIZE = 16;
    private final LinkedHashMap<Long, Long> probes = new LinkedHashMap<>();
    private final Set<String> retiredSessions = new HashSet<>();
    private String observerUuid, dimension, clockId, subscriptionId, sessionId;
    private long nextProbeSequence, lastProbeAt = -1, firstProbeAt = -1;
    private long receivedAt, lastSequence = -1, lastTick = -1;
    private Long sampleProbeAt;
    private AggroProtocol.Snapshot snapshot;
    private boolean componentAbsent = true, protocolError;

    public record View(String status, String reasonCode, AggroProtocol.Snapshot snapshot,
                       String clockId, Long receivedAt, Long probeSentAt) {}

    public void begin(String observerUuid, String dimension, String clockId) {
        clear();
        this.observerUuid = observerUuid;
        this.dimension = dimension;
        this.clockId = clockId;
        this.subscriptionId = UUID.randomUUID().toString();
        componentAbsent = false;
    }

    public void clear() {
        observerUuid = dimension = clockId = subscriptionId = sessionId = null;
        probes.clear(); retiredSessions.clear();
        nextProbeSequence = 0; lastProbeAt = firstProbeAt = -1;
        receivedAt = 0; lastSequence = lastTick = -1;
        sampleProbeAt = null; snapshot = null;
        protocolError = false; componentAbsent = true;
    }

    public String subscriptionId() { return subscriptionId; }
    public void componentAvailable(boolean available) { componentAbsent = !available; }

    /** Called at most once per client tick. The time is in ClientSampleClock's domain. */
    public AggroProtocol.Probe nextProbe(long nowNs) {
        if (subscriptionId == null || componentAbsent) return null;
        if (nowNs < 0 || (lastProbeAt >= 0 && nowNs < lastProbeAt))
            throw new IllegalArgumentException("aggro probe clock regressed");
        if (lastProbeAt >= 0 && nowNs - lastProbeAt < SERVER_AGGRO_PROBE_INTERVAL_NS) return null;
        long sequence = nextProbeSequence;
        nextProbeSequence = Math.incrementExact(nextProbeSequence);
        probes.put(sequence, nowNs);
        if (probes.size() > PROBE_HISTORY_SIZE) probes.remove(probes.keySet().iterator().next());
        lastProbeAt = nowNs;
        if (firstProbeAt < 0) firstProbeAt = nowNs;
        return new AggroProtocol.Probe(AggroProtocol.REVISION, subscriptionId, sequence);
    }

    /** A delayed packet never creates a subscription or refreshes a duplicate. */
    public boolean receive(AggroProtocol.Snapshot incoming, long nowNs) {
        if (subscriptionId == null || incoming == null
                || !subscriptionId.equals(incoming.subscriptionId())) return false;
        try {
            AggroProtocol.encodeSnapshot(incoming); // Validate the same closed binary grammar.
        } catch (IllegalArgumentException error) {
            protocolError = true;
            return false;
        }
        if (!observerUuid.equals(incoming.observerUuid()) || !dimension.equals(incoming.dimension())
                || nowNs < 0 || (snapshot != null && nowNs < receivedAt)) {
            protocolError = true;
            return false;
        }
        if (retiredSessions.contains(incoming.serverSessionId())) return false;
        if (sessionId != null && sessionId.equals(incoming.serverSessionId())) {
            if (incoming.sequence() <= lastSequence) return false;
            if (incoming.serverTick() < lastTick) {
                protocolError = true;
                return false;
            }
        } else {
            // A new server session must answer a probe from this live subscription.
            if (sessionId != null && !probes.containsKey(incoming.probeSequence())) return false;
            if (sessionId != null) retiredSessions.add(sessionId);
        }
        Long sent = probes.get(incoming.probeSequence());
        if (sent != null && sent > nowNs) {
            protocolError = true;
            return false;
        }
        sessionId = incoming.serverSessionId();
        lastSequence = incoming.sequence(); lastTick = incoming.serverTick();
        snapshot = incoming; receivedAt = nowNs; sampleProbeAt = sent;
        componentAbsent = false; protocolError = false;
        return true;
    }

    public View view(long completedAtNs) {
        if (protocolError) return view("invalid", "protocol_error");
        if (componentAbsent) return view("unsupported", "component_absent");
        if (snapshot == null) {
            return view("missing", firstProbeAt >= 0
                    && completedAtNs - firstProbeAt > SERVER_AGGRO_MAX_AGE_NS
                    ? "stream_timeout" : "not_received");
        }
        if (completedAtNs < receivedAt) return view("invalid", "protocol_error");
        if ("observer_not_authorized".equals(snapshot.reasonCode()))
            return view("unsupported", "observer_not_authorized");
        if ("protocol_unsupported".equals(snapshot.reasonCode()))
            return view("unsupported", "protocol_unsupported");
        if ("truncated".equals(snapshot.completeness()))
            return view("missing", "snapshot_truncated");
        if (!"available".equals(snapshot.availability()))
            return view("missing", "server_population_changed".equals(snapshot.reasonCode())
                    ? "server_population_changed" : "server_sample_unavailable");
        if (sampleProbeAt == null) return view("missing", "sample_age_unbounded");
        if (completedAtNs - sampleProbeAt > SERVER_AGGRO_MAX_AGE_NS)
            return view("stale", "server_aggro_stale");
        return view("valid", null);
    }

    private View view(String status, String reason) {
        return new View(status, reason, snapshot, clockId,
                snapshot == null ? null : receivedAt, sampleProbeAt);
    }

    /** Read-only evidence for a separate test component; no I/O or test controls. */
    public Map<String, Object> diagnosticSnapshot() {
        var result = new LinkedHashMap<String, Object>();
        View current = view(Math.max(receivedAt, Math.max(0L, lastProbeAt)));
        result.put("status", current.status()); result.put("reason_code", current.reasonCode());
        result.put("snapshot", snapshot); result.put("subscription_id", subscriptionId);
        result.put("client_clock_id", clockId);
        result.put("received_at_client_monotonic_ns", current.receivedAt());
        result.put("probe_sent_at_client_monotonic_ns", sampleProbeAt);
        return java.util.Collections.unmodifiableMap(result);
    }
}
