package com.mc2p.fixture.client;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

/** Test-only receive gate, armed at the return of a real valid collector sample. */
public final class AggroStreamGate {
    private static final List<String> HEAD = List.of("server_session_id", "subscription_id", "observer_uuid",
        "dimension", "sequence", "server_tick");
    private String token;
    private JsonObject latchedHead;

    private JsonObject armed(Path path) {
        if (!Files.exists(path)) { token = null; latchedHead = null; return null; }
        JsonObject control;
        try { control = JsonParser.parseString(Files.readString(path, StandardCharsets.UTF_8)).getAsJsonObject(); }
        catch (IOException error) { throw new IllegalStateException("stream fixture control read failed", error); }
        String incomingToken = control.get("token").getAsString();
        if (!incomingToken.equals(token)) { token = incomingToken; latchedHead = null; }
        if (!"arm".equals(control.get("state").getAsString())) { latchedHead = null; return null; }
        return control;
    }

    public boolean holdIncoming(Path control) { return armed(control) != null && latchedHead != null; }
    public boolean isHolding() { return latchedHead != null; }
    public String token() { return token; }

    /** Returns evidence only once, without changing the payload or any original timestamp. */
    public JsonObject collected(byte[] payload, Path path) {
        JsonObject control = armed(path);
        if (control == null || latchedHead != null) return null;
        JsonObject root = JsonParser.parseString(new String(payload, StandardCharsets.UTF_8)).getAsJsonObject();
        JsonObject group = root.getAsJsonObject("server_aggro");
        if (!"valid".equals(group.get("status").getAsString())
                || group.getAsJsonObject("value").getAsJsonArray("entities").size() != 1) return null;
        JsonObject metadata = group.getAsJsonObject("metadata");
        if (!control.get("server_session_id").getAsString().equals(metadata.get("server_session_id").getAsString())
                || metadata.get("server_tick").getAsLong() <= control.get("min_server_tick").getAsLong()) return null;
        latchedHead = new JsonObject();
        for (String field : HEAD) {
            if (!metadata.has(field) || metadata.get(field).isJsonNull())
                throw new IllegalStateException("stream fixture observation lacks exact head: " + field);
            latchedHead.add(field, metadata.get(field).deepCopy());
        }
        return latchedHead.deepCopy();
    }
}
