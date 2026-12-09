package com.mc2p.democontrol;

import com.google.gson.*;
import com.google.gson.stream.JsonReader;
import com.google.gson.stream.JsonToken;
import java.io.*;
import java.net.InetSocketAddress;
import java.nio.ByteBuffer;
import java.nio.channels.SocketChannel;
import java.nio.charset.CodingErrorAction;
import java.nio.charset.StandardCharsets;
import java.util.*;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.atomic.AtomicBoolean;
import com.mc2p.democontrol.DemoCommands.DemoCommand;

/** One bounded I/O worker. Commands and feedback cross queues, never the Minecraft state. */
public final class DemoControlConnection implements AutoCloseable {
    private final int port;
    private final String session;
    private String token;
    private final ArrayBlockingQueue<DemoCommand> commands = new ArrayBlockingQueue<>(32);
    private final ArrayBlockingQueue<String> feedback = new ArrayBlockingQueue<>(64);
    private final AtomicBoolean closed = new AtomicBoolean();
    private volatile SocketChannel channel;
    private volatile boolean ready;
    private volatile String failure;
    private Thread worker;
    private record Pending(boolean accepted, long deadline) {}

    private DemoControlConnection(int port, String token, String session) {
        this.port = port; this.token = token; this.session = session;
    }
    public static DemoControlConnection fromEnvironment(Map<String,String> env) {
        String rawPort = env.getOrDefault("MC2P_DEMO_CONTROL_PORT", "");
        String token = env.getOrDefault("MC2P_DEMO_CONTROL_TOKEN", "");
        String session = env.getOrDefault("MC2P_DEMO_SESSION_ID", "");
        if (!rawPort.matches("[0-9]{1,5}") || !token.matches("[0-9a-f]{64}") || !session.matches("[A-Za-z0-9_-]{1,128}"))
            throw new IllegalArgumentException("invalid demo control environment");
        int port = Integer.parseInt(rawPort);
        if (port < 1 || port > 65535) throw new IllegalArgumentException("invalid demo control port");
        return new DemoControlConnection(port, token, session);
    }
    public synchronized void start() {
        if (worker != null || closed.get()) throw new IllegalStateException("control cannot restart");
        worker = new Thread(this::run, "mc2p-human-control");
        worker.setDaemon(true); worker.start();
    }
    public boolean isReady() { return ready && !closed.get(); }
    public String failure() { return failure; }
    public String pollFeedback() { return feedback.poll(); }
    public boolean submit(DemoCommand command) {
        if (!isReady()) return false;
        if (command == null || command.kind() == null || !Set.of(
                "follow_start", "follow_stop", "follow_status", "follow_mode", "follow_distance", "demo_stop",
                "scene_select", "scene_restart", "fight_select", "melee_zombie", "melee_stop", "status").contains(command.kind()))
            throw new IllegalArgumentException("unsupported demo command");
        if (command.kind().equals("follow_mode") ? command.mode() == null
                || !Set.of("slow","normal","fast","max","auto").contains(command.mode()) : command.mode() != null)
            throw new IllegalArgumentException("invalid demo mode");
        if (command.kind().equals("follow_distance") ? command.distanceBlocks() == null || !Double.isFinite(command.distanceBlocks())
                || command.distanceBlocks() < 1.5 || command.distanceBlocks() > 6 : command.distanceBlocks() != null)
            throw new IllegalArgumentException("invalid demo distance");
        String scene = command.scene();
        boolean validScene = switch (command.kind()) {
            case "scene_select" -> scene != null && DemoCommands.SCENES.contains(scene);
            case "fight_select" -> scene != null && DemoCommands.FIGHTS.containsKey(scene);
            default -> scene == null;
        };
        if (!validScene)
            throw new IllegalArgumentException("invalid demo scene");
        if (!commands.offer(command)) { seal("command_queue_full"); return false; }
        return true;
    }
    private void notifyUser(String message) throws IOException {
        if (!feedback.offer(message)) throw new IOException("feedback queue full");
    }
    private void seal(String reason) {
        if (reason != null && failure == null) failure = reason;
        closed.set(true); ready = false; token = null; commands.clear();
        SocketChannel current = channel;
        if (current != null) try { current.close(); } catch (IOException ignored) {}
    }
    private void run() {
        Map<Long, Pending> pending = new HashMap<>();
        try (SocketChannel socket = SocketChannel.open()) {
            channel = socket;
            if (closed.get()) return;
            socket.configureBlocking(false);
            socket.socket().setTcpNoDelay(true);
            socket.connect(new InetSocketAddress("127.0.0.1", port));
            long handshakeDeadline = System.nanoTime()+3_000_000_000L;
            while (!socket.finishConnect()) { checkDeadline(handshakeDeadline); Thread.sleep(5); }
            JsonObject hello = new JsonObject();
            hello.addProperty("schema_version", "mc2p.demo-handshake.v1");
            hello.addProperty("session_id", session); hello.addProperty("token", token);
            write(socket, hello, handshakeDeadline); token = null;
            ByteBuffer input = ByteBuffer.allocate(8192);
            long sequence = 0, nextHeartbeat = 0;
            while (!closed.get()) {
                long now = System.nanoTime();
                if (!ready) checkDeadline(handshakeDeadline);
                else {
                    for (Pending item : pending.values()) if (now >= item.deadline()) throw new IOException("reply deadline");
                    if (now >= nextHeartbeat) {
                        write(socket, command(++sequence, "heartbeat"), now+1_000_000_000L);
                        nextHeartbeat = System.nanoTime()+1_000_000_000L;
                    }
                    if (pending.size() < 32) {
                        DemoCommand intent = commands.poll();
                        if (intent != null) {
                            JsonObject request = command(++sequence, intent.kind());
                            if (intent.mode() != null) request.addProperty("mode", intent.mode());
                            if (intent.distanceBlocks() != null) request.addProperty("distance_blocks", intent.distanceBlocks());
                            if (intent.scene() != null) request.addProperty("scene", intent.scene());
                            pending.put(sequence, new Pending(false, now+5_000_000_000L));
                            write(socket, request, now+1_000_000_000L);
                        }
                    }
                }
                int count = socket.read(input);
                if (count < 0) throw new EOFException("closed control");
                input.flip(); int start = input.position();
                while (input.hasRemaining()) {
                    if (input.get() != '\n') continue;
                    int end = input.position();
                    byte[] frame = new byte[end-start-1];
                    System.arraycopy(input.array(), start, frame, 0, frame.length); start = end;
                    JsonObject response = decode(frame);
                    if (!ready) {
                        keys(response, Set.of("schema_version", "session_id"));
                        if (!string(response,"schema_version").equals("mc2p.demo-ready.v1") || !string(response,"session_id").equals(session))
                            throw new IOException("invalid ready");
                        checkDeadline(handshakeDeadline); ready = true; notifyUser("control ready");
                    } else {
                        keys(response, Set.of("schema_version","session_id","sequence","phase","status"));
                        if (!string(response,"schema_version").equals("mc2p.demo-reply.v1") || !string(response,"session_id").equals(session)
                                || !response.get("status").isJsonObject()) throw new IOException("invalid reply");
                        String number = response.get("sequence").toString();
                        if (!number.matches("[1-9][0-9]{0,18}")) throw new IOException("invalid sequence");
                        long id = Long.parseLong(number);
                        Pending old = pending.get(id);
                        if (old == null || System.nanoTime() >= old.deadline()) throw new IOException("unsolicited or late reply");
                        String phase = string(response,"phase");
                        if (phase.equals("accepted") && !old.accepted()) pending.put(id, new Pending(true, old.deadline()));
                        else if (Set.of("applied","rejected","failed").contains(phase) && old.accepted()) pending.remove(id);
                        else throw new IOException("invalid receipt phase");
                        String status = response.get("status").toString();
                        notifyUser("#"+id+" "+phase+" "+status.substring(0, Math.min(1000,status.length())));
                    }
                }
                input.position(start); input.compact();
                if (!input.hasRemaining()) throw new IOException("oversized control frame");
                Thread.sleep(5);
            }
        } catch (Exception error) {
            if (!closed.get()) seal("control_"+error.getClass().getSimpleName());
        } finally { pending.clear(); seal(null); }
    }
    private static JsonObject command(long sequence, String kind) throws IOException {
        if (sequence <= 0) throw new IOException("sequence exhausted");
        JsonObject request = new JsonObject();
        request.addProperty("schema_version","mc2p.demo-command.v1");
        request.addProperty("sequence",sequence); request.addProperty("kind",kind); return request;
    }
    private void checkDeadline(long deadline) throws IOException {
        if (closed.get() || System.nanoTime() >= deadline) throw new IOException("control deadline");
    }
    private void write(SocketChannel socket, JsonObject value, long deadline) throws Exception {
        byte[] bytes = (value.toString()+"\n").getBytes(StandardCharsets.UTF_8);
        if (bytes.length > 8192) throw new IOException("oversized output");
        ByteBuffer output = ByteBuffer.wrap(bytes);
        while (output.hasRemaining()) { checkDeadline(deadline); if (socket.write(output) == 0) Thread.sleep(5); }
    }
    private static void keys(JsonObject value, Set<String> expected) throws IOException {
        if (!value.keySet().equals(expected)) throw new IOException("invalid fields");
    }
    private static String string(JsonObject value, String key) throws IOException {
        JsonElement entry = value.get(key);
        if (entry == null || !entry.isJsonPrimitive() || !entry.getAsJsonPrimitive().isString()) throw new IOException("invalid string");
        return entry.getAsString();
    }
    private static JsonObject decode(byte[] frame) throws IOException {
        String text = StandardCharsets.UTF_8.newDecoder().onMalformedInput(CodingErrorAction.REPORT)
            .onUnmappableCharacter(CodingErrorAction.REPORT).decode(ByteBuffer.wrap(frame)).toString();
        try (JsonReader reader = new JsonReader(new StringReader(text))) {
            reader.setLenient(false);
            JsonElement value = readJson(reader, 0);
            if (!value.isJsonObject() || reader.peek() != JsonToken.END_DOCUMENT) throw new IOException("invalid frame");
            return value.getAsJsonObject();
        }
    }
    private static JsonElement readJson(JsonReader reader, int depth) throws IOException {
        if (depth > 16) throw new IOException("control nesting limit");
        switch (reader.peek()) {
            case BEGIN_OBJECT: {
                reader.beginObject(); JsonObject value = new JsonObject();
                while (reader.hasNext()) { String key = reader.nextName();
                    if (value.has(key) || value.size() >= 256) throw new IOException("duplicate or excess keys");
                    value.add(key, readJson(reader, depth+1)); }
                reader.endObject(); return value;
            }
            case BEGIN_ARRAY: {
                reader.beginArray(); JsonArray value = new JsonArray();
                while (reader.hasNext()) { if (value.size() >= 256) throw new IOException("excess array"); value.add(readJson(reader,depth+1)); }
                reader.endArray(); return value;
            }
            case STRING: return new JsonPrimitive(reader.nextString());
            case BOOLEAN: return new JsonPrimitive(reader.nextBoolean());
            case NULL: reader.nextNull(); return JsonNull.INSTANCE;
            case NUMBER: {
                String number = reader.nextString();
                if (!Double.isFinite(Double.parseDouble(number))) throw new IOException("nonfinite number");
                return new JsonPrimitive(new java.math.BigDecimal(number));
            }
            default: throw new IOException("invalid JSON token");
        }
    }
    @Override public void close() {
        seal(null);
        Thread current = worker;
        if (current != null && current != Thread.currentThread()) {
            try { current.join(1000); } catch (InterruptedException error) { Thread.currentThread().interrupt(); }
            if (current.isAlive()) throw new IllegalStateException("control worker did not stop");
        }
    }
}
