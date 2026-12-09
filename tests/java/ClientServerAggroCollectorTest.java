import com.mc2p.observation.ClientObservationCollector;
import com.mc2p.observation.ClientObservationRequestV3;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import net.minecraft.Bootstrap;
import net.minecraft.SharedConstants;
import net.minecraft.client.MinecraftClient;
import net.minecraft.block.BlockState;
import net.minecraft.entity.Entity;
import net.minecraft.entity.EntityType;
import net.minecraft.entity.mob.ZombieEntity;
import net.minecraft.network.packet.Packet;
import net.minecraft.network.packet.s2c.play.EntityPositionS2CPacket;
import net.minecraft.network.packet.s2c.play.EntitySpawnS2CPacket;
import net.minecraft.server.network.EntityTrackerEntry;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.server.world.ChunkTicketType;
import net.minecraft.server.world.ServerChunkManager;
import net.minecraft.server.world.ServerWorld;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.ChunkPos;
import net.minecraft.util.math.Vec3d;
import net.minecraft.world.chunk.WorldChunk;
import net.minecraft.world.entity.ClientEntityManager;
import net.minecraft.world.entity.EntityHandler;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/** Real collector's no-world branch, with no window, connection or client startup. */
public final class ClientServerAggroCollectorTest {
    public static void main(String[] args) throws Exception {
        SharedConstants.createGameVersion(); Bootstrap.initialize();
        var field = sun.misc.Unsafe.class.getDeclaredField("theUnsafe"); field.setAccessible(true);
        var unsafe = (sun.misc.Unsafe) field.get(null);
        if (args.length > 0 && args[0].equals("--fixture-races")) {
            fixtureRaces(unsafe);
            System.out.println("CLIENT_SERVER_AGGRO_FIXTURE_RACES_OK");
            return;
        }
        if (args.length > 0 && args[0].equals("--fixture-reload")) {
            fixtureReload(unsafe);
            System.out.println("CLIENT_SERVER_AGGRO_FIXTURE_RELOAD_OK");
            return;
        }
        var client = (MinecraftClient) unsafe.allocateInstance(MinecraftClient.class);
        var thread = MinecraftClient.class.getDeclaredField("thread"); thread.setAccessible(true);
        thread.set(client, Thread.currentThread());
        byte[] payload = ClientObservationCollector.collectV3(client, 0L, ClientObservationRequestV3.navigation());
        Files.writeString(Path.of(args[0]), new String(payload, StandardCharsets.UTF_8) + "\n", StandardCharsets.UTF_8);
        System.out.println("CLIENT_SERVER_AGGRO_COLLECTOR_OK");
    }

    private static void fixtureRaces(sun.misc.Unsafe unsafe) throws Exception {
        Class<?> type = Class.forName("com.mc2p.fixture.AggroFixtureScene");
        Object scene = unsafe.allocateInstance(type);
        setField(type, scene, "scenario", "server-unload");
        setField(type, scene, "phase", "unload");
        var hold = type.getDeclaredMethod("holdAfterPopulationChange", java.util.Map.class);
        hold.setAccessible(true);
        var ack = type.getDeclaredMethod("acknowledge", List.class); ack.setAccessible(true);
        var missing = new java.util.LinkedHashMap<String, Object>();
        missing.put("server_session_id", "session"); missing.put("subscription_id", "subscription");
        missing.put("observer_uuid", "observer"); missing.put("dimension", "minecraft:overworld");
        missing.put("sequence", 706L); missing.put("server_tick", 1387L);
        missing.put("reason_code", "server_population_changed");
        require(!(boolean) hold.invoke(scene, missing), "first population change must reach the client");
        var next = new java.util.LinkedHashMap<>(missing);
        next.put("sequence", 707L); next.put("server_tick", 1388L); next.put("reason_code", null);
        for (int poll = 0; poll < 500; poll++) require((boolean) hold.invoke(scene, next), "single tick event overwritten before Python ack");
        var key = List.of("session", "subscription", "observer", "minecraft:overworld", "706", "1387");
        var wrong = new ArrayList<>(key); wrong.set(4, "705");
        require(!(boolean) ack.invoke(scene, wrong), "wrong sequence acknowledged");
        require((boolean) hold.invoke(scene, next), "wrong ack released the event");
        require((boolean) ack.invoke(scene, key), "exact ack rejected");
        require(!(boolean) hold.invoke(scene, next), "packets not resumed after ack");

        DetachedTestWorld entityWorld = new DetachedTestWorld();
        SpyWorld world = (SpyWorld) unsafe.allocateInstance(SpyWorld.class);
        world.blocks = new java.util.HashMap<>();
        ZombieEntity zombie = new ZombieEntity(EntityType.ZOMBIE, entityWorld);
        zombie.setAiDisabled(true);
        world.watchedZombie = zombie;
        setField(type, scene, "world", world); setField(type, scene, "scenario", "path-wall");
        setField(type, scene, "anchor", new Vec3d(.5, 100, .5));
        setField(type, scene, "zombies", new ArrayList<>(List.of(zombie)));
        var ready = type.getDeclaredMethod("prepareNaturalTargets"); ready.setAccessible(true);
        ready.invoke(scene);
        require(world.blocks.size() == 21 && !zombie.isAiDisabled(), "AI enabled without the complete wall");
        var verified = type.getDeclaredField("wallVerified"); verified.setAccessible(true);
        require(verified.getBoolean(scene), "wall verification evidence absent");
    }

    /** The fixture moves the observer, leaving the server entity and its ticket stable. */
    private static void fixtureReload(sun.misc.Unsafe unsafe) throws Exception {
        DetachedTestWorld world = new DetachedTestWorld();
        ZombieEntity zombie = new ZombieEntity(EntityType.ZOMBIE, world);
        zombie.setAiDisabled(true);
        zombie.refreshPositionAndAngles(8.5, 100, .5, 0, 0);
        var uuid = zombie.getUuid();
        SpyWorld sceneWorld = (SpyWorld) unsafe.allocateInstance(SpyWorld.class);
        sceneWorld.chunks = (SpyChunks) unsafe.allocateInstance(SpyChunks.class);
        SpyPlayer observer = (SpyPlayer) unsafe.allocateInstance(SpyPlayer.class);
        setField(Entity.class, observer, "pos", new Vec3d(.5, 100, .5));
        zombie.setTarget(observer);
        Class<?> sceneType = Class.forName("com.mc2p.fixture.AggroFixtureScene");
        Object scene = unsafe.allocateInstance(sceneType);
        setField(sceneType, scene, "world", sceneWorld);
        setField(sceneType, scene, "observer", observer);
        setField(sceneType, scene, "anchor", new Vec3d(.5, 100, .5));
        setField(sceneType, scene, "scenario", "dedup-reload");
        setField(sceneType, scene, "zombies", new ArrayList<>(List.of(zombie)));
        var tickets = new ArrayList<>(List.of(new ChunkPos(0, 0)));
        setField(sceneType, scene, "tickets", tickets);
        var apply = sceneType.getDeclaredMethod("apply", String.class);
        apply.setAccessible(true);
        apply.invoke(scene, "untrack");
        require(zombie.getPos().equals(new Vec3d(8.5, 100, .5)), "untrack moved the zombie instead of the observer");
        require(observer.squaredDistanceTo(zombie) > 256 * 256, "observer did not leave tracking range");
        require(zombie.getUuid().equals(uuid) && zombie.getTarget() == observer && tickets.equals(List.of(new ChunkPos(0, 0)))
                && sceneWorld.chunks.additions == 0, "untrack changed identity or the stationary loading ticket");
        apply.invoke(scene, "reload");
        require(observer.getPos().equals(new Vec3d(.5, 100, .5)) && observer.getYaw() == -90,
                "reload did not return the observer facing the zombie");
        require(zombie.getPos().equals(new Vec3d(8.5, 100, .5)) && zombie.getUuid().equals(uuid) && zombie.getTarget() == observer
                && tickets.equals(List.of(new ChunkPos(0, 0))), "reload changed the stationary server fact");
        // The other scenario's untrack still moves the zombie for real server unloading.
        setField(sceneType, scene, "scenario", "server-unload");
        apply.invoke(scene, "untrack");
        require(zombie.getX() == 384.5 && observer.getX() == .5 && sceneWorld.chunks.additions == 1,
                "server-unload fixture semantics changed");
        nativeReloadBoundary(world);
    }

    /** Real cached spawn, client lookup, and chunk tick membership reproduce the original failure. */
    private static void nativeReloadBoundary(DetachedTestWorld world) throws Exception {
        ZombieEntity server = new ZombieEntity(EntityType.ZOMBIE, world);
        server.setAiDisabled(true);
        server.refreshPositionAndAngles(8.5, 100, .5, 0, 0);
        List<Packet<?>> sent = new ArrayList<>();
        var entry = new EntityTrackerEntry(null, server, 3, false, sent::add);
        server.refreshPositionAndAngles(384.5, 100, .5, 0, 0);
        for (int tick = 0; tick < 4; tick++) entry.tick();
        server.refreshPositionAndAngles(8.5, 100, .5, 0, 0);
        var client = new ZombieEntity(EntityType.ZOMBIE, world);
        client.setAiDisabled(true);
        client.onSpawnPacket(new EntitySpawnS2CPacket(server, entry));
        require(client.getX() == 384.5, "native spawn no longer exposes the previous tracked position");
        var ticking = new HashSet<Entity>();
        var manager = manager(ticking);
        manager.startTicking(new ChunkPos(0, 0));
        manager.addEntity(client);
        sent.clear();
        for (int tick = 0; tick < 6; tick++) entry.tick();
        int absolutePackets = 0;
        for (Packet<?> packet : sent) if (packet instanceof EntityPositionS2CPacket p) {
            client.updateTrackedPosition(p.getX(), p.getY(), p.getZ());
            require(!client.isLogicalSideForUpdatingMovement(), "client would reject the native position packet");
            client.updateTrackedPositionAndAngles(p.getX(), p.getY(), p.getZ(),
                    p.getYaw() * 360f / 256, p.getPitch() * 360f / 256, 3);
            absolutePackets++;
        }
        require(absolutePackets > 0, "native tracker did not send the new position");
        require(client.getLerpTargetX() == 8.5 && client.getX() == 384.5,
                "native position packet did not install the pending interpolation target");
        int ticks = 0;
        for (int frame = 0; frame < 500; frame++) for (Entity entity : List.copyOf(ticking)) {
            entity.tick(); ticks++;
        }
        require(manager.getLookup().get(client.getId()) == client && ticks == 0 && client.getX() == 384.5,
                "unloaded spawn chunk no longer explains loaded lookup without interpolation");
        var stationary = new ZombieEntity(EntityType.ZOMBIE, world);
        stationary.refreshPositionAndAngles(8.5, 100, .5, 0, 0);
        var stationaryEntry = new EntityTrackerEntry(null, stationary, 3, false, sent::add);
        var fresh = new ZombieEntity(EntityType.ZOMBIE, world);
        fresh.onSpawnPacket(new EntitySpawnS2CPacket(stationary, stationaryEntry));
        var freshTicks = new HashSet<Entity>();
        var freshManager = manager(freshTicks);
        freshManager.startTicking(new ChunkPos(0, 0));
        freshManager.addEntity(fresh);
        require(fresh.getX() == 8.5 && freshTicks.contains(fresh), "stationary entity did not reload into the ticking chunk");
    }

    private static ClientEntityManager<Entity> manager(Set<Entity> ticking) {
        return new ClientEntityManager<>(Entity.class, new EntityHandler<Entity>() {
            public void create(Entity e) {} public void destroy(Entity e) {}
            public void startTicking(Entity e) { ticking.add(e); } public void stopTicking(Entity e) { ticking.remove(e); }
            public void startTracking(Entity e) {} public void stopTracking(Entity e) {}
            public void updateLoadStatus(Entity e) {}
        });
    }

    private static void require(boolean value, String message) { if (!value) throw new AssertionError(message); }
    private static void setField(Class<?> type, Object object, String name, Object value) throws Exception {
        var field = type.getDeclaredField(name); field.setAccessible(true); field.set(object, value);
    }

    /** No constructors run: these spies only replace fixture terrain writes and player teleport I/O. */
    private static class SpyWorld extends ServerWorld {
        SpyChunks chunks;
        java.util.Map<BlockPos, BlockState> blocks;
        ZombieEntity watchedZombie;
        private SpyWorld() { super(null, null, null, null, null, null, null, false, 0, List.of(), false, null); }
        @Override public ServerChunkManager getChunkManager() { return chunks; }
        @Override public WorldChunk getChunk(int x, int z) { return null; }
        @Override public boolean setBlockState(BlockPos position, BlockState state) {
            if (blocks != null) {
                require(watchedZombie.isAiDisabled(), "zombie acquired a target before wall construction");
                blocks.put(position.toImmutable(), state);
            }
            return true;
        }
        @Override public BlockState getBlockState(BlockPos position) {
            return blocks.getOrDefault(position, net.minecraft.block.Blocks.AIR.getDefaultState());
        }
    }
    private static class SpyChunks extends ServerChunkManager {
        int additions;
        private SpyChunks() { super(null, null, null, null, null, null, 0, 0, false, null, null, null); }
        @Override public <T> void addTicket(ChunkTicketType<T> type, ChunkPos pos, int radius, T argument) { additions++; }
    }
    private static class SpyPlayer extends ServerPlayerEntity {
        private SpyPlayer() { super(null, null, null, null); }
        @Override public void teleport(ServerWorld world, double x, double y, double z, float yaw, float pitch) {
            try { setField(Entity.class, this, "pos", new Vec3d(x, y, z)); }
            catch (Exception error) { throw new AssertionError(error); }
            setYaw(yaw); setPitch(pitch);
        }
    }
}
