import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.mc2p.observation.ClientBlockObservationV3;
import com.mc2p.observation.ClientCrosshairAccess;
import com.mc2p.observation.ClientObservationCollector;
import com.mc2p.observation.ClientObservationRequestV3;
import com.mc2p.surface.SurfaceSensor;
import com.mojang.authlib.GameProfile;
import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.UUID;
import net.minecraft.Bootstrap;
import net.minecraft.SharedConstants;
import net.minecraft.block.BlockState;
import net.minecraft.block.Blocks;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.render.GameRenderer;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.client.world.ClientChunkManager;
import com.mc2p.surface.DirtyTracker;
import net.minecraft.entity.Entity;
import net.minecraft.entity.player.PlayerEntity;
import net.minecraft.fluid.FluidState;
import net.minecraft.util.hit.HitResult;
import net.minecraft.util.math.BlockPos;
import net.minecraft.world.World;

/** Real V3 collector -> real Java sensor/JNI, with detached vanilla world/player reads. */
public final class ExplicitAirTimestampTest {
    static void require(boolean value,String message) { if(!value)throw new AssertionError(message); }
    static void field(Class<?> owner,Object target,String name,Object value) throws Exception {
        var field=owner.getDeclaredField(name);field.setAccessible(true);field.set(target,value);
    }
    public static void main(String[] args) throws Exception {
        SharedConstants.createGameVersion();Bootstrap.initialize();System.load(args[0]);
        var unsafeField=sun.misc.Unsafe.class.getDeclaredField("theUnsafe");unsafeField.setAccessible(true);
        var unsafe=(sun.misc.Unsafe)unsafeField.get(null);
        var client=(MinecraftClient)unsafe.allocateInstance(MinecraftClient.class);
        field(MinecraftClient.class,client,"thread",Thread.currentThread());
        var world=(ClockWorld)unsafe.allocateInstance(ClockWorld.class);
        world.chunks=(ClockChunkManager)unsafe.allocateInstance(ClockChunkManager.class);
        world.tick=100;
        var base=new PlayerEntity(new DetachedTestWorld(),new BlockPos(0,64,0),0,
                new GameProfile(UUID.fromString("00000000-0000-0000-0000-000000000214"),"T214")) {
            public boolean isSpectator() { return false; }
            public boolean isCreative() { return false; }
        };
        base.setPosition(.5,64,.5);
        var player=(ClockPlayer)unsafe.allocateInstance(ClockPlayer.class);
        // Reuse vanilla-initialized body/inventory/data tracker state without a network or window.
        for(Class<?> type=PlayerEntity.class;type!=Object.class;type=type.getSuperclass())
            for(var member:type.getDeclaredFields()) if(!java.lang.reflect.Modifier.isStatic(member.getModifiers())) {
                member.setAccessible(true);member.set(player,member.get(base));
            }
        field(Entity.class,player,"world",world);
        client.world=world;client.player=player;
        field(MinecraftClient.class,client,"gameRenderer",unsafe.allocateInstance(ClockRenderer.class));
        var request=new ClientObservationRequestV3("navigation_v1",
                List.of(new ClientObservationRequestV3.Grid(0,65,3)));
        try(var sensor=new SurfaceSensor()) {
            ClientBlockObservationV3.installSurfaceProvider(sensor);
            require(world.isChunkLoaded(new BlockPos(0,65,3))&&!world.getChunkManager().isChunkLoaded(0,0),
                    "fixture must expose the real ClientWorld always-loaded convenience method");
            var unavailable=collect(client,10,request).getAsJsonObject("perception").getAsJsonObject("value");
            require(unavailable.getAsJsonObject("visible_air_cells").getAsJsonArray("offsets").isEmpty(),
                    "unloaded chunks leaked compact air through ClientWorld's convenience method");
            require(unavailable.getAsJsonArray("air_query_results").get(0).getAsJsonObject()
                    .get("status").getAsString().equals("unavailable"),"unloaded explicit request was judged");
            world.chunks.loaded=true;
            for(int x=-2;x<=1;x++)for(int z=-2;z<=1;z++)DirtyTracker.chunk(world,x,z,true);
            world.tick++;
            var first=collect(client,11,request);
            require(!sensor.diagnostics().visibility_reused(),"initial explicit sample unexpectedly reused");
            world.tick++;
            var second=collect(client,12,request);
            require(sensor.diagnostics().visibility_reused(),"second same-pose explicit sample did not reuse core");
            require(sensor.diagnostics().air_candidate_count()==1&&sensor.diagnostics().visibility_compute_ns()>0,
                    "explicit sample skipped its mandatory native computation");
            require(second.get("generation_id").getAsLong()==first.get("generation_id").getAsLong()+1,
                    "formal observation generation was stale");
            require(second.get("sample_world_tick").getAsLong()==world.getTime(),"root world tick was stale");
            var firstGroup=first.getAsJsonObject("perception");var secondGroup=second.getAsJsonObject("perception");
            require(secondGroup.get("sample_world_tick").getAsLong()==world.getTime()
                    &&secondGroup.get("sample_world_tick").getAsLong()>firstGroup.get("sample_world_tick").getAsLong(),
                    "explicit evidence retained the old group tick");
            require(secondGroup.get("source_kind").getAsString().equals("client_perception_filtered"),"formal source changed");
            var firstAir=firstGroup.getAsJsonObject("value").getAsJsonArray("air_query_results");
            var secondAir=secondGroup.getAsJsonObject("value").getAsJsonArray("air_query_results");
            require(firstAir.size()==1&&firstAir.equals(secondAir),"reused explicit evidence changed or disappeared");
            require(secondAir.get(0).getAsJsonObject().get("lower_region_visible").getAsBoolean(),"lower evidence missing");
            var firstClock=first.getAsJsonObject("client_sample");var secondClock=second.getAsJsonObject("client_sample");
            require(firstClock.get("clock_id").equals(secondClock.get("clock_id")),"sample clock domain changed");
            require(secondClock.get("started_at_monotonic_ns").getAsLong()
                    >firstClock.get("completed_at_monotonic_ns").getAsLong(),"explicit evidence reused the old client interval");
            require(secondClock.get("completed_at_monotonic_ns").getAsLong()
                    >=secondClock.get("started_at_monotonic_ns").getAsLong(),"fresh client interval regressed");
            require(firstGroup.getAsJsonObject("value").getAsJsonArray("blocks").size()>100,
                    "chunk-load event did not refresh the previously empty geometry tiles");
            System.out.println("EXPLICIT_AIR_TIMESTAMP_OK generation=11->12 tick=101->102 auto_reused=true explicit_recomputed=true unloaded_gate=true");
        }
    }
    static JsonObject collect(MinecraftClient client,long generation,ClientObservationRequestV3 request) {
        return JsonParser.parseString(new String(ClientObservationCollector.collectV3(client,generation,request),
                StandardCharsets.UTF_8)).getAsJsonObject();
    }
    public static final class ClockWorld extends ClientWorld {
        long tick;
        ClockChunkManager chunks;
        private ClockWorld() { super(null,null,null,null,0,0,null,null,false,0); }
        public long getTime() { return tick; }
        public int getBottomY() { return -64; }
        public int getHeight() { return 384; }
        public ClientChunkManager getChunkManager() { return chunks; }
        public BlockState getBlockState(BlockPos p) { return (chunks.loaded&&p.getY()==63 ? Blocks.STONE : Blocks.AIR).getDefaultState(); }
        public FluidState getFluidState(BlockPos p) { return getBlockState(p).getFluidState(); }
        public Iterable<Entity> getEntities() { return List.of(); }
        public Entity getEntityById(int id) { return null; }
    }
    public static final class ClockChunkManager extends ClientChunkManager {
        boolean loaded;
        private ClockChunkManager() { super(null,0); }
        public boolean isChunkLoaded(int x,int z) { return loaded; }
    }
    public static final class ClockPlayer extends ClientPlayerEntity {
        private ClockPlayer() { super(null,null,null,null,null,false,false); }
        public boolean isSneaking() { return false; }
        public boolean isSpectator() { return false; }
        public boolean isCreative() { return false; }
    }
    public static final class ClockRenderer extends GameRenderer implements ClientCrosshairAccess {
        private ClockRenderer() { super(null,null,null,null); }
        public HitResult mc2p$findCrosshairTarget(Entity entity,double blockRange,double entityRange,float delta) { return null; }
    }
}
