package com.mc2p.surface;

import java.lang.reflect.Field;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import net.minecraft.client.MinecraftClient;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Vec3d;

/** Internal trace observes the actual native branch without changing facts or cache state. */
public final class SurfaceAirTraceTest {
    static void require(boolean condition,String message) { if(!condition)throw new AssertionError(message); }
    static MinecraftClient client() {
        var client=new MinecraftClient();
        for(int x=-18;x<=18;x++)for(int z=-18;z<=18;z++)
            client.world.blocks.put(new BlockPos(x,0,z),new TileGeometryStore.Record(x,0,z,
                    "minecraft:stone","stone",true,true,true,new double[]{x,0,z,x+1,1,z+1}));
        for(int x=-5;x<=5;x++)for(int y=1;y<=7;y++)
            client.world.blocks.put(new BlockPos(x,y,4),new TileGeometryStore.Record(x,y,4,
                    "minecraft:stone","stone",true,true,true,new double[]{x,y,4,x+1,y+1,5}));
        return client;
    }
    static Set<BlockPos> resolveAndReport(SurfaceSensor sensor,
            com.mc2p.observation.ClientBlockObservationV3.SurfaceFrame frame) {
        var strong=new HashSet<>(frame.visibleBlocks());strong.add(new BlockPos(0,1,0));
        sensor.resolvedFacts(strong);var reported=new HashSet<BlockPos>();
        for(var p:frame.visibleAirCells())if(!strong.contains(p))reported.add(p);
        for(var result:frame.airResults())if(result.status()==com.mc2p.observation.ClientBlockObservationV3.AirStatus.VISIBLE
                &&!strong.contains(result.position()))reported.add(result.position());
        sensor.reportedAir(reported);return reported;
    }
    @SuppressWarnings("unchecked")
    public static void main(String[] args) throws Exception {
        System.load(args[0]);var eye=new Vec3d(.5,2.62,.5);var plainClient=client();var tracedClient=client();
        Field statusField=SurfaceSensor.class.getDeclaredField("lastAirStatuses");statusField.setAccessible(true);
        Field cacheField=SurfaceSensor.class.getDeclaredField("reportedAir");cacheField.setAccessible(true);
        boolean sawActual=false,sawDeferred=false,sawPreoccluded=false,sawMissingTile=false;
        try(var plain=new SurfaceSensor(64);var traced=new SurfaceSensor(64,true)) {
            for(float[] pose:new float[][]{{0,0},{0,0},{36,0},{36,0},{36,-10},{36,-10},{180,0}}) {
                List<BlockPos> requested=pose[0]==36 ? List.of(new BlockPos(0,2,3),new BlockPos(0,2,18)) : List.of();
                var expected=plain.sample(plainClient,eye,pose[0],pose[1],requested);
                var actual=traced.sample(tracedClient,eye,pose[0],pose[1],requested);
                require(expected.equals(actual),"trace changed the production surface/air frame");
                var a=plain.diagnostics();var b=traced.diagnostics();
                require(a.air_exact_count()==b.air_exact_count()&&a.air_preoccluded_count()==b.air_preoccluded_count()
                        &&a.air_deferred_count()==b.air_deferred_count()
                        &&a.air_real_surface_excluded_count()==b.air_real_surface_excluded_count(),"trace changed native decisions");
                require(plain.airTrace().isEmpty()&&plain.airTraceDecodeNs()==0,"normal path produced internal trace");
                require(traced.airTrace().size()==b.air_candidate_count(),"trace lost a submitted native candidate");
                long exact=0,occluded=0,deferred=0,excluded=0;
                for(var row:traced.airTrace()) {
                    require(row.precheckFailureReason()>=0&&row.precheckFailureReason()<=5,"invalid trace reason");
                    switch(row.decision()) {
                        case 0x10 -> require(row.status()!=5,"explicit trace was deferred");
                        case 0x20 -> excluded++;
                        case 0x30 -> {occluded++;require(row.status()==0,"preocclusion changed classification");}
                        case 0x40 -> {deferred++;require(row.status()==5,"deferred trace lost unknown status");}
                        case 0x50 -> {exact++;require(row.status()!=5,"actual exact trace was deferred");}
                        default -> throw new AssertionError("invalid trace decision "+row.decision());
                    }
                    sawMissingTile|=row.precheckFailureReason()==1;
                }
                require(exact==b.air_exact_count()&&occluded==b.air_preoccluded_count()
                        &&deferred==b.air_deferred_count(),"trace phase counts disagree with native statistics");
                require(excluded>=b.air_real_surface_excluded_count(),"trace omitted real surface exclusions");
                sawActual|=exact>0;sawDeferred|=deferred>0;sawPreoccluded|=occluded>0;
                require(resolveAndReport(plain,expected).equals(resolveAndReport(traced,actual)),"trace changed final AIR report");
                require(((Map<BlockPos,Byte>)statusField.get(plain)).equals(statusField.get(traced)),"trace changed same-key C state");
                require(((Set<BlockPos>)cacheField.get(plain)).equals(cacheField.get(traced)),"trace changed successful AIR cache");
            }
        }
        require(sawActual&&sawDeferred&&sawPreoccluded&&sawMissingTile,"trace fixture missed required native paths");
        System.out.println("SURFACE_AIR_TRACE_OK");
    }
}
