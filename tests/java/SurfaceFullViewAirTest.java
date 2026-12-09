package com.mc2p.surface;

import com.mc2p.observation.ClientBlockObservationV3.AirStatus;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import net.minecraft.client.MinecraftClient;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Box;
import net.minecraft.util.math.Vec3d;

/** Production Java sensor -> production JNI -> continuous native visibility. */
public final class SurfaceFullViewAirTest {
    static void require(boolean value,String message) { if(!value) throw new AssertionError(message); }
    static TileGeometryStore.Record stone(int x,int y,int z) {
        return new TileGeometryStore.Record(x,y,z,"minecraft:stone","stone",true,true,true,
                new double[]{x,y,z,x+1,y+1,z+1});
    }
    static void block(MinecraftClient client,int x,int y,int z) {
        client.world.blocks.put(new BlockPos(x,y,z),stone(x,y,z));
    }
    static Set<BlockPos> allVisible(SurfaceSensor sensor,MinecraftClient client,Vec3d eye,float yaw,float pitch) {
        sensor.beginFrame(0);
        return Set.copyOf(sensor.sample(client,eye,yaw,pitch,List.of()).visibleAirCells());
    }
    public static void main(String[] args) {
        System.load(args[0]);
        var client=new MinecraftClient();
        for(int x=-18;x<=18;x++)for(int z=-18;z<=18;z++)block(client,x,0,z);
        var eye=new Vec3d(.5,2.62,.5);var target=new BlockPos(0,2,3);
        try(var sensor=new SurfaceSensor(-1)) {
            var first=sensor.sample(client,eye,0,0,List.of());
            require(first.fullViewAir()&&first.visibleAirCells().contains(target),"empty-request first frame missing air");
            require(first.airResults().isEmpty()&&first.visualAir().isEmpty(),"automatic air used explicit wire evidence");
            require(first.visibleAirCells().size()>3000,"unexpectedly incomplete full view");
            var initial=Set.copyOf(first.visibleAirCells());
            int firstCandidates=sensor.diagnostics().air_candidate_count();
            var unreported=sensor.sample(client,eye,0,0,List.of());
            require(Set.copyOf(unreported.visibleAirCells()).equals(initial),"unreported success entered cache");
            sensor.reportedAir(Set.copyOf(unreported.visibleAirCells()));
            var second=sensor.sample(client,eye,0,0,List.of());
            require(second.visibleAirCells().isEmpty()&&sensor.diagnostics().visibility_reused(),"stationary frame not reused/deduplicated");
            require(sensor.diagnostics().visibility_compute_ns()==0,"reused frame reported native work");
            var explicit=sensor.sample(client,eye,0,0,List.of(target));
            require(explicit.airResults().size()==1&&explicit.airResults().getFirst().status()==AirStatus.VISIBLE
                    &&Boolean.TRUE.equals(explicit.airResults().getFirst().lowerRegionVisible()),"known air lost explicit lower evidence");
            require(explicit.visibleAirCells().isEmpty(),"explicit result duplicated compact air");
            require(sensor.diagnostics().air_candidate_count()==1&&sensor.diagnostics().visibility_compute_ns()>0,
                    "explicit request skipped native evidence computation");
            sensor.sample(client,new Vec3d(.6,2.62,.5),0,0,List.of());
            require(sensor.diagnostics().air_candidate_count()>0
                    &&sensor.diagnostics().air_candidate_count()<firstCandidates-initial.size()+500,
                    "reported successes were not removed before JNI or failures were cached");
            sensor.sample(client,eye,180,0,List.of());
            require(!sensor.diagnostics().visibility_reused(),"yaw change reused native result");
            var revisit=sensor.sample(client,eye,0,0,List.of());
            require(!revisit.visibleAirCells().contains(target),"known reported air was rejudged after turning");
            sensor.beginFrame(0);
            var reset=sensor.sample(client,eye,0,0,List.of());
            require(Set.copyOf(reset.visibleAirCells()).equals(initial),"session reset did not resend entire view");
            sensor.reportedAir(Set.copyOf(reset.visibleAirCells()));
            sensor.resolvedFacts(Set.of(target));
            require(sensor.sample(client,eye,0,0,List.of()).visibleAirCells().contains(target),"resolved fact retained air suppression");
            block(client,0,2,3);DirtyTracker.block(client.world,0,2,3);
            var solid=sensor.sample(client,eye,0,0,List.of(target));
            require(solid.visibleBlocks().contains(target)&&!solid.visibleAirCells().contains(target)
                    &&solid.airResults().isEmpty(),"surface did not override air");
            require(!sensor.diagnostics().visibility_reused(),"geometry change reused old visibility");
            client.world.blocks.remove(target);DirtyTracker.block(client.world,0,2,3);
            var reopened=sensor.sample(client,eye,0,0,List.of());
            require(reopened.visibleAirCells().contains(target),"air-block-air did not resend");
            sensor.reportedAir(Set.copyOf(reopened.visibleAirCells()));
            client.world.unloaded.add(MinecraftClient.TestWorld.key(0,0));DirtyTracker.chunk(client.world,0,0,false);
            var unloaded=sensor.sample(client,eye,0,0,List.of(target));
            require(unloaded.airResults().getFirst().status()==AirStatus.UNAVAILABLE,"unloaded explicit query was classified");
            require(unloaded.visibleAirCells().stream().noneMatch(p -> Math.floorDiv(p.getX(),16)==0&&Math.floorDiv(p.getZ(),16)==0),"unloaded chunk leaked air");
            require(!sensor.diagnostics().visibility_reused(),"loading change reused native result");
            client.world.unloaded.clear();DirtyTracker.chunk(client.world,0,0,true);
            require(sensor.sample(client,eye,0,0,List.of()).visibleAirCells().contains(target),"reload did not resend");
            sensor.reportedAir(Set.of(target));
            var originalBody=client.player.body;
            client.player.body=new Box(47.7,1,.2,48.3,2.8,.8);
            sensor.sample(client,new Vec3d(48,2.62,.5),0,0,List.of());
            client.player.body=originalBody;
            require(!sensor.sample(client,eye,0,0,List.of()).visibleAirCells().contains(target),
                    "section at exact 32-block boundary was evicted");
            client.player.body=new Box(47.71,1,.2,48.31,2.8,.8);
            sensor.sample(client,new Vec3d(48.01,2.62,.5),0,0,List.of());
            client.player.body=originalBody;
            require(sensor.sample(client,eye,0,0,List.of()).visibleAirCells().contains(target),
                    "section beyond 32 blocks did not rejudge on revisit");
            sensor.sample(client,new Vec3d(.6,2.62,.5),0,0,List.of());
            require(!sensor.diagnostics().visibility_reused(),"eye change reused result");
            sensor.sample(client,new Vec3d(.6,2.62,.5),0,-30,List.of());
            require(!sensor.diagnostics().visibility_reused(),"pitch change reused result");
            client.player.body=new Box(.2,1,.2,.8,2.5,.8);
            sensor.sample(client,new Vec3d(.6,2.62,.5),0,-30,List.of());
            require(!sensor.diagnostics().visibility_reused(),"body change reused result");
            // Height restriction and arbitrary loaded boundaries are applied before native submission.
            var bounded=SurfaceAirCandidates.enumerate(eye,0,35,1,4,p -> p.getX()<0);
            require(bounded.stream().allMatch(p -> p.getY()>=1&&p.getY()<4&&p.getX()<0),"candidate availability filtering failed");
            var hidden=new BlockPos(0,2,8);
            for(int x=-8;x<=8;x++)for(int y=1;y<=8;y++)block(client,x,y,7);
            DirtyTracker.chunk(client.world,0,0,true);DirtyTracker.chunk(client.world,-1,0,true);
            sensor.beginFrame(0);
            var failed=sensor.sample(client,eye,0,0,List.of(hidden));
            require(failed.airResults().getFirst().status()==AirStatus.OCCLUDED,"occlusion fixture failed");
            sensor.reportedAir(Set.copyOf(failed.visibleAirCells()));
            for(int x=-8;x<=8;x++)for(int y=1;y<=8;y++)client.world.blocks.remove(new BlockPos(x,y,7));
            DirtyTracker.chunk(client.world,0,0,true);DirtyTracker.chunk(client.world,-1,0,true);
            require(sensor.sample(client,eye,0,0,List.of()).visibleAirCells().contains(hidden),"failed query entered known-air cache");
            // Full-view and explicit requests must match, including range/frustum edges and occlusion.
            for(int x=-8;x<=8;x++)for(int y=1;y<=8;y++)block(client,x,y,7);
            DirtyTracker.chunk(client.world,0,0,true);DirtyTracker.chunk(client.world,-1,0,true);
            for(float[] angles:new float[][]{{0,0},{45,-30},{-70,55},{179,0},{0,-90}}) {
                var full=allVisible(sensor,client,eye,angles[0],angles[1]);
                var candidates=new ArrayList<BlockPos>();
                for(int x=-17;x<=17;x++)for(int y=-14;y<=18;y++)for(int z=-17;z<=17;z++) {
                    double dx=Math.max(Math.max(x-eye.x,eye.x-x-1),0),dy=Math.max(Math.max(y-eye.y,eye.y-y-1),0),dz=Math.max(Math.max(z-eye.z,eye.z-z-1),0);
                    if(dx*dx+dy*dy+dz*dz<=256)candidates.add(new BlockPos(x,y,z));
                }
                var explicitVisible=new HashSet<BlockPos>();
                for(int offset=0;offset<candidates.size();offset+=128) {
                    var result=sensor.sample(client,eye,angles[0],angles[1],candidates.subList(offset,Math.min(offset+128,candidates.size())));
                    for(var air:result.airResults())if(air.status()==AirStatus.VISIBLE)explicitVisible.add(air.position());
                }
                require(full.equals(explicitVisible),"full/requested mismatch at "+angles[0]+","+angles[1]+" missing="+difference(explicitVisible,full)+" extra="+difference(full,explicitVisible));
            }
            client.world=new MinecraftClient.TestWorld();
            require(sensor.sample(client,eye,0,0,List.of()).visibleAirCells().contains(target),"world rebuild kept old success cache");
            System.out.println("SURFACE_FULL_VIEW_AIR_OK initial="+initial.size());
        }
        System.setProperty("mc2p.surface.fullViewAir","false");
        try(var disabled=new SurfaceSensor(-1)) {
            require(!disabled.sample(client,eye,0,0,List.of()).fullViewAir(),"single comparison switch ignored");
            require(disabled.sample(client,eye,0,0,List.of(target)).airResults().size()==1,"disabled mode lost explicit evidence");
        }
    }
    static Set<BlockPos> difference(Set<BlockPos> a,Set<BlockPos> b) {
        var result=new HashSet<>(a);result.removeAll(b);return result;
    }
}
