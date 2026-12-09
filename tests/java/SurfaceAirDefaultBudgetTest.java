package com.mc2p.surface;

import java.util.List;
import java.util.HashSet;
import java.util.Map;
import net.minecraft.client.MinecraftClient;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Vec3d;

/** The public production constructor applies the selected budget after its first loaded view. */
public final class SurfaceAirDefaultBudgetTest {
    public static void main(String[] args) throws Exception {
        System.load(args[0]);
        var client=new MinecraftClient();var eye=new Vec3d(.5,2.62,.5);
        try(var sensor=new SurfaceSensor()) {
            for(int x=-2;x<=2;x++)for(int z=-2;z<=2;z++)
                client.world.unloaded.add(MinecraftClient.TestWorld.key(x,z));
            sensor.sample(client,eye,0,0,List.of());
            if(sensor.diagnostics().air_first_frame_unlimited()
                    ||sensor.diagnostics().air_candidate_count()!=0)
                throw new AssertionError("unloaded empty view consumed the first loaded exemption");
            client.world.unloaded.clear();
            for(int x=-2;x<=2;x++)for(int z=-2;z<=2;z++)
                DirtyTracker.chunk(client.world,x,z,true);
            var first=sensor.sample(client,eye,0,0,List.of());
            if(!sensor.diagnostics().air_first_frame_unlimited()
                    ||sensor.diagnostics().air_automatic_budget()!=-1
                    ||sensor.diagnostics().air_exact_count()<=1152)
                throw new AssertionError("production first loaded view lost its exemption");
            var firstReported=new HashSet<>(first.visibleAirCells());
            sensor.resolvedFacts(new HashSet<>(first.visibleBlocks()));
            sensor.reportedAir(firstReported);
            var turned=sensor.sample(client,eye,180,0,List.of());
            var d=sensor.diagnostics();
            if(d.air_automatic_budget()!=1152||d.air_exact_count()!=1152||!d.air_limit_hit()
                    ||d.air_deferred_count()==0||d.air_first_frame_unlimited())
                throw new AssertionError("production default did not limit exact automatic work to 1152");
            var statusField=SurfaceSensor.class.getDeclaredField("lastAirStatuses");
            statusField.setAccessible(true);
            var statuses=(Map<?,?>)statusField.get(sensor);
            var facts=new HashSet<BlockPos>(turned.visibleAirCells());
            int freshCandidates=0,deferredCandidates=0;
            for(var position:sensor.airReachability().retained()) {
                if(firstReported.contains(position))continue;
                freshCandidates++;
                if(!statuses.containsKey(position)) {
                    deferredCandidates++;
                    if(facts.contains(position)||turned.visualAir().contains(position)
                            ||turned.airResults().stream().anyMatch(result->result.position().equals(position)))
                        throw new AssertionError("deferred automatic cell produced an air fact: "+position);
                }
            }
            if(freshCandidates<=1152||deferredCandidates!=d.air_deferred_count())
                throw new AssertionError("opposite view did not exercise more than the public default budget");
            if(facts.size()>1152)
                throw new AssertionError("deferred automatic candidates leaked facts");
            for(var position:facts) {
                var status=(Byte)statuses.get(position);
                if(status==null||(status!=1&&status!=4))
                    throw new AssertionError("automatic fact lacks a completed visible result: "+position);
            }
            if(statuses.containsValue((byte)5))
                throw new AssertionError("deferred result entered the completed-view cache");
            sensor.resolvedFacts(new HashSet<>(turned.visibleBlocks()));
            sensor.reportedAir(facts);
            var cacheField=SurfaceSensor.class.getDeclaredField("reportedAir");
            cacheField.setAccessible(true);
            var expectedCache=new HashSet<>(firstReported);expectedCache.addAll(facts);
            if(!expectedCache.equals(cacheField.get(sensor)))
                throw new AssertionError("successful AIR cache contains unreported or deferred cells");
        }
        System.out.println("SURFACE_AIR_DEFAULT_BUDGET_OK");
    }
}
