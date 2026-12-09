package com.mc2p.surface;

import java.lang.reflect.Field;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import net.minecraft.client.MinecraftClient;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Vec3d;
import com.mc2p.observation.ClientBlockObservationV3.AirStatus;

/** Budget behavior uses production sorting, partial C state and the native precheck. */
public final class SurfaceAirBudgetTest {
    static void require(boolean value,String message) { if(!value)throw new AssertionError(message); }
    static Set<BlockPos> report(SurfaceSensor sensor,List<BlockPos> positions) {
        var cells=Set.copyOf(positions);sensor.reportedAir(cells);return cells;
    }
    static void sorting() {
        var eye=new Vec3d(.49,1.5,.5);
        var near=new BlockPos(0,1,5);var far=new BlockPos(0,1,10);
        require(Math.abs(SurfaceAirCandidates.yawOffset(near,eye,0))
                >Math.abs(SurfaceAirCandidates.yawOffset(far,eye,0)),"angle fixture lacks within-bucket difference");
        require(SurfaceAirCandidates.ordered(List.of(far,near),eye,0).equals(List.of(near,far)),
                "one-degree neighbors did not prefer nearer cell box");
        var highCenter=new BlockPos(0,12,5);var sideNear=new BlockPos(1,1,2);
        require(SurfaceAirCandidates.ordered(List.of(sideNear,highCenter),new Vec3d(.5,1.5,.5),0)
                .getFirst().equals(highCenter),"vertical direction entered horizontal angle priority");
        require(SurfaceAirCandidates.ordered(List.of(highCenter,near),new Vec3d(.5,1.5,.5),0)
                .getFirst().equals(near),"same horizontal column ignored three-dimensional nearest distance");
        require(Math.abs(SurfaceAirCandidates.yawOffset(new BlockPos(0,1,-5),new Vec3d(.5,1.5,.5),179)-1)<1e-9,
                "horizontal bearing failed to wrap across 180 degrees");
        require(SurfaceAirCandidates.yawOffset(new BlockPos(0,20,0),new Vec3d(.5,1.5,.5),75)==0,
                "vertical-only direction invented a horizontal deviation");
    }
    @SuppressWarnings("unchecked")
    public static void main(String[] args) throws Exception {
        sorting();System.load(args[0]);var client=new MinecraftClient();var eye=new Vec3d(.5,2.62,.5);
        Field statusField=SurfaceSensor.class.getDeclaredField("lastAirStatuses");statusField.setAccessible(true);
        var known=new HashSet<BlockPos>();int completedAt=-1;
        try(var sensor=new SurfaceSensor(128)) {
            for(int x=-2;x<=2;x++)for(int z=-2;z<=2;z++)client.world.unloaded.add(MinecraftClient.TestWorld.key(x,z));
            var unloaded=sensor.sample(client,eye,0,0,List.of());
            require(unloaded.visibleAirCells().isEmpty()&&!sensor.diagnostics().air_first_frame_unlimited(),
                    "unloaded empty frame consumed first-frame exemption");
            client.world.unloaded.clear();
            for(int x=-2;x<=2;x++)for(int z=-2;z<=2;z++)DirtyTracker.chunk(client.world,x,z,true);
            var first=sensor.sample(client,eye,0,0,List.of());
            require(sensor.diagnostics().air_first_frame_unlimited()
                    &&sensor.diagnostics().air_automatic_budget()==-1
                    &&sensor.diagnostics().air_exact_count()>128
                    &&sensor.diagnostics().air_deferred_count()==0,"first loaded view was capped");
            known.addAll(report(sensor,first.visibleAirCells()));
            Set<BlockPos> oracle;
            try(var reference=new SurfaceSensor(-1)) {
                oracle=Set.copyOf(reference.sample(new MinecraftClient(),eye,180,0,List.of()).visibleAirCells());
            }
            int previousDeferred=Integer.MAX_VALUE;
            for(int frame=1;frame<=100;frame++) {
                var result=sensor.sample(client,eye,180,0,List.of());var diagnostic=sensor.diagnostics();
                require(diagnostic.air_exact_count()<=128,"automatic exact work exceeded budget");
                require(!diagnostic.air_first_frame_unlimited(),"turning granted a new first-frame exemption");
                require(diagnostic.air_deferred_count()<=previousDeferred,"same-key pending work failed to advance");
                require(oracle.containsAll(result.visibleAirCells()),"budget path introduced an extra visible-air fact");
                Map<BlockPos,Byte> statuses=(Map<BlockPos,Byte>)statusField.get(sensor);
                require(!statuses.containsValue((byte)5),"DEFERRED entered the C completion cache");
                if(frame==1) {
                    require(diagnostic.air_limit_hit()&&diagnostic.air_deferred_count()>0
                            &&diagnostic.skipped_abs_yaw_min_degrees()!=null
                            &&diagnostic.skipped_abs_yaw_max_degrees()>=diagnostic.skipped_abs_yaw_min_degrees(),
                            "capped view lost pending angles or limit telemetry");
                    require(!statuses.containsKey(new BlockPos(0,2,-15)),"unjudged far-edge candidate was marked complete");
                }
                known.addAll(report(sensor,result.visibleAirCells()));previousDeferred=diagnostic.air_deferred_count();
                if(previousDeferred==0) { completedAt=frame;break; }
            }
            require(completedAt>1&&completedAt<=100,"central failed candidates starved the remaining view");
            require(known.containsAll(oracle),"completed budget view missed legal air from unlimited oracle");
            var complete=sensor.sample(client,eye,180,0,List.of());
            require(complete.visibleAirCells().isEmpty()&&sensor.diagnostics().visibility_compute_ns()==0
                    &&!sensor.diagnostics().air_limit_hit(),"completed same-key failures consumed a new budget");
            sensor.sample(client,new Vec3d(.51,2.62,.5),180,0,List.of());
            require(!sensor.diagnostics().visibility_reused()&&sensor.diagnostics().visibility_compute_ns()>0,
                    "pose change retained old failed C results");
            sensor.beginFrame(0);sensor.sample(client,eye,180,0,List.of());
            require(sensor.diagnostics().air_first_frame_unlimited(),"new session did not reset first-frame exemption");
        }
        try(var zero=new SurfaceSensor(0)) {
            zero.sample(client,eye,0,0,List.of());
            var target=new BlockPos(0,2,-3);var far=new BlockPos(0,2,18);
            var result=zero.sample(client,eye,180,0,List.of(target,far));
            require(zero.diagnostics().air_exact_count()==0&&zero.diagnostics().air_limit_hit(),
                    "zero automatic quota still ran exact automatic work");
            require(result.airResults().stream().anyMatch(r->r.position().equals(target)
                    &&r.status()==AirStatus.VISIBLE&&Boolean.TRUE.equals(r.lowerRegionVisible())),
                    "explicit request lost full lower evidence under zero automatic quota");
            require(result.airResults().stream().anyMatch(r->r.position().equals(far)&&r.status()==AirStatus.OUT_OF_RANGE),
                    "explicit range boundary was changed by the automatic precheck");
            require(result.visibleAirCells().isEmpty(),"deferred automatic work leaked an AIR fact");
        }
        System.out.println("SURFACE_AIR_BUDGET_OK completion_frames="+completedAt);
    }
}
