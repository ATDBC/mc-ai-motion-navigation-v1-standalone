package com.mc2p.surface;

import com.mc2p.observation.ClientBlockObservationV3;
import com.mc2p.observation.ClientBlockObservationV3.AirResult;
import com.mc2p.observation.ClientBlockObservationV3.AirStatus;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import net.minecraft.client.MinecraftClient;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Box;
import net.minecraft.util.math.Vec3d;

/** Incremental same-call surface visibility for the formal Fabric observer. */
public final class SurfaceSensor implements ClientBlockObservationV3.SurfaceProvider, AutoCloseable {
    private static final int MAX_BLOCKS = 25_000;
    private static final int MAX_BOXES = 100_000;
    private static final int MAX_STORE_RECORDS = 100_000;
    private static final int MAX_ENTITY_BOXES = 256;
    static final int DEFAULT_AUTOMATIC_AIR_BUDGET = 1152;
    private final int automaticAirBudget;
    private final boolean a1Enabled;
    private final boolean fullViewAir = Boolean.parseBoolean(
            System.getProperty("mc2p.surface.fullViewAir", "true"));
    private Object world;
    private SurfaceWorldSource source;
    private TileGeometryStore store;
    private long scene;
    private Geometry geometry;
    private Set<BlockPos> previousVisibleAir = Set.of();
    private final Set<BlockPos> reportedAir = new HashSet<>();
    private Set<BlockPos> pendingVisibleAir = Set.of();
    private VisibilityKey lastVisibilityKey;
    private VisibilityKey lastA1Key;
    private SurfaceAirCandidates.Reachability lastA1;
    private List<BlockPos> lastVisibleBlocks = List.of();
    private Map<BlockPos,Byte> lastAirStatuses = Map.of();
    private boolean hasAutomaticFrame;
    private List<AirTraceCell> latestAirTrace = List.of();
    private long latestAirTraceDecodeNs;
    private Diagnostics latestDiagnostics = Diagnostics.empty();

    public record Diagnostics(
            long block_read_ns,
            long surface_pack_ns,
            long surface_compute_ns,
            long air_query_ns,
            long block_read_count,
            int store_record_count,
            int packed_block_count,
            int packed_box_count,
            int culled_block_count,
            long halo_read_count,
            boolean cache_rebuilt,
            boolean visibility_reused,
            int air_candidate_count,
            int visible_air_count,
            int delta_air_count,
            long visibility_compute_ns,
            boolean air_limit_hit,
            int air_deferred_count,
            int air_preoccluded_count,
            int air_exact_count,
            int air_real_surface_excluded_count,
            long air_precheck_build_ns,
            long air_precheck_query_ns,
            long air_exact_auto_ns,
            long air_explicit_ns,
            Double skipped_yaw_min_degrees,
            Double skipped_yaw_max_degrees,
            Double skipped_abs_yaw_min_degrees,
            Double skipped_abs_yaw_max_degrees,
            boolean air_first_frame_unlimited,
            int air_automatic_budget,
            long air_a1_java_ns,
            long air_a1_native_ns,
            long air_work_ns,
            int air_a1_input_count,
            int air_a1_removed_count,
            int air_a1_reachable_count,
            boolean air_a1_reused) {
        static Diagnostics empty() {
            return new Diagnostics(0L, 0L, 0L, 0L, 0L, 0, 0, 0, 0, 0L, false,
                    false,0,0,0,0L,false,0,0,0,0,0L,0L,0L,0L,
                    null,null,null,null,false,-1,0L,0L,0L,0,0,0,false);
        }
    }
    private record VisibilityKey(Vec3d eye, float yaw, float pitch, Box body,
                                 Geometry geometry, Set<Long> loadedChunks) {}

    private final ByteBuffer boxes = CacheBridge.direct(MAX_BOXES * 48);
    private final ByteBuffer owners = CacheBridge.direct(MAX_BOXES * 4);
    private final ByteBuffer centers = CacheBridge.direct(MAX_BLOCKS * 24);
    private final ByteBuffer opaque = CacheBridge.direct(MAX_BLOCKS);
    private final ByteBuffer query = CacheBridge.direct(MAX_BLOCKS);
    private final ByteBuffer identities = CacheBridge.direct(MAX_BLOCKS * 16);
    private final ByteBuffer camera = CacheBridge.direct(40);
    private final ByteBuffer output = CacheBridge.direct(MAX_BLOCKS);
    private final ByteBuffer areas = CacheBridge.direct(MAX_BLOCKS * 8);
    private final ByteBuffer times = CacheBridge.direct(24);
    private final ByteBuffer stats = CacheBridge.direct(64);
    private final ByteBuffer preparation = CacheBridge.direct(64);
    private final ByteBuffer entityBoxes = CacheBridge.direct(MAX_ENTITY_BOXES * 48);
    private final ByteBuffer entityVisible = CacheBridge.direct(MAX_ENTITY_BOXES);
    private final ByteBuffer airPositions = CacheBridge.direct(SurfaceAirCandidates.CAPACITY * 12);
    private final ByteBuffer airVisible = CacheBridge.direct(SurfaceAirCandidates.CAPACITY);
    private final ByteBuffer airStats = CacheBridge.direct(64);
    private final ByteBuffer nativeAirTrace;

    record AirTraceCell(BlockPos position,int status,int decision,int precheckFailureReason) {}

    List<AirTraceCell> airTrace() { return latestAirTrace; }
    long airTraceDecodeNs() { return latestAirTraceDecodeNs; }
    SurfaceAirCandidates.Reachability airReachability() { return lastA1; }

    public SurfaceSensor() { this(DEFAULT_AUTOMATIC_AIR_BUDGET); }

    SurfaceSensor(int automaticBudget) {
        this(automaticBudget,false);
    }

    SurfaceSensor(int automaticBudget,boolean trace) {
        this(automaticBudget,trace,true);
    }

    SurfaceSensor(int automaticBudget,boolean trace,boolean a1) {
        if(automaticBudget < -1) throw new IllegalArgumentException("invalid automatic air budget");
        automaticAirBudget=automaticBudget;
        nativeAirTrace=trace ? CacheBridge.direct(SurfaceAirCandidates.CAPACITY) : null;
        a1Enabled=a1;
    }

    private static final class Geometry {
        final ArrayList<int[]> positions = new ArrayList<>();
        int boxCount;
        int culledBlockCount;
    }

    public Diagnostics diagnostics() { return latestDiagnostics; }

    @Override
    public void beginFrame(long generationId) {
        if (generationId==0L) {
            reportedAir.clear();
            previousVisibleAir=Set.of();
            pendingVisibleAir=Set.of();
            lastVisibilityKey=null;
            lastA1Key=null;lastA1=null;
            hasAutomaticFrame=false;
        }
    }

    @Override
    public void resolvedFacts(Set<BlockPos> positions) {
        reportedAir.removeAll(positions);
        var retainedPrevious=new HashSet<>(previousVisibleAir);
        retainedPrevious.removeAll(positions);
        previousVisibleAir=retainedPrevious;
        if (!java.util.Collections.disjoint(pendingVisibleAir,positions)) {
            var retainedPending=new HashSet<>(pendingVisibleAir);
            retainedPending.removeAll(positions);
            pendingVisibleAir=retainedPending;
        }
    }

    private void invalidateBlockAir(int x, int y, int z) {
        BlockPos position = new BlockPos(x, y, z);
        reportedAir.remove(position);
        if (previousVisibleAir.contains(position)) {
            var retainedPrevious = new HashSet<>(previousVisibleAir);
            retainedPrevious.remove(position);
            previousVisibleAir = Set.copyOf(retainedPrevious);
        }
        if (pendingVisibleAir.contains(position)) {
            var retainedPending = new HashSet<>(pendingVisibleAir);
            retainedPending.remove(position);
            pendingVisibleAir = Set.copyOf(retainedPending);
        }
    }

    @Override
    public void reportedAir(Set<BlockPos> positions) {
        var successful=new HashSet<>(pendingVisibleAir);
        successful.retainAll(positions);
        reportedAir.addAll(successful);
        previousVisibleAir=Set.copyOf(successful);
        pendingVisibleAir=Set.of();
    }

    @Override
    public void close() {
        DirtyTracker.clear();
        if (scene != 0) {
            CacheBridge.destroy(scene);
            scene = 0;
        }
        world = null;
        source = null;
        store = null;
        geometry = null;
        reportedAir.clear();
        previousVisibleAir=Set.of();
        pendingVisibleAir=Set.of();
        lastVisibilityKey = null;
        lastA1Key=null;lastA1=null;
        lastVisibleBlocks = List.of();
        lastAirStatuses = Map.of();
        hasAutomaticFrame=false;
    }

    private Geometry pack() {
        var result = new Geometry();
        boxes.clear(); owners.clear(); centers.clear(); opaque.clear();
        int boxCount = 0;
        store.beginSurfaceSelection();
        var selected = SurfaceGeometryCuller.select(
                store.records(), store::occludingFullCubeAt);
        result.culledBlockCount = store.records().size() - selected.size();
        for (var block : selected) {
            if (block.boxes.length == 0) continue;
            int owner = result.positions.size();
            int addedBoxes = block.boxes.length / 6;
            if (owner >= MAX_BLOCKS)
                throw new IllegalStateException("surface packed block capacity exceeded");
            if (boxCount + addedBoxes > MAX_BOXES)
                throw new IllegalStateException("surface packed box capacity exceeded");
            result.positions.add(new int[]{block.x, block.y, block.z});
            centers.putDouble(block.x + .5).putDouble(block.y + .5).putDouble(block.z + .5);
            opaque.put((byte)(block.opaque ? 1 : 0));
            for (double value : block.boxes) boxes.putDouble(value);
            for (int index = 0; index < addedBoxes; index++) {
                owners.putInt(owner);
                boxCount++;
            }
        }
        CacheBridge.update(scene, boxes, owners, boxCount, centers, opaque,
                result.positions.size(), identities, preparation);
        result.boxCount = boxCount;
        return result;
    }

    @Override
    public List<BlockPos> visible(MinecraftClient client, Vec3d eye, float yaw, float pitch) {
        return sample(client,eye,yaw,pitch,List.of()).visibleBlocks();
    }

    @Override
    public ClientBlockObservationV3.SurfaceFrame sample(
            MinecraftClient client, Vec3d eye, float yaw, float pitch,
            List<BlockPos> airCandidates) {
        if (!client.isOnThread() || client.world == null || client.player == null)
            throw new IllegalStateException("surface sampling requires client thread and body");
        latestAirTrace=List.of();
        latestAirTraceDecodeNs=0;
        if (world != client.world) {
            close();
            scene = CacheBridge.create(4);
            world = client.world;
            source = new SurfaceWorldSource(client);
            store = new TileGeometryStore(4, source, client.world.getBottomY(), client.world.getTopY());
            DirtyTracker.bind(world, new DirtyTracker.Listener() {
                public void block(int x, int y, int z) {
                    store.blockChanged(x, y, z);
                    invalidateBlockAir(x, y, z);
                }
                public void chunk(int x, int z) {
                    store.chunkChanged(x, z);
                    reportedAir.removeIf(position -> Math.floorDiv(position.getX(),16)==x
                            &&Math.floorDiv(position.getZ(),16)==z);
                    var retainedPrevious=new HashSet<>(previousVisibleAir);
                    retainedPrevious.removeIf(position -> Math.floorDiv(position.getX(),16)==x
                            &&Math.floorDiv(position.getZ(),16)==z);
                    previousVisibleAir=retainedPrevious;
                }
            });
        }
        long blockReadStarted = System.nanoTime();
        source.begin();
        store.refresh(eye.x, eye.y, eye.z);
        if (store.records().size() > MAX_STORE_RECORDS)
            throw new IllegalStateException("surface store record capacity exceeded");
        long blockReadFinished = System.nanoTime();
        boolean rebuilt = geometry == null || store.changed;
        long packStarted = System.nanoTime();
        if (rebuilt) geometry = pack();
        long packFinished = System.nanoTime();
        int count = geometry.positions.size();
        Vec3d bodyPosition=client.player.getPos();
        reportedAir.removeIf(position -> !protectedSection(position,bodyPosition)
                || !loaded(client,position));
        var retainedPrevious=new HashSet<>(previousVisibleAir);
        retainedPrevious.retainAll(reportedAir);
        previousVisibleAir=retainedPrevious;
        camera.putDouble(0, eye.x).putDouble(8, eye.y).putDouble(16, eye.z)
                .putDouble(24, -yaw).putDouble(32, pitch);
        query.clear();
        for (var position : geometry.positions) {
            double dx = Math.max(Math.max(position[0] - eye.x, eye.x - position[0] - 1), 0);
            double dy = Math.max(Math.max(position[1] - eye.y, eye.y - position[1] - 1), 0);
            double dz = Math.max(Math.max(position[2] - eye.z, eye.z - position[2] - 1), 0);
            query.put((byte)(dx * dx + dy * dy + dz * dz <= 256 ? 1 : 0));
        }
        if (airCandidates.size()>128)
            throw new IllegalStateException("surface visual-air candidate budget exceeded");
        var loadedChunks=new HashSet<Long>();
        int minChunkX=Math.floorDiv((int)Math.floor(eye.x)-17,16);
        int maxChunkX=Math.floorDiv((int)Math.floor(eye.x)+17,16);
        int minChunkZ=Math.floorDiv((int)Math.floor(eye.z)-17,16);
        int maxChunkZ=Math.floorDiv((int)Math.floor(eye.z)+17,16);
        for (int x=minChunkX;x<=maxChunkX;x++) for(int z=minChunkZ;z<=maxChunkZ;z++)
            if(client.world.getChunkManager().isChunkLoaded(x,z))
                loadedChunks.add(chunkKey(x,z));
        var visibilityKey=new VisibilityKey(eye,yaw,pitch,client.player.getBoundingBox(),
                geometry,Set.copyOf(loadedChunks));
        long a1Started=System.nanoTime();
        boolean a1Active=fullViewAir&&a1Enabled;
        boolean a1Reused=a1Active&&visibilityKey.equals(lastA1Key);
        if(a1Active&&!a1Reused) {
            lastA1=SurfaceAirCandidates.reachable(eye,yaw,pitch,
                    client.world.getBottomY(),client.world.getTopY(),
                    position -> loadedChunks.contains(chunkKey(Math.floorDiv(position.getX(),16),
                            Math.floorDiv(position.getZ(),16))),store.records());
            lastA1Key=visibilityKey;
        }
        var automaticCandidates=a1Active ? lastA1.retained() : fullViewAir ? SurfaceAirCandidates.enumerate(
                eye,yaw,pitch,client.world.getBottomY(),client.world.getTopY(),
                position -> loadedChunks.contains(chunkKey(Math.floorDiv(position.getX(),16),
                        Math.floorDiv(position.getZ(),16)))) : List.<BlockPos>of();
        long a1JavaNs=a1Active?Math.max(0L,System.nanoTime()-a1Started):0L;
        var requested = Set.copyOf(airCandidates);
        var eligibleAirCandidates = new ArrayList<BlockPos>();
        var airResults = new ArrayList<AirResult>();
        for (BlockPos position : airCandidates) {
            if (position.getY() >= client.world.getBottomY()
                    && position.getY() < client.world.getTopY()
                    && loaded(client,position))
                eligibleAirCandidates.add(position);
            else
                airResults.add(new AirResult(position,AirStatus.UNAVAILABLE));
        }
        int explicitCount=eligibleAirCandidates.size();
        var uncachedAutomatic=new ArrayList<BlockPos>();
        for(BlockPos position:automaticCandidates) if(!requested.contains(position)&&!reportedAir.contains(position))
            uncachedAutomatic.add(position);
        uncachedAutomatic=new ArrayList<>(SurfaceAirCandidates.ordered(uncachedAutomatic,eye,yaw));
        eligibleAirCandidates.addAll(uncachedAutomatic);
        if (eligibleAirCandidates.size()>SurfaceAirCandidates.CAPACITY)
            throw new IllegalStateException("complete visual-air capacity exceeded");
        boolean reused=visibilityKey.equals(lastVisibilityKey);
        var remainingAutomatic=new ArrayList<BlockPos>();
        for(var position:uncachedAutomatic)
            if(!reused||!lastAirStatuses.containsKey(position))remainingAutomatic.add(position);
        boolean firstAutomaticFrame=!hasAutomaticFrame&&!uncachedAutomatic.isEmpty();
        int frameAutomaticBudget=firstAutomaticFrame ? -1 : automaticAirBudget;
        long surfaceStarted = System.nanoTime();
        long nativeComputeNs=0L;
        int submittedCount=0;
        long preoccludedCount=0,exactCount=0,deferredCount=0,surfaceExcludedCount=0;
        long precheckBuildNs=0,precheckQueryNs=0,exactAutoNs=0,explicitNs=0;
        if (!reused || explicitCount>0 || !remainingAutomatic.isEmpty()) {
            airPositions.clear();
            var submitted=new ArrayList<>(eligibleAirCandidates.subList(0,explicitCount));
            submitted.addAll(remainingAutomatic);
            submittedCount=submitted.size();
            for (BlockPos position : submitted)
                airPositions.putInt(position.getX()).putInt(position.getY()).putInt(position.getZ());
            long nativeStarted=System.nanoTime();
            if(nativeAirTrace==null)
                CacheBridge.framePoseAirBudget(scene,camera,query,count,output,areas,times,stats,
                        airPositions,submitted.size(),explicitCount,frameAutomaticBudget,16.0,airVisible,airStats);
            else
                CacheBridge.framePoseAirBudgetTrace(scene,camera,query,count,output,areas,times,stats,
                        airPositions,submitted.size(),explicitCount,frameAutomaticBudget,16.0,airVisible,airStats,
                        nativeAirTrace);
            nativeComputeNs=Math.max(0L,System.nanoTime()-nativeStarted);
            if(nativeAirTrace!=null) {
                long decodeStarted=System.nanoTime();
                var trace=new ArrayList<AirTraceCell>(submitted.size());
                for(int index=0;index<submitted.size();index++) {
                    int code=Byte.toUnsignedInt(nativeAirTrace.get(index));
                    trace.add(new AirTraceCell(submitted.get(index),Byte.toUnsignedInt(airVisible.get(index)),
                            code&0xf0,code&0x0f));
                }
                latestAirTrace=List.copyOf(trace);
                latestAirTraceDecodeNs=Math.max(0L,System.nanoTime()-decodeStarted);
            }
            preoccludedCount=airStats.getLong(0);exactCount=airStats.getLong(8);
            deferredCount=airStats.getLong(16);surfaceExcludedCount=airStats.getLong(24);
            precheckBuildNs=airStats.getLong(32);precheckQueryNs=airStats.getLong(40);
            exactAutoNs=airStats.getLong(48);explicitNs=airStats.getLong(56);
            var statuses=reused ? new HashMap<>(lastAirStatuses) : new HashMap<BlockPos,Byte>();
            for(int index=0;index<submitted.size();index++)
                if(airVisible.get(index)!=5)statuses.put(submitted.get(index),airVisible.get(index));
            lastAirStatuses=statuses;
            var visible=new ArrayList<BlockPos>();
            for (int index = 0; index < count; index++) if (output.get(index) != 0) {
                var position = geometry.positions.get(index);
                visible.add(new BlockPos(position[0], position[1], position[2]));
            }
            lastVisibleBlocks=List.copyOf(visible);
            lastVisibilityKey=visibilityKey;
            if(firstAutomaticFrame)hasAutomaticFrame=true;
        }
        long surfaceFinished = System.nanoTime();
        var visible = lastVisibleBlocks;
        var visibleSet = new java.util.HashSet<BlockPos>(visible);
        var visualAir = new ArrayList<BlockPos>();
        var currentVisibleAir = new HashSet<BlockPos>();
        var deltaAir = new ArrayList<BlockPos>();
        Double skippedMin=null,skippedMax=null,skippedAbsMin=null,skippedAbsMax=null;
        for (int index=0;index<eligibleAirCandidates.size();index++) {
            BlockPos position=eligibleAirCandidates.get(index);
            // A real surface from this frame resolves the request as a block.
            // The hypothetical-cube projection must not also call it air.
            if (visibleSet.contains(position)) continue;
            Byte status=lastAirStatuses.get(position);
            if(status==null) {
                double angle=SurfaceAirCandidates.yawOffset(position,eye,yaw),absolute=Math.abs(angle);
                skippedMin=skippedMin==null?angle:Math.min(skippedMin,angle);
                skippedMax=skippedMax==null?angle:Math.max(skippedMax,angle);
                skippedAbsMin=skippedAbsMin==null?absolute:Math.min(skippedAbsMin,absolute);
                skippedAbsMax=skippedAbsMax==null?absolute:Math.max(skippedAbsMax,absolute);
                continue;
            }
            if (status==1 || status==4) {
                if (fullViewAir) currentVisibleAir.add(position);
                if (!requested.contains(position)) {
                    if(!previousVisibleAir.contains(position)) deltaAir.add(position);
                    continue;
                }
                visualAir.add(position);
                double dx=Math.max(Math.max(position.getX()-eye.x,eye.x-position.getX()-1),0);
                double dy=Math.max(Math.max(position.getY()-eye.y,eye.y-position.getY()-1),0);
                double dz=Math.max(Math.max(position.getZ()-eye.z,eye.z-position.getZ()-1),0);
                airResults.add(new AirResult(
                        position,AirStatus.VISIBLE,Math.sqrt(dx*dx+dy*dy+dz*dz),status==4));
            }
            else if(requested.contains(position)) airResults.add(new AirResult(
                    position,
                    status==2 ? AirStatus.OUTSIDE_VIEW
                            : status==3 ? AirStatus.OUT_OF_RANGE
                            : AirStatus.OCCLUDED));
        }
        pendingVisibleAir=currentVisibleAir;
        long nativeAirNs=nativeComputeNs==0L?0L:Math.max(0L,Math.round(times.getDouble(16)*1_000_000.0));
        latestDiagnostics = new Diagnostics(
                Math.max(0L, blockReadFinished - blockReadStarted),
                Math.max(0L, packFinished - packStarted),
                nativeComputeNs==0L ? 0L : Math.max(0L, surfaceFinished - surfaceStarted),
                nativeAirNs,
                store.reads,
                store.records().size(),
                geometry.positions.size(),
                geometry.boxCount,
                geometry.culledBlockCount,
                store.haloReads,
                rebuilt,reused,submittedCount,currentVisibleAir.size(),deltaAir.size(),
                nativeComputeNs,deferredCount>0,(int)deferredCount,(int)preoccludedCount,(int)exactCount,
                (int)surfaceExcludedCount,precheckBuildNs,precheckQueryNs,exactAutoNs,explicitNs,
                skippedMin,skippedMax,skippedAbsMin,skippedAbsMax,firstAutomaticFrame,frameAutomaticBudget,
                a1JavaNs,0L,a1JavaNs+nativeAirNs,a1Active?lastA1.input().size():0,a1Active?lastA1.removed().size():0,
                a1Active?automaticCandidates.size():0,a1Reused);
        airResults.sort(java.util.Comparator.comparingInt((AirResult result)->result.position().getX())
                .thenComparingInt(result->result.position().getY())
                .thenComparingInt(result->result.position().getZ()));
        return new ClientBlockObservationV3.SurfaceFrame(visible,visualAir,airResults,fullViewAir,deltaAir);
    }

    private static long chunkKey(int x,int z) {
        return ((long)x<<32) ^ (z & 0xffffffffL);
    }

    private static boolean loaded(MinecraftClient client,BlockPos position) {
        return client.world.getChunkManager().isChunkLoaded(
                Math.floorDiv(position.getX(),16),Math.floorDiv(position.getZ(),16));
    }

    /** Matches WorldKnowledge's 16-cube section protection around the body, radius 32. */
    private static boolean protectedSection(BlockPos position,Vec3d body) {
        double squared=sectionDistanceSquared(position.getX(),body.x)
                +sectionDistanceSquared(position.getY(),body.y)
                +sectionDistanceSquared(position.getZ(),body.z);
        return squared<=32.0*32.0;
    }

    private static double sectionDistanceSquared(int coordinate,double center) {
        int minimum=Math.floorDiv(coordinate,16)*16;
        double distance=Math.max(Math.max(minimum-center,center-minimum-16),0);
        return distance*distance;
    }

    @Override
    public boolean[] visibleBoxes(
            MinecraftClient client, Vec3d eye, float yaw, float pitch, List<Box> candidates) {
        if (!client.isOnThread() || client.world == null || client.player == null)
            throw new IllegalStateException("surface entity sampling requires client thread and body");
        if (world != client.world || scene == 0 || geometry == null)
            throw new IllegalStateException("surface block frame must precede entity sampling");
        if (candidates.size() > MAX_ENTITY_BOXES)
            throw new IllegalStateException("surface entity candidate budget exceeded");
        camera.putDouble(0, eye.x).putDouble(8, eye.y).putDouble(16, eye.z)
                .putDouble(24, -yaw).putDouble(32, pitch);
        entityBoxes.clear();
        for (Box box : candidates) {
            entityBoxes.putDouble(box.minX).putDouble(box.minY).putDouble(box.minZ)
                    .putDouble(box.maxX).putDouble(box.maxY).putDouble(box.maxZ);
        }
        CacheBridge.visibleBoxes(
                scene,camera,entityBoxes,candidates.size(),16.0,entityVisible);
        boolean[] result = new boolean[candidates.size()];
        for (int index = 0; index < result.length; index++)
            result[index] = entityVisible.get(index) != 0;
        return result;
    }
}
