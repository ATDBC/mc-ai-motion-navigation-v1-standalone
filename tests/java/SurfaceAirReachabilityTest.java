package com.mc2p.surface;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Vec3d;

/** Cached physical shape/occlusion facts own the seal; unknown space remains open. */
public final class SurfaceAirReachabilityTest {
    static void require(boolean value,String message) { if(!value)throw new AssertionError(message); }
    static TileGeometryStore.Record record(int x,int y,int z,String id,boolean full,boolean occludes,double[] boxes) {
        return new TileGeometryStore.Record(x,y,z,id,id,occludes,false,full&&occludes,boxes);
    }
    static TileGeometryStore.Record full(int x,int y,int z,String id,boolean occludes) {
        return record(x,y,z,id,true,occludes,new double[]{x,y,z,x+1,y+1,z+1});
    }
    public static void main(String[] args) {
        var eye=new Vec3d(.5,2.62,.5);var hole=new BlockPos(0,2,4);var behind=new BlockPos(0,2,8);
        var wall=new HashMap<BlockPos,TileGeometryStore.Record>();
        for(int x=-17;x<=17;x++)for(int y=-17;y<=20;y++)wall.put(new BlockPos(x,y,4),full(x,y,4,"minecraft:stone",true));
        var sealed=SurfaceAirCandidates.reachable(eye,0,0,-64,320,p->true,wall.values());
        require(sealed.input().contains(behind)&&!sealed.retained().contains(behind),"solid wall failed to seal its hidden component");
        require(sealed.input().size()==sealed.retained().size()+sealed.removed().size(),"loaded candidate partition is incomplete");
        wall.remove(hole);
        require(SurfaceAirCandidates.reachable(eye,0,0,-64,320,p->true,wall.values()).retained().contains(behind),"one-cell opening was sealed");
        wall.put(hole,full(0,2,4,"minecraft:glass",false));
        require(SurfaceAirCandidates.reachable(eye,0,0,-64,320,p->true,wall.values()).retained().contains(behind),"existing glass occlusion rule was tightened");
        wall.put(hole,full(0,2,4,"minecraft:oak_leaves",true));
        require(!SurfaceAirCandidates.reachable(eye,0,0,-64,320,p->true,wall.values()).retained().contains(behind),"full occluding leaves ignored the existing seal rule");
        wall.put(hole,record(0,2,4,"minecraft:stone_slab",false,true,new double[]{0,2,4,1,2.5,5}));
        require(SurfaceAirCandidates.reachable(eye,0,0,-64,320,p->true,wall.values()).retained().contains(behind),"partial slab shape sealed a whole cell");
        wall.put(hole,record(0,2,4,"minecraft:oak_fence",false,true,new double[]{.375,2,4.375,.625,3.5,4.625}));
        require(SurfaceAirCandidates.reachable(eye,0,0,-64,320,p->true,wall.values()).retained().contains(behind),"partial fence shape sealed a whole cell");
        wall.put(hole,full(0,2,4,"minecraft:stone",true));
        var unavailable=SurfaceAirCandidates.reachable(eye,0,0,-64,320,p->!p.equals(hole),wall.values());
        require(unavailable.retained().contains(behind)&&!unavailable.input().contains(hole),"unloaded cell sealed an unknown passage or leaked into output");
        var neighbors=new ArrayList<TileGeometryStore.Record>();
        for(int[] d:new int[][]{{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}})
            neighbors.add(full(d[0],2+d[1],d[2],"minecraft:stone",true));
        require(SurfaceAirCandidates.reachable(eye,0,0,-64,320,p->true,neighbors).retained()
                .contains(new BlockPos(1,3,1)),"flood lost 26-neighbor diagonal reachability");
        var outsideHeight=new ArrayList<TileGeometryStore.Record>();
        for(int x=-17;x<=17;x++)for(int z=-17;z<=17;z++)outsideHeight.add(full(x,320,z,"minecraft:stone",true));
        var above=SurfaceAirCandidates.reachable(new Vec3d(.5,321.62,.5),0,80,-64,320,p->true,outsideHeight);
        require(!above.input().isEmpty()&&above.removed().isEmpty()
                &&above.retained().contains(new BlockPos(0,318,2)),"world-height clipping lost an outside eye or sealed unknown height");
        System.out.println("SURFACE_AIR_REACHABILITY_OK");
    }
}
