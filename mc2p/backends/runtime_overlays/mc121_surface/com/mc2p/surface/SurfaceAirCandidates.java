package com.mc2p.surface;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.Collection;
import java.util.List;
import java.util.function.Predicate;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Vec3d;

/** Conservative cell-box intersection with the formal 16-block, 120 degree view. */
public final class SurfaceAirCandidates {
    public static final int CAPACITY = 34 * 34 * 34 + 128;
    private SurfaceAirCandidates() {}

    static final class Reachability {
        private final List<BlockPos> input,retained,removed;
        private final byte[] mask;
        private final int minX,minY,minZ;
        Reachability(List<BlockPos> input,List<BlockPos> retained,List<BlockPos> removed,
                     byte[] mask,int minX,int minY,int minZ) {
            this.input=List.copyOf(input);this.retained=List.copyOf(retained);this.removed=List.copyOf(removed);
            this.mask=mask;this.minX=minX;this.minY=minY;this.minZ=minZ;
        }
        List<BlockPos> input() { return input; }
        List<BlockPos> retained() { return retained; }
        List<BlockPos> removed() { return removed; }
        boolean isReachable(BlockPos position) {
            int x=position.getX()-minX,y=position.getY()-minY,z=position.getZ()-minZ;
            return x>=0&&x<35&&y>=0&&y<35&&z>=0&&z<35&&(mask[(x*35+y)*35+z]&8)!=0;
        }
    }

    /** Unknown cells are traversable; only cached loaded full occluders seal the graph. */
    static Reachability reachable(Vec3d eye,float yaw,float pitch,int bottom,int top,
            Predicate<BlockPos> loaded,Collection<TileGeometryStore.Record> records) {
        int minX=(int)Math.floor(eye.x)-17,minY=(int)Math.floor(eye.y)-17,minZ=(int)Math.floor(eye.z)-17;
        var domain=enumerate(eye,yaw,pitch,minY,minY+35,position->true);
        byte[] mask=new byte[35*35*35];
        var input=new ArrayList<BlockPos>();
        for(var position:domain) {
            int index=((position.getX()-minX)*35+position.getY()-minY)*35+position.getZ()-minZ;
            mask[index]=1;
            if(position.getY()>=bottom&&position.getY()<top&&loaded.test(position)) {
                mask[index]|=2;input.add(position);
            }
        }
        for(var record:records) {
            if(!record.occludingFullCube)continue;
            int x=record.x-minX,y=record.y-minY,z=record.z-minZ;
            if(x<0||x>=35||y<0||y>=35||z<0||z>=35)continue;
            int index=(x*35+y)*35+z;
            if((mask[index]&3)==3)mask[index]|=4;
        }
        int[] queue=new int[domain.size()];int head=0,tail=0;
        int seed=(17*35+17)*35+17;
        if((mask[seed]&1)!=0) {mask[seed]|=8;queue[tail++]=seed;}
        while(head<tail) {
            int index=queue[head++],x=index/(35*35),y=index/35%35,z=index%35;
            for(int dx=-1;dx<=1;dx++) {
                int nx=x+dx;if(nx<0||nx>=35)continue;
                for(int dy=-1;dy<=1;dy++) {
                    int ny=y+dy;if(ny<0||ny>=35)continue;
                    for(int dz=-1;dz<=1;dz++) {
                        int nz=z+dz;if(nz<0||nz>=35)continue;
                        int neighbor=(nx*35+ny)*35+nz;
                        if((mask[neighbor]&13)!=1)continue;
                        mask[neighbor]|=8;queue[tail++]=neighbor;
                    }
                }
            }
        }
        var retained=new ArrayList<BlockPos>();var removed=new ArrayList<BlockPos>();
        for(var position:input) {
            int index=((position.getX()-minX)*35+position.getY()-minY)*35+position.getZ()-minZ;
            ((mask[index]&8)!=0?retained:removed).add(position);
        }
        return new Reachability(input,retained,removed,mask,minX,minY,minZ);
    }

    private record Ranked(BlockPos position,int angleBucket,double distanceSquared) {}

    /** Horizontal bearing only; one-degree neighbors prefer the nearer cell box. */
    public static List<BlockPos> ordered(List<BlockPos> positions,Vec3d eye,float yaw) {
        var ranked=new ArrayList<Ranked>(positions.size());
        for(var position:positions) ranked.add(new Ranked(position,
                (int)Math.floor(Math.abs(yawOffset(position,eye,yaw))),distanceSquared(position,eye)));
        ranked.sort(Comparator.comparingInt(Ranked::angleBucket)
                .thenComparingDouble(Ranked::distanceSquared)
                .thenComparingInt(row->row.position().getX())
                .thenComparingInt(row->row.position().getY())
                .thenComparingInt(row->row.position().getZ()));
        return ranked.stream().map(Ranked::position).toList();
    }

    public static double yawOffset(BlockPos position,Vec3d eye,float yaw) {
        double dx=position.getX()+.5-eye.x,dz=position.getZ()+.5-eye.z;
        if(dx==0&&dz==0)return 0;
        double offset=Math.toDegrees(Math.atan2(-dx,dz))-yaw;
        return offset-360.0*Math.floor((offset+180.0)/360.0);
    }

    private static double distanceSquared(BlockPos position,Vec3d eye) {
        double dx=Math.max(Math.max(position.getX()-eye.x,eye.x-position.getX()-1),0);
        double dy=Math.max(Math.max(position.getY()-eye.y,eye.y-position.getY()-1),0);
        double dz=Math.max(Math.max(position.getZ()-eye.z,eye.z-position.getZ()-1),0);
        return dx*dx+dy*dy+dz*dz;
    }

    public static List<BlockPos> enumerate(Vec3d eye, float yaw, float pitch,
            int bottom, int top, Predicate<BlockPos> loaded) {
        double y=Math.toRadians(-yaw), p=Math.toRadians(pitch), co=Math.cos(y), si=Math.sin(y);
        double cp=Math.cos(p), sp=Math.sin(p), tangent=Math.sqrt(3.0);
        double[] right={co,0,-si}, up={si*sp,cp,co*sp}, forward={si*cp,-sp,co*cp};
        var planes=new double[5][3];
        for (int axis=0;axis<3;axis++) {
            planes[0][axis]=forward[axis];
            planes[1][axis]=tangent*forward[axis]+right[axis];
            planes[2][axis]=tangent*forward[axis]-right[axis];
            planes[3][axis]=tangent*forward[axis]+up[axis];
            planes[4][axis]=tangent*forward[axis]-up[axis];
        }
        var result=new ArrayList<BlockPos>();
        int minX=(int)Math.floor(eye.x)-17, minY=Math.max(bottom,(int)Math.floor(eye.y)-17);
        int minZ=(int)Math.floor(eye.z)-17;
        for (int x=minX;x<minX+35;x++) for (int yy=minY;yy<=Math.min(top-1,(int)Math.floor(eye.y)+17);yy++)
            for (int z=minZ;z<minZ+35;z++) {
                double dx=Math.max(Math.max(x-eye.x,eye.x-x-1),0);
                double dy=Math.max(Math.max(yy-eye.y,eye.y-yy-1),0);
                double dz=Math.max(Math.max(z-eye.z,eye.z-z-1),0);
                if (dx*dx+dy*dy+dz*dz>256.0) continue;
                double cx=x+.5-eye.x,cy=yy+.5-eye.y,cz=z+.5-eye.z;
                boolean outside=false;
                for (var plane:planes) if (plane[0]*cx+plane[1]*cy+plane[2]*cz
                        +.5*(Math.abs(plane[0])+Math.abs(plane[1])+Math.abs(plane[2])) < -1e-12) {
                    outside=true; break;
                }
                if (outside) continue;
                var position=new BlockPos(x,yy,z);
                if (loaded.test(position)) result.add(position);
            }
        return result;
    }
}
