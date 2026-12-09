// Continuous surface geometry, derived from the frozen 2026-09-11 reference.
// Modes 0-2 retain reference behavior; 3 is boolean-only, 4 retains full areas.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <tuple>
#include <vector>
#include "clipper2/clipper.engine.h"
using Clipper2Lib::Paths64; using Clipper2Lib::Path64; using Clipper2Lib::Point64; using Clipper2Lib::Clipper64; using Clipper2Lib::ClipType; using Clipper2Lib::FillRule; using Clipper2Lib::Area; using Clipper2Lib::PointInPolygon; using Clipper2Lib::PointInPolygonResult;
using Clock=std::chrono::steady_clock;using V=std::array<double,3>;using P=std::array<double,2>;using Box=std::array<double,6>;using Rect=std::array<double,4>;using Poly=std::vector<P>;
constexpr double SCALE=1e12,S=0.5773502691896257645,EPS=1e-12;
// Roughly one pixel in the normalized 854x480 diagnostic viewport.  EPS is
// only for numerical stability; it is too small to prove useful visibility.
constexpr double AIR_VISIBLE_AREA=1e-5;
// A complete 16-block view fits in a 34-cell cube, plus explicit requests.
constexpr int MAX_AIR_CANDIDATES=34*34*34+128;
static double ms(Clock::time_point a,Clock::time_point b){return std::chrono::duration<double,std::milli>(b-a).count();}
[[maybe_unused]] static double cross(P a,P b,P c){return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);}
static double area(const Poly& p){double a=0;for(size_t i=0;i<p.size();++i){auto x=p[i],y=p[(i+1)%p.size()];a+=x[0]*y[1]-x[1]*y[0];}return a*.5;}
static Poly halfplane(const Poly& p,double a,double b,double c){
 if(p.empty())return {};Poly out;P prev=p.back();double dp=a*prev[0]+b*prev[1]+c;
 for(P cur:p){double dc=a*cur[0]+b*cur[1]+c;if((dp>=0)!=(dc>=0)){double t=dp/(dp-dc);out.push_back({prev[0]+t*(cur[0]-prev[0]),prev[1]+t*(cur[1]-prev[1])});}if(dc>=0)out.push_back(cur);prev=cur;dp=dc;}return out;
}
static Paths64 boolean_op(const Paths64& subject,const Paths64& clip,ClipType type){
 if(subject.empty())return {};Clipper64 c;c.PreserveCollinear(false);c.AddSubject(subject);if(!clip.empty())c.AddClip(clip);Paths64 result;c.Execute(type,FillRule::NonZero,result);return result;
}
static Path64 quantize(const Poly& p){Path64 r;for(P a:p)r.emplace_back(int64_t(std::llround(a[0]*SCALE)),int64_t(std::llround(a[1]*SCALE)));if(Area(r)<0)std::reverse(r.begin(),r.end());return r;}
static Rect bounds(const Poly& p){Rect r={1e30,1e30,-1e30,-1e30};for(P a:p){r[0]=std::min(r[0],a[0]);r[1]=std::min(r[1],a[1]);r[2]=std::max(r[2],a[0]);r[3]=std::max(r[3],a[1]);}return r;}
static bool overlaps(Rect a,Rect b){return std::max(a[0],b[0])<std::min(a[2],b[2])-EPS&&std::max(a[1],b[1])<std::min(a[3],b[3])-EPS;}
static std::vector<Rect> subtract_rect(Rect a,Rect b){
 double x0=std::max(a[0],b[0]),y0=std::max(a[1],b[1]),x1=std::min(a[2],b[2]),y1=std::min(a[3],b[3]);if(x1<=x0||y1<=y0)return {a};std::vector<Rect> out;
 if(a[0]<x0)out.push_back({a[0],a[1],x0,a[3]});if(x1<a[2])out.push_back({x1,a[1],a[2],a[3]});if(a[1]<y0)out.push_back({x0,a[1],x1,y0});if(y1<a[3])out.push_back({x0,y1,x1,a[3]});return out;
}
struct Face{int owner,axis,sign;double coord;Rect uv;};
struct Scene{std::vector<Box> boxes;std::vector<int> owner,query;std::vector<V> centers;std::vector<unsigned char> opaque;std::vector<Face> faces;double prep[5]={};};
struct Projected{int owner,face;Poly p;Path64 path;Rect rect;V inv;};
struct ProjectedFaceIndex {
 static constexpr int EDGE=32;
 std::array<std::vector<int>,EDGE*EDGE> bins;
 mutable std::vector<uint64_t> seen;
 mutable std::vector<int> selected;
 mutable uint64_t sequence=0;
 static int cell(double value){return std::clamp(int(std::floor((value+1)*EDGE*.5)),0,EDGE-1);}
 void build(const std::vector<Projected>& faces,const std::vector<unsigned char>& opaque){
  seen.resize(faces.size());
  for(int i=0;i<int(faces.size());++i){const auto& f=faces[i];if(!opaque[f.owner])continue;
   for(int y=cell(f.rect[1]);y<=cell(f.rect[3]);++y)for(int x=cell(f.rect[0]);x<=cell(f.rect[2]);++x)bins[y*EDGE+x].push_back(i);
  }
 }
 const std::vector<int>& candidates(const Rect& rect)const{
  selected.clear();++sequence;
  for(int y=cell(rect[1]);y<=cell(rect[3]);++y)for(int x=cell(rect[0]);x<=cell(rect[2]);++x)
   for(int face:bins[y*EDGE+x])if(seen[face]!=sequence){seen[face]=sequence;selected.push_back(face);}
  // Preserve the original face order supplied to depth clipping and Clipper.
  std::sort(selected.begin(),selected.end());return selected;
 }
};
// Each finite tile is fully covered by opaque faces. Its value bounds every
// contributing face's farthest camera depth over the complete covered domain.
struct OcclusionTiles {
 static constexpr int EDGE=128;
 static constexpr double MARGIN=1e-9;
 std::vector<double> farDepth;
 OcclusionTiles():farDepth(EDGE*EDGE,1e30){}
 static int cell(double value){return std::clamp(int(std::floor((value+1)*EDGE*.5)),0,EDGE-1);}
 void build(const std::vector<Projected>& faces,const std::vector<unsigned char>& opaque,const ProjectedFaceIndex& index,const std::vector<unsigned char>& needed){
  for(const auto& face:faces){if(!opaque[face.owner])continue;
   for(int y=cell(face.rect[1]);y<=cell(face.rect[3]);++y)for(int x=cell(face.rect[0]);x<=cell(face.rect[2]);++x){
    double x0=-1.+2.*x/EDGE,y0=-1.+2.*y/EDGE;
    std::array<P,4> corners={P{x0,y0},P{x0+2./EDGE,y0},P{x0+2./EDGE,y0+2./EDGE},P{x0,y0+2./EDGE}};
    bool inside=true;double minimumInverse=1e30;
    for(P corner:corners){
     for(size_t j=0;j<face.p.size();++j){P a=face.p[j],b=face.p[(j+1)%face.p.size()];
      if(cross(a,b,corner)<=MARGIN*std::hypot(b[0]-a[0],b[1]-a[1])){inside=false;break;}}
     if(!inside)break;
     minimumInverse=std::min(minimumInverse,face.inv[0]*corner[0]+face.inv[1]*corner[1]+face.inv[2]);
    }
    if(inside&&minimumInverse>MARGIN)farDepth[y*EDGE+x]=std::min(farDepth[y*EDGE+x],1./minimumInverse);
   }
  }
  // Reuse the exact quantized face paths without shrinking each face: adjacent
  // opaque faces can jointly cover a tile even when neither covers it alone.
  std::vector<double> faceDepth(faces.size(),1e30);
  for(size_t i=0;i<faces.size();++i){const auto& face=faces[i];if(!opaque[face.owner])continue;
   double minimumInverse=1e30;
   for(const auto& p:face.path)minimumInverse=std::min(minimumInverse,face.inv[0]*(p.x/SCALE)+face.inv[1]*(p.y/SCALE)+face.inv[2]);
   // Reciprocal depth is affine, so its vertex minimum bounds the complete
   // quantized polygon. An invalid or near-zero denominator stays uncertain.
   if(minimumInverse>MARGIN&&std::isfinite(minimumInverse))faceDepth[i]=1./minimumInverse;
  }
  for(int y=0;y<EDGE;++y)for(int x=0;x<EDGE;++x){
   int tile=y*EDGE+x;if(!needed[tile]||farDepth[tile]<1e30)continue;
   double x0=-1.+2.*x/EDGE,y0=-1.+2.*y/EDGE,x1=x0+2./EDGE,y1=y0+2./EDGE;
   Rect rect={x0-MARGIN,y0-MARGIN,x1+MARGIN,y1+MARGIN};Paths64 paths;double maximumDepth=0;
   for(int i:index.candidates(rect)){const auto& face=faces[i];
    if(faceDepth[i]>=1e30||face.rect[2]<rect[0]||face.rect[3]<rect[1]||face.rect[0]>rect[2]||face.rect[1]>rect[3])continue;
    paths.push_back(face.path);maximumDepth=std::max(maximumDepth,faceDepth[i]);
   }
   if(paths.empty())continue;
   Path64 boundary=quantize(Poly{{x0,y0},{x1,y0},{x1,y1},{x0,y1}});
   if(boolean_op({boundary},paths,ClipType::Difference).empty())farDepth[tile]=std::min(farDepth[tile],maximumDepth);
  }
 }
};
struct View{std::vector<Projected> faces;ProjectedFaceIndex airIndex;std::vector<Paths64> silhouettes;std::vector<Rect> rects;std::vector<double> z,dist;V eye,right,up,forward;double* airProfile=nullptr;};
static void orient(View& v,const double* cam,double pitch){
 v.eye={cam[0],cam[1],cam[2]};double yaw=cam[3]*3.14159265358979323846/180.,p=pitch*3.14159265358979323846/180.;double co=cos(yaw),si=sin(yaw),cp=cos(p),sp=sin(p);
 v.right={co,0,-si};v.up={si*sp,cp,co*sp};v.forward={si*cp,-sp,co*cp};
}
static V worldpoint(const Face& f,double u,double v){V p={};p[f.axis]=f.coord;p[(f.axis+1)%3]=u;p[(f.axis+2)%3]=v;return p;}
static V camera(V p,const View& v){V out={};for(int i=0;i<3;i++){double d=p[i]-v.eye[i];out[0]+=v.right[i]*d;out[1]+=v.up[i]*d;out[2]+=v.forward[i]*d;}return out;}
static Poly project_face(const Face& f,const View& v);
static bool cell_precheck_bounds(const View& view,int x,int y,int z,double maxDistance,Rect& rect,double& nearestDepth){
 Box box={double(x),double(y),double(z),double(x+1),double(y+1),double(z+1)};
 double distanceSquared=0;
 for(int axis=0;axis<3;++axis){double delta=std::clamp(view.eye[axis],box[axis],box[axis+3])-view.eye[axis];distanceSquared+=delta*delta;}
 // Range precedes occlusion in the exact classifier. Preserve that ordering.
 if(distanceSquared>maxDistance*maxDistance+EPS)return false;
 rect={1e30,1e30,-1e30,-1e30};nearestDepth=1e30;
 for(int dx:{0,1})for(int dy:{0,1})for(int dz:{0,1}){
  V point=camera({double(x+dx),double(y+dy),double(z+dz)},view);
  // Near-plane intersections use the exact clipped-face implementation.
  if(point[2]<=.01+OcclusionTiles::MARGIN)return false;
  nearestDepth=std::min(nearestDepth,point[2]);
  double px=point[0]*S/point[2],py=point[1]*S/point[2];
  rect[0]=std::min(rect[0],px);rect[1]=std::min(rect[1],py);rect[2]=std::max(rect[2],px);rect[3]=std::max(rect[3],py);
 }
 if(rect[0]>=1||rect[1]>=1||rect[2]<=-1||rect[3]<=-1)return false;
 rect[0]=std::max(-1.,rect[0]-OcclusionTiles::MARGIN);rect[1]=std::max(-1.,rect[1]-OcclusionTiles::MARGIN);
 rect[2]=std::min(1.,rect[2]+OcclusionTiles::MARGIN);rect[3]=std::min(1.,rect[3]+OcclusionTiles::MARGIN);
 return true;
}
static bool conservatively_occluded(const OcclusionTiles& tiles,const View& view,int x,int y,int z,double maxDistance){
 Rect rect;double nearestDepth;
 if(!cell_precheck_bounds(view,x,y,z,maxDistance,rect,nearestDepth))return false;
 for(int row=OcclusionTiles::cell(rect[1]);row<=OcclusionTiles::cell(rect[3]);++row)
  for(int col=OcclusionTiles::cell(rect[0]);col<=OcclusionTiles::cell(rect[2]);++col)
   if(!(nearestDepth>tiles.farDepth[row*OcclusionTiles::EDGE+col]+1e-7))return false;
 // A bounding rectangle can touch a frustum corner without any actual face
 // surviving its clipping. Only the original projected-face test proves view.
 Box box={double(x),double(y),double(z),double(x+1),double(y+1),double(z+1)};
 for(int axis=0;axis<3;++axis)for(int sign:{-1,1}){int u=(axis+1)%3,w=(axis+2)%3;
  Face face={-1,axis,sign,box[axis+(sign>0?3:0)],{box[u],box[w],box[u+3],box[w+3]}};
  if(area(project_face(face,view))>EPS)return true;
 }
 return false;
}
static Poly project_face(const Face& f,const View& v){
 if((v.eye[f.axis]-f.coord)*f.sign<=EPS)return {};
 std::vector<V> a;for(P p:Poly{{f.uv[0],f.uv[1]},{f.uv[2],f.uv[1]},{f.uv[2],f.uv[3]},{f.uv[0],f.uv[3]}})a.push_back(camera(worldpoint(f,p[0],p[1]),v));
 std::vector<V> b;V prev=a.back();for(V cur:a){if((prev[2]>=.01)!=(cur[2]>=.01)){double t=(.01-prev[2])/(cur[2]-prev[2]);b.push_back({prev[0]+t*(cur[0]-prev[0]),prev[1]+t*(cur[1]-prev[1]),.01});}if(cur[2]>=.01)b.push_back(cur);prev=cur;}
 Poly p;for(V q:b)p.push_back({q[0]*S/q[2],q[1]*S/q[2]});if(area(p)<0)std::reverse(p.begin(),p.end());
 p=halfplane(p,1,0,1);p=halfplane(p,-1,0,1);p=halfplane(p,0,1,1);p=halfplane(p,0,-1,1);return p;
}
// Trace-only explanation of an uncertain precheck. Inspect every covered tile
// so a later gap takes priority over an earlier insufficient-depth tile.
// 1 missing tile, 2 depth, 3 range, 4 outside view, 5 near plane.
static unsigned char precheck_diagnostic_reason(const OcclusionTiles& tiles,const View& view,int x,int y,int z,double maxDistance){
 Box box={double(x),double(y),double(z),double(x+1),double(y+1),double(z+1)};
 double distanceSquared=0;
 for(int axis=0;axis<3;++axis){double delta=std::clamp(view.eye[axis],box[axis],box[axis+3])-view.eye[axis];distanceSquared+=delta*delta;}
 if(distanceSquared>maxDistance*maxDistance+EPS)return 3;
 Rect rect={1e30,1e30,-1e30,-1e30};double nearestDepth=1e30;
 for(int dx:{0,1})for(int dy:{0,1})for(int dz:{0,1}){
  V point=camera({double(x+dx),double(y+dy),double(z+dz)},view);
  if(point[2]<=.01+OcclusionTiles::MARGIN)return 5;
  nearestDepth=std::min(nearestDepth,point[2]);
  double px=point[0]*S/point[2],py=point[1]*S/point[2];
  rect[0]=std::min(rect[0],px);rect[1]=std::min(rect[1],py);rect[2]=std::max(rect[2],px);rect[3]=std::max(rect[3],py);
 }
 bool intersectsView=false;
 for(int axis=0;axis<3&&!intersectsView;++axis)for(int sign:{-1,1}){int u=(axis+1)%3,w=(axis+2)%3;
  Face face={-1,axis,sign,box[axis+(sign>0?3:0)],{box[u],box[w],box[u+3],box[w+3]}};
  if(area(project_face(face,view))>EPS){intersectsView=true;break;}
 }
 if(!intersectsView)return 4;
 rect[0]=std::max(-1.,rect[0]-OcclusionTiles::MARGIN);rect[1]=std::max(-1.,rect[1]-OcclusionTiles::MARGIN);
 rect[2]=std::min(1.,rect[2]+OcclusionTiles::MARGIN);rect[3]=std::min(1.,rect[3]+OcclusionTiles::MARGIN);
 bool missing=false,depth=false;
 for(int row=OcclusionTiles::cell(rect[1]);row<=OcclusionTiles::cell(rect[3]);++row)
  for(int col=OcclusionTiles::cell(rect[0]);col<=OcclusionTiles::cell(rect[2]);++col){
   double far=tiles.farDepth[row*OcclusionTiles::EDGE+col];
   missing=missing||far==1e30;depth=depth||!(nearestDepth>far+1e-7);
  }
 return missing?1:(depth?2:0);
}
static V coefficients(const Face& f,const View& v){double d=f.coord-v.eye[f.axis];return {v.right[f.axis]/S/d,v.up[f.axis]/S/d,v.forward[f.axis]/d};}
static V unproject(P p,const Projected& f,const View& v){double z=1/(f.inv[0]*p[0]+f.inv[1]*p[1]+f.inv[2]),x=p[0]*z/S,y=p[1]*z/S;V out=v.eye;for(int i=0;i<3;i++)out[i]+=v.right[i]*x+v.up[i]*y+v.forward[i]*z;return out;}
static double sqdist(V a,V b){double d=0;for(int k=0;k<3;++k)d+=(a[k]-b[k])*(a[k]-b[k]);return d;}
static double segdist(V p,V a,V b){double num=0,den=0;for(int k=0;k<3;++k){num+=(p[k]-a[k])*(b[k]-a[k]);den+=(b[k]-a[k])*(b[k]-a[k]);}double t=den>0?std::clamp(num/den,0.,1.):0.;V q;for(int k=0;k<3;++k)q[k]=a[k]+t*(b[k]-a[k]);return sqdist(p,q);}
static bool in_range(const Paths64& paths,const Projected& pf,const Face& f,const View& v,double limitSquared){
 double total=0;for(auto& p:paths)total+=Area(p)/(SCALE*SCALE);if(total<=EPS)return false;
 for(auto& p:paths)for(size_t i=0;i<p.size();++i){auto a=p[i],b=p[(i+1)%p.size()];if(segdist(v.eye,unproject({a.x/SCALE,a.y/SCALE},pf,v),unproject({b.x/SCALE,b.y/SCALE},pf,v))<limitSquared-1e-10)return true;}
 // If the perpendicular foot is inside the filled region, it can be closer than
 // every boundary segment. Hole orientation is preserved by Clipper NonZero.
 V foot=v.eye;foot[f.axis]=f.coord;V c=camera(foot,v);if(c[2]<=.01)return false;
 Point64 p(int64_t(std::llround(c[0]*S/c[2]*SCALE)),int64_t(std::llround(c[1]*S/c[2]*SCALE)));int winding=0;
 for(auto& poly:paths){auto loc=PointInPolygon(p,poly);if(loc==PointInPolygonResult::IsOn)return sqdist(foot,v.eye)<limitSquared-1e-10;if(loc==PointInPolygonResult::IsInside)winding+=Area(poly)>0?1:-1;}
 return winding!=0&&sqdist(foot,v.eye)<limitSquared-1e-10;
}
// 0: the candidate intersects the current view but is fully occluded;
// 1: a useful projected region is visible inside the range;
// 2: outside view; 3: outside range; 4: visible and the bottom quarter is exposed.
static unsigned char cell_visibility_status(const Scene& scene,const View& view,int x,int y,int z,double maxDistance,bool lowerEvidence=true){
 Box box={double(x),double(y),double(z),double(x+1),double(y+1),double(z+1)};V nearest;
 for(int axis=0;axis<3;++axis)nearest[axis]=std::clamp(view.eye[axis],box[axis],box[axis+3]);
 double limitSquared=maxDistance*maxDistance;if(sqdist(nearest,view.eye)>limitSquared+EPS)return 3;
 bool intersectsView=false,visibleBeyondRange=false,visibleInsideRange=false,lowerRegionVisible=false;
 for(int axis=0;axis<3;++axis)for(int sign:{-1,1}){int u=(axis+1)%3,w=(axis+2)%3;
  Face face={-1,axis,sign,box[axis+(sign>0?3:0)],{box[u],box[w],box[u+3],box[w+3]}};Poly p=project_face(face,view);if(area(p)<=EPS)continue;intersectsView=true;
  Projected query={-1,-1,p,quantize(p),bounds(p),coefficients(face,view)};Paths64 cutters;
  const auto& candidates=view.airIndex.candidates(query.rect);if(view.airProfile){view.airProfile[4]+=candidates.size();view.airProfile[7]++;}
  for(int index:candidates){const auto& blocker=view.faces[index];if(!scene.opaque[blocker.owner]||!overlaps(query.rect,blocker.rect))continue;if(view.airProfile)view.airProfile[5]++;V d={blocker.inv[0]-query.inv[0],blocker.inv[1]-query.inv[1],blocker.inv[2]-query.inv[2]};if(std::abs(d[0])+std::abs(d[1])+std::abs(d[2])<1e-12)continue;Poly closer=halfplane(blocker.p,d[0],d[1],d[2]);if(area(closer)>EPS)cutters.push_back(quantize(closer));}
  if(view.airProfile&&!cutters.empty())view.airProfile[6]++;
  Paths64 result=cutters.empty()?Paths64{query.path}:boolean_op({query.path},cutters,ClipType::Difference);double visible=0;for(auto& path:result)visible+=Area(path)/(SCALE*SCALE);if(visible>AIR_VISIBLE_AREA){if(in_range(result,query,face,view,limitSquared)){if(!lowerEvidence)return 1;visibleInsideRange=true;for(const auto& path:result)for(const auto& point:path)if(unproject({point.x/SCALE,point.y/SCALE},query,view)[1]<=double(y)+.25+EPS)lowerRegionVisible=true;}else visibleBeyondRange=true;}
 }
 return visibleInsideRange?(lowerRegionVisible?4:1):(visibleBeyondRange?3:(intersectsView?0:2));
}
extern "C" {
__declspec(dllexport) void* center_create(const double* boxes,const int* owners,int nb,const double* centers,const unsigned char* opaque,const int* query,int no,int trim,double* stats){
 auto start=Clock::now();Scene* s=new Scene;s->boxes.resize(nb);s->owner.assign(owners,owners+nb);s->centers.resize(no);s->opaque.assign(opaque,opaque+no);s->query.assign(query,query+no);
 for(int i=0;i<nb;++i)std::copy(boxes+6*i,boxes+6*i+6,s->boxes[i].begin());for(int i=0;i<no;++i)std::copy(centers+3*i,centers+3*i+3,s->centers[i].begin());
 std::map<std::tuple<int,int,int>,std::vector<int>> grid;
 auto cells=[&](const Box& b,auto fn){for(int x=int(floor(b[0]));x<=int(floor(b[3]));++x)for(int y=int(floor(b[1]));y<=int(floor(b[4]));++y)for(int z=int(floor(b[2]));z<=int(floor(b[5]));++z)fn(std::make_tuple(x,y,z));};
 if(trim)for(int i=0;i<nb;++i)cells(s->boxes[i],[&](auto key){grid[key].push_back(i);});
 for(int i=0;i<nb;++i){auto box=s->boxes[i];int owner=s->owner[i];std::set<int> neighbors;if(trim)cells(box,[&](auto key){for(int j:grid[key])if(i!=j&&(s->opaque[s->owner[j]]||s->owner[j]==owner))neighbors.insert(j);});
  for(int axis=0;axis<3;++axis)for(int sign:{-1,1}){int u=(axis+1)%3,v=(axis+2)%3;double coord=box[axis+(sign>0?3:0)];Rect rect={box[u],box[v],box[u+3],box[v+3]};s->prep[0]++;s->prep[2]+=(rect[2]-rect[0])*(rect[3]-rect[1]);std::vector<Rect> pieces={rect};
   for(int j:neighbors){auto b=s->boxes[j];bool beyond=sign>0?(b[axis]<=coord&&b[axis+3]>coord):(b[axis]<coord&&b[axis+3]>=coord);if(!beyond)continue;
    Rect cutter={b[u],b[v],b[u+3],b[v+3]};std::vector<Rect> next;for(auto p:pieces){auto r=subtract_rect(p,cutter);next.insert(next.end(),r.begin(),r.end());}pieces=std::move(next);if(pieces.empty())break;
   }
   for(Rect p:pieces){s->faces.push_back({owner,axis,sign,coord,p});s->prep[3]+=(p[2]-p[0])*(p[3]-p[1]);}
  }
 }
 s->prep[1]=double(s->faces.size());s->prep[4]=ms(start,Clock::now());std::copy(s->prep,s->prep+5,stats);return s;
}
__declspec(dllexport) void center_destroy(void* ptr){delete static_cast<Scene*>(ptr);}
// Diagnostic-only merged outer boundary, retaining holes; not assigned a single
// depth when it spans multiple blocks. Per-block labels remain in center_frame.
__declspec(dllexport) void center_contours(void* ptr,const double* cam,double* stats){
 const Scene& s=*static_cast<Scene*>(ptr);View v;orient(v,cam,0);Paths64 paths;
 for(auto& f:s.faces){Poly p=project_face(f,v);if(area(p)>EPS)paths.push_back(quantize(p));}
 paths=boolean_op(paths,{},ClipType::Union);std::fill(stats,stats+4,0.);stats[0]=double(paths.size());for(auto& p:paths){stats[1]+=p.size();stats[2]+=(Area(p)<0);stats[3]+=Area(p)/(SCALE*SCALE);}
}
// mode 0: camera-space block center depth; 1: Euclidean center distance;
// mode 2: position-dependent real surface depth (continuous geometry reference).
}
static int center_frame_pose_impl(void* ptr,const double* cam,int mode,unsigned char* output,double* areas,double* times,int64_t* stats,const int* airPositions,int airCount,double airDistance,unsigned char* airOutput,double* profile=nullptr,int explicitCount=-1,int automaticBudget=-1,int64_t* airStats=nullptr,unsigned char* decisionTrace=nullptr){
 const Scene& s=*static_cast<Scene*>(ptr);int no=int(s.centers.size());auto t0=Clock::now();std::fill(output,output+no,static_cast<unsigned char>(0));std::fill(areas,areas+no,0.);std::fill(stats,stats+8,0);
 View v;orient(v,cam,cam[4]);v.airProfile=profile;if(profile)std::fill(profile,profile+8,0.);if(airStats)std::fill(airStats,airStats+8,0);
 if(mode<3){v.silhouettes.resize(no);v.rects.resize(no,{1e30,1e30,-1e30,-1e30});v.z.resize(no);v.dist.resize(no);
 for(int i=0;i<no;++i){v.z[i]=camera(s.centers[i],v)[2];v.dist[i]=sqdist(s.centers[i],v.eye);}}
 for(int i=0;i<int(s.faces.size());++i){auto f=s.faces[i];
  if(mode==3){V near=v.eye;near[f.axis]=f.coord;near[(f.axis+1)%3]=std::clamp(near[(f.axis+1)%3],f.uv[0],f.uv[2]);near[(f.axis+2)%3]=std::clamp(near[(f.axis+2)%3],f.uv[1],f.uv[3]);if(sqdist(near,v.eye)>256.)continue;}
  Poly p=project_face(f,v);if(area(p)<=EPS)continue;Projected pf={f.owner,i,p,quantize(p),bounds(p),coefficients(f,v)};v.faces.push_back(pf);
  if(mode<3){v.silhouettes[f.owner].push_back(pf.path);auto& r=v.rects[f.owner];r[0]=std::min(r[0],pf.rect[0]);r[1]=std::min(r[1],pf.rect[1]);r[2]=std::max(r[2],pf.rect[2]);r[3]=std::max(r[3],pf.rect[3]);}}
 stats[0]=v.faces.size();
 for(auto& paths:v.silhouettes)if(!paths.empty()){paths=boolean_op(paths,{},ClipType::Union);stats[1]+=paths.size();for(auto& p:paths){stats[2]+=p.size();stats[3]+=(Area(p)<0);}}
 auto t1=Clock::now();
 for(const auto& q:v.faces){int owner=q.owner;if(s.query[owner]<0||(mode==3&&output[owner]))continue;Paths64 cutters;
  if(mode<2){double qdepth=mode==0?v.z[owner]:v.dist[owner];for(int b=0;b<no;++b){if(b==owner||!s.opaque[b]||v.silhouettes[b].empty())continue;double bd=mode==0?v.z[b]:v.dist[b];if(!(bd<qdepth||(bd==qdepth&&b<owner)))continue;++stats[5];if(!overlaps(q.rect,v.rects[b]))continue;cutters.insert(cutters.end(),v.silhouettes[b].begin(),v.silhouettes[b].end());}}
  else{for(const auto& b:v.faces){if(b.owner==owner||!s.opaque[b.owner])continue;++stats[5];if(!overlaps(q.rect,b.rect))continue;V d={b.inv[0]-q.inv[0],b.inv[1]-q.inv[1],b.inv[2]-q.inv[2]};if(std::abs(d[0])+std::abs(d[1])+std::abs(d[2])<1e-12)continue;Poly closer=halfplane(b.p,d[0],d[1],d[2]);if(area(closer)>EPS)cutters.push_back(quantize(closer));}}
  Paths64 result;if(cutters.empty())result={q.path};else{++stats[4];result=boolean_op({q.path},cutters,ClipType::Difference);}
  double a=0;for(auto& p:result){a+=Area(p)/(SCALE*SCALE);++stats[6];stats[7]+=p.size();}areas[owner]+=a;
  if(a>EPS&&in_range(result,q,s.faces[q.face],v,256.))output[owner]=1;
 }
 auto t2=Clock::now();if(airCount>MAX_AIR_CANDIDATES)throw std::invalid_argument("visual-air capacity exceeded");if(decisionTrace&&airCount>0)std::fill(decisionTrace,decisionTrace+airCount,static_cast<unsigned char>(0));
 auto indexFinished=t2,excludeFinished=t2;int excluded=0;
 if(airCount>0){
  if(!airPositions||!airOutput||!std::isfinite(airDistance)||airDistance<=0)throw std::invalid_argument("invalid visual-air query");
  v.airIndex.build(v.faces,s.opaque);indexFinished=Clock::now();
  std::set<std::array<int,3>> realSurfaces;
  for(int i=0;i<no;++i)if(output[i]&&s.query[i]>=0)realSurfaces.insert({int(std::floor(s.centers[i][0])),int(std::floor(s.centers[i][1])),int(std::floor(s.centers[i][2]))});
  std::vector<unsigned char> eligible(airCount,1);
  std::fill(airOutput,airOutput+airCount,static_cast<unsigned char>(0));
  for(int i=0;i<airCount;++i){int x=airPositions[3*i],y=airPositions[3*i+1],z=airPositions[3*i+2];
   if(std::abs(double(x))>30000000||std::abs(double(y))>30000000||std::abs(double(z))>30000000)throw std::invalid_argument("visual-air position outside world coordinate range");
   if(realSurfaces.find({x,y,z})!=realSurfaces.end()){eligible[i]=0;++excluded;if(airStats&&explicitCount>=0&&i>=explicitCount)airStats[3]++;if(decisionTrace)decisionTrace[i]=0x20;}
  }
  excludeFinished=Clock::now();
  OcclusionTiles occlusion;
  bool hasAutomatic=explicitCount>=0&&explicitCount<airCount;
  if(hasAutomatic){auto started=Clock::now();std::vector<unsigned char> needed(OcclusionTiles::EDGE*OcclusionTiles::EDGE,0);
   // Only these tiles can be queried this frame, including automatic cells
   // beyond the exact budget. Share the query's bounds and guard ordering.
   for(int i=explicitCount;i<airCount;++i)if(eligible[i]){Rect rect;double depth;
    if(!cell_precheck_bounds(v,airPositions[3*i],airPositions[3*i+1],airPositions[3*i+2],airDistance,rect,depth))continue;
    for(int y=OcclusionTiles::cell(rect[1]);y<=OcclusionTiles::cell(rect[3]);++y)
     std::fill(needed.begin()+y*OcclusionTiles::EDGE+OcclusionTiles::cell(rect[0]),needed.begin()+y*OcclusionTiles::EDGE+OcclusionTiles::cell(rect[2])+1,static_cast<unsigned char>(1));
   }
   occlusion.build(v.faces,s.opaque,v.airIndex,needed);if(airStats)airStats[4]=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-started).count();}
  int exactAutomatic=0;
  for(int i=0;i<airCount;++i)if(eligible[i]){
   bool explicitCell=explicitCount<0||i<explicitCount;unsigned char diagnosticReason=0;
   if(!explicitCell){auto started=Clock::now();bool hidden=conservatively_occluded(occlusion,v,airPositions[3*i],airPositions[3*i+1],airPositions[3*i+2],airDistance);if(airStats)airStats[5]+=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-started).count();
    if(hidden){if(airStats)airStats[0]++;if(decisionTrace)decisionTrace[i]=0x30;continue;}
    if(decisionTrace)diagnosticReason=precheck_diagnostic_reason(occlusion,v,airPositions[3*i],airPositions[3*i+1],airPositions[3*i+2],airDistance);
    if(automaticBudget>=0&&exactAutomatic>=automaticBudget){airOutput[i]=5;if(airStats)airStats[2]++;if(decisionTrace)decisionTrace[i]=0x40|diagnosticReason;continue;}
    ++exactAutomatic;if(airStats)airStats[1]++;
   }
   auto started=Clock::now();
   airOutput[i]=cell_visibility_status(s,v,airPositions[3*i],airPositions[3*i+1],airPositions[3*i+2],airDistance,explicitCell);
   if(airStats)airStats[explicitCell?7:6]+=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-started).count();
   if(decisionTrace)decisionTrace[i]=(explicitCell?0x10:0x50)|diagnosticReason;
  }
 }
 auto t3=Clock::now();times[0]=ms(t0,t1);times[1]=ms(t1,t2);if(airCount>=0)times[2]=ms(t2,t3);if(profile){profile[0]=ms(t2,indexFinished);profile[1]=ms(indexFinished,excludeFinished);profile[2]=ms(excludeFinished,t3);profile[3]=double(excluded);}int count=0;for(int i=0;i<no;++i)count+=output[i];return count;
}
extern "C" {
__declspec(dllexport) int center_frame_pose(void* ptr,const double* cam,int mode,unsigned char* output,double* areas,double* times,int64_t* stats){
 return center_frame_pose_impl(ptr,cam,mode,output,areas,times,stats,nullptr,-1,0,nullptr);
}
__declspec(dllexport) int center_frame_pose_air(void* ptr,const double* cam,int mode,unsigned char* output,double* areas,double* times,int64_t* stats,const int* airPositions,int airCount,double airDistance,unsigned char* airOutput){
 return center_frame_pose_impl(ptr,cam,mode,output,areas,times,stats,airPositions,airCount,airDistance,airOutput);
}
__declspec(dllexport) int center_frame(void* ptr,const double* cam,int mode,unsigned char* output,double* areas,double* times,int64_t* stats){
 double pose[5]={cam[0],cam[1],cam[2],cam[3],0};return center_frame_pose(ptr,pose,mode,output,areas,times,stats);
}
}
static int center_visible_boxes(void* ptr,const double* cam,const double* boxes,int count,double maxDistance,unsigned char* output){
 const Scene& s=*static_cast<Scene*>(ptr);if(count<0||count>256||!std::isfinite(maxDistance)||maxDistance<=0)throw std::invalid_argument("invalid visible-box query");
 for(int i=0;i<5;++i)if(!std::isfinite(cam[i]))throw std::invalid_argument("nonfinite camera");if(std::abs(cam[4])>90)throw std::invalid_argument("pitch outside -90..90");
 View v;orient(v,cam,cam[4]);
 for(int i=0;i<int(s.faces.size());++i){auto f=s.faces[i];Poly p=project_face(f,v);if(area(p)<=EPS)continue;v.faces.push_back({f.owner,i,p,quantize(p),bounds(p),coefficients(f,v)});}
 std::fill(output,output+count,static_cast<unsigned char>(0));double limit=maxDistance*maxDistance;
 for(int qi=0;qi<count;++qi){Box box;std::copy(boxes+qi*6,boxes+qi*6+6,box.begin());
  for(int axis=0;axis<3;++axis)if(!std::isfinite(box[axis])||!std::isfinite(box[axis+3])||box[axis]>=box[axis+3])throw std::invalid_argument("invalid visible box");
  V nearest;for(int axis=0;axis<3;++axis)nearest[axis]=std::clamp(v.eye[axis],box[axis],box[axis+3]);if(sqdist(nearest,v.eye)>limit)continue;
  for(int axis=0;axis<3&&!output[qi];++axis)for(int sign:{-1,1}){int u=(axis+1)%3,w=(axis+2)%3;Face face={-1,axis,sign,box[axis+(sign>0?3:0)],{box[u],box[w],box[u+3],box[w+3]}};Poly p=project_face(face,v);if(area(p)<=EPS)continue;
   Projected q={-1,-1,p,quantize(p),bounds(p),coefficients(face,v)};Paths64 cutters;
   for(const auto& b:v.faces){if(!s.opaque[b.owner]||!overlaps(q.rect,b.rect))continue;V d={b.inv[0]-q.inv[0],b.inv[1]-q.inv[1],b.inv[2]-q.inv[2]};if(std::abs(d[0])+std::abs(d[1])+std::abs(d[2])<1e-12)continue;Poly closer=halfplane(b.p,d[0],d[1],d[2]);if(area(closer)>EPS)cutters.push_back(quantize(closer));}
   Paths64 result=cutters.empty()?Paths64{q.path}:boolean_op({q.path},cutters,ClipType::Difference);double visible=0;for(auto& path:result)visible+=Area(path)/(SCALE*SCALE);if(visible>EPS)output[qi]=1;
  }
 }
 int visible=0;for(int i=0;i<count;++i)visible+=output[i];return visible;
}

