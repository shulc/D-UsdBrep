// SPDX-License-Identifier: Apache-2.0
#include "usdbrep.h"
#include <SmSmlibAll.h>
#include <SmPoly.h>
#include <SmCylinder.h>
#include <SmApiTrimmedSurfaces.h>
#include <map>
#include <SmLine.h>
#include <SmBSplineCurve.h>
#include <SmCopyBrepMap.h>
#include <SmLoop.h>
#include <SmEdgeuse.h>
#include <SmLoopuse.h>
#include <SmVertexuse.h>
#include <SmApiGeneral.h>
#include <SmApiPrimitives.h>
#include <SmApiBrep.h>
#include <SmApiFillets.h>
#include <SmApiQueries.h>
#include <SmApiCurves.h>
#include <SmApiSurfaces.h>
#include <SmApiImportExport.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <vector>

struct DbBody {
    std::unique_ptr<SmBrep> value;
    SmTArray<SmVertex*> vertices;
    SmTArray<SmEdge*> edges;
    SmTArray<SmFace*> faces;
    explicit DbBody(std::unique_ptr<SmBrep> p):value(std::move(p)) {
        value->GetVertices(vertices); value->GetEdges(edges); value->GetFaces(faces);
    }
};
struct DbCurve { std::unique_ptr<SmCurve> value; };
struct DbMesh {
    std::vector<DbVec3> points, normals;
    std::vector<uint32_t> indices, sizes, sources;
};

struct DbTopology {
    std::vector<DbBoundaryVertex> vertices;
    std::vector<DbBoundaryEdge> edges;
    std::vector<DbBoundaryFace> faces;
    std::vector<DbBoundaryLoop> loops;
    std::vector<DbBoundaryUse> uses;
    std::vector<DbVec3> samples;
};

namespace {
std::mutex kernel_mutex;
thread_local char error_text[512] = {};
thread_local int64_t kernel_status = 0;
struct Failure { DbStatus code; };
[[noreturn]] void invalid(const char* message) {
    std::snprintf(error_text,sizeof(error_text),"%s",message);
    throw Failure{DB_INVALID_ARGUMENT};
}
void require(bool test,const char* message) { if(!test) invalid(message); }
void check(SmApiStatus status,const char* operation) {
    if(status==SM_SUCCESS) return;
    kernel_status=static_cast<int64_t>(status);
    std::snprintf(error_text,sizeof(error_text),"%s failed (SMLib status %lld)",operation,
                  static_cast<long long>(kernel_status));
    throw Failure{DB_KERNEL_ERROR};
}
template<class F> DbStatus guarded(F&& f) noexcept {
    error_text[0]=0;kernel_status=0;
    try {
        std::lock_guard<std::mutex> lock(kernel_mutex);
        // Initialization and every native access use the same lock. Default
        // context is process-lived, matching the upstream lifetime contract.
        static const bool initialized=[] {SmApiCreateContext();return true;}();
        (void)initialized;
        f();return DB_OK;
    } catch(const Failure& e) {return e.code;}
    catch(const std::bad_alloc&) {
        std::snprintf(error_text,sizeof(error_text),"allocation failed");return DB_OUT_OF_MEMORY;
    } catch(const std::exception& e) {
        std::snprintf(error_text,sizeof(error_text),"C++ exception: %s",e.what());return DB_EXCEPTION;
    } catch(...) {
        std::snprintf(error_text,sizeof(error_text),"unknown native exception");return DB_EXCEPTION;
    }
}
bool validValue(double v) {return std::isfinite(v)&&std::abs(v)<=1e18;}
bool validValue(DbVec3 v) {return validValue(v.x)&&validValue(v.y)&&validValue(v.z);}
void point(DbVec3 v) {require(validValue(v),"coordinates must be finite and within +/-1e18");}
void positive(double v) {require(validValue(v)&&v>1e-12,"length must be finite and positive");}
void direction(DbVec3 v) {point(v);require(std::hypot(v.x,v.y,v.z)>1e-12,"direction must be nonzero");}
void accuracy(double v) {require(validValue(v)&&v>=1e-8&&v<1,"relative accuracy must be in [1e-8,1)");}
void flag(int32_t v) {require(v==0||v==1,"flag must be 0 or 1");}
SmVector3d native(DbVec3 v) {return SmVector3d(v.x,v.y,v.z);}
DbVec3 plain(const SmVector3d& v) {return {v.x,v.y,v.z};}
SmBrep* body(const DbBody* b) {require(b&&b->value,"body is null");return b->value.get();}
SmCurve* nativeCurve(const DbCurve* c) {require(c&&c->value,"curve is null");return c->value.get();}
template<class F> DbStatus produce(DbBody** out,F&& f) noexcept {
    if(out)*out=nullptr;
    return guarded([&]{require(out,"output slot is null");
        auto value=f();require(value!=nullptr,"kernel returned a null body");
        *out=new DbBody(std::move(value));});
}
template<class T,class Delete=std::default_delete<T>,class F>
std::unique_ptr<T,Delete> nativeResult(F&& f,const char* name) {
    T* raw=nullptr;
    struct SlotGuard {T*& slot;~SlotGuard(){if(slot)Delete{}(slot);}} cleanup{raw};
    const auto status=f(raw);
    std::unique_ptr<T,Delete> result(raw);raw=nullptr;
    check(status,name);return result;
}
template<class F> std::unique_ptr<SmBrep> create(F&& f,const char* name) {
    return nativeResult<SmBrep>(std::forward<F>(f),name);
}
std::unique_ptr<SmBrep> copy(const DbBody* b,SmCopyBrepMap* reverse=nullptr) {
    auto* p=body(b);
    if(!reverse) return create([&](SmBrep*& out){return SmApiBrepCopy(p,out);},"copy");
    std::unique_ptr<SmBrep> result(new (*SmApiGetOrCreateContext()) SmBrep(*p,nullptr,reverse,TRUE,FALSE));
    check(result->GetCopyStatus(),"copy with topology map");return result;
}
template<class F> DbStatus changed(const DbBody* b,DbBody** out,const char* name,F&& f) noexcept {
    return produce(out,[&]{auto result=copy(b);check(f(result.get()),name);return result;});
}
void selection(const uint32_t* indices,size_t count,size_t limit,bool allow_empty=false) {
    require((indices||!count)&&(count||allow_empty)&&count<=limit,"invalid selection size");
    std::unordered_set<uint32_t> seen;
    for(size_t i=0;i<count;++i) require(indices[i]<limit&&seen.insert(indices[i]).second,
                                       "selection contains duplicate or out-of-range index");
}
template<class T> T* mapped(SmCopyBrepMap& map,T* source) {
    auto* result=dynamic_cast<T*>(map.GetAt(source));
    require(result!=nullptr,"topology copy mapping is missing");return result;
}
SmTArray<SmCurve*> profile(const DbCurve* const* curves,size_t count) {
    require(curves&&count&&count<=std::numeric_limits<ULONG>::max(),"invalid profile array");
    SmTArray<SmCurve*> result;
    for(size_t i=0;i<count;++i) result.Add(nativeCurve(curves[i]));
    return result;
}
// These profiles are private to the operation: knot compatibility can rewrite them.
std::unique_ptr<SmBSplineCurve> bridgeProfile(const DbVec3* sites,size_t count) {
    require(sites && count>=2 && count<=std::numeric_limits<ULONG>::max(),"invalid bridge profile");
    SmTArray<SmPoint3d> poles;
    for(size_t i=0;i<count;++i) {
        point(sites[i]);
        poles.Add(native(sites[i]));
    }
    require(poles[0].DistanceBetweenSquared(poles[count-1])>1e-24,"bridge requires open profiles");
    if(count>=4) {
        auto fit=nativeResult<SmCurve>([&](SmCurve*& c){return SmApiCreateCurveInterpPoints(poles,c);},"bridge spline");
        auto* spline=dynamic_cast<SmBSplineCurve*>(fit.get());
        require(spline,"expected a B-spline profile");
        fit.release();
        return std::unique_ptr<SmBSplineCurve>(spline);
    }
    SmTArray<double> knots;
    SmTArray<ULONG> mult;
    ULONG degree=1;
    knots.Add(0.0);
    if(count==3) {
        const auto a=poles[1]-poles[0], b=poles[2]-poles[1];
        const bool straight=a.y*b.z==a.z*b.y && a.z*b.x==a.x*b.z &&
                            a.x*b.y==a.y*b.x && a.x*b.x+a.y*b.y+a.z*b.z>=0;
        if(straight)knots.Add(0.5);
        else {
            // Quadratic Bezier pole for interpolation at t = 1/2.
            degree=2;
            poles[1]=SmPoint3d(2*poles[1].x-(poles[0].x+poles[2].x)/2,
                               2*poles[1].y-(poles[0].y+poles[2].y)/2,
                               2*poles[1].z-(poles[0].z+poles[2].z)/2);
        }
    }
    mult.Add(degree+1);
    if(knots.GetSize()==2)mult.Add(1);
    knots.Add(1.0);
    mult.Add(degree+1);
    return nativeResult<SmBSplineCurve>([&](SmBSplineCurve*& c){
        return SmApiCreateCanonicalCurve(poles,knots,mult,nullptr,degree,SM_CF_UNSPECIFIED,c);
    },"short bridge spline");
}
struct PolyDelete {void operator()(SmPolyBrep* p) const {if(p){p->SetOKBackPtrs(FALSE);delete p;}}};
DbVec3 normal(SmPolyVertex* v,SmFace* face) {
    const auto& fs=v->GetFacesRef();const auto& ns=v->GetNormalsRef();
    SmVector3d n(0,0,0);bool found=false;
    if(face) for(ULONG i=0;i<fs.GetSize()&&i<ns.GetSize();++i)
        if(fs[i]==static_cast<SmTopology*>(face)){n=ns[i];found=true;break;}
    if(!found)for(ULONG i=0;i<ns.GetSize();++i)n+=ns[i];
    const auto length=std::hypot(n.x,n.y,n.z);
    return std::isfinite(length)&&length>1e-30?DbVec3{n.x/length,n.y/length,n.z/length}:DbVec3{0,0,1};
}
}

#include "planar_face_move.inc"
#include <SmFilletSolver.h>
#include "box_round.inc"

thread_local bool dbrepCoonsControlCorner=false;
#include "box_control.inc"

extern "C" {
uint32_t dbrep_abi_version(void){return 1;}
const char* dbrep_upstream_commit(void){return DB_UPSTREAM_COMMIT;}
const char* dbrep_last_error(void){return error_text;}
int64_t dbrep_last_kernel_status(void){return kernel_status;}
DbStatus dbrep_initialize(void){return guarded([]{});}
void dbrep_body_destroy(DbBody* p){if(p){std::lock_guard<std::mutex> lock(kernel_mutex);delete p;}}
void dbrep_curve_destroy(DbCurve* p){if(p){std::lock_guard<std::mutex> lock(kernel_mutex);delete p;}}
void dbrep_mesh_destroy(DbMesh* p){delete p;}

DbStatus dbrep_box(DbVec3 origin,DbVec3 size,DbBody** out){return produce(out,[&]{
    point(origin);positive(size.x);positive(size.y);positive(size.z);
    return create([&](SmBrep*& p){return SmApiCreateBox(native(origin),size.x,size.y,size.z,p);},"box");});}
DbStatus dbrep_sphere(DbVec3 center,double radius,DbBody** out){return produce(out,[&]{
    point(center);positive(radius);return create([&](SmBrep*& p){return SmApiCreateSphere(native(center),radius,p);},"sphere");});}
DbStatus dbrep_cylinder(DbVec3 base,double radius,double height,DbBody** out){return produce(out,[&]{
    point(base);positive(radius);positive(height);
    return create([&](SmBrep*& p){return SmApiCreateCylinder(native(base),radius,height,p);},"cylinder");});}
DbStatus dbrep_cone(DbVec3 base,double r0,double r1,double height,DbBody** out){return produce(out,[&]{
    point(base);positive(r0);require(validValue(r1)&&r1>=0,"invalid top radius");positive(height);
    return create([&](SmBrep*& p){return SmApiCreateCone(native(base),r0,r1,height,p);},"cone");});}
DbStatus dbrep_torus(DbVec3 center,double major,double minor,DbBody** out){return produce(out,[&]{
    point(center);positive(major);positive(minor);require(major>minor,"major radius must exceed minor radius");
    return create([&](SmBrep*& p){return SmApiCreateTorus(native(center),major,minor,p);},"torus");});}
DbStatus dbrep_component_subset(const DbBody* b,uint32_t domain,const uint32_t* ids,size_t count,
                                int32_t remainder,DbBody** out) {
    return produce(out,[&]{
        body(b);require(domain<=2&&(remainder==0||remainder==1),"invalid component subset");
        selection(ids,count,domain==0?b->vertices.GetSize():domain==1?b->edges.GetSize():b->faces.GetSize());
        std::unordered_set<SmVertex*> vertices;
        std::unordered_set<SmEdge*> edges;
        std::unordered_set<SmFace*> faces;
        for(size_t i=0;i<count;++i) {
            if(domain==0)vertices.insert(b->vertices[ids[i]]);
            if(domain==1)edges.insert(b->edges[ids[i]]);
            if(domain==2)faces.insert(b->faces[ids[i]]);
        }
        if(remainder) {
            // Surviving faces own their boundaries. Preserve unrelated wires
            // and isolated vertices even when they share the same body.
            for(ULONG i=0;i<b->edges.GetSize();++i) {
                auto* edge=b->edges[i];
                if(vertices.count(edge->GetStartVertex())||vertices.count(edge->GetEndVertex()))edges.insert(edge);
            }
            for(auto* edge:edges) {
                SmTArray<SmFace*> incident;edge->GetFaces(incident);
                for(ULONG i=0;i<incident.GetSize();++i)faces.insert(incident[i]);
            }
            for(auto* vertex:vertices) {
                SmTArray<SmFace*> incident;vertex->GetFaces(incident);
                for(ULONG i=0;i<incident.GetSize();++i)faces.insert(incident[i]);
            }
            for(ULONG i=0;i<b->faces.GetSize();++i) {
                auto* face=b->faces[i];if(!faces.erase(face))faces.insert(face);
            }
            for(ULONG i=0;i<b->edges.GetSize();++i) {
                auto* edge=b->edges[i];if(!edges.erase(edge)&&edge->IsWire())edges.insert(edge);
            }
            for(ULONG i=0;i<b->vertices.GetSize();++i) {
                auto* v=b->vertices[i];if(!vertices.erase(v)&&v->IsShellVertex())vertices.insert(v);
            }
        }
        for(auto* face:faces){face->GetVertices(vertices);face->GetEdges(edges);}
        for(auto* edge:edges){vertices.insert(edge->GetStartVertex());vertices.insert(edge->GetEndVertex());}
        SmCopyBrepMap copies;
        auto result=copy(b,&copies);
        SmTemporaryChangeValue<SmBoolean> editing(result->m_bEditingEnabled,TRUE);
        for(ULONG i=0;i<b->faces.GetSize();++i)if(!faces.count(b->faces[i]))
            check(result->DeleteFace(mapped(copies,b->faces[i]),FALSE),"remove face");
        for(ULONG i=0;i<b->edges.GetSize();++i)if(!edges.count(b->edges[i])) {
            auto* edge=mapped(copies,b->edges[i]);require(edge->IsWire(),"subset still references an edge");
            check(result->DeleteEdge(edge),"remove wire edge");
        }
        for(ULONG i=0;i<b->vertices.GetSize();++i)if(!vertices.count(b->vertices[i])) {
            auto* vertex=mapped(copies,b->vertices[i]);require(vertex->IsShellVertex(),"subset still references a vertex");
            check(result->DeleteVertex(vertex),"remove isolated vertex");
        }
        return result;
    });
}
DbStatus dbrep_body_copy(const DbBody* b,DbBody** out){return produce(out,[&]{return copy(b);});}
DbStatus dbrep_boolean(const DbBody* a,const DbBody* b,int32_t op,DbBody** out){return produce(out,[&]{
    require(op>=DB_UNION&&op<=DB_INTERSECTION,"invalid Boolean operation");
    auto first=copy(a),second=copy(b);SmBrep* result=nullptr;
    const auto operation=op==DB_UNION?SM_BO_UNION:op==DB_DIFFERENCE?SM_BO_DIFFERENCE:SM_BO_INTERSECTION;
    // Keep B even inside the native call, so both owners remain valid if an
    // exception occurs during the Boolean's final cleanup after modeling.
    const auto status=SmApiBooleanWithOptions(first.get(),second.get(),operation,
        FALSE,FALSE,TRUE,FALSE,TRUE,result);
    check(status,"Boolean");
    require(result==first.get(),"unexpected Boolean result alias");return first;});}
DbStatus dbrep_translate(const DbBody* b,DbVec3 delta,DbBody** out){return changed(b,out,"translate",[&](SmBrep* p){
    point(delta);return SmApiTranslate(p,native(delta));});}
DbStatus dbrep_rotate(const DbBody* b,DbVec3 origin,DbVec3 axis,double degrees,DbBody** out){return changed(b,out,"rotate",[&](SmBrep* p){
    point(origin);direction(axis);require(validValue(degrees),"invalid rotation angle");return SmApiRotate(p,native(origin),native(axis),degrees);});}
DbStatus dbrep_scale(const DbBody* b,DbVec3 factors,DbBody** out){return changed(b,out,"scale",[&](SmBrep* p){
    point(factors);require(std::abs(factors.x)>1e-12&&std::abs(factors.y)>1e-12&&std::abs(factors.z)>1e-12,"scale must be nondegenerate");
    return SmApiScale(p,native(factors));});}
DbStatus dbrep_cut(const DbBody* b,DbVec3 origin,DbVec3 n,DbBody** out){return changed(b,out,"cut",[&](SmBrep* p){
    point(origin);direction(n);return SmApiCut(p,native(origin),native(n));});}
DbStatus dbrep_box_controls(const DbBody* b,DbBoxControls* out){
    if(out)*out={};
    return guarded([&]{require(out,"missing controls output");*out=recognizeControls(b);});
}
DbStatus dbrep_box_control_target(const DbBody* b,const DbBoxControls* data,uint32_t mode,uint32_t ordinal,uint32_t* first,uint32_t* last){
    if(first)*first=0;
    if(last)*last=0;
    return guarded([&]{body(b);require(data&&first&&last,"missing box control arguments");
        auto ids=resolveControl(b,storedRoles(b,*data),mode,ordinal);*first=ids.first;*last=ids.second;});
}
DbStatus dbrep_move_box_control(const DbBody* b,const DbBoxControls* data,uint32_t mode,uint32_t ordinal,
                                DbVec3 delta,DbBoxControls* updated,DbBody** out){
    DbBoxControls next{};
    auto status=produce(out,[&]{
        body(b);require(data&&updated,"missing controls");next=*data;
        // Try the simultaneous solve first, then an alternative corner
        // construction. Refine the sweep only for rounded corners that fail.
        const unsigned attempts=b->faces.GetSize()==10?6:b->faces.GetSize()==26?4:1;
        for(unsigned pass=0;;++pass){
            bool retryBlend=false;next=*data;
            try{return movedControls(b,next,mode,ordinal,delta,pass,retryBlend);}
            catch(const Failure&){
                if(!retryBlend||pass+1==attempts)throw;
                error_text[0]=0;kernel_status=0;
            }
        }
    });
    if(updated)*updated=status==DB_OK?next:DbBoxControls{};
    return status;
}
DbStatus dbrep_planar_face_normal(const DbBody* b,uint32_t face,DbVec3* out) {
    if(out)*out={};
    return guarded([&]{require(out,"output is null");*out=plain(faceBands(b,face).axis);});
}
DbStatus dbrep_move_planar_face(const DbBody* b,uint32_t face,double distance,DbBody** out) {
    return produce(out,[&]{
        require(validValue(distance),"invalid face distance");
        const auto plan=faceBands(b,face);
        return distance==0?copy(b):moveFaceBands(b,plan,distance);
    });
}
DbStatus dbrep_fillet(const DbBody* b,const uint32_t* edges,size_t count,double radius,int32_t type,int32_t continuity,DbBody** out){return produce(out,[&]{
    body(b);selection(edges,count,b->edges.GetSize());positive(radius);
    require(type>=DB_LINEAR&&type<=DB_BLEND&&continuity>=1&&continuity<=3,"invalid fillet profile or continuity");
    SmCopyBrepMap map;auto result=copy(b,&map);SmTArray<SmEdge*> chosen;
    for(size_t i=0;i<count;++i)chosen.Add(mapped(map,b->edges[edges[i]]));
    check(SmApiFilletEdges(result.get(),chosen,radius,static_cast<ULONG>(type),static_cast<ULONG>(continuity),1.0),"fillet selected edges");return result;});}
DbStatus dbrep_fillet_all(const DbBody* b,double radius,DbBody** out){return changed(b,out,"fillet all",[&](SmBrep* p){positive(radius);return SmApiCircularFillet(p,radius);});}
DbStatus dbrep_chamfer_all(const DbBody* b,double width,DbBody** out){return changed(b,out,"chamfer all",[&](SmBrep* p){positive(width);return SmApiChamferFillet(p,width);});}
DbStatus dbrep_shell(const DbBody* b,const uint32_t* faces,size_t count,double offset,int32_t extended,DbBody** out){return produce(out,[&]{
    body(b);selection(faces,count,b->faces.GetSize(),true);require(validValue(offset)&&std::abs(offset)>1e-12,"invalid shell offset");flag(extended);
    SmTArray<const SmFace*> chosen;for(size_t i=0;i<count;++i)chosen.Add(b->faces[faces[i]]);
    return create([&](SmBrep*& p){return SmApiShellBrepFull(body(b),offset,extended,TRUE,TRUE,chosen,p);},"shell");});}
DbStatus dbrep_offset(const DbBody* b,double offset,int32_t extended,DbBody** out){return produce(out,[&]{
    require(validValue(offset)&&std::abs(offset)>1e-12,"invalid offset");flag(extended);
    auto input=copy(b);return create([&](SmBrep*& p){return SmApiOffsetBrepFull(input.get(),offset,extended,TRUE,p);},"offset");});}

DbStatus dbrep_counts(const DbBody* b,DbCounts* out){if(out)*out={};return guarded([&]{body(b);require(out,"output is null");*out={b->vertices.GetSize(),b->edges.GetSize(),b->faces.GetSize()};});}
DbStatus dbrep_is_manifold(const DbBody* b,int32_t* out){if(out)*out=0;return guarded([&]{require(out,"output is null");SmBoolean result=FALSE;check(SmApiBrepIsManifoldSolid(body(b),result),"manifold query");*out=result?1:0;});}
DbStatus dbrep_volume(const DbBody* b,double acc,double* out){if(out)*out=0;return guarded([&]{require(out,"output is null");accuracy(acc);SmBoolean solid=FALSE;
    check(SmApiBrepIsManifoldSolid(body(b),solid),"manifold query");require(solid,"volume requires a manifold solid");double value=0;check(SmApiBrepComputeVolume(body(b),acc,value),"volume");*out=value;});}
DbStatus dbrep_area(const DbBody* b,double acc,double* out){if(out)*out=0;return guarded([&]{require(out,"output is null");accuracy(acc);double value=0;check(SmApiBrepComputeArea(body(b),acc,value),"area");*out=value;});}
DbStatus dbrep_bounds(const DbBody* b,int32_t tight,DbBounds* out){if(out)*out={};return guarded([&]{require(out,"output is null");flag(tight);SmPoint3d lo,hi;check(SmApiBrepBoundingBox(body(b),tight,lo,hi),"bounds");*out={plain(lo),plain(hi)};});}
DbStatus dbrep_closest_point(const DbBody* b,DbVec3 p,DbClosest* out){if(out)*out={};return guarded([&]{require(out,"output is null");point(p);SmPoint3d closest;double distance=0;check(SmApiGetClosestPoint(body(b),native(p),closest,distance),"closest point");*out={plain(closest),distance};});}
DbStatus dbrep_vertex_point(const DbBody* b,uint32_t i,DbVec3* out){if(out)*out={};return guarded([&]{body(b);require(out&&i<b->vertices.GetSize(),"invalid vertex query");*out=plain(b->vertices[i]->GetPoint());});}
DbStatus dbrep_edge_info(const DbBody* b,uint32_t i,DbEdgeInfo* out){if(out)*out={};return guarded([&]{body(b);require(out&&i<b->edges.GetSize(),"invalid edge query");auto* e=b->edges[i];
    require(e->GetStartVertex()&&e->GetEndVertex(),"edge has no endpoint vertices");DbEdgeInfo value{};
    value.start=plain(e->GetStartVertex()->GetPoint());value.end=plain(e->GetEndVertex()->GetPoint());check(SmApiEdgeComputeLength(e,1e-6,value.length),"edge length");*out=value;});}

DbStatus dbrep_tessellate(const DbBody* b,const DbTessellation* opts,DbMesh** out){if(out)*out=nullptr;return guarded([&]{
    body(b);require(out,"output is null");SmTessellationParams params;
    if(opts){require(validValue(opts->chord_height)&&opts->chord_height>=0&&validValue(opts->curve_angle_degrees)&&opts->curve_angle_degrees>=0&&validValue(opts->surface_angle_degrees)&&opts->surface_angle_degrees>=0&&validValue(opts->max_edge_length)&&validValue(opts->max_aspect_ratio)&&opts->max_aspect_ratio>=0,"invalid tessellation options");
        params.dChordHeightTol=opts->chord_height;params.dCurveAngleTolDeg=opts->curve_angle_degrees;params.dSurfaceAngleTolDeg=opts->surface_angle_degrees;params.dMaxEdgeLength=opts->max_edge_length;params.dMaxAspectRatio=opts->max_aspect_ratio;}
    // Extract synchronously while the source is alive; retain no kernel mesh.
    auto poly=nativeResult<SmPolyBrep,PolyDelete>([&](SmPolyBrep*& p){return SmApiTessellate(body(b),p,params);},"tessellate");require(poly!=nullptr,"null tessellation");
    auto result=std::make_unique<DbMesh>();SmTArray<SmPolyVertex*> vertices;SmTArray<SmPolyFace*> faces;
    poly->GetPolyVertices(vertices);poly->GetPolyFaces(faces);
    require(vertices.GetSize()<=UINT32_MAX&&b->faces.GetSize()<=UINT32_MAX,"mesh exceeds 32-bit index capacity");
    std::unordered_map<SmPolyVertex*,uint32_t> indices;
    for(ULONG i=0;i<vertices.GetSize();++i){indices.emplace(vertices[i],static_cast<uint32_t>(i));auto p=plain(vertices[i]->GetPoint());require(validValue(p),"nonfinite mesh point");result->points.push_back(p);}
    std::unordered_map<SmFace*,uint32_t> sources;for(ULONG i=0;i<b->faces.GetSize();++i)sources.emplace(b->faces[i],static_cast<uint32_t>(i));
    for(ULONG i=0;i<faces.GetSize();++i){auto* face=faces[i];SmTArray<SmPolyLoop*> loops;face->GetPolyLoops(loops);
        require(loops.GetSize()==1&&face->GetOuterPolyLoop(),"unsupported tessellation face loops");
        SmTArray<SmPolyEdge*> edges;face->GetOuterPolyLoop()->GetPolyEdges(edges);require(edges.GetSize()>=3&&edges.GetSize()<=UINT32_MAX,"invalid tessellation face");
        result->sizes.push_back(static_cast<uint32_t>(edges.GetSize()));auto source=sources.find(face->GetOriginalFace());result->sources.push_back(source==sources.end()?UINT32_MAX:source->second);
        for(ULONG j=0;j<edges.GetSize();++j){auto* v=edges[j]->GetStartPolyVertex();auto found=indices.find(v);require(found!=indices.end(),"mesh references unknown vertex");result->indices.push_back(found->second);result->normals.push_back(normal(v,face->GetOriginalFace()));}
    }
    *out=result.release();});}
DbStatus dbrep_mesh_view(const DbMesh* mesh,DbMeshView* out){if(out)*out={};return guarded([&]{require(mesh&&out,"mesh or output is null");*out={mesh->points.data(),mesh->points.size(),mesh->indices.data(),mesh->indices.size(),mesh->sizes.data(),mesh->sources.data(),mesh->sizes.size(),mesh->normals.data()};});}

DbStatus dbrep_line(DbVec3 start,DbVec3 end,DbCurve** out){if(out)*out=nullptr;return guarded([&]{require(out,"output is null");point(start);point(end);direction({end.x-start.x,end.y-start.y,end.z-start.z});
    auto value=nativeResult<SmLine>([&](SmLine*& p){return SmApiCreateLineSegment(native(start),native(end),p);},"line");auto result=std::make_unique<DbCurve>();result->value=std::move(value);*out=result.release();});}
DbStatus dbrep_circle(DbVec3 center,double radius,DbCurve** out){if(out)*out=nullptr;return guarded([&]{require(out,"output is null");point(center);positive(radius);
    auto value=nativeResult<SmBSplineCurve>([&](SmBSplineCurve*& p){return SmApiCreateCircle(native(center),radius,p);},"circle");auto result=std::make_unique<DbCurve>();result->value=std::move(value);*out=result.release();});}
DbStatus dbrep_interpolate(const DbVec3* points,size_t count,DbCurve** out){if(out)*out=nullptr;return guarded([&]{require(out&&points&&count>=4&&count<=std::numeric_limits<ULONG>::max(),"spline requires at least four points");
    SmTArray<SmPoint3d> input;for(size_t i=0;i<count;++i){point(points[i]);input.Add(native(points[i]));}
    auto value=nativeResult<SmCurve>([&](SmCurve*& p){return SmApiCreateCurveInterpPoints(input,p);},"interpolating spline");auto result=std::make_unique<DbCurve>();result->value=std::move(value);*out=result.release();});}
DbStatus dbrep_curve_interval(const DbCurve* c,DbInterval* out){if(out)*out={};return guarded([&]{require(out,"output is null");auto interval=nativeCurve(c)->GetNaturalInterval();*out={interval.GetMin(),interval.GetMax()};});}
DbStatus dbrep_curve_point(const DbCurve* c,double t,DbVec3* out){if(out)*out={};return guarded([&]{require(out,"output is null");auto* p=nativeCurve(c);auto interval=p->GetNaturalInterval();require(validValue(t)&&t>=interval.GetMin()&&t<=interval.GetMax(),"curve parameter outside natural interval");SmPoint3d value;check(p->EvaluatePoint(t,value),"curve evaluate");*out=plain(value);});}
DbStatus dbrep_bridge(const DbVec3* first,size_t first_count,const DbVec3* second,size_t second_count,DbBody** out) {
    return produce(out,[&]{
        auto a=bridgeProfile(first,first_count);
        auto b=bridgeProfile(second,second_count);
        SmTArray<SmBSplineCurve*> profiles;
        profiles.Add(a.get());
        profiles.Add(b.get());
        check(SmApiMakeCurvesCompatible(profiles),"compatible bridge profiles");
        auto surface=nativeResult<SmSurface>([&](SmSurface*& s){
            return SmApiCreateRuledSurface(a.get(),b.get(),s);
        },"ruled surface");
        require(surface!=nullptr,"empty bridge surface");
        double area=0;
        check(surface->Area(surface->GetNaturalUVDomain(),1e-4,area),"bridge surface area");
        require(std::isfinite(area) && area>0,"bridge profiles enclose no surface area");
        auto sheet=std::unique_ptr<SmBrep>(new (*SmApiGetOrCreateContext()) SmBrep());
        SmFace* face=nullptr;
        auto status=sheet->CreateFaceFromSurface(surface.get(),surface->GetNaturalUVDomain(),face);
        if(surface->GetOwner())surface.release();
        check(status,"bridge face");
        require(face && !surface,"could not attach bridge face");
        return sheet;
    });
}
DbStatus dbrep_linear_sweep(const DbCurve* const* curves,size_t count,DbVec3 dir,double distance,int32_t cap,DbBody** out){return produce(out,[&]{auto input=profile(curves,count);direction(dir);positive(distance);flag(cap);
    return create([&](SmBrep*& p){return SmApiCreateLinearSweep(input,native(dir),distance,cap,p);},"linear sweep");});}
DbStatus dbrep_revolve(const DbCurve* const* curves,size_t count,DbVec3 origin,DbVec3 axis,double degrees,int32_t cap,DbBody** out){return produce(out,[&]{auto input=profile(curves,count);point(origin);direction(axis);require(validValue(degrees)&&std::abs(degrees)>1e-12&&std::abs(degrees)<=360,"invalid revolution angle");flag(cap);
    return create([&](SmBrep*& p){return SmApiCreateRotationalSweep(input,native(origin),native(axis),degrees,cap,p);},"revolution");});}
DbStatus dbrep_read_smb(const char* path,int32_t ascii,DbBody** out){return produce(out,[&]{require(path&&*path,"filename is empty");flag(ascii);
    return create([&](SmBrep*& p){return SmApiReadBrepFromFile(path,ascii,TRUE,p);},"read SMB");});}
DbStatus dbrep_write_smb(const DbBody* b,const char* path,int32_t ascii){return guarded([&]{require(path&&*path,"filename is empty");flag(ascii);check(SmApiWriteBrepToFile(body(b),path,ascii),"write SMB");});}
// Read-only detached boundary records. Index fields are local to this view;
// user indices are persistent caller-owned labels, not guessed identities.
DbStatus dbrep_with_component_labels(const DbBody* b,const DbLabel* vertices,size_t nv,
        const DbLabel* edges,size_t ne,const DbLabel* faces,size_t nf,DbBody** out) {
    return produce(out,[&]{
        body(b);require(nv==b->vertices.GetSize()&&ne==b->edges.GetSize()&&nf==b->faces.GetSize(),"component label coverage mismatch");
        require((!nv||vertices)&&(!ne||edges)&&(!nf||faces),"component labels are null");
        SmCopyBrepMap copies;auto result=copy(b,&copies);
        auto stamp=[&](SmTopology* source,DbLabel label){
            require(label.first!=123456789&&label.second!=123456789,"reserved component label value");
            require(label.first<=std::numeric_limits<ULONG>::max()&&label.second<=std::numeric_limits<ULONG>::max(),"component label overflow");
            auto* target=mapped(copies,source);require(target,"missing copied topology");
            target->SetUserIndex1(static_cast<ULONG>(label.first));target->SetUserIndex2(static_cast<ULONG>(label.second));
        };
        for(size_t i=0;i<nv;++i)stamp(b->vertices[static_cast<ULONG>(i)],vertices[i]);
        for(size_t i=0;i<ne;++i)stamp(b->edges[static_cast<ULONG>(i)],edges[i]);
        for(size_t i=0;i<nf;++i)stamp(b->faces[static_cast<ULONG>(i)],faces[i]);
        return result;
    });
}
void dbrep_topology_destroy(DbTopology* t){if(t){std::lock_guard<std::mutex> lock(kernel_mutex);delete t;}}
DbStatus dbrep_topology_view(const DbTopology* t,DbTopologyView* out){if(out)*out={};return guarded([&]{
    require(t&&out,"topology or output is null");
    *out={t->vertices.data(),t->vertices.size(),t->edges.data(),t->edges.size(),t->faces.data(),t->faces.size(),
        t->loops.data(),t->loops.size(),t->uses.data(),t->uses.size(),t->samples.data(),t->samples.size()};
});}
DbStatus dbrep_topology(const DbBody* b,double chord,size_t per_edge_limit,size_t total_limit,DbTopology** out){if(out)*out=nullptr;return guarded([&]{
    body(b);require(out,"output slot is null");positive(chord);
    require(b->vertices.GetSize()<=UINT32_MAX&&b->edges.GetSize()<=UINT32_MAX&&b->faces.GetSize()<=UINT32_MAX,"boundary index capacity exceeded");
    require(per_edge_limit>=5&&per_edge_limit<=65536&&total_limit>=per_edge_limit&&total_limit<=8'000'000,"invalid edge sampling budget");
    auto t=std::make_unique<DbTopology>();
    std::unordered_map<const SmVertex*,uint32_t> vertex_indices;
    std::unordered_map<const SmEdge*,uint32_t> edge_indices;
    auto label=[](SmTopology* p){return DbLabel{p->GetUserIndex1(),p->GetUserIndex2()};};
    for(ULONG i=0;i<b->vertices.GetSize();++i){SmPoint3d p;check(SmApiVertexGetPoint(b->vertices[i],p),"vertex point");point(plain(p));
        vertex_indices.emplace(b->vertices[i],i);t->vertices.push_back({label(b->vertices[i]),plain(p)});}
    auto vertex_id=[&](const SmVertex* p){if(!p)return UINT32_MAX;auto found=vertex_indices.find(p);require(found!=vertex_indices.end(),"edge references unknown vertex");return found->second;};
    for(ULONG i=0;i<b->edges.GetSize();++i){auto* edge=b->edges[i];edge_indices.emplace(edge,i);
        DbBoundaryEdge row{};row.label=label(edge);row.start_vertex=vertex_id(edge->GetStartVertex());row.end_vertex=vertex_id(edge->GetEndVertex());
        row.closed=edge->IsClosed()?1u:0u;row.seam=edge->IsSeam()?1u:0u;row.sample_first=static_cast<uint32_t>(t->samples.size());
        auto* curve=edge->GetCurve();const auto interval=edge->GetInterval();const double lo=interval.GetMin(),hi=interval.GetMax();
        require(validValue(lo)&&validValue(hi)&&lo<=hi,"invalid trimmed edge interval");
        auto add=[&](DbVec3 p){require(t->samples.size()<total_limit&&t->samples.size()-row.sample_first<per_edge_limit,"edge sampling budget exceeded");t->samples.push_back(p);};
        if(!curve||lo==hi){row.degenerate=1;if(row.start_vertex!=UINT32_MAX)add(t->vertices[row.start_vertex].point);}
        else {
            auto eval=[&](double u){SmPoint3d p;check(curve->EvaluatePoint(u,p),"trimmed edge evaluate");point(plain(p));return plain(p);};
            auto square=[](DbVec3 a,DbVec3 c){const auto x=a.x-c.x,y=a.y-c.y,z=a.z-c.z;return x*x+y*y+z*z;};
            auto deviation=[&](DbVec3 a,DbVec3 c,DbVec3 p){const double d=square(a,c);double v=d?((p.x-a.x)*(c.x-a.x)+(p.y-a.y)*(c.y-a.y)+(p.z-a.z)*(c.z-a.z))/d:0;v=std::clamp(v,0.,1.);return square(p,{a.x+v*(c.x-a.x),a.y+v*(c.y-a.y),a.z+v*(c.z-a.z)});};
            const double tolerance=chord*chord;
            auto split=[&](auto&& self,double a,DbVec3 pa,double c,DbVec3 pc,unsigned depth)->void{
                const double middle=a+(c-a)*.5;const auto pm=eval(middle);
                const double q1=a+(c-a)*.25,q3=a+(c-a)*.75;
                const auto p1=eval(q1),p3=eval(q3);
                if(deviation(pa,pc,pm)<=tolerance&&deviation(pa,pc,p1)<=tolerance&&deviation(pa,pc,p3)<=tolerance){add(pc);return;}
                require(depth<20&&middle>a&&middle<c,"trimmed edge sampling did not converge");
                self(self,a,pa,middle,pm,depth+1);self(self,middle,pm,c,pc,depth+1);
            };
            auto p=eval(lo);add(p);
            for(unsigned k=0;k<4;++k){const double a=lo+(hi-lo)*(k/4.),c=k==3?hi:lo+(hi-lo)*((k+1)/4.);const auto q=eval(c);split(split,a,p,c,q,0);p=q;}
        }
        row.sample_count=static_cast<uint32_t>(t->samples.size()-row.sample_first);t->edges.push_back(row);
    }
    for(ULONG f=0;f<b->faces.GetSize();++f){auto* face=b->faces[f];DbBoundaryFace row{};row.label=label(face);row.loop_first=static_cast<uint32_t>(t->loops.size());
        SmTArray<SmLoop*> loops;face->GetLoops(loops);
        for(ULONG l=0;l<loops.GetSize();++l){DbBoundaryLoop loop{};loop.face=f;loop.vertex=UINT32_MAX;loop.use_first=static_cast<uint32_t>(t->uses.size());
            auto* lu=loops[l]->GetLoopuse();
            if(lu->IsVertexLoopuse()){auto* vu=lu->GetVertexuse();require(vu,"vertex loop has no vertex use");loop.vertex=vertex_id(vu->GetVertex());}
            SmTArray<SmEdgeuse*> uses;loops[l]->GetEdgeuses(uses);
            for(ULONG u=0;u<uses.GetSize();++u){auto* use=uses[u];auto found=edge_indices.find(use->GetEdge());
                require(found!=edge_indices.end(),"face loop references unknown edge");
                require(t->uses.size()<8'000'000,"face loop budget exceeded");
                const auto orientation=use->GetOrientation();require(orientation==SM_OT_SAME||orientation==SM_OT_OPPOSITE,"unknown edge-use orientation");
                t->uses.push_back({found->second,orientation==SM_OT_OPPOSITE?1u:0u});
            }
            require(t->loops.size()<8'000'000,"face loop budget exceeded");loop.use_count=static_cast<uint32_t>(t->uses.size()-loop.use_first);t->loops.push_back(loop);
        }
        row.loop_count=static_cast<uint32_t>(t->loops.size()-row.loop_first);t->faces.push_back(row);
    }
    *out=t.release();
});}

}
