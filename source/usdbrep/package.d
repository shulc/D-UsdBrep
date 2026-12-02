// SPDX-License-Identifier: Apache-2.0
/// Owned, noncopyable D handles. Every modeling operation returns a new body.
module usdbrep;

import usdbrep.c;
import std.string : fromStringz, toStringz;
public alias Vec3=DbVec3;
public alias Bounds=DbBounds;
public alias BoxControls=DbBoxControls;
public alias TopologyCounts=DbCounts;
public alias EdgeInfo=DbEdgeInfo;
public alias ComponentLabel=DbLabel;
public alias ClosestPoint=DbClosest;
public alias Interval=DbInterval;
public alias TessellationOptions=DbTessellation;
enum BooleanOperation : int { unite=DB_UNION, subtract=DB_DIFFERENCE, intersect=DB_INTERSECTION }
enum FilletProfile : int { linear=DB_LINEAR, circular=DB_CIRCULAR, blend=DB_BLEND }

class BrepException : Exception {
    DbStatus status;
    long kernelStatus;
    this(DbStatus code,long nativeCode,string message) {
        super(message);status=code;kernelStatus=nativeCode;
    }
}
private void check(DbStatus status) {
    if(status!=DB_OK) {
        // Capture diagnostics before any cleanup or subsequent native call.
        const nativeCode=dbrep_last_kernel_status();
        const message=dbrep_last_error().fromStringz.idup;
        throw new BrepException(status,nativeCode,message);
    }
}
void initialize() {check(dbrep_initialize());}
string upstreamCommit() {return dbrep_upstream_commit().fromStringz.idup;}
uint abiVersion() nothrow @nogc {return dbrep_abi_version();}

enum ComponentDomain : uint { vertex, edge, face }

/// The body owns its native topology. Indices are local to this exact Body;
/// reacquire indices after any modeling operation. close() is idempotent.
struct Body {
    private DbBody* handle_;
    @disable this(this);
    private this(DbBody* handle) nothrow @nogc {handle_=handle;}
    ~this() nothrow @nogc {close();}
    void close() nothrow @nogc {dbrep_body_destroy(handle_);handle_=null;}
    bool valid() const nothrow @nogc {return handle_ !is null;}

    static Body box(Vec3 min,Vec3 size) {
        DbBody* p;check(dbrep_box(min,size,&p));return Body(p);
    }
    static Body sphere(Vec3 center,double radius) {
        DbBody* p;check(dbrep_sphere(center,radius,&p));return Body(p);
    }
    /// Cylinder/cone axes are +Z; origin is the base center.
    static Body cylinder(Vec3 base,double radius,double height) {
        DbBody* p;check(dbrep_cylinder(base,radius,height,&p));return Body(p);
    }
    static Body cone(Vec3 base,double baseRadius,double topRadius,double height) {
        DbBody* p;check(dbrep_cone(base,baseRadius,topRadius,height,&p));return Body(p);
    }
    static Body torus(Vec3 center,double majorRadius,double minorRadius) {
        DbBody* p;check(dbrep_torus(center,majorRadius,minorRadius,&p));return Body(p);
    }
    Body withComponentLabels(scope const(ComponentLabel)[] vertices,scope const(ComponentLabel)[] edges,scope const(ComponentLabel)[] faces) const {
        DbBody* p;check(dbrep_with_component_labels(handle_,vertices.ptr,vertices.length,edges.ptr,edges.length,faces.ptr,faces.length,&p));return Body(p);
    }
    BoundaryTopology topology(double chordHeight,size_t perEdgeLimit=4096,size_t totalLimit=1_000_000) const {
        DbTopology* p;check(dbrep_topology(handle_,chordHeight,perEdgeLimit,totalLimit,&p));return BoundaryTopology(p);
    }
    Body componentSubset(ComponentDomain domain,scope const(uint)[] ids,bool remainder=false) const {
        DbBody* result;
        check(dbrep_component_subset(handle_,cast(uint)domain,ids.ptr,ids.length,remainder,&result));
        return Body(result);
    }
    Body clone() const {DbBody* p;check(dbrep_body_copy(handle_,&p));return Body(p);}
    Body booleanWith(scope const ref Body other,BooleanOperation operation) const {
        DbBody* p;check(dbrep_boolean(handle_,other.handle_,operation,&p));return Body(p);
    }
    Body translated(Vec3 delta) const {DbBody* p;check(dbrep_translate(handle_,delta,&p));return Body(p);}
    Body rotated(Vec3 origin,Vec3 axis,double degrees) const {DbBody* p;check(dbrep_rotate(handle_,origin,axis,degrees,&p));return Body(p);}
    Body scaled(Vec3 factors) const {DbBody* p;check(dbrep_scale(handle_,factors,&p));return Body(p);}
    /// Remove the positive half-space; the cut boundary is open, not capped.
    Body cut(Vec3 origin,Vec3 normal) const {DbBody* p;check(dbrep_cut(handle_,origin,normal,&p));return Body(p);}
    Body filleted(scope const(uint)[] edges,double radius,FilletProfile profile=FilletProfile.circular,int continuity=1) const {
        DbBody* p;check(dbrep_fillet(handle_,edges.ptr,edges.length,radius,cast(int)profile,continuity,&p));return Body(p);
    }
    double boxRoundRadius(uint face,out DbVec3 direction) const {
        double radius;check(dbrep_box_round_info(handle_,face,&radius,&direction));return radius;
    }
    Body resizedBoxRound(uint face,double radius) const {
        DbBody* p;check(dbrep_resize_box_round(handle_,face,radius,&p));return Body(p);
    }
    Body resizedBoxRounds(scope const(uint)[] faces,scope const(double)[] radii) const {
        if(faces.length!=radii.length)throw new Exception("Each box round requires a radius");
        DbBody* p;check(dbrep_resize_box_rounds(handle_,faces.ptr,radii.ptr,faces.length,&p));return Body(p);
    }
    /// Controls are paired with this body's stable, dense face labels.
    BoxControls boxControls() const {
        BoxControls result;check(dbrep_box_controls(handle_,&result));return result;
    }
    uint[2] boxControlTarget(scope const ref BoxControls controls,ComponentDomain domain,uint ordinal) const {
        uint[2] corners;
        check(dbrep_box_control_target(handle_,&controls,domain,ordinal,&corners[0],&corners[1]));return corners;
    }
    Body movedBoxControl(scope const ref BoxControls controls,ComponentDomain domain,uint ordinal,Vec3 delta,out BoxControls updated) const {
        DbBody* result;check(dbrep_move_box_control(handle_,&controls,domain,ordinal,delta,&updated,&result));return Body(result);
    }
    DbVec3 planarFaceNormal(uint face) const {DbVec3 n;check(dbrep_planar_face_normal(handle_,face,&n));return n;}
    Body movedPlanarFace(uint face,double distance) const {
        DbBody* p;check(dbrep_move_planar_face(handle_,face,distance,&p));return Body(p);
    }
    Body filletedAll(double radius) const {DbBody* p;check(dbrep_fillet_all(handle_,radius,&p));return Body(p);}
    /// Width across the chamfer face; distinct from setback along each face.
    Body chamferedAll(double width) const {DbBody* p;check(dbrep_chamfer_all(handle_,width,&p));return Body(p);}
    Body shelled(scope const(uint)[] openFaces,double offset,bool extended=false) const {
        DbBody* p;check(dbrep_shell(handle_,openFaces.ptr,openFaces.length,offset,extended,&p));return Body(p);
    }
    Body offset(double distance,bool extended=false) const {DbBody* p;check(dbrep_offset(handle_,distance,extended,&p));return Body(p);}
    TopologyCounts counts() const {TopologyCounts r;check(dbrep_counts(handle_,&r));return r;}
    bool isManifold() const {int r;check(dbrep_is_manifold(handle_,&r));return r!=0;}
    double volume(double relativeAccuracy=1e-6) const {double r;check(dbrep_volume(handle_,relativeAccuracy,&r));return r;}
    double area(double relativeAccuracy=1e-6) const {double r;check(dbrep_area(handle_,relativeAccuracy,&r));return r;}
    Bounds bounds(bool tight=false) const {Bounds r;check(dbrep_bounds(handle_,tight,&r));return r;}
    ClosestPoint closestPoint(Vec3 p) const {ClosestPoint r;check(dbrep_closest_point(handle_,p,&r));return r;}
    Vec3 vertexPoint(uint index) const {Vec3 r;check(dbrep_vertex_point(handle_,index,&r));return r;}
    EdgeInfo edgeInfo(uint index) const {EdgeInfo r;check(dbrep_edge_info(handle_,index,&r));return r;}
    Mesh tessellate(TessellationOptions options=TessellationOptions.init) const {
        DbMesh* p;check(dbrep_tessellate(handle_,&options,&p));return Mesh(p);
    }
    static Body readSmb(string filename,bool ascii=true) {
        pathCheck(filename);DbBody* p;check(dbrep_read_smb(filename.toStringz,ascii,&p));return Body(p);
    }
    void writeSmb(string filename,bool ascii=true) const {
        pathCheck(filename);check(dbrep_write_smb(handle_,filename.toStringz,ascii));
    }
    /// Bridge two open spline profiles. Correspondence follows array order.
    static Body bridge(scope const(Vec3)[] first,scope const(Vec3)[] second) {
        DbBody* result;
        check(dbrep_bridge(first.ptr,first.length,second.ptr,second.length,&result));
        return Body(result);
    }
    static Body extrude(scope const(Curve)[] curves,Vec3 direction,double distance,bool cap=true) {
        auto handles=curveHandles(curves);DbBody* p;
        check(dbrep_linear_sweep(handles.ptr,handles.length,direction,distance,cap,&p));return Body(p);
    }
    static Body revolve(scope const(Curve)[] curves,Vec3 origin,Vec3 axis,double degrees,bool cap=true) {
        auto handles=curveHandles(curves);DbBody* p;
        check(dbrep_revolve(handles.ptr,handles.length,origin,axis,degrees,cap,&p));return Body(p);
    }
}

/// Standalone curve, independent of every Body built from it.
struct Curve {
    private DbCurve* handle_;
    @disable this(this);
    private this(DbCurve* handle) nothrow @nogc {handle_=handle;}
    ~this() nothrow @nogc {close();}
    void close() nothrow @nogc {dbrep_curve_destroy(handle_);handle_=null;}
    bool valid() const nothrow @nogc {return handle_ !is null;}
    static Curve line(Vec3 start,Vec3 end) {DbCurve* p;check(dbrep_line(start,end,&p));return Curve(p);}
    static Curve circle(Vec3 center,double radius) {DbCurve* p;check(dbrep_circle(center,radius,&p));return Curve(p);}
    static Curve interpolate(scope const(Vec3)[] points) {DbCurve* p;check(dbrep_interpolate(points.ptr,points.length,&p));return Curve(p);}
    Interval interval() const {Interval r;check(dbrep_curve_interval(handle_,&r));return r;}
    Vec3 pointAt(double parameter) const {Vec3 r;check(dbrep_curve_point(handle_,parameter,&r));return r;}
}
private const(DbCurve)*[] curveHandles(scope const(Curve)[] curves) {
    auto handles=new const(DbCurve)*[curves.length];
    foreach(i,ref c;curves)handles[i]=c.handle_;
    return handles;
}

/// Detached D arrays. Can outlive both the native Mesh and its source Body.
struct MeshArrays {
    Vec3[] points;
    uint[] indices;
    uint[] faceSizes;
    uint[] sourceFaces;
    Vec3[] cornerNormals;
}
struct Mesh {
    private DbMesh* handle_;
    @disable this(this);
    private this(DbMesh* handle) nothrow @nogc {handle_=handle;}
    ~this() nothrow @nogc {close();}
    void close() nothrow @nogc {dbrep_mesh_destroy(handle_);handle_=null;}
    bool valid() const nothrow @nogc {return handle_ !is null;}
    MeshArrays arrays() const {
        DbMeshView view;check(dbrep_mesh_view(handle_,&view));
        return MeshArrays(view.points[0..view.point_count].dup,
            view.indices[0..view.index_count].dup,view.face_sizes[0..view.face_count].dup,
            view.source_faces[0..view.face_count].dup,view.corner_normals[0..view.index_count].dup);
    }
}
private void pathCheck(string path) {
    import std.algorithm.searching : canFind;
    if(path.length==0||path.canFind('\0'))throw new BrepException(DB_INVALID_ARGUMENT,0,"filename is empty or contains NUL");
}

// Ownership types must never silently duplicate native handles.
static assert(!__traits(compiles, {Body a;Body b=a;}));
static assert(!__traits(compiles, {Curve a;Curve b=a;}));
static assert(!__traits(compiles, {Mesh a;Mesh b=a;}));

struct BoundaryArrays {
    DbBoundaryVertex[] vertices;
    DbBoundaryEdge[] edges;
    DbBoundaryFace[] faces;
    DbBoundaryLoop[] loops;
    DbBoundaryUse[] uses;
    Vec3[] samples;
}
struct BoundaryTopology {
    private DbTopology* handle_;
    @disable this(this);
    private this(DbTopology* p) nothrow @nogc {handle_=p;}
    ~this() nothrow @nogc {close();}
    void close() nothrow @nogc {dbrep_topology_destroy(handle_);handle_=null;}
    bool valid() const nothrow @nogc {return handle_ !is null;}
    BoundaryArrays arrays() const {
        DbTopologyView v;check(dbrep_topology_view(handle_,&v));
        return BoundaryArrays(v.vertices[0..v.vertex_count].dup,v.edges[0..v.edge_count].dup,v.faces[0..v.face_count].dup,
            v.loops[0..v.loop_count].dup,v.uses[0..v.use_count].dup,v.samples[0..v.sample_count].dup);
    }
}
static assert(!__traits(compiles, {BoundaryTopology a;BoundaryTopology b=a;}));
