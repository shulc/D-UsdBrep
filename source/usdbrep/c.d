// SPDX-License-Identifier: Apache-2.0
/// ABI v1: see native/usdbrep.h for lifetime, threading and error contracts.
module usdbrep.c;

struct DbBody;
struct DbCurve;
struct DbMesh;
struct DbVec3 { double x=0, y=0, z=0; }
struct DbBoxControls { DbVec3[8] corners; double[12] radii; ubyte[26] face_roles; }
struct DbBounds { DbVec3 min, max; }
struct DbCounts { size_t vertices, edges, faces; }
struct DbEdgeInfo { DbVec3 start, end; double length=0; }
struct DbClosest { DbVec3 point; double distance=0; }
struct DbInterval { double min=0, max=0; }
struct DbTessellation {
    double chord_height=0;
    double curve_angle_degrees=25;
    double surface_angle_degrees=25;
    double max_edge_length=0;
    double max_aspect_ratio=0;
}
struct DbMeshView {
    const(DbVec3)* points;
    size_t point_count;
    const(uint)* indices;
    size_t index_count;
    const(uint)* face_sizes;
    const(uint)* source_faces;
    size_t face_count;
    const(DbVec3)* corner_normals;
}
struct DbTopology;
struct DbLabel { ulong first,second; }
struct DbBoundaryVertex { DbLabel label;DbVec3 point; }
struct DbBoundaryEdge { DbLabel label;uint start_vertex,end_vertex,sample_first,sample_count,closed,seam,degenerate; }
struct DbBoundaryFace { DbLabel label;uint loop_first,loop_count; }
struct DbBoundaryLoop { uint face,use_first,use_count,vertex; }
struct DbBoundaryUse { uint edge,reversed; }
struct DbTopologyView {
    const(DbBoundaryVertex)* vertices;size_t vertex_count;
    const(DbBoundaryEdge)* edges;size_t edge_count;
    const(DbBoundaryFace)* faces;size_t face_count;
    const(DbBoundaryLoop)* loops;size_t loop_count;
    const(DbBoundaryUse)* uses;size_t use_count;
    const(DbVec3)* samples;size_t sample_count;
}
alias DbStatus=int;
enum : DbStatus { DB_OK=0, DB_INVALID_ARGUMENT=1, DB_KERNEL_ERROR=2,
    DB_OUT_OF_MEMORY=3, DB_EXCEPTION=4, DB_UNSUPPORTED=5 }
enum : int { DB_UNION=0, DB_DIFFERENCE=1, DB_INTERSECTION=2 }
enum : int { DB_LINEAR=0, DB_CIRCULAR=1, DB_BLEND=2 }

extern(C) nothrow @nogc {
    DbStatus dbrep_with_component_labels(const(DbBody)*,const(DbLabel)*,size_t,const(DbLabel)*,size_t,const(DbLabel)*,size_t,DbBody**);
    DbStatus dbrep_topology(const(DbBody)*,double,size_t,size_t,DbTopology**);
    DbStatus dbrep_topology_view(const(DbTopology)*,DbTopologyView*);
    void dbrep_topology_destroy(DbTopology*);
    uint dbrep_abi_version();
    const(char)* dbrep_upstream_commit();
    const(char)* dbrep_last_error();
    long dbrep_last_kernel_status();
    DbStatus dbrep_initialize();
    void dbrep_body_destroy(DbBody*);
    void dbrep_curve_destroy(DbCurve*);
    void dbrep_mesh_destroy(DbMesh*);
    DbStatus dbrep_box(DbVec3,DbVec3,DbBody**);
    DbStatus dbrep_sphere(DbVec3,double,DbBody**);
    DbStatus dbrep_cylinder(DbVec3,double,double,DbBody**);
    DbStatus dbrep_cone(DbVec3,double,double,double,DbBody**);
    DbStatus dbrep_torus(DbVec3,double,double,DbBody**);
    DbStatus dbrep_component_subset(const(DbBody)*,uint,const(uint)*,size_t,int,DbBody**);
    DbStatus dbrep_body_copy(const(DbBody)*,DbBody**);
    DbStatus dbrep_boolean(const(DbBody)*,const(DbBody)*,int,DbBody**);
    DbStatus dbrep_translate(const(DbBody)*,DbVec3,DbBody**);
    DbStatus dbrep_rotate(const(DbBody)*,DbVec3,DbVec3,double,DbBody**);
    DbStatus dbrep_scale(const(DbBody)*,DbVec3,DbBody**);
    DbStatus dbrep_cut(const(DbBody)*,DbVec3,DbVec3,DbBody**);
    DbStatus dbrep_box_controls(const(DbBody)*,DbBoxControls*);
    DbStatus dbrep_box_control_target(const(DbBody)*,const(DbBoxControls)*,uint,uint,uint*,uint*);
    DbStatus dbrep_move_box_control(const(DbBody)*,const(DbBoxControls)*,uint,uint,DbVec3,DbBoxControls*,DbBody**);
    DbStatus dbrep_planar_face_normal(const(DbBody)*,uint,DbVec3*);
    DbStatus dbrep_move_planar_face(const(DbBody)*,uint,double,DbBody**);
    DbStatus dbrep_box_round_info(const(DbBody)*,uint,double*,DbVec3*);
    DbStatus dbrep_resize_box_round(const(DbBody)*,uint,double,DbBody**);
    DbStatus dbrep_resize_box_rounds(const(DbBody)*,const(uint)*,const(double)*,size_t,DbBody**);
    DbStatus dbrep_fillet(const(DbBody)*,const(uint)*,size_t,double,int,int,DbBody**);
    DbStatus dbrep_fillet_all(const(DbBody)*,double,DbBody**);
    DbStatus dbrep_chamfer_all(const(DbBody)*,double,DbBody**);
    DbStatus dbrep_shell(const(DbBody)*,const(uint)*,size_t,double,int,DbBody**);
    DbStatus dbrep_offset(const(DbBody)*,double,int,DbBody**);
    DbStatus dbrep_counts(const(DbBody)*,DbCounts*);
    DbStatus dbrep_is_manifold(const(DbBody)*,int*);
    DbStatus dbrep_volume(const(DbBody)*,double,double*);
    DbStatus dbrep_area(const(DbBody)*,double,double*);
    DbStatus dbrep_bounds(const(DbBody)*,int,DbBounds*);
    DbStatus dbrep_closest_point(const(DbBody)*,DbVec3,DbClosest*);
    DbStatus dbrep_vertex_point(const(DbBody)*,uint,DbVec3*);
    DbStatus dbrep_edge_info(const(DbBody)*,uint,DbEdgeInfo*);
    DbStatus dbrep_tessellate(const(DbBody)*,const(DbTessellation)*,DbMesh**);
    DbStatus dbrep_mesh_view(const(DbMesh)*,DbMeshView*);
    DbStatus dbrep_line(DbVec3,DbVec3,DbCurve**);
    DbStatus dbrep_circle(DbVec3,double,DbCurve**);
    DbStatus dbrep_interpolate(const(DbVec3)*,size_t,DbCurve**);
    DbStatus dbrep_curve_interval(const(DbCurve)*,DbInterval*);
    DbStatus dbrep_curve_point(const(DbCurve)*,double,DbVec3*);
    DbStatus dbrep_bridge(const(DbVec3)*,size_t,const(DbVec3)*,size_t,DbBody**);
    DbStatus dbrep_linear_sweep(const(DbCurve*)*,size_t,DbVec3,double,int,DbBody**);
    DbStatus dbrep_revolve(const(DbCurve*)*,size_t,DbVec3,DbVec3,double,int,DbBody**);
    DbStatus dbrep_read_smb(const(char)*,int,DbBody**);
    DbStatus dbrep_write_smb(const(DbBody)*,const(char)*,int);
}

static assert(DbVec3.sizeof==24 && DbTessellation.sizeof==40);
static assert(DbVec3.x.offsetof==0 && DbVec3.y.offsetof==8 && DbVec3.z.offsetof==16);
static assert(long.sizeof==8 && uint.sizeof==4 && DbStatus.sizeof==4);
