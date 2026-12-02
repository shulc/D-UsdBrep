// SPDX-License-Identifier: Apache-2.0
#ifndef D_USDBREP_H
#define D_USDBREP_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* ABI v1. All modeling calls are serialized inside this runtime. Every producer
 * leaves its inputs unchanged and sets *out=NULL on failure. Output slots must
 * not already own a handle. Free only with the matching destroy function.
 * Never use a handle after destroy, or destroy it concurrently with another call.
 * Native crashes/abort cannot be caught: isolate untrusted jobs in processes. */
typedef struct DbTopology DbTopology;
typedef struct DbLabel { uint64_t first, second; } DbLabel;
typedef struct DbBody DbBody;
typedef struct DbCurve DbCurve;
typedef struct DbMesh DbMesh;
typedef struct DbVec3 { double x, y, z; } DbVec3;
typedef struct DbBounds { DbVec3 min, max; } DbBounds;
/* Local sharp supports. Each bit in face_roles selects one of the six sides;
 * roles are indexed by the caller's dense, one-based face label minus one. */
typedef struct DbBoxControls {
    DbVec3 corners[8];
    double radii[12];
    uint8_t face_roles[26];
} DbBoxControls;
typedef struct DbCounts { size_t vertices, edges, faces; } DbCounts;
typedef struct DbEdgeInfo { DbVec3 start, end; double length; } DbEdgeInfo;
typedef struct DbClosest { DbVec3 point; double distance; } DbClosest;
typedef struct DbInterval { double min, max; } DbInterval;
typedef struct DbTessellation {
    double chord_height, curve_angle_degrees, surface_angle_degrees;
    double max_edge_length, max_aspect_ratio;
} DbTessellation;
/* Borrowed arrays live until mesh_destroy; no array references the source body.
 * Normals are per polygon corner. source_faces has one entry per polygon,
 * indexing the source body's face list; UINT32_MAX means unavailable.
 * XYZ are double precision. Polygon indices are uint32_t. */
typedef struct DbMeshView {
    const DbVec3* points;
    size_t point_count;
    const uint32_t* indices;
    size_t index_count;
    const uint32_t* face_sizes;
    const uint32_t* source_faces;
    size_t face_count;
    const DbVec3* corner_normals;
} DbMeshView;

/* Index fields refer to this immutable snapshot. UINT32_MAX means no endpoint
 * or no isolated loop vertex. A vertex-loop has no edge uses and carries its
 * exact vertex index; other loops carry ordered uses. reversed=1 means the
 * edge's trimmed interval is traversed max->min (SM_OT_OPPOSITE).
 * Edge samples are display approximations. Per-edge budget is [5,65536], total
 * budget is [per-edge,8000000]; failure returns no partial snapshot.
 * Label value 123456789 is reserved by the native file codec and rejected. */
typedef struct DbBoundaryVertex { DbLabel label; DbVec3 point; } DbBoundaryVertex;
typedef struct DbBoundaryEdge {
    DbLabel label;
    uint32_t start_vertex, end_vertex, sample_first, sample_count, closed, seam, degenerate;
} DbBoundaryEdge;
typedef struct DbBoundaryFace { DbLabel label; uint32_t loop_first, loop_count; } DbBoundaryFace;
typedef struct DbBoundaryLoop { uint32_t face, use_first, use_count, vertex; } DbBoundaryLoop;
typedef struct DbBoundaryUse { uint32_t edge, reversed; } DbBoundaryUse;
typedef struct DbTopologyView {
    const DbBoundaryVertex* vertices; size_t vertex_count;
    const DbBoundaryEdge* edges; size_t edge_count;
    const DbBoundaryFace* faces; size_t face_count;
    const DbBoundaryLoop* loops; size_t loop_count;
    const DbBoundaryUse* uses; size_t use_count;
    const DbVec3* samples; size_t sample_count;
} DbTopologyView;
typedef int32_t DbStatus;
enum { DB_OK=0, DB_INVALID_ARGUMENT=1, DB_KERNEL_ERROR=2, DB_OUT_OF_MEMORY=3,
       DB_EXCEPTION=4, DB_UNSUPPORTED=5 };
enum { DB_UNION=0, DB_DIFFERENCE=1, DB_INTERSECTION=2 };
enum { DB_LINEAR=0, DB_CIRCULAR=1, DB_BLEND=2 };
/* Errors are thread-local, valid until the next status-returning call on that
 * thread. destroy preserves diagnostics. kernel_status is 0 for bridge errors;
 * upstream success is SM_SUCCESS=1000, normalized to DB_OK here. */
/* Component labels occupy the persistent SMLib user-index pair. This call
 * requires complete caller-provided tables, changes only a deep copy, and does
 * not reserve or overwrite fields on the input. Preserve foreign labels before
 * applying a private namespace; IDs have no meaning outside their source body.
 * Topology views own their records and trimmed-edge samples independently of
 * the source body. Local indices are not persistent labels. */
DbStatus dbrep_with_component_labels(const DbBody*,const DbLabel*,size_t,const DbLabel*,size_t,const DbLabel*,size_t,DbBody**);
DbStatus dbrep_topology(const DbBody*,double,size_t,size_t,DbTopology**);
DbStatus dbrep_topology_view(const DbTopology*,DbTopologyView*);
void dbrep_topology_destroy(DbTopology*);
uint32_t dbrep_abi_version(void);
const char* dbrep_upstream_commit(void);
const char* dbrep_last_error(void);
int64_t dbrep_last_kernel_status(void);
DbStatus dbrep_initialize(void);
void dbrep_body_destroy(DbBody* body);
void dbrep_curve_destroy(DbCurve* curve);
void dbrep_mesh_destroy(DbMesh* mesh);

DbStatus dbrep_box(DbVec3 min, DbVec3 size, DbBody** out);
DbStatus dbrep_sphere(DbVec3 center, double radius, DbBody** out);
DbStatus dbrep_cylinder(DbVec3 base, double radius, double height, DbBody** out);
DbStatus dbrep_cone(DbVec3 base, double base_radius, double top_radius, double height, DbBody** out);
DbStatus dbrep_torus(DbVec3 center, double major_radius, double minor_radius, DbBody** out);
/* Extract selected topology with its boundary (domain 0 vertex, 1 edge, 2 face).
 * With remainder=1 remove selected components and their incident faces.
 * Output owns its topology; a completely removed body has zero components. */
DbStatus dbrep_component_subset(const DbBody*,uint32_t domain,const uint32_t* indices,
                                size_t count,int32_t remainder,DbBody** out);
DbStatus dbrep_body_copy(const DbBody* body, DbBody** out);
DbStatus dbrep_boolean(const DbBody* a, const DbBody* b, int32_t operation, DbBody** out);
DbStatus dbrep_translate(const DbBody* body, DbVec3 delta, DbBody** out);
DbStatus dbrep_rotate(const DbBody* body, DbVec3 origin, DbVec3 axis, double degrees, DbBody** out);
DbStatus dbrep_scale(const DbBody* body, DbVec3 factors, DbBody** out);
/* Remove the positive side of the plane, leaving an OPEN boundary (no cap). */
DbStatus dbrep_cut(const DbBody* body, DbVec3 origin, DbVec3 normal, DbBody** out);
/* Control data describes one exact revision with unique dense 1-based face
 * labels. Persist it alongside the returned body. Domain 0 selects a corner,
 * domain 1 a longitudinal edge. Indices address the supplied body's topology.
 * The caller supplies a displacement in local coordinates for both endpoints. */
DbStatus dbrep_box_controls(const DbBody*,DbBoxControls* out);
DbStatus dbrep_box_control_target(const DbBody*,const DbBoxControls*,uint32_t domain,uint32_t ordinal,
                                  uint32_t* first,uint32_t* last);
DbStatus dbrep_move_box_control(const DbBody*,const DbBoxControls*,uint32_t domain,uint32_t ordinal,
                                DbVec3 local_delta,DbBoxControls* updated,DbBody** out);
/* Move an outer planar cap of a prismatic solid along its outward normal.
 * Parallel straight walls change length; cap blends translate rigidly. The
 * operation preserves user labels and rejects unsupported wall topology. */
DbStatus dbrep_planar_face_normal(const DbBody*,uint32_t face,DbVec3* out);
DbStatus dbrep_move_planar_face(const DbBody*,uint32_t face,double distance,DbBody** out);
/* Recognized local-axis box with one circular edge, four around one side, or twelve circular edges.
 * Direction points toward increasing radius. Faces retain labels; uniquely
 * corresponding edges/vertices retain theirs, ambiguous or new ones get zero. */
DbStatus dbrep_box_round_info(const DbBody*,uint32_t,double* radius,DbVec3* direction);
DbStatus dbrep_resize_box_round(const DbBody*,uint32_t,double radius,DbBody** out);
DbStatus dbrep_resize_box_rounds(const DbBody*,const uint32_t* faces,const double* radii,size_t count,DbBody** out);
DbStatus dbrep_fillet(const DbBody* body, const uint32_t* edges, size_t count,
                     double radius, int32_t profile, int32_t continuity, DbBody** out);
DbStatus dbrep_fillet_all(const DbBody* body, double radius, DbBody** out);
DbStatus dbrep_chamfer_all(const DbBody* body, double width, DbBody** out);
DbStatus dbrep_shell(const DbBody* body, const uint32_t* open_faces, size_t count,
                    double offset, int32_t extended, DbBody** out);
DbStatus dbrep_offset(const DbBody* body, double offset, int32_t extended, DbBody** out);

DbStatus dbrep_counts(const DbBody* body, DbCounts* out);
DbStatus dbrep_is_manifold(const DbBody* body, int32_t* out);
DbStatus dbrep_volume(const DbBody* body, double relative_accuracy, double* out);
DbStatus dbrep_area(const DbBody* body, double relative_accuracy, double* out);
DbStatus dbrep_bounds(const DbBody* body, int32_t tight, DbBounds* out);
DbStatus dbrep_closest_point(const DbBody* body, DbVec3 point, DbClosest* out);
DbStatus dbrep_vertex_point(const DbBody* body, uint32_t index, DbVec3* out);
DbStatus dbrep_edge_info(const DbBody* body, uint32_t index, DbEdgeInfo* out);
DbStatus dbrep_tessellate(const DbBody* body, const DbTessellation* options, DbMesh** out);
DbStatus dbrep_mesh_view(const DbMesh* mesh, DbMeshView* out);

DbStatus dbrep_line(DbVec3 start, DbVec3 end, DbCurve** out);
/* Circle lies in the XY plane. Interpolating spline needs >=4 finite points. */
DbStatus dbrep_circle(DbVec3 center, double radius, DbCurve** out);
DbStatus dbrep_interpolate(const DbVec3* points, size_t count, DbCurve** out);
DbStatus dbrep_curve_interval(const DbCurve* curve, DbInterval* out);
DbStatus dbrep_curve_point(const DbCurve* curve, double parameter, DbVec3* out);
/* Single ruled sheet through two ordered, open interpolating profiles.
 * Sites are uniformly parameterized in the supplied direction. */
DbStatus dbrep_bridge(const DbVec3* first, size_t first_count,
                      const DbVec3* second, size_t second_count, DbBody** out);
DbStatus dbrep_linear_sweep(const DbCurve* const* curves, size_t count, DbVec3 direction,
                           double distance, int32_t cap, DbBody** out);
DbStatus dbrep_revolve(const DbCurve* const* curves, size_t count, DbVec3 origin,
                      DbVec3 axis, double degrees, int32_t cap, DbBody** out);
/* Native SMLib persistence (.smb), not USD/STEP. ASCII flag is 0 or 1. */
DbStatus dbrep_read_smb(const char* filename, int32_t ascii, DbBody** out);
DbStatus dbrep_write_smb(const DbBody* body, const char* filename, int32_t ascii);

#ifdef __cplusplus
}
#endif
#endif
