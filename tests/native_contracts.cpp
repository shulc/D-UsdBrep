// SPDX-License-Identifier: Apache-2.0
#include "usdbrep.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>

#define EXPECT(x) do {if(!(x)){std::fprintf(stderr,"%s:%d: %s; %s\n",__FILE__,__LINE__,#x,dbrep_last_error());std::abort();}} while(0)
#define OK(x) EXPECT((x)==DB_OK)
struct BodyOwner {
    DbBody* p=nullptr;
    ~BodyOwner(){dbrep_body_destroy(p);}
    BodyOwner()=default;
    BodyOwner(const BodyOwner&)=delete;
};
double volume(const DbBody* b){double v=0;OK(dbrep_volume(b,1e-6,&v));return v;}
bool near(double a,double b,double tol=1e-5){return std::abs(a-b)<tol;}

// Four side planes share the top ring. The quarter circles meet at mitres.
void checkSideMoves(const DbBody* rounded,DbCounts counts) {
    unsigned sides=0;
    for(uint32_t f=0;f<counts.faces;++f) {
        DbVec3 n;
        if(dbrep_planar_face_normal(rounded,f,&n)!=DB_OK||std::abs(n.z)>.5)continue;
        ++sides;
        for(double d:{5.,-4.}) {
            BodyOwner moved;OK(dbrep_move_planar_face(rounded,f,d,&moved.p));
            DbBounds bounds;OK(dbrep_bounds(moved.p,1,&bounds));
            EXPECT(near(bounds.min.x,std::min(n.x,0.)*d)&&near(bounds.max.x,40+std::max(n.x,0.)*d));
            EXPECT(near(bounds.min.y,std::min(n.y,0.)*d)&&near(bounds.max.y,30+std::max(n.y,0.)*d));
            EXPECT(near(bounds.min.z,0)&&near(bounds.max.z,20));
            const double width=bounds.max.x-bounds.min.x,depth=bounds.max.y-bounds.min.y;
            const double cx=bounds.min.x+width/2,cy=bounds.min.y+depth/2;
            const double corner=3*(1-std::sqrt(.5));
            for(double sign:{-1.,1.}) {
                for(DbVec3 sample:std::vector<DbVec3>{{cx+sign*(width/2-corner),cy,20-corner},
                                                      {cx,cy+sign*(depth/2-corner),20-corner},
                                                      {cx+sign*(width/2-corner),cy+(depth/2-corner),20-corner}}) {
                    DbClosest q;OK(dbrep_closest_point(moved.p,sample,&q));EXPECT(q.distance<1e-5);
                }
            }
            int solid=0;OK(dbrep_is_manifold(moved.p,&solid));EXPECT(solid);
            const double area=(std::abs(n.x)>.5?30.:40.)*20.-2*(1-std::acos(-1.)/4)*9.;
            EXPECT(near(volume(moved.p)-volume(rounded),d*area,.01));
        }
    }
    EXPECT(sides==4);
    BodyOwner rotated;
    OK(dbrep_rotate(rounded,{7,-4,150},{1,2,-3},27,&rotated.p));
    unsigned rotatedSides=0;
    for(uint32_t f=0;f<counts.faces;++f) {
        DbVec3 n;
        if(dbrep_planar_face_normal(rotated.p,f,&n)!=DB_OK||std::abs(n.z)>.5)continue;
        BodyOwner moved;OK(dbrep_move_planar_face(rotated.p,f,-23,&moved.p));
        int solid=0;OK(dbrep_is_manifold(moved.p,&solid));EXPECT(solid);
        ++rotatedSides;
    }
    EXPECT(rotatedSides==4);

    // Repeated expansion/contraction must also restore the underlying
    // support domains; oversized untrimmed cylinders eventually lose precision.
    BodyOwner current;
    for(unsigned step=0;step<48;++step) {
        auto* source=step?current.p:rounded;
        uint32_t face=0;
        for(;face<counts.faces;++face) {
            DbVec3 n;
            if(dbrep_planar_face_normal(source,face,&n)==DB_OK&&n.x>.99)break;
        }
        EXPECT(face<counts.faces);
        DbBody* result=nullptr;
        OK(dbrep_move_planar_face(source,face,step%2?-20.:20.,&result));
        dbrep_body_destroy(current.p);current.p=result;
    }
    EXPECT(near(volume(current.p),volume(rounded),.01));
}

void checkFaceMove(unsigned selectedCount) {
    BodyOwner box,rounded;
    OK(dbrep_box({0,0,0},{40,30,20},&box.p));
    std::vector<uint32_t> ids;
    for(uint32_t i=0;i<12;++i){
        DbEdgeInfo edge;OK(dbrep_edge_info(box.p,i,&edge));
        if(selectedCount==12||(edge.start.z==20&&edge.end.z==20&&ids.size()<selectedCount))ids.push_back(i);
    }
    OK(dbrep_fillet(box.p,ids.data(),ids.size(),3,DB_CIRCULAR,1,&rounded.p));
    DbCounts counts;OK(dbrep_counts(rounded.p,&counts));
    uint32_t top=UINT32_MAX;
    for(uint32_t i=0;i<counts.faces;++i){
        DbVec3 n;
        if(dbrep_planar_face_normal(rounded.p,i,&n)==DB_OK&&near(n.z,1))top=i;
    }
    EXPECT(top!=UINT32_MAX);
    const double area=selectedCount==12?1200-(4-std::acos(-1.))*9:1200;
    for(double delta:{5.,-4.}){
        BodyOwner moved;OK(dbrep_move_planar_face(rounded.p,top,delta,&moved.p));
        DbBounds bounds;OK(dbrep_bounds(moved.p,1,&bounds));
        EXPECT(near(bounds.min.z,0)&&near(bounds.max.z,20+delta));
        EXPECT(near(volume(moved.p)-volume(rounded.p),delta*area,.01));
        // Sample the 45 degree point on the top/front fillet.
        DbClosest closest;const double corner=3*(1-std::sqrt(.5));
        OK(dbrep_closest_point(moved.p,{20,corner,20+delta-corner},&closest));
        if(selectedCount!=1)EXPECT(closest.distance<1e-5);
        int solid=0;OK(dbrep_is_manifold(moved.p,&solid));EXPECT(solid);
    }
    if(selectedCount==4)checkSideMoves(rounded.p,counts);
    if(selectedCount==12) {
        // A non-axis-aligned imported solid and a second edit after file IO.
        std::vector<DbLabel> vertices(counts.vertices),edges(counts.edges),faces(counts.faces);
        for(size_t i=0;i<vertices.size();++i)vertices[i]={i+1,11};
        for(size_t i=0;i<edges.size();++i)edges[i]={i+1,22};
        for(size_t i=0;i<faces.size();++i)faces[i]={i+1,33};
        BodyOwner tagged,rotated,first,loaded,second;
        OK(dbrep_with_component_labels(rounded.p,vertices.data(),vertices.size(),edges.data(),edges.size(),faces.data(),faces.size(),&tagged.p));
        OK(dbrep_rotate(tagged.p,{0,0,0},{1,0,0},30,&rotated.p));
        auto target=[&](DbBody* model) {
            DbTopology* t=nullptr;OK(dbrep_topology(model,.01,4096,100000,&t));DbTopologyView view;OK(dbrep_topology_view(t,&view));
            uint32_t f=UINT32_MAX;
            for(uint32_t i=0;i<view.face_count;++i)if(view.faces[i].label.first==top+1&&view.faces[i].label.second==33)f=i;
            dbrep_topology_destroy(t);EXPECT(f!=UINT32_MAX);return f;
        };
        DbVec3 n;OK(dbrep_planar_face_normal(rotated.p,target(rotated.p),&n));EXPECT(near(n.y,-.5));
        OK(dbrep_move_planar_face(rotated.p,target(rotated.p),5,&first.p));
        OK(dbrep_write_smb(first.p,"face-move.smb",1));OK(dbrep_read_smb("face-move.smb",1,&loaded.p));std::remove("face-move.smb");
        OK(dbrep_move_planar_face(loaded.p,target(loaded.p),-4,&second.p));
        EXPECT(near(volume(second.p)-volume(rounded.p),area,.01));
        DbTopology* t=nullptr;OK(dbrep_topology(second.p,.01,4096,100000,&t));DbTopologyView view;OK(dbrep_topology_view(t,&view));
        auto labels=[](auto* rows,size_t count,uint64_t tag) {
            std::vector<bool> seen(count);
            for(size_t i=0;i<count;++i) {
                auto l=rows[i].label;EXPECT(l.second==tag&&l.first&&l.first<=count&&!seen[l.first-1]);seen[l.first-1]=true;
            }
        };
        labels(view.vertices,view.vertex_count,11);labels(view.edges,view.edge_count,22);labels(view.faces,view.face_count,33);
        dbrep_topology_destroy(t);
    }
    BodyOwner failed;EXPECT(dbrep_move_planar_face(rounded.p,top,-20,&failed.p)!=DB_OK&&!failed.p);
}

void checkBoxRoundEdit(unsigned count) {
    BodyOwner box,rounded,loaded;
    OK(dbrep_box({-1,-1,-1},{2,2,2},&box.p));
    std::vector<uint32_t> edges;
    for(uint32_t i=0;i<12;i++){
        DbEdgeInfo edge;OK(dbrep_edge_info(box.p,i,&edge));
        if(count==12||(count==4?(edge.start.z==1&&edge.end.z==1):
                (edge.start.x==-1&&edge.end.x==-1&&edge.start.y==1&&edge.end.y==1)))edges.push_back(i);
    }
    OK(dbrep_fillet(box.p,edges.data(),edges.size(),.2,DB_CIRCULAR,1,&rounded.p));
    const char* path="box-round.smb";
    OK(dbrep_write_smb(rounded.p,path,1));OK(dbrep_read_smb(path,1,&loaded.p));
    for(double target:{.35,.12,.2}){
        DbCounts counts;OK(dbrep_counts(loaded.p,&counts));uint32_t face=UINT32_MAX;
        for(uint32_t i=0;i<counts.faces;i++){
            double radius;DbVec3 n;
            if(dbrep_box_round_info(loaded.p,i,&radius,&n)==DB_OK&&(count==1||(n.x<-.5&&n.z<-.5)))face=i;
        }
        EXPECT(face!=UINT32_MAX);BodyOwner edited;
        OK(dbrep_resize_box_round(loaded.p,face,target,&edited.p));
        int32_t solid=0;OK(dbrep_is_manifold(edited.p,&solid));EXPECT(solid);
        OK(dbrep_write_smb(edited.p,path,1));dbrep_body_destroy(loaded.p);loaded.p=nullptr;
        OK(dbrep_read_smb(path,1,&loaded.p));unsigned rounds=0;
        for(uint32_t i=0;i<counts.faces;i++){
            double radius;DbVec3 n;
            if(dbrep_box_round_info(loaded.p,i,&radius,&n)!=DB_OK)continue;
            ++rounds;EXPECT(near(radius,count==1||(n.x<-.5&&n.z<-.5)?target:.2));
        }
        EXPECT(rounds==edges.size());
    }
    if(count==12){
        // Include repeated small drags from an SMB with unequal upper strips.
        const double upper[][2]={
            {.200001,.200001},{.199999,.199999},{.2,.200001},{.2,.199999},
            {.200001,.2},{.199999,.2},{.120001,.200001},{.119999,.199999},{.1201,.2001},{.121,.201},{.119,.199},{.122,.202},{.136,.216},
            {double(.12f)+double(.22f)-.2f,double(.22f)},{.24,.24},{.15,.15},
            // A law span reaches two adjacent doubles while fitting this corner.
            {double(.12f)+0.5989999175071716-.2f,0.5989999175071716}
        };
        for(const auto& target:upper){
            std::vector<uint32_t> faces;std::vector<double> radii;
            for(uint32_t f=0;f<26;++f){
                double r;DbVec3 n;
                if(dbrep_box_round_info(loaded.p,f,&r,&n)==DB_OK&&n.z<-.5){
                    faces.push_back(f);radii.push_back(target[n.x<-.5?0:1]);
                }
            }
            EXPECT(faces.size()==4);BodyOwner edited;
            OK(dbrep_resize_box_rounds(loaded.p,faces.data(),radii.data(),faces.size(),&edited.p));
            OK(dbrep_write_smb(edited.p,path,1));dbrep_body_destroy(loaded.p);loaded.p=nullptr;
            OK(dbrep_read_smb(path,1,&loaded.p));
            unsigned strips=0;
            for(uint32_t f=0;f<26;++f){
                double r;DbVec3 n;
                if(dbrep_box_round_info(loaded.p,f,&r,&n)==DB_OK){
                    ++strips;
                    const double expected=target[n.x<-.5?0:1];
                    EXPECT(std::abs(r-(n.z<-.5?expected:.2))<2e-8);
                }
            }
            EXPECT(strips==12);
        }
    }
    std::remove(path);
}

void checkControlMove(unsigned count,bool mixed){
    BodyOwner box,rounded,changed,tagged,loaded;
    OK(dbrep_box({-1,-1,-1},{2,2,2},&box.p));
    auto source=box.p;
    std::vector<uint32_t> edges;
    for(uint32_t i=0;i<12;++i){
        DbEdgeInfo e;OK(dbrep_edge_info(source,i,&e));
        if(count==12||(e.start.z==1&&e.end.z==1&&(count==4||(count==1&&e.start.y==1&&e.end.y==1))))
            edges.push_back(i);
    }
    EXPECT(edges.size()==count);
    if(count){
        OK(dbrep_fillet(source,edges.data(),count,.2,DB_CIRCULAR,1,&rounded.p));
        source=rounded.p;
    }
    DbCounts n;OK(dbrep_counts(source,&n));
    if(mixed){
        std::vector<uint32_t> ids;std::vector<double> rs;
        for(uint32_t i=0;i<n.faces;++i){
            double radius;DbVec3 norm;
            if(dbrep_box_round_info(source,i,&radius,&norm)==DB_OK&&norm.z<-.5&&(norm.x<-.5||norm.y<-.5)){
                ids.push_back(i);rs.push_back(norm.x<-.5?.16:.12);
            }
        }
        EXPECT(ids.size()==2);
        OK(dbrep_resize_box_rounds(source,ids.data(),rs.data(),ids.size(),&changed.p));source=changed.p;
        OK(dbrep_counts(source,&n));
    }
    std::vector<DbLabel> vertices(n.vertices),edgeLabels(n.edges),faces(n.faces);
    for(auto labels:{&vertices,&edgeLabels,&faces})for(uint32_t i=0;i<labels->size();++i)(*labels)[i]={i+1,3};
    OK(dbrep_with_component_labels(source,vertices.data(),vertices.size(),edgeLabels.data(),edgeLabels.size(),
        faces.data(),faces.size(),&tagged.p));
    const char* path="box-controls.smb";
    OK(dbrep_write_smb(tagged.p,path,1));OK(dbrep_read_smb(path,1,&loaded.p));std::remove(path);
    DbBoxControls controls{};OK(dbrep_box_controls(loaded.p,&controls));
    for(unsigned mode:{0u,1u}){
        unsigned ordinal=0,limit=mode?n.edges:n.vertices;
        for(;ordinal<limit;++ordinal){
            uint32_t first,last;
            if(dbrep_box_control_target(loaded.p,&controls,mode,ordinal,&first,&last)==DB_OK&&last==7&&first==(mode?6u:7u))break;
        }
        EXPECT(ordinal<limit);
        for(double delta:{-.2,.02,.2}){
            BodyOwner result;DbBoxControls next{};
            OK(dbrep_move_box_control(loaded.p,&controls,mode,ordinal,{0,0,delta},&next,&result.p));
            for(unsigned k=0;k<8;++k){
                EXPECT(near(next.corners[k].x,controls.corners[k].x)&&near(next.corners[k].y,controls.corners[k].y));
                EXPECT(near(next.corners[k].z,controls.corners[k].z+(k==7||(mode&&k==6)?delta:0)));
            }
            EXPECT(!std::memcmp(next.radii,controls.radii,sizeof(next.radii)));
            int32_t manifold;OK(dbrep_is_manifold(result.p,&manifold));EXPECT(manifold);
        }
        if(mode==0&&count==4){
            for(double d:{-.2,.2}){
                DbVec3 shift{.27*d,-.35*d,d};
                BodyOwner result;DbBoxControls next{};
                OK(dbrep_move_box_control(loaded.p,&controls,mode,ordinal,shift,&next,&result.p));
                EXPECT(near(next.corners[7].x,controls.corners[7].x+shift.x));
                EXPECT(near(next.corners[7].y,controls.corners[7].y+shift.y));
                EXPECT(near(next.corners[7].z,controls.corners[7].z+shift.z));
                EXPECT(!std::memcmp(next.radii,controls.radii,sizeof(next.radii)));
            }
        }
        BodyOwner invalid;DbBoxControls rejected{};
        EXPECT(dbrep_move_box_control(loaded.p,&controls,mode,ordinal,{0,0,-3},&rejected,&invalid.p)!=DB_OK&&!invalid.p);
    }
}

int main(){
    for(unsigned count:{0,1,4,12}){checkControlMove(count,false);if(count>=4)checkControlMove(count,true);}
    for(unsigned count:{1,4,12})checkBoxRoundEdit(count);
    EXPECT(dbrep_abi_version()==1);EXPECT(std::strlen(dbrep_upstream_commit())==40);
    OK(dbrep_initialize());
    checkFaceMove(1);checkFaceMove(4);checkFaceMove(12);
    BodyOwner box;OK(dbrep_box({0,0,0},{10,10,10},&box.p));
    DbCounts counts{};OK(dbrep_counts(box.p,&counts));EXPECT(counts.vertices==8&&counts.edges==12&&counts.faces==6);
    EXPECT(near(volume(box.p),1000));
    // Every failure clears its output and preserves the previously accepted body.
    DbBody* bad=reinterpret_cast<DbBody*>(1);
    EXPECT(dbrep_box({0,0,0},{-1,2,3},&bad)==DB_INVALID_ARGUMENT);EXPECT(!bad);
    EXPECT(dbrep_last_error()[0]);EXPECT(dbrep_last_kernel_status()==0);
    EXPECT(dbrep_box({0,0,0},{1,1,1},nullptr)==DB_INVALID_ARGUMENT);
    double numeric=42;EXPECT(dbrep_volume(nullptr,1e-6,&numeric)==DB_INVALID_ARGUMENT);EXPECT(numeric==0);
    EXPECT(near(volume(box.p),1000));
    // Alias-safe pure Boolean: both input handles remain usable.
    BodyOwner second,cut,unite,intersect,self;
    OK(dbrep_box({5,0,0},{10,10,10},&second.p));
    OK(dbrep_boolean(box.p,second.p,DB_DIFFERENCE,&cut.p));EXPECT(near(volume(cut.p),500));
    OK(dbrep_boolean(box.p,second.p,DB_UNION,&unite.p));EXPECT(near(volume(unite.p),1500));
    OK(dbrep_boolean(box.p,second.p,DB_INTERSECTION,&intersect.p));EXPECT(near(volume(intersect.p),500));
    OK(dbrep_boolean(box.p,box.p,DB_UNION,&self.p));EXPECT(near(volume(self.p),1000));
    EXPECT(near(volume(box.p),1000)&&near(volume(second.p),1000));
    EXPECT(dbrep_boolean(box.p,second.p,99,&bad)==DB_INVALID_ARGUMENT);EXPECT(!bad);
    // Selection mapping must refer to the chosen source edge, not traversal order
    // in a copied BRep: its endpoints disappear, all other box corners survive.
    DbEdgeInfo edge{};OK(dbrep_edge_info(box.p,0,&edge));
    for(uint32_t domain=0;domain<3;++domain) {
        uint32_t first=0;
        BodyOwner extracted,remainder;
        OK(dbrep_component_subset(box.p,domain,&first,1,0,&extracted.p));
        OK(dbrep_component_subset(box.p,domain,&first,1,1,&remainder.p));
        DbCounts piece{},rest{};
        OK(dbrep_counts(extracted.p,&piece));OK(dbrep_counts(remainder.p,&rest));
        EXPECT(piece.vertices==(domain==0?1u:domain==1?2u:4u));
        EXPECT(piece.edges==(domain==0?0u:domain==1?1u:4u));
        EXPECT(piece.faces==(domain==2?1u:0u));EXPECT(rest.faces==3+domain);
    }
    EXPECT(near(volume(box.p),1000));
    {
        DbTopology* topology=nullptr;
        OK(dbrep_topology(box.p,.01,4096,100000,&topology));
        DbTopologyView boundary{};OK(dbrep_topology_view(topology,&boundary));
        uint32_t adjacent[]={0,1};const auto vertex=boundary.edges[0].start_vertex;
        while(adjacent[1]<boundary.edge_count&&boundary.edges[adjacent[1]].start_vertex!=vertex&&
              boundary.edges[adjacent[1]].end_vertex!=vertex)++adjacent[1];
        EXPECT(adjacent[1]<boundary.edge_count);
        BodyOwner wires;OK(dbrep_component_subset(box.p,1,adjacent,2,0,&wires.p));
        DbCounts wireCounts{};OK(dbrep_counts(wires.p,&wireCounts));
        EXPECT(wireCounts.vertices==3&&wireCounts.edges==2&&wireCounts.faces==0);
        adjacent[1]=adjacent[0];EXPECT(dbrep_component_subset(box.p,1,adjacent,2,0,&bad)==DB_INVALID_ARGUMENT&&!bad);
        dbrep_topology_destroy(topology);
    }
    uint32_t chosen=0;BodyOwner fillet;
    OK(dbrep_fillet(box.p,&chosen,1,0.5,DB_CIRCULAR,1,&fillet.p));
    EXPECT(volume(fillet.p)<1000&&volume(fillet.p)>990);
    DbCounts roundedCounts{};OK(dbrep_counts(fillet.p,&roundedCounts));EXPECT(roundedCounts.faces>counts.faces);
    auto samePoint=[](DbVec3 a,DbVec3 b){return near(a.x,b.x)&&near(a.y,b.y)&&near(a.z,b.z);};
    for(uint32_t i=0;i<counts.vertices;++i){DbVec3 original{};OK(dbrep_vertex_point(box.p,i,&original));bool found=false;
        for(uint32_t j=0;j<roundedCounts.vertices;++j){DbVec3 candidate{};OK(dbrep_vertex_point(fillet.p,j,&candidate));if(samePoint(original,candidate))found=true;}
        const bool endpoint=samePoint(original,edge.start)||samePoint(original,edge.end);
        EXPECT(found!=endpoint);
    }
    EXPECT(near(volume(box.p),1000));
    uint32_t invalid=UINT32_MAX;
    EXPECT(dbrep_fillet(box.p,&invalid,1,0.5,DB_CIRCULAR,1,&bad)==DB_INVALID_ARGUMENT);EXPECT(!bad);
    uint32_t duplicates[]={0,0};
    EXPECT(dbrep_fillet(box.p,duplicates,2,0.5,DB_CIRCULAR,1,&bad)==DB_INVALID_ARGUMENT);EXPECT(!bad);
    // A native error retains its native status; source geometry is unchanged.
    EXPECT(dbrep_fillet(box.p,&chosen,1,1e-8,DB_CIRCULAR,1,&bad)==DB_KERNEL_ERROR);EXPECT(!bad);
    EXPECT(dbrep_last_kernel_status()!=0&&dbrep_last_error()[0]);
    dbrep_body_destroy(nullptr);EXPECT(dbrep_last_kernel_status()!=0);
    EXPECT(near(volume(box.p),1000));
    // Detach mesh data before destroying the source. Normals are per corner;
    // source-face IDs are copied labels, not borrowed pointers.
    DbMesh* mesh=nullptr;DbTessellation opts{0.01,15,15,0,0};
    OK(dbrep_tessellate(fillet.p,&opts,&mesh));dbrep_body_destroy(fillet.p);fillet.p=nullptr;
    DbMeshView view{};OK(dbrep_mesh_view(mesh,&view));
    EXPECT(view.point_count>0&&view.face_count>0&&view.index_count>0);
    size_t corners=0;for(size_t i=0;i<view.face_count;++i){EXPECT(view.face_sizes[i]>=3);corners+=view.face_sizes[i];EXPECT(view.source_faces[i]<roundedCounts.faces);}
    EXPECT(corners==view.index_count);
    for(size_t i=0;i<view.index_count;++i){EXPECT(view.indices[i]<view.point_count);const auto n=view.corner_normals[i];EXPECT(near(std::hypot(n.x,n.y,n.z),1));}
    dbrep_mesh_destroy(mesh);
    opts.chord_height=-1;mesh=reinterpret_cast<DbMesh*>(1);
    EXPECT(dbrep_tessellate(box.p,&opts,&mesh)==DB_INVALID_ARGUMENT);EXPECT(!mesh);
    // Validate all components and native diagnostic storage through concurrent
    // entry: the bridge serializes SMLib, but diagnostics remain thread-local.
    std::vector<std::thread> threads;
    for(int i=0;i<4;++i)threads.emplace_back([&]{
        for(int n=0;n<5;++n){BodyOwner b;OK(dbrep_translate(box.p,{1,2,3},&b.p));EXPECT(near(volume(b.p),1000));
            DbBody* error=nullptr;EXPECT(dbrep_sphere({0,0,0},-1,&error)==DB_INVALID_ARGUMENT);EXPECT(!error);EXPECT(std::strstr(dbrep_last_error(),"positive"));}
    });
    for(auto& t:threads)t.join();

    {BodyOwner sphere;OK(dbrep_sphere({0,0,0},1,&sphere.p));DbTopology* topo=nullptr;OK(dbrep_topology(sphere.p,.001,4096,100000,&topo));dbrep_topology_destroy(topo);}
    // Persistent caller labels survive the native file ABI; a snapshot never
    // borrows the body, and closed/seam edges retain their real sampled paths.
    BodyOwner cylinder;OK(dbrep_cylinder({0,0,0},2,3,&cylinder.p));DbTopology* topology=nullptr;
    OK(dbrep_topology(cylinder.p,.01,4096,100000,&topology));DbTopologyView boundary{};OK(dbrep_topology_view(topology,&boundary));
    EXPECT(boundary.vertex_count==2&&boundary.edge_count==3&&boundary.face_count==3);
    std::vector<DbLabel> vertexLabels(boundary.vertex_count),edgeLabels(boundary.edge_count),faceLabels(boundary.face_count);
    for(size_t i=0;i<vertexLabels.size();++i)vertexLabels[i]={(uint64_t{1}<<40)+100+i,34567};
    for(size_t i=0;i<edgeLabels.size();++i)edgeLabels[i]={200+i,34567};
    for(size_t i=0;i<faceLabels.size();++i)faceLabels[i]={300+i,34567};
    bool closed=false,seam=false;for(size_t i=0;i<boundary.edge_count;++i){const auto& edge=boundary.edges[i];closed|=edge.closed;seam|=edge.seam;
        EXPECT(edge.start_vertex<boundary.vertex_count&&edge.end_vertex<boundary.vertex_count);
        if(edge.closed){EXPECT(edge.sample_count>8);const auto a=boundary.samples[edge.sample_first],b=boundary.samples[edge.sample_first+edge.sample_count-1];EXPECT(near(a.x,b.x)&&near(a.y,b.y)&&near(a.z,b.z));}
    }EXPECT(closed&&seam);dbrep_topology_destroy(topology);topology=nullptr;
    {auto invalidLabels=vertexLabels;invalidLabels[0].first=123456789;DbBody* invalid=reinterpret_cast<DbBody*>(1);
        EXPECT(dbrep_with_component_labels(cylinder.p,invalidLabels.data(),invalidLabels.size(),edgeLabels.data(),edgeLabels.size(),faceLabels.data(),faceLabels.size(),&invalid)==DB_INVALID_ARGUMENT);EXPECT(!invalid);}
    BodyOwner labeled;OK(dbrep_with_component_labels(cylinder.p,vertexLabels.data(),vertexLabels.size(),edgeLabels.data(),edgeLabels.size(),faceLabels.data(),faceLabels.size(),&labeled.p));
    const char* topologyPath="topology-roundtrip.smb";OK(dbrep_write_smb(labeled.p,topologyPath,1));BodyOwner restored;OK(dbrep_read_smb(topologyPath,1,&restored.p));std::remove(topologyPath);
    OK(dbrep_topology(restored.p,.005,4096,100000,&topology));OK(dbrep_topology_view(topology,&boundary));
    dbrep_body_destroy(restored.p);restored.p=nullptr;
    for(size_t i=0;i<boundary.vertex_count;++i){EXPECT(boundary.vertices[i].label.second==34567);EXPECT(boundary.vertices[i].label.first>=(uint64_t{1}<<40)+100&&boundary.vertices[i].label.first<(uint64_t{1}<<40)+102);}
    for(size_t i=0;i<boundary.edge_count;++i){EXPECT(boundary.edges[i].label.second==34567);EXPECT(boundary.edges[i].label.first>=200&&boundary.edges[i].label.first<203);}
    for(size_t i=0;i<boundary.face_count;++i){EXPECT(boundary.faces[i].label.second==34567);EXPECT(boundary.faces[i].label.first>=300&&boundary.faces[i].label.first<303);}
    for(size_t i=0;i<boundary.loop_count;++i){const auto& loop=boundary.loops[i];EXPECT(loop.face<boundary.face_count&&loop.use_first+loop.use_count<=boundary.use_count);}
    for(size_t i=0;i<boundary.use_count;++i)EXPECT(boundary.uses[i].edge<boundary.edge_count);
    for(size_t i=0;i<boundary.loop_count;++i){const auto& loop=boundary.loops[i];
        for(size_t j=0;j<loop.use_count;++j){const auto& current=boundary.uses[loop.use_first+j];const auto& next=boundary.uses[loop.use_first+(j+1)%loop.use_count];
            const auto& a=boundary.edges[current.edge];const auto& c=boundary.edges[next.edge];
            const auto end=current.reversed?a.start_vertex:a.end_vertex;const auto start=next.reversed?c.end_vertex:c.start_vertex;
            EXPECT(end==start);
        }
    }

    dbrep_topology_destroy(topology);topology=nullptr;
    OK(dbrep_topology(cylinder.p,.01,4096,100000,&topology));OK(dbrep_topology_view(topology,&boundary));
    for(size_t i=0;i<boundary.vertex_count;++i)EXPECT(boundary.vertices[i].label.first==0&&boundary.vertices[i].label.second==0);
    dbrep_topology_destroy(topology);topology=reinterpret_cast<DbTopology*>(1);
    EXPECT(dbrep_topology(cylinder.p,.000001,5,5,&topology)==DB_INVALID_ARGUMENT);EXPECT(!topology);
    EXPECT(dbrep_topology(cylinder.p,-1,4096,100000,&topology)==DB_INVALID_ARGUMENT);EXPECT(!topology);
    std::puts("native contracts: passed");
}
