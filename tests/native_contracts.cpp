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

int main(){
    EXPECT(dbrep_abi_version()==1);EXPECT(std::strlen(dbrep_upstream_commit())==40);
    OK(dbrep_initialize());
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
    std::puts("native contracts: passed");
}
