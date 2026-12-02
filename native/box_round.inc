// SPDX-License-Identifier: Apache-2.0
#include <set>

// Local box coordinates are independent of scene and body placements.
namespace {
using Supports = std::pair<int,int>; // Each plane is 2*axis + (maximum side).
struct BoxRounds {
    SmPoint3d lo,hi;
    std::map<Supports,SmFace*> faces;
    std::map<Supports,double> radii;
    std::map<SmFace*,Supports> roles;
    double plane(int id) const {return id%2?hi[id/2]:lo[id/2];}
};
double sideSign(int id){return id%2?1.:-1.;}

BoxRounds inspectBoxRounds(SmBrep* solid) {
    SmTArray<SmFace*> faces;solid->GetFaces(faces);
    const bool fullyRounded=faces.GetSize()==26;
    require(faces.GetSize()==7||faces.GetSize()==10||fullyRounded,"unsupported rounded box");
    SmBoolean closed;long regions,voids;
    check(SmApiBrepIsManifoldSolid(solid,closed),"box shell");
    check(SmApiBrepMaterialCensus(solid,regions,voids),"box regions");
    require(closed&&regions==1&&!voids,"expected one closed box");
    BoxRounds box;
    check(SmApiBrepBoundingBox(solid,TRUE,box.lo,box.hi),"box bounds");
    const double extent=(box.hi-box.lo).Length();
    const double eps=std::max(1e-8,extent*1e-7);
    std::vector<SmFace*> corners;
    for(auto f:faces){
        SmTArray<SmLoop*> loops;f->GetLoops(loops);
        require(loops.GetSize()==1,"unsupported trimmed box face");
        auto surface=f->GetSurface();
        SmPoint3d point;SmVector3d normal;
        Supports role{-1,-1};
        if(surface->IsPlanar(eps,&point,&normal)){
            for(int i=0;i<6;i++)if(std::abs(std::abs(normal[i/2])-1)<1e-10&&
                std::abs(point[i/2]-box.plane(i))<=eps)role={i,i};
        }else{
            // The straight generator and the two tangency extents identify the
            // edge even after the corner seam splits into several trimmed edges.
            std::unique_ptr<SmSurface> recognized;
            auto cylinder=dynamic_cast<SmCone*>(surface);
            if(!cylinder){
                SmSurface* analytic=nullptr;
                check(surface->CopyAndAddAnalytics(*surface->GetContext(),analytic),"recognize box cylinder");
                recognized.reset(analytic);cylinder=dynamic_cast<SmCone*>(analytic);
            }
            if(!cylinder&&fullyRounded){
                corners.push_back(f);
                continue;
            }
            require(cylinder&&std::abs(cylinder->GetBotRadius()-cylinder->GetTopRadius())<=eps,"box round must be cylindrical");
            SmExtent3d bounds;check(f->CalculateTightBoundingBox(bounds),"round bounds");
            for(int axis=0;axis<3;axis++){
                SmVector3d along(0,0,0);along[axis]=1;
                if((along*cylinder->GetZAxis()).Length()>1e-8)continue;
                int a=(axis+1)%3,b=(axis+2)%3;if(a>b)std::swap(a,b);
                // A corner trim can extend slightly beyond the cylinder quadrant.
                // Its coordinate span is then larger than the analytic radius.
                const double r=cylinder->GetBotRadius();if(r<=eps)continue;
                for(int i:{2*a,2*a+1})for(int j:{2*b,2*b+1}){
                    const auto center=cylinder->GetOrigin();
                    if(std::abs(center[a]+sideSign(i)*r-box.plane(i))>eps||
                       std::abs(center[b]+sideSign(j)*r-box.plane(j))>eps)continue;
                    if(std::abs((i%2?bounds.GetMax(a):bounds.GetMin(a))-box.plane(i))>eps||
                       std::abs((j%2?bounds.GetMax(b):bounds.GetMin(b))-box.plane(j))>eps)continue;
                    bool circle=true;
                    for(double u:{.2,.5,.8})for(double v:{.2,.5,.8}){
                        SmPoint3d p;check(surface->EvaluatePoint(f->GetUVDomain().Evaluate(u,v),p),"round profile");
                        double x=(p[a]-box.plane(i))*sideSign(i)+r;
                        double y=(p[b]-box.plane(j))*sideSign(j)+r;
                        circle&=x>=-eps&&y>=-eps&&std::abs(std::hypot(x,y)-r)<=eps;
                    }
                    if(circle){require(role.first<0,"ambiguous box round");role={i,j};box.radii[role]=cylinder->GetBotRadius();}
                }
            }
        }
        require(role.first>=0&&box.faces.emplace(role,f).second,"unsupported box face");
        box.roles.emplace(f,role);
    }
    for(int i=0;i<6;i++)require(box.faces.count({i,i}),"missing box support");
    if(fullyRounded){
        require(box.radii.size()==12&&corners.size()==8,"incomplete rounded box");
        for(auto corner:corners){
            SmTArray<SmEdge*> edges;corner->GetEdges(edges);
            std::set<Supports> bands;
            std::set<int> planes;
            for(auto edge:edges){
                SmTArray<SmFace*> adj;edge->GetFaces(adj);
                require(adj.GetSize()==2&&adj[0]!=adj[1],"open corner seam");
                auto it=box.roles.find(adj[0]==corner?adj[1]:adj[0]);
                require(it!=box.roles.end()&&it->second.first>=0,"unexpected adjacent corner");
                auto role=it->second;
                if(role.first!=role.second)bands.insert(role);
                planes.insert(role.first);planes.insert(role.second);
            }
            require(bands.size()==3&&planes.size()==3,"expected three incident rounds");
            int mask=0,axes=0;
            for(int plane:planes){axes|=1<<(plane/2);mask|=(plane%2)<<(plane/2);}
            Supports role{-1,mask};
            require(axes==7&&box.faces.emplace(role,corner).second,"ambiguous box corner");
            box.roles.emplace(corner,role);
        }
    }else if(box.radii.size()==4){
        bool common=false;
        for(int i=0;i<6;i++){
            int count=0;for(auto& r:box.radii)count+=(r.first.first==i||r.first.second==i);
            common|=count==4;
        }
        require(common,"expected four rounds around one box face");
    }else require(box.radii.size()==1,"expected one rounded edge");
    return box;
}

template<class T> void mapRoundComponents(const SmTArray<T*>& old,const SmTArray<T*>& now,
                                          const BoxRounds& a,const BoxRounds& b) {
    using Key=std::vector<Supports>;
    auto group=[](const SmTArray<T*>& items,const BoxRounds& box){
        std::map<Key,std::vector<T*>> groups;
        for(auto item:items){
            SmTArray<SmFace*> incident;item->GetFaces(incident);
            Key key;for(auto f:incident)key.push_back(box.roles.at(f));
            std::sort(key.begin(),key.end());groups[key].push_back(item);
        }
        return groups;
    };
    auto before=group(old,a);
    for(auto& row:group(now,b)){
        auto it=before.find(row.first);
        for(auto item:row.second){
            item->SetUserIndex1(0);item->SetUserIndex2(0);
            if(it!=before.end()&&it->second.size()==1&&row.second.size()==1)
                transferLabel(item,it->second.front());
        }
    }
}

#include "box_corner_tangency.inc"

bool cornerSeamsTangent(SmFace* face,double tolerance,int divisions) {
    constexpr double normalCosine=0.9999984769132877; // cos(0.1 degrees)
    SmTArray<SmEdge*> edges;face->GetEdges(edges);
    for(auto edge:edges){
        SmTArray<SmFace*> adj;edge->GetFaces(adj);
        require(adj.GetSize()==2,"open corner seam");
        SmEdgeuse* uses[]={edge->GetEdgeuseOfFace(adj[0]),edge->GetEdgeuseOfFace(adj[1])};
        require(uses[0]&&uses[1],"missing corner trim");
        const auto interval=edge->GetInterval();
        // Also sample inside the short endpoint spans where the twist is corrected.
        constexpr double ends[]={1./1024,1./512,1./256,1.-1./256,1.-1./512,1.-1./1024};
        for(int sample=1;sample<divisions+6;++sample){
            const double fraction=sample<divisions?double(sample)/divisions:ends[sample-divisions];
            SmPoint3d point;
            check(edge->GetCurve()->EvaluatePoint(interval.GetMin()+
                (interval.GetMax()-interval.GetMin())*fraction,point),"evaluate corner seam");
            SmVector3d normals[2];
            for(int i=0;i<2;++i){
                auto surface=adj[i]->GetSurface();
                const double t=uses[i]->GetOrientation()==SM_OT_SAME?fraction:1.-fraction;
                SmPoint3d trim,position;
                check(uses[i]->NormalizedEvaluate(t,TRUE,trim),"evaluate corner trim");
                SmPoint2d uv(trim.x,trim.y);
                check(surface->EvaluatePoint(uv,position),"evaluate corner surface");
                require((position-point).Length()<=tolerance,"corner seam gap");
                check(surface->EvaluateNormal(uv,TRUE,TRUE,normals[i]),"corner seam normal");
            }
            const double length=normals[0].Length()*normals[1].Length();
            require(length>0,"singular corner normal");
            if(std::abs(normals[0].Dot(normals[1]))<length*normalCosine)return false;
        }
    }
    return true;
}

void checkCornerSeams(const BoxRounds& box,double tolerance) {
    for(const auto& row:box.faces){
        if(row.first.first>=0||cornerSeamsTangent(row.second,tolerance,40))continue;
        fitCornerTangents(box,row.second,row.first.second,tolerance);
        require(cornerSeamsTangent(row.second,tolerance,128),"corner seam exceeds tangency tolerance");
    }
}

std::unique_ptr<SmBrep> rebuildBoxRounds(const DbBody* src,const BoxRounds& plan,
        const std::map<Supports,double>& wanted,double scale) {
    const auto size=plan.hi-plan.lo;
    auto result=create([&](SmBrep*& p){return SmApiCreateBox({0,0,0},size.x*scale,size.y*scale,size.z*scale,p);},"box supports");
    SmTArray<SmEdge*> edges,chosen;result->GetEdges(edges);
    SmTArray<double> radii;SmTArray<SmFilletSurfaceGeneratorType> profiles;
    for(auto edge:edges){
        auto a=edge->GetStartVertex()->GetPoint(),b=edge->GetEndVertex()->GetPoint();
        std::vector<int> sides;
        for(int j=0;j<3;j++)if(a[j]==b[j])sides.push_back(2*j+(a[j]>0));
        require(sides.size()==2,"invalid box edge");
        auto it=wanted.find({sides[0],sides[1]});
        if(it!=wanted.end()){chosen.Add(edge);radii.Add(it->second*scale);profiles.Add(SM_FSG_CIRCULAR);}
    }
    require(chosen.GetSize()==wanted.size(),"missing box radius edge");
    check(SmApiFilletEdgesPerEdge(result.get(),chosen,radii,profiles,1,1.),"rebuild box rounds");
    check(SmApiScaleByPt(result.get(),{0,0,0},{1/scale,1/scale,1/scale}),"restore box size");
    check(SmApiTranslate(result.get(),plan.lo),"restore box origin");
    auto rebuilt=inspectBoxRounds(result.get());
    const double tol=std::max(1e-8,size.Length()*1e-7);
    require((rebuilt.lo-plan.lo).Length()<tol&&(rebuilt.hi-plan.hi).Length()<tol,"box supports changed");
    for(auto& row:wanted)require(rebuilt.radii.count(row.first)&&std::abs(rebuilt.radii.at(row.first)-row.second)<tol,"box radius mismatch");
    for(auto& row:rebuilt.radii)
        require(blendTrimGap(rebuilt.faces.at(row.first))<=std::max(faceTolerance,size.Length()*1e-6),"box round trim gap");
    if(wanted.size()==12)checkCornerSeams(rebuilt,std::max(faceTolerance,size.Length()*1e-6));
    for(auto& row:plan.faces)transferLabel(rebuilt.faces.at(row.first),row.second);
    SmTArray<SmEdge*> newEdges;SmTArray<SmVertex*> newVertices;
    result->GetEdges(newEdges);result->GetVertices(newVertices);
    mapRoundComponents(src->edges,newEdges,plan,rebuilt);mapRoundComponents(src->vertices,newVertices,plan,rebuilt);
    return result;
}

std::unique_ptr<SmBrep> resizedBoxRounds(const DbBody* src,const uint32_t* faces,const double* targets,size_t count) {
    body(src);
    require(count&&count<=12&&faces&&targets,"expected one to twelve box rounds");
    auto plan=inspectBoxRounds(body(src));
    auto wanted=plan.radii;
    std::set<Supports> selected;
    for(size_t i=0;i<count;++i){
        positive(targets[i]);
        require(faces[i]<src->faces.GetSize(),"invalid face index");
        const auto key=plan.roles.at(src->faces[faces[i]]);
        require(wanted.count(key)&&selected.insert(key).second,"select distinct circular box rounds");
        wanted[key]=targets[i];
    }
    // Preserve equality across SMB round trips. Machine-level noise between
    // equal radii can select a different three-edge corner solution.
    for(auto i=wanted.begin();i!=wanted.end();++i)
        for(auto j=wanted.begin();j!=i;++j)
            if(std::abs(i->second-j->second)<=64*std::numeric_limits<double>::epsilon()*
                    std::max(i->second,j->second)){i->second=j->second;break;}
    const auto size=plan.hi-plan.lo;
    const double extent=std::max({size.x,size.y,size.z});
    const double baseScale=(wanted.size()==12?200.:20.)/extent;
    bool nearCoincident=false;
    if(wanted.size()==12){
        // SMLib can fail to intersect almost coincident corner trims at the
        // usual working size. Keep the model nearer its native merging tolerance
        // for this case. All twelve target radii are verified after rescaling.
        for(int x:{0,1})for(int y:{2,3})for(int z:{4,5}){
            const double a=wanted.at({x,y}),b=wanted.at({x,z}),c=wanted.at({y,z});
            for(double gap:{std::abs(a-b),std::abs(a-c),std::abs(b-c)})
                if(gap>0&&gap*baseScale<120*faceTolerance)nearCoincident=true;
        }
    }
    for(auto& entry:wanted){
        for(int plane:{entry.first.first,entry.first.second}){
            int other=plane==entry.first.first?entry.first.second:entry.first.first;
            Supports opposite{std::min(plane^1,other),std::max(plane^1,other)};
            auto it=wanted.find(opposite);
            const double clear=size[plane/2]-entry.second-(it==wanted.end()?0.:it->second);
            require(entry.second*baseScale>1e-4&&clear*baseScale>1e-3,"radius would collapse a box face");
        }
    }
    if(!nearCoincident)return rebuildBoxRounds(src,plan,wanted,baseScale);
    // Near-coincident intersections are sensitive to the kernel's absolute
    // tolerance. Retry once at an intermediate working size with identical
    // physical radii if the first candidate cannot be constructed or verified.
    try {
        return rebuildBoxRounds(src,plan,wanted,40./extent);
    } catch(const Failure&) {
        error_text[0]=0;kernel_status=0;
        return rebuildBoxRounds(src,plan,wanted,100./extent);
    }
}
}

extern "C" DbStatus dbrep_box_round_info(const DbBody* b,uint32_t ordinal,double* radius,DbVec3* direction) {
    if(radius)*radius=0;
    if(direction)*direction={};
    return guarded([&]{
        body(b);require(radius&&direction&&ordinal<b->faces.GetSize(),"invalid box round query");
        auto plan=inspectBoxRounds(body(b));auto key=plan.roles.at(b->faces[ordinal]);
        require(plan.radii.count(key),"select a circular box round");
        SmVector3d n(0,0,0);for(int side:{key.first,key.second})n[side/2]=-sideSign(side)/std::sqrt(2.);
        *direction=plain(n);*radius=plan.radii.at(key);
    });
}
extern "C" DbStatus dbrep_resize_box_round(const DbBody* b,uint32_t face,double radius,DbBody** out) {
    return dbrep_resize_box_rounds(b,&face,&radius,1,out);
}

extern "C" DbStatus dbrep_resize_box_rounds(const DbBody* b,const uint32_t* faces,const double* radii,size_t count,DbBody** out) {
    return produce(out,[&]{return resizedBoxRounds(b,faces,radii,count);});
}
