// SPDX-License-Identifier: Apache-2.0
#include <array>
#include <SmFilletExecutive.h>
#include <SmFilletSolver.h>

namespace {
// Corner bits are X,Y,Z. A face role is the union of its incident sharp
// support planes: one bit for a side, two for a round, three for a corner.
constexpr int sideCorners[6][4]={{0,4,6,2},{1,3,7,5},{0,1,5,4},
                                  {2,6,7,3},{0,2,3,1},{4,5,7,6}};
unsigned roleBit(int side){return 1u<<side;}
unsigned cornerRole(int corner) {
    unsigned role=0;
    for(int axis=0;axis<3;++axis)role|=roleBit(2*axis+((corner>>axis)&1));
    return role;
}
unsigned supportRole(Supports key){
    return key.first<0?cornerRole(key.second):roleBit(key.first)|roleBit(key.second);
}
int radiusSlot(int a,int b) {
    if(a>b)std::swap(a,b);
    require(a>=0&&b<6&&a/2!=b/2,"invalid control edge supports");
    const int axis=3-a/2-b/2;
    return axis*4+(a%2)*2+b%2;
}
using FaceRoles=std::map<SmFace*,unsigned>;
FaceRoles storedRoles(const DbBody* b,const DbBoxControls& controls){
    FaceRoles roles;std::set<unsigned> used;
    for(auto f:b->faces){
        const auto label=f->GetUserIndex1();
        require(label>=1&&label<=26,"control faces require stable labels");
        const auto role=controls.face_roles[label-1];
        require(role&&role<64&&used.insert(role).second,"invalid control face roles");
        roles[f]=role;
    }
    return roles;
}
DbBoxControls recognizeControls(const DbBody* b){
    auto solid=body(b);DbBoxControls data{};SmPoint3d lo,hi;FaceRoles roles;
    if(b->faces.GetSize()==6){
        require(b->vertices.GetSize()==8&&b->edges.GetSize()==12,"expected box topology");
        SmBoolean closed;long regions,voids;
        check(SmApiBrepIsManifoldSolid(solid,closed),"control solid");
        check(SmApiBrepMaterialCensus(solid,regions,voids),"control regions");
        require(closed&&regions==1&&!voids,"expected one closed box");
        check(SmApiBrepBoundingBox(solid,TRUE,lo,hi),"control bounds");
        for(auto f:b->faces){
            SmTArray<SmVertex*> verts;f->GetVertices(verts);require(verts.GetSize()==4,"expected four box corners");
            unsigned common=63;
            for(auto v:verts){
                unsigned mask=0;auto p=v->GetPoint();
                for(int axis=0;axis<3;++axis){
                    const double eps=(hi[axis]-lo[axis])*1e-8;
                    require(eps>0,"collapsed box");
                    if(std::abs(p[axis]-lo[axis])<=eps)mask|=roleBit(axis*2);
                    else if(std::abs(p[axis]-hi[axis])<=eps)mask|=roleBit(axis*2+1);
                }
                require(mask&&(mask&3)&&(mask&12)&&(mask&48),"unsupported box corner");common&=mask;
            }
            require(f->GetSurface()->IsPlanar(faceTolerance)&&common&&!(common&(common-1)),"unsupported box face");
            roles[f]=common;
        }
    }else{
        const auto plan=inspectBoxRounds(solid);lo=plan.lo;hi=plan.hi;
        for(auto row:plan.roles)roles[row.first]=supportRole(row.second);
        for(auto row:plan.radii)data.radii[radiusSlot(row.first.first,row.first.second)]=row.second;
    }
    for(unsigned i=0;i<8;i++)data.corners[i]=plain({i&1?hi.x:lo.x,i&2?hi.y:lo.y,i&4?hi.z:lo.z});
    std::set<unsigned> used;
    for(auto row:roles){
        require(used.insert(row.second).second,"duplicate box role");
        const auto id=row.first->GetUserIndex1();
        require(id&&id<=26&&!data.face_roles[id-1],"control faces require unique stable labels");
        data.face_roles[id-1]=static_cast<uint8_t>(row.second);
    }
    return data;
}

std::pair<unsigned,unsigned> resolveControl(const DbBody* b,const FaceRoles& roles,unsigned mode,unsigned index){
    SmTArray<SmFace*> adj;
    if(mode==0){require(index<b->vertices.GetSize(),"invalid control vertex");b->vertices[index]->GetFaces(adj);}
    else {require(mode==1&&index<b->edges.GetSize(),"invalid control edge");b->edges[index]->GetFaces(adj);}
    unsigned mask=0;for(auto f:adj)mask|=roles.at(f);
    unsigned ids[2]{},n=0;
    for(unsigned i=0;i<8;++i)if((cornerRole(i)&mask)==mask){
        require(n<2,"ambiguous box control");ids[n++]=i;
    }
    require(n==mode+1,"select a corner or a longitudinal edge of a strip");
    return {ids[0],mode?ids[1]:ids[0]};
}

using ControlPoints=std::array<SmPoint3d,8>;
void checkControlCell(const ControlPoints& p) {
    // det(J) of the trilinear hexahedron is at most quadratic in each
    // parameter. Positive Bernstein coefficients certify an entire cell.
    double coeff[3][3][3];
    for(int x=0;x<3;++x)for(int y=0;y<3;++y)for(int z=0;z<3;++z){
        const double t[]={x*.5,y*.5,z*.5};SmVector3d d[3]={{0,0,0},{0,0,0},{0,0,0}};
        for(int a=0;a<3;++a)for(int i=0;i<8;++i)if(!(i&(1<<a))){
            double weight=1;
            for(int j=0;j<3;++j)if(j!=a)weight*=i&(1<<j)?t[j]:1-t[j];
            d[a]+=(p[i|(1<<a)]-p[i])*weight;
        }
        coeff[x][y][z]=(d[0]*d[1]).Dot(d[2]);
    }
    for(int a=0;a<3;++a)for(int i=0;i<3;i++)for(int j=0;j<3;j++){
        auto at=[&](int k)->double&{return a==0?coeff[k][i][j]:a==1?coeff[i][k][j]:coeff[i][j][k];};
        at(1)=2*at(1)-.5*(at(0)+at(2));
    }
    for(auto& u:coeff)for(auto& v:u)for(double d:v)require(d>1e-8&&std::isfinite(d),"inverted or degenerate box control volume");
}
std::unique_ptr<SmBrep> buildSupports(const ControlPoints& p) {
    auto solid=std::unique_ptr<SmBrep>(new (*SmApiGetOrCreateContext()) SmBrep());
    for(unsigned i=0;i<6;++i){
        auto ids=sideCorners[i];const auto n=(p[ids[1]]-p[ids[0]])*(p[ids[3]]-p[ids[0]]);
        SmFace* face=nullptr;
        if(std::abs(n.Dot(p[ids[2]]-p[ids[0]]))<=1e-11*n.Length()){
            SmTArray<SmCurve*> lines;std::unique_ptr<SmLine> owned[4];
            for(int j=0;j<4;++j){
                owned[j]=nativeResult<SmLine>([&](SmLine*& line){return SmApiCreateLineSegment(p[ids[j]],p[ids[(j+1)%4]],line);},"support edge");
                lines.Add(owned[j].get());
            }
            auto sheet=create([&](SmBrep*& out){return SmApiCreatePlanarFaces(lines,out);},"planar support");
            for(auto& line:owned)line.release();
            SmTArray<SmFace*> faces;sheet->GetFaces(faces);require(faces.GetSize()==1,"split planar support");
            SmCopyBrepMap reverse;check(solid->MergeBrep(*sheet,nullptr,&reverse),"assemble support");face=mapped(reverse,faces[0]);
        }else{
            auto surface=nativeResult<SmSurface>([&](SmSurface*& s){
                return SmApiCreateSurfaceFromCornerPoints(p[ids[0]],p[ids[1]],p[ids[3]],p[ids[2]],s);
            },"bilinear support");
            auto status=solid->CreateFaceFromSurface(surface.get(),surface->GetNaturalUVDomain(),face);
            if(surface->GetOwner())surface.release();
            check(status,"trim bilinear support");
        }
        face->SetUserIndex1(i+1);
    }
    SmBoolean closed;ULONG joined;double vg,eg;
    check(SmApiStitchIntoSolid(solid.get(),closed,joined,vg,eg),"stitch box supports");
    require(closed&&std::max(vg,eg)<=faceTolerance,"open control box");
    return solid;
}
struct SeamQuality {double cosine=1,gap=0;};
SeamQuality controlSeam(SmEdge* edge,unsigned divisions){
    SmTArray<SmFace*> adj;edge->GetFaces(adj);require(adj.GetSize()==2&&adj[0]!=adj[1],"open support seam");
    SmEdgeuse* uses[]={edge->GetEdgeuseOfFace(adj[0]),edge->GetEdgeuseOfFace(adj[1])};
    const auto range=edge->GetInterval();SeamQuality result;
    for(unsigned i=1;i<=divisions+1;i++){
        const double t=i<divisions?double(i)/divisions:i==divisions?.001:.999;
        SmPoint3d p;check(edge->GetCurve()->EvaluatePoint(range.GetMin()+t*(range.GetMax()-range.GetMin()),p),"control trim point");
        SmVector3d n[2];
        for(int j=0;j<2;j++){
            require(uses[j],"missing support edge use");SmPoint3d trim,q;
            check(uses[j]->NormalizedEvaluate(uses[j]->GetOrientation()==SM_OT_SAME?t:1-t,TRUE,trim),"control UV trim");
            SmPoint2d uv(trim.x,trim.y);auto surface=adj[j]->GetSurface();
            check(surface->EvaluatePoint(uv,q),"control seam position");
            check(surface->EvaluateNormal(uv,TRUE,TRUE,n[j]),"control seam normal");
            result.gap=std::max(result.gap,(p-q).Length());
        }
        const double length=n[0].Length()*n[1].Length();require(length>0,"singular seam");
        result.cosine=std::min(result.cosine,std::abs(n[0].Dot(n[1]))/length);
    }
    return result;
}
// A twisted support needs the circular sweep about the rolling-ball
// centerline. Interpolate the three homogeneous arc controls along the rails.
class ControlSections final:public SmCircularCrossSectionFSG {
    const unsigned segments;
    using Section=std::array<std::array<double,4>,3>;
public:
    explicit ControlSections(unsigned spans):SmCircularCrossSectionFSG(FALSE,1e-5),segments(spans){}
    SmStatus CreateSurface(SmFilletSolver& solver,SmBSplineCurve* center,SmBSplineCurve* first,SmBSplineCurve* second,
            const SmTArray<SmTsectPnt*>& points,SmSurface* a,SmBSplineCurve* ua,SmSurface* b,SmBSplineCurve* ub,SmBSplineSurface*& output) override {
        if(a->IsPlanar(faceTolerance)&&b->IsPlanar(faceTolerance))
            return SmCircularCrossSectionFSG::CreateSurface(solver,center,first,second,points,a,ua,b,ub,output);
        const auto domain=first->GetNaturalInterval();
        const double lo=domain.GetMin(),hi=domain.GetMax();
        auto sample=[&](double t,Section& row)->SmStatus{
            SmPoint3d c,p,q;
            SER(center->EvaluatePoint(t,c));SER(first->EvaluatePoint(t,p));SER(second->EvaluatePoint(t,q));
            const auto v=p-c,w=q-c;
            if(v.Length()<=0||w.Length()<=0)return SM_ERR_INVALID_INPUT;
            const auto u=v/v.Length(),z=w/w.Length();
            const auto cosine=1+u.Dot(z);
            if(cosine<=1e-12)return SM_ERR_INVALID_INPUT;
            const double weight=std::sqrt(cosine/2);
            const auto mid=c+(u+z)*((v.Length()+w.Length())/(2*cosine));
            row={{{p.x,p.y,p.z,1},{mid.x*weight,mid.y*weight,mid.z*weight,weight},{q.x,q.y,q.z,1}}};
            return SM_SUCCESS;
        };
        SmTArray<double> knots,vknots,weights;SmTArray<ULONG> mult,vmult;SmTArray<SmPoint3d> poles;
        const double dt=(hi-lo)/segments,eps=dt*1e-4;
        for(unsigned i=0;i<=segments;++i){
            const double t=i==segments?hi:lo+i*dt;
            const double l=std::max(lo,t-eps),r=std::min(hi,t+eps);
            Section row,left,right;
            SER(sample(t,row));SER(sample(l,left));SER(sample(r,right));
            knots.Add(t);mult.Add(i&&i<segments?3:4);
            for(int direction=i?-1:0;direction<=(i<segments?1:0);++direction){
                // Only one knot control is shared by adjacent Bezier spans.
                for(unsigned j=0;j<3;++j){
                    auto h=row[j];
                    for(int k=0;k<4;++k)h[k]+=direction*(right[j][k]-left[j][k])*dt/(3*(r-l));
                    if(h[3]<=0)return SM_ERR_INVALID_INPUT;
                    poles.Add({h[0]/h[3],h[1]/h[3],h[2]/h[3]});weights.Add(h[3]);
                }
            }
        }
        vknots.Add(0.);vknots.Add(1.);vmult.Add(3);vmult.Add(3);
        return SmBSplineSurface::CreateCanonical(solver.GetCreationContext(),3,2,poles,SM_SF_UNSPECIFIED,
            mult,vmult,knots,vknots,SM_KT_PIECEWISE_BEZIER_KNOTS,&weights,nullptr,output);
    }
};
void filletSupports(SmBrep* solid,const DbBoxControls& data,double scale,unsigned spans){
    SmTArray<SmEdge*> edges,chosen;solid->GetEdges(edges);require(edges.GetSize()==12,"control edge count");
    SmTArray<double> radii;SmTArray<SmFilletSurfaceGeneratorType> profiles;
    for(auto edge:edges){
        SmTArray<SmFace*> adj;edge->GetFaces(adj);require(adj.GetSize()==2,"open control edge");
        const auto r=data.radii[radiusSlot(adj[0]->GetUserIndex1()-1,adj[1]->GetUserIndex1()-1)];
        require(std::isfinite(r)&&r>=0,"invalid control radius");if(!r)continue;
        positive(r*scale);chosen.Add(edge);radii.Add(r*scale);profiles.Add(SM_FSG_CIRCULAR);
    }
    if(!chosen.GetSize())return;
    SmFilletExecutive exec(*solid->GetContext(),solid);SmTArray<SmFilletSolverType> types;types.Add(SM_FS_CONST_RADIUS);
    check(exec.SetFilletParameters(solid,chosen,profiles,types,radii,nullptr,1e-5,5.,.1,1e-5,1,1.),"control fillet parameters");
    auto generator=new (*solid->GetContext()) ControlSections(spans);
    exec.AddFilletSurfaceGenerator(generator);
    for(auto solver:exec.GetFilletSolvers())solver->SetFilletSurfaceGenerator(generator);
    check(exec.DoFillet(),"control fillets");check(solid->StitchAndOrient(),"orient rounded box");
}
double sectionError(SmFace* f,double radius,bool swap){
    auto surface=f->GetSurface();const auto domain=f->GetUVDomain();double worst=0;
    unsigned sections=0;
    for(double along:{.15,.25,.35,.5,.65,.75,.85}){
        bool inside=true;
        SmPoint3d points[5];
        for(unsigned j=0;j<5;++j){
            double across=.15+j*.175;
            auto uv=swap?domain.Evaluate(along,across):domain.Evaluate(across,along);
            SmPointClassification classification;
            check(f->PointClassify(uv,SmTol::GetZoneTol3d(f),FALSE,TRUE,classification),"classify round sample");
            if(classification.GetPointClass()!=SM_PC_FACE){inside=false;break;}
            check(surface->EvaluatePoint(uv,points[j]),"measure round section");
        }
        if(!inside)continue;
        ++sections;
        const auto a=points[2]-points[0],b=points[4]-points[0],cross=a*b;const double area=cross.Dot(cross);
        if(area<=1e-20*a.Dot(a)*b.Dot(b)||area==0)return std::numeric_limits<double>::infinity();
        const auto center=points[0]+((b*cross)*a.Dot(a)+(cross*a)*b.Dot(b))/(2*area);
        for(auto point:points){
            const double error=std::abs((point-center).Length()-radius);
            if(!std::isfinite(error))return std::numeric_limits<double>::infinity();
            worst=std::max(worst,error);
            worst=std::max(worst,std::abs((point-points[0]).Dot(cross))/std::sqrt(area));
        }
    }
    return sections>=3?worst:std::numeric_limits<double>::infinity();
}
BoxRounds identifyBuiltControls(SmBrep* solid,const ControlPoints& p,const DbBoxControls& controls,double scale,double tolerance){
    SmTArray<SmFace*> faces;solid->GetFaces(faces);
    BoxRounds result;result.lo=p[0];result.hi=p[0];
    for(auto q:p)for(int a=0;a<3;++a){result.lo[a]=std::min(result.lo[a],q[a]);result.hi[a]=std::max(result.hi[a],q[a]);}
    for(auto f:faces)if(auto id=f->GetUserIndex1()){
        require(id<=6,"invalid support index");const int side=int(id)-1;
        result.roles[f]={side,side};require(result.faces.emplace(Supports{side,side},f).second,"split control support");
    }
    require(result.faces.size()==6,"lost box support");
    std::vector<SmFace*> corners;
    for(auto f:faces)if(!result.roles.count(f)){
        std::set<int> supports,failed;SmTArray<SmEdge*> edges;f->GetEdges(edges);
        for(auto e:edges){
            SmTArray<SmFace*> adj;e->GetFaces(adj);require(adj.GetSize()==2,"open blend");
            auto neighbor=adj[0]==f?adj[1]:adj[0];auto id=neighbor->GetUserIndex1();
            if(!id)continue;
            const auto seam=controlSeam(e,24);
            if(seam.cosine>.9999984769132877&&seam.gap<=tolerance)supports.insert(int(id)-1);
            else failed.insert(int(id)-1);
        }
        if(supports.size()<2){corners.push_back(f);continue;}
        require(supports.size()==2,"ambiguous support strip");
        for(int side:supports)require(!failed.count(side),"discontinuous longitudinal seam");
        Supports key{*supports.begin(),*supports.rbegin()};
        const double r=controls.radii[radiusSlot(key.first,key.second)]*scale;
        require(r>0&&result.faces.emplace(key,f).second,"unexpected control strip");
        const auto error=std::min(sectionError(f,r,false),sectionError(f,r,true));
        require(error<=tolerance,"control strip radius differs from requested value");
        result.roles[f]=key;result.radii[key]=r;
    }
    for(auto f:corners){
        SmTArray<SmEdge*> es;f->GetEdges(es);unsigned planes=0;std::set<Supports> bands;
        for(auto e:es){
            SmTArray<SmFace*> adj;e->GetFaces(adj);auto n=adj[0]==f?adj[1]:adj[0];
            require(result.roles.count(n),"missing corner neighbor");const auto role=result.roles.at(n);
            require(role.first>=0,"invalid corner neighbor");
            if(role.first!=role.second)bands.insert(role);
            planes|=supportRole(role);
        }
        int index=0;while(index<8&&cornerRole(index)!=planes)++index;
        require(bands.size()==3&&index<8&&result.faces.emplace(Supports{-1,index},f).second,"ambiguous control corner");result.roles[f]={-1,index};
        if(!cornerSeamsTangent(f,tolerance,40)){
            fitCornerTangents(result,f,index,tolerance,true);
            require(cornerSeamsTangent(f,tolerance,128),"control corner exceeds tangency tolerance");
        }
    }
    require(result.faces.size()==faces.GetSize(),"incomplete support face map");
    return result;
}
std::unique_ptr<SmBrep> movedControls(const DbBody* b,DbBoxControls& controls,
        unsigned mode,unsigned ordinal,DbVec3 delta,unsigned pass,bool& retryBlend){
    const bool coons=(pass%2)!=0;
    const unsigned spans=pass>=2?24:8;
    const double normalizedExtent=pass>=4?400.:pass>=2?100.:175.;
    point(delta);auto old=storedRoles(b,controls);
    auto target=resolveControl(b,old,mode,ordinal);
    ControlPoints points;
    for(unsigned i=0;i<8;i++){
        point(controls.corners[i]);points[i]=native(controls.corners[i]);
        if(i==target.first||i==target.second)points[i]+=native(delta);
        controls.corners[i]=plain(points[i]);
    }
    const auto origin=points[0];double extent=0;for(auto q:points)extent=std::max(extent,(q-origin).Length());
    positive(extent);const double scale=normalizedExtent/extent;
    for(auto& q:points)q=(q-origin)*scale;
    checkControlCell(points);
    auto result=buildSupports(points);
    struct Reset {~Reset(){dbrepCoonsControlCorner=false;}} reset;
    dbrepCoonsControlCorner=coons;retryBlend=true;
    if(coons&&b->faces.GetSize()==10){
        // Opposite rounds never meet. Intersect the two solids to trim the
        // four pairwise mitres when the simultaneous corner solve fails.
        auto other=buildSupports(points);
        auto first=controls,second=controls;
        int direction=-1;unsigned counts[2]{};
        for(int i=0;i<12;++i)if(controls.radii[i]>0){
            if(direction<0)direction=i/4;
            if(i/4==direction){second.radii[i]=0;counts[0]++;}
            else {first.radii[i]=0;counts[1]++;}
        }
        require(counts[0]==2&&counts[1]==2,"unsupported mitre configuration");
        filletSupports(result.get(),first,scale,spans);filletSupports(other.get(),second,scale,spans);
        SmBrep* joined=nullptr;
        check(SmApiBooleanWithOptions(result.get(),other.get(),SM_BO_INTERSECTION,
            FALSE,FALSE,TRUE,FALSE,TRUE,joined),"control mitres");
        require(joined==result.get(),"unexpected mitre result");
    }else filletSupports(result.get(),controls,scale,spans);
    auto newBox=identifyBuiltControls(result.get(),points,controls,scale,1e-4*normalizedExtent/175.);
    retryBlend=false;
    std::map<unsigned,SmFace*> byRole;
    BoxRounds oldBox;
    for(auto row:old)byRole[row.second]=row.first;
    require(byRole.size()==newBox.faces.size(),"control rebuild changed face roles");
    for(auto row:newBox.faces){
        const unsigned mask=supportRole(row.first);
        require(byRole.count(mask),"control rebuild lost a support");
        auto prior=byRole.at(mask);oldBox.roles[prior]=row.first;
        transferLabel(row.second,prior);
    }
    SmTArray<SmEdge*> edges;SmTArray<SmVertex*> vertices;result->GetEdges(edges);result->GetVertices(vertices);
    mapRoundComponents(b->edges,edges,oldBox,newBox);mapRoundComponents(b->vertices,vertices,oldBox,newBox);
    SmBoolean closed;long regions,voids;
    check(SmApiBrepIsManifoldSolid(result.get(),closed),"control solid");
    check(SmApiBrepMaterialCensus(result.get(),regions,voids),"control regions");
    require(closed&&regions==1&&!voids,"control rebuild is not one closed solid");
    check(SmApiScaleByPt(result.get(),{0,0,0},{1/scale,1/scale,1/scale}),"restore control size");
    check(SmApiTranslate(result.get(),origin),"restore control origin");
    return result;
}
}
