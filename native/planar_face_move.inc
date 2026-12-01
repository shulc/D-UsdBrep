// SPDX-License-Identifier: Apache-2.0
// Included in the bridge translation unit to share its opaque handle and guards.
namespace {
constexpr double faceTolerance=1e-5;
struct FaceBands {
    SmVector3d axis;
    double lower,upper;
    std::vector<unsigned> band;
};

// A rational tensor-product extrusion has matching weights on the two
// rows and one common translation between corresponding poles. A finite
// cylindrical support with perpendicular ends also has constant row heights.
bool extrusionSpan(SmSurface* surface,const SmVector3d& axis,SmExtent1d* span=nullptr) {
    auto* spline=dynamic_cast<SmBSplineSurface*>(surface);
    if(!spline)return false;
    for(auto dir:{SM_SP_U,SM_SP_V}) {
        auto other=dir==SM_SP_U?SM_SP_V:SM_SP_U;
        if(spline->GetDegree(dir)!=1||spline->GetNumberControlPoints(dir)!=2)continue;
        bool straight=true;
        SmVector3d first;
        double start=0;
        for(ULONG i=0;i<spline->GetNumberControlPoints(other);++i) {
            SmPoint3d a,b;
            double wa,wb;
            check(spline->GetControlPoint(SM_CP_EUCLIDIAN_RATIONAL,dir==SM_SP_U?0:i,dir==SM_SP_U?i:0,a,wa),"wall pole");
            check(spline->GetControlPoint(SM_CP_EUCLIDIAN_RATIONAL,dir==SM_SP_U?1:i,dir==SM_SP_U?i:1,b,wb),"wall pole");
            auto delta=b-a;
            if(!i){first=delta;start=a.Dot(axis);}
            if(span&&std::abs(a.Dot(axis)-start)>faceTolerance)straight=false;
            straight &= (delta*axis).Length()<faceTolerance && (delta-first).Length()<faceTolerance && std::abs(wa-wb)<1e-12;
        }
        const double length=first.Dot(axis);
        if(straight&&std::isfinite(length)&&std::abs(length)>faceTolerance) {
            if(span)*span=SmExtent1d(std::min(start,start+length),std::max(start,start+length));
            return true;
        }
    }
    return false;
}

bool straightSupport(SmSurface* surface,const SmVector3d& axis) {
    SmVector3d normal;
    if(surface->IsPlanar(faceTolerance,nullptr,&normal))
        return std::abs(normal.Dot(axis))<1e-8;
    SmSurface* raw=nullptr;
    check(surface->CopyAndAddAnalytics(*surface->GetContext(),raw),"recognize straight wall");
    std::unique_ptr<SmSurface> analytic(raw);
    if(auto* cylinder=dynamic_cast<SmCylinder*>(raw))
        return (cylinder->GetZAxis()*axis).Length()<1e-8;
    return extrusionSpan(surface,axis);
}

// Rotate only when necessary. Use the same signed Z direction for near-pole
// normals so almost-antiparallel normals do not lose their transverse axis.
void alignToZ(SmBrep* piece,SmVector3d normal,SmPoint3d origin,bool undo) {
    SmVector3d z(0,0,normal.z<0?-1:1);
    auto rotation=normal*z;
    const double sine=rotation.Length();
    if(sine==0)return;
    const auto unit=rotation*(1/sine);
    const double angle=std::atan2(sine,std::abs(normal.z))*180/std::acos(-1.);
    check(SmApiRotate(piece,origin,unit,undo?-angle:angle),"align face coordinates");
}

FaceBands faceBands(const DbBody* b,uint32_t index) {
    body(b);
    require(index<b->faces.GetSize(),"invalid face index");
    auto* selected=b->faces[index];
    FaceBands plan{};
    SmPoint3d point;
    require(selected->GetSurface()->IsPlanar(faceTolerance,&point,&plan.axis),"select a planar face");
    check(plan.axis.Unitize(),"plane normal");
    long solids,voids;
    check(SmApiBrepMaterialCensus(body(b),solids,voids),"solid regions");
    SmBoolean solid;
    check(SmApiBrepIsManifoldSolid(body(b),solid),"solid boundary");
    require(solid&&solids==1&&!voids,"face move requires one solid without internal shells");
    double pos=0,neg=0;
    for(auto v:b->vertices) {
        const double h=(v->GetPoint()-point).Dot(plan.axis);
        pos=std::max(pos,h);neg=std::min(neg,h);
    }
    require(pos<=faceTolerance||neg>=-faceTolerance,"select an exterior support plane");
    if(pos>-neg)plan.axis=-plan.axis;
    // A cap and its blends form a rigid end. The axial walls determine both
    // interfaces; looking at both ends handles either face of a rounded box.
    plan.lower=-HUGE_VAL;plan.upper=HUGE_VAL;
    const double end=point.Dot(plan.axis);
    struct Range {double lo,hi;bool wall;};
    std::vector<Range> ranges;
    SmCopyBrepMap reverse;
    auto aligned=copy(b,&reverse);
    alignToZ(aligned.get(),plan.axis,{0,0,0},false);
    for(auto f:b->faces) {
        SmExtent3d bounds;
        check(mapped(reverse,f)->CalculateTightBoundingBox(bounds),"trimmed face bounds");
        Range range{bounds.GetMin(2),bounds.GetMax(2),straightSupport(f->GetSurface(),plan.axis)};
        require(!bounds.IsInit()&&std::isfinite(range.lo)&&std::isfinite(range.hi)&&range.lo<=range.hi,"invalid face extent");
        if(plan.axis.z<0)range={-range.hi,-range.lo,range.wall};
        require(range.hi<=end+faceTolerance,"selected face is not an exterior support plane");
        if(f!=selected)require(range.lo<end-faceTolerance,"multiple faces on the support plane");
        if(range.wall) {
            plan.lower=std::max(plan.lower,range.lo);
            plan.upper=std::min(plan.upper,range.hi);
        }
        ranges.push_back(range);
    }
    require(std::isfinite(plan.lower)&&std::isfinite(plan.upper)&&plan.upper-plan.lower>faceTolerance,
            "no common straight wall section");
    for(const auto& r:ranges) {
        if(r.hi<=plan.lower+faceTolerance)plan.band.push_back(0);
        else if(r.lo>=plan.upper-faceTolerance)plan.band.push_back(2);
        else {
            require(r.wall,"curved boundary crosses the straight section");
            const bool uniform=std::abs(r.lo-plan.lower)<=faceTolerance&&std::abs(r.hi-plan.upper)<=faceTolerance;
            if(!uniform) {
                auto* surface=b->faces[static_cast<ULONG>(plan.band.size())]->GetSurface();
                SmExtent1d span;
                require(surface->IsPlanar(faceTolerance)||extrusionSpan(surface,plan.axis,&span),
                        "unsupported trimmed wall support");
            }
            plan.band.push_back(uniform?1:3);
        }
    }
    require(plan.band[index]==2,"invalid cap");
    return plan;
}

void stretchWall(SmBrep* piece,const SmVector3d& axis,double lower,double upper,double distance) {
    const double factor=1+distance/(upper-lower);
    require(std::isfinite(factor)&&factor>0,"collapsed wall support");
    const SmPoint3d origin=axis*lower;
    alignToZ(piece,axis,origin,false);
    check(SmApiScaleByPt(piece,origin,{1,1,factor}),"resize straight wall");
    alignToZ(piece,axis,origin,true);
}

void moveWallTrim(SmBSplineCurve* c,const FaceBands& plan,double distance) {
    double low=HUGE_VAL,high=-HUGE_VAL;
    for(ULONG j=0;j<c->GetNumberControlPoints();++j) {
        double weight;SmPoint3d point;
        check(c->GetControlPoint(SM_CP_EUCLIDIAN_RATIONAL,j,point,weight),"trim control point");
        require(weight>0,"invalid trim weights");
        const double height=point.Dot(plan.axis);
        low=std::min(low,height);high=std::max(high,height);
    }
    require(std::isfinite(low)&&std::isfinite(high)&&low<=high,"empty trim extent");
    if(low>=plan.upper-faceTolerance)check(SmApiTranslate(c,plan.axis*distance),"move cap trim");
    else if(high>plan.lower+faceTolerance) {
        SmPoint3d a,b;
        auto interval=c->GetNaturalInterval();
        check(c->EvaluatePoint(interval.GetMin(),a),"trim start");
        check(c->EvaluatePoint(interval.GetMax(),b),"trim end");
        if(a.Dot(plan.axis)>b.Dot(plan.axis))std::swap(a,b);
        const auto v=b-a;
        require(a.Dot(plan.axis)<=plan.lower+faceTolerance&&b.Dot(plan.axis)>=plan.upper-faceTolerance&&
                c->IsLinear(faceTolerance)&&(v*plan.axis).Length()<faceTolerance,"unsupported wall trim");
        const double span=v.Dot(plan.axis);
        require(std::isfinite(span)&&span>faceTolerance,"degenerate axial trim");
        const double factor=1+distance/span;
        require(std::isfinite(factor)&&factor>0,"collapsed axial trim");
        check(SmApiScaleByPt(c,a,{factor,factor,factor}),"extend axial trim");
    }
}

// Some planar side walls meet the flat cap on one edge and a blend on
// another. Rebuild their trims: rigid end curves and straight axial spans.
std::unique_ptr<SmBrep> retrimWall(SmFace* wall,const FaceBands& plan,double distance) {
    SmTArray<ULONG> loops;
    SmTArray<SmBSplineCurve*> trims;
    struct TrimOwner {
        SmTArray<SmBSplineCurve*>& trims;
        ~TrimOwner(){for(auto c:trims)delete c;}
    } guard{trims};
    check(wall->CreateOrientedTrimBoundary(*wall->GetContext(),FALSE,FALSE,loops,trims),"copy planar trims");
    SmTArray<SmCurve*> curves;
    for(auto c:trims) {
        c->SetOwner(nullptr);
        moveWallTrim(c,plan,distance);
        curves.Add(c);
    }
    auto result=create([&](SmBrep*& out){return SmApiCreatePlanarFaces(curves,out);},"rebuild planar wall");
    trims.ReSet(); // the successful planar face producer consumed the curves
    return result;
}

double blendTrimGap(SmFace* face) {
    double meanSurface,maxSurface,meanVertex,maxVertex,meanUV,maxUV;
    check(face->CreateUVTrimCurves(FALSE,nullptr,nullptr,meanSurface,maxSurface,
          meanVertex,maxVertex,meanUV,maxUV),"check blend parameter trims");
    require(std::isfinite(maxSurface)&&maxVertex<=faceTolerance,"invalid blend trim");
    return maxSurface;
}

// A side fillet can have two oblique end trims. Keep its exact support,
// translate the moving end trim, and extend just the straight generators.
std::unique_ptr<SmBrep> retrimStraightBlend(SmFace* wall,const FaceBands& plan,double distance) {
    auto piece=std::unique_ptr<SmBrep>(new (*wall->GetContext()) SmBrep());
    SmTArray<SmFace*> original,copies;
    original.Add(wall);
    check(wall->GetBrep()->CopyFaces(original,piece.get(),&copies,FALSE),"copy straight blend");
    require(copies.GetSize()==1,"missing straight blend");
    const double originalGap=blendTrimGap(copies[0]);
    SmTArray<SmEdge*> edges;
    piece->GetEdges(edges);
    std::vector<std::unique_ptr<SmBSplineCurve>> curves;
    for(auto edge:edges) {
        std::unique_ptr<SmBSplineCurve> trim(edge->CreateTrimmedNURBSCurve(*piece->GetContext()));
        require(trim!=nullptr,"missing exact blend trim");
        trim->SetOwner(nullptr);
        moveWallTrim(trim.get(),plan,distance);
        curves.push_back(std::move(trim));
    }
    SmTArray<SmVertex*> vertices;
    piece->GetVertices(vertices);
    std::vector<SmPoint3d> points;
    for(auto vertex:vertices) {
        auto point=vertex->GetPoint();
        const double h=point.Dot(plan.axis);
        if(h>=plan.upper-faceTolerance)point+=plan.axis*distance;
        else require(h<=plan.lower+faceTolerance,"blend vertex in straight section");
        points.push_back(point);
    }
    // Resize the support over its own complete axial domain. The mitres
    // sit inside that domain. Resizing over the shorter common straight
    // section would cut off their ends on inward moves.
    SmExtent1d span;
    require(extrusionSpan(copies[0]->GetSurface(),plan.axis,&span),"unsupported blend support");
    stretchWall(piece.get(),plan.axis,span.GetMin(),span.GetMax(),distance);
    for(ULONG i=0;i<vertices.GetSize();++i)vertices[i]->SetPoint(points[i]);
    for(ULONG i=0;i<edges.GetSize();++i) {
        check(piece->ReplaceCurve(edges[i],curves[i].get()),"replace blend trim");
        curves[i].release();
    }
    const double movedGap=blendTrimGap(copies[0]);
    require(movedGap<=originalGap+faceTolerance,"blend trim exceeds original tolerance");
    return piece;
}

void transferLabel(SmTopology* dst,SmTopology* src) {
    dst->SetUserIndex1(src->GetUserIndex1());dst->SetUserIndex2(src->GetUserIndex2());
}
using FaceOrdinals=std::unordered_map<SmFace*,ULONG>;
template<class T> void restoreIncidenceLabels(const SmTArray<T*>& before,const FaceOrdinals& oldFaces,
                                              const SmTArray<T*>& after,const FaceOrdinals& newFaces) {
    require(before.GetSize()==after.GetSize(),"stitch changed component count");
    auto signature=[](T* item,const FaceOrdinals& ordinals) {
        SmTArray<SmFace*> faces;item->GetFaces(faces);
        std::vector<ULONG> key;
        for(auto face:faces)key.push_back(ordinals.at(face));
        std::sort(key.begin(),key.end());
        return key;
    };
    std::map<std::vector<ULONG>,T*> source;
    for(auto item:before)require(source.emplace(signature(item,oldFaces),item).second,"ambiguous component incidence");
    for(auto item:after) {
        auto it=source.find(signature(item,newFaces));
        require(it!=source.end(),"stitch changed adjacency");
        transferLabel(item,it->second);source.erase(it);
    }
}

std::unique_ptr<SmBrep> moveFaceBands(const DbBody* b,const FaceBands& plan,double distance) {
    require(plan.upper-plan.lower+distance>faceTolerance,"face would collapse the straight wall");
    auto empty=[] {return std::unique_ptr<SmBrep>(new (*SmApiGetOrCreateContext()) SmBrep());};
    auto result=empty();
    FaceOrdinals oldFaces,newFaces;
    for(ULONG i=0;i<b->faces.GetSize();++i)oldFaces.emplace(b->faces[i],i);
    for(unsigned band=0;band<3;++band) {
        auto piece=empty();
        SmTArray<SmFace*> faces,copies;
        for(ULONG i=0;i<b->faces.GetSize();++i)if(plan.band[i]==band)faces.Add(b->faces[i]);
        if(!faces.GetSize())continue;
        check(body(b)->CopyFaces(faces,piece.get(),&copies,FALSE),"copy boundary section");
        require(copies.GetSize()==faces.GetSize(),"missing copied face");
        if(band==1)stretchWall(piece.get(),plan.axis,plan.lower,plan.upper,distance);
        if(band==2)check(SmApiTranslate(piece.get(),plan.axis*distance),"move cap");
        SmCopyBrepMap reverse;
        check(result->MergeBrep(*piece,nullptr,&reverse),"assemble boundary sections");
        for(ULONG i=0;i<faces.GetSize();++i)
            mapped(reverse,copies[i])->SetUserIndex1(oldFaces.at(faces[i])+1);
    }
    for(ULONG i=0;i<b->faces.GetSize();++i)if(plan.band[i]==3) {
        auto* wall=b->faces[i];
        auto piece=wall->GetSurface()->IsPlanar(faceTolerance)?retrimWall(wall,plan,distance):
                       retrimStraightBlend(wall,plan,distance);
        SmTArray<SmFace*> faces;piece->GetFaces(faces);
        require(faces.GetSize()==1,"wall split");
        SmCopyBrepMap reverse;
        check(result->MergeBrep(*piece,nullptr,&reverse),"assemble trimmed wall");
        mapped(reverse,faces[0])->SetUserIndex1(i+1);
    }
    SmBoolean solid=FALSE;ULONG stitched=0;double vertexGap=0,edgeGap=0;
    check(SmApiStitchIntoSolid(result.get(),solid,stitched,vertexGap,edgeGap),"sew moved face");
    require(solid&&vertexGap<=faceTolerance&&edgeGap<=faceTolerance,"face move produced an open boundary");
    SmTArray<SmFace*> faces;SmTArray<SmEdge*> edges;SmTArray<SmVertex*> vertices;
    result->GetFaces(faces);result->GetEdges(edges);result->GetVertices(vertices);
    require(faces.GetSize()==b->faces.GetSize(),"stitch changed face count");
    std::unordered_set<ULONG> seen;
    for(auto f:faces) {
        ULONG id=f->GetUserIndex1();
        require(id>0&&id<=faces.GetSize()&&seen.insert(id).second,"stitch lost a face");
        newFaces.emplace(f,id-1);transferLabel(f,b->faces[id-1]);
    }
    restoreIncidenceLabels(b->edges,oldFaces,edges,newFaces);
    restoreIncidenceLabels(b->vertices,oldFaces,vertices,newFaces);
    return result;
}
}
