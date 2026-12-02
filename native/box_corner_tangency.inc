// SPDX-License-Identifier: Apache-2.0
// Three-sided Coons corners have one collapsed parameter side. Their boundary
// curves can fit while the interpolated cross derivatives miss a cylinder.
struct CornerBoundary {
    SmSurfParamType fixed,varying;
    bool upper;
    Supports supports;
};

std::vector<CornerBoundary> cornerBoundaries(const BoxRounds& box,SmFace* face,SmBSplineSurface* surface) {
    SmTArray<SmEdge*> edges;face->GetEdges(edges);
    require((edges.GetSize()==3||edges.GetSize()==4)&&!surface->IsRational(),"unsupported corner for tangent fitting");
    const auto domain=surface->GetNaturalUVDomain();
    const auto lo=domain.GetMin(),hi=domain.GetMax();
    std::vector<CornerBoundary> sides;
    for(auto edge:edges){
        SmTArray<SmFace*> adj;edge->GetFaces(adj);
        require(adj.GetSize()==2,"missing corner neighbor");
        const auto key=box.roles.at(adj[0]==face?adj[1]:adj[0]);
        require(box.radii.count(key)||key.first==key.second,"unsupported corner neighbor");
        const auto use=edge->GetEdgeuseOfFace(face);
        SmPoint3d uv[3];
        for(unsigned i=0;i<3;++i)
            check(use->NormalizedEvaluate((i+1)*.25,TRUE,uv[i]),"read corner boundary");
        bool found=false;
        for(int axis=0;axis<2;++axis)for(bool upper:{false,true}){
            const double level=upper?hi[axis]:lo[axis];
            const double tol=(hi[axis]-lo[axis])*1e-5;
            if(std::any_of(uv,uv+3,[&](const SmPoint3d& p){return std::abs(p[axis]-level)>tol;}))continue;
            const auto fixed=axis?SM_SP_V:SM_SP_U;
            require(!found&&std::none_of(sides.begin(),sides.end(),[&](const CornerBoundary& side){
                return side.fixed==fixed&&side.upper==upper;
            }),"ambiguous corner boundary");
            sides.push_back({fixed,axis?SM_SP_U:SM_SP_V,upper,key});found=true;
        }
        require(found,"trim does not follow a corner patch boundary");
    }
    return sides;
}

void fitCornerTangents(const BoxRounds& box,SmFace* face,int corner,double tolerance,bool shaped=false) {
    auto s=dynamic_cast<SmBSplineSurface*>(face->GetSurface());
    require(s,"expected a spline corner");
    const auto sides=cornerBoundaries(box,face,s);
    // Localize the twist correction at the ends. Knot insertion preserves
    // the initial patch, including its boundary curves and parameterization.
    for(auto dir:{SM_SP_U,SM_SP_V}){
        SmTArray<double> knots,extra;
        check(s->GetKnots(dir,knots),"read corner knots");
        const double width=knots.GetLast()-knots[0];
        for(double q:{1./128,1./64,1./32,1.-1./32,1.-1./64,1.-1./128}){
            const double t=knots[0]+width*q;
            bool exists=false;for(double knot:knots)exists|=std::abs(t-knot)<=width*1e-8;
            if(!exists)extra.Add(t);
        }
        if(extra.GetSize())check(s->InsertKnots(dir,extra),"refine corner knot spans");
    }
    const auto domain=s->GetNaturalUVDomain();
    SmVector3d centerNormal;
    check(s->EvaluateNormal(domain.Evaluate(.5,.5),TRUE,TRUE,centerNormal),"read corner orientation");
    const SmVector3d diagonal(corner&1?1.:-1.,corner&2?1.:-1.,corner&4?1.:-1.);
    const double orientation=centerNormal.Dot(diagonal);
    // At a clamped boundary the transverse derivative is degree / first knot
    // span times the first control-point difference. Project at the Greville
    // sites and iterate because adjacent basis functions share control points.
    // Only interior poles change. The positions and target surface normals
    // of boundary Greville sites remain fixed throughout all eight passes.
    std::vector<std::vector<SmVector3d>> targetNormals(sides.size());
    for(unsigned pass=0;pass<8;++pass)for(size_t sideIndex=0;sideIndex<sides.size();++sideIndex){
        const auto& side=sides[sideIndex];
        const int axis=side.fixed==SM_SP_U?0:1;
        const auto n=s->GetNumberControlPoints(side.fixed),m=s->GetNumberControlPoints(side.varying);
        const auto row=side.upper?n-2:1;
        SmTArray<double> knots;check(s->GetKnots(side.fixed,knots),"read transverse knots");
        const double span=side.upper?knots[knots.GetSize()-2]-knots.GetLast():knots[1]-knots[0];
        const double step=span/s->GetDegree(side.fixed);
        for(unsigned k=1;k+1<m;++k){
            SmPoint2d uv;uv[axis]=(side.upper?domain.GetMax():domain.GetMin())[axis];
            uv[1-axis]=s->GetGrevilleAbscissa(side.varying,k);
            SmVector3d pv[4];check(s->Evaluate(uv,1,1,TRUE,TRUE,TRUE,pv,FALSE),"evaluate corner derivatives");
            SmVector3d normal(0,0,0);
            if(shaped&&pass){normal=targetNormals[sideIndex][k-1];}
            else if(shaped){
                auto neighbor=box.faces.at(side.supports)->GetSurface();
                SmPoint3d nearest;SmTArray<SmPoint2d> choices;double distance;
                check(SmApiSurfaceClosestPoint(neighbor,pv[0],nearest,choices,distance),"control neighbor UV");
                require(choices.GetSize()&&distance<=tolerance,"corner misses neighboring surface");
                check(neighbor->EvaluateNormal(choices[0],TRUE,TRUE,normal),"control neighbor normal");
                targetNormals[sideIndex].push_back(normal);
            }else if(side.supports.first==side.supports.second){
                normal[side.supports.first/2]=1;
            }else for(int plane:{side.supports.first,side.supports.second}){
                const double center=box.plane(plane)-sideSign(plane)*box.radii.at(side.supports);
                normal[plane/2]=pv[0][plane/2]-center;
            }
            const auto u=axis?k:row,v=axis?row:k;
            SmPoint3d point;double weight;
            check(s->GetControlPoint(SM_CP_NON_RATIONAL,u,v,point,weight),"read corner control point");
            const double norm2=normal.Dot(normal);
            require(norm2>0,"invalid neighboring normal");
            const auto& transverse=pv[axis?1:2]; // flat matrix [S, Sv, Su, Suv]
            point-=normal*(step*transverse.Dot(normal)/norm2);
            check(s->SetControlPoint(SM_CP_NON_RATIONAL,u,v,point,1.),"fit corner tangent");
        }
    }
    // A convex box corner is a graph viewed along the corner diagonal. Check
    // regularity inside the patch, including the refined spans near each seam.
    SmTArray<double> uKnots,vKnots;
    check(s->GetKnots(SM_SP_U,uKnots),"read corner U spans");
    check(s->GetKnots(SM_SP_V,vKnots),"read corner V spans");
    for(unsigned i=1;i<uKnots.GetSize();++i)for(unsigned j=1;j<vKnots.GetSize();++j){
        SmVector3d pv[4];
        const SmPoint2d uv((uKnots[i-1]+uKnots[i])*.5,(vKnots[j-1]+vKnots[j])*.5);
        check(s->Evaluate(uv,1,1,TRUE,TRUE,TRUE,pv,FALSE),"evaluate fitted corner");
        require((pv[2]*pv[1]).Dot(diagonal)*orientation>0,"folded box corner");
        for(int axis=0;axis<3;++axis)
            require(pv[0][axis]>=box.lo[axis]-tolerance&&pv[0][axis]<=box.hi[axis]+tolerance,"corner exceeds box bounds");
    }
}
