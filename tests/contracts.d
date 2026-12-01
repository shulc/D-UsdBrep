// SPDX-License-Identifier: Apache-2.0
import usdbrep;
import usdbrep.c;
import std.exception : enforce;
import std.math : abs, PI;
import std.stdio : writeln;
import std.file : remove, exists;
import std.algorithm.searching : canFind;

void near(double actual,double expected,double tolerance=1e-4) {
    import std.conv : to;
    enforce(abs(actual-expected)<tolerance,"expected "~expected.to!string~", got "~actual.to!string);
}
void expectError(scope void delegate() operation) {
    bool failed;
    try operation();catch(BrepException e){failed=true;enforce(e.msg.length>0);}
    enforce(failed,"operation should fail");
}
int main(){
    initialize();enforce(abiVersion()==1&&upstreamCommit().length==40);
    Vec3[2] first=[Vec3(0,0,0),Vec3(2,0,0)];
    Vec3[3] second=[Vec3(0,1,0),Vec3(1,1,1),Vec3(2,1,0)];
    auto bridge=Body.bridge(first,second);
    enforce(bridge.counts().faces==1 && bridge.counts().edges==4);
    near(bridge.closestPoint(second[1]).distance,0);
    near(bridge.closestPoint(Vec3(1,0.5,0.5)).distance,0);
    expectError({auto invalid=Body.bridge(first[0..1],second);});
    expectError({auto invalid=Body.bridge(second,second);});
    expectError({auto invalid=Body.bridge(first,[Vec3(3,0,0),Vec3(4,0,0)]);});
    auto box=Body.box(Vec3(0,0,0),Vec3(10,10,10));
    auto counts=box.counts();enforce(counts.vertices==8&&counts.edges==12&&counts.faces==6);
    near(box.volume(),1000);near(box.area(),600);enforce(box.isManifold());
    auto clone=box.clone();clone.close();clone.close();enforce(!clone.valid());near(box.volume(),1000);
    expectError({auto invalid=Body.box(Vec3(0,0,0),Vec3(double.nan,1,1));});
    expectError({auto invalid=clone.translated(Vec3(1,0,0));});
    expectError({auto invalid=box.volume(double.nan);});
    expectError({auto invalid=box.edgeInfo(uint.max);});
    expectError({auto invalid=box.vertexPoint(uint.max);});
    auto lo=box.vertexPoint(0);enforce(lo.x>=0&&lo.y>=0&&lo.z>=0);
    near(box.edgeInfo(0).length,10);
    auto bounds=box.bounds(true);near(bounds.min.x,0);near(bounds.max.z,10);
    auto closest=box.closestPoint(Vec3(5,5,15));near(closest.point.z,10);near(closest.distance,5);
    auto moved=box.translated(Vec3(20,0,0));near(moved.bounds(true).min.x,20);near(box.bounds(true).min.x,0);
    auto scaled=box.scaled(Vec3(2,3,4));near(scaled.volume(),24000);
    auto rotated=box.rotated(Vec3(0,0,0),Vec3(0,0,1),90);near(rotated.volume(),1000);near(rotated.bounds(true).min.x,-10);
    auto cut=box.cut(Vec3(0,0,5),Vec3(0,0,1));enforce(!cut.isManifold());near(cut.bounds(true).max.z,5);near(box.volume(),1000);
    expectError({cut.volume();}); // native cut leaves an open boundary
    auto other=Body.box(Vec3(5,0,0),Vec3(10,10,10));
    auto difference=box.booleanWith(other,BooleanOperation.subtract);near(difference.volume(),500);
    auto unionBody=box.booleanWith(other,BooleanOperation.unite);near(unionBody.volume(),1500);
    auto intersection=box.booleanWith(other,BooleanOperation.intersect);near(intersection.volume(),500);
    near(box.volume(),1000);near(other.volume(),1000);
    auto sphere=Body.sphere(Vec3(0,0,0),2);near(sphere.volume(),4*PI*8/3,1e-3);
    auto cylinder=Body.cylinder(Vec3(0,0,0),2,5);near(cylinder.volume(),PI*4*5,1e-3);
    auto cone=Body.cone(Vec3(0,0,0),2,0,5);near(cone.volume(),PI*4*5/3,1e-3);
    auto torus=Body.torus(Vec3(0,0,0),4,1);near(torus.volume(),2*PI*PI*4,1e-3);
    uint[1] selected=[0];auto fillet=box.filleted(selected,0.5);enforce(fillet.volume()<1000&&fillet.isManifold());
    auto allFillet=box.filletedAll(0.5);enforce(allFillet.volume()<fillet.volume());
    auto chamfer=box.chamferedAll(0.5);enforce(chamfer.isManifold()&&chamfer.volume()<1000);
    expectError({auto invalid=box.filleted([uint.max],0.5);});near(box.volume(),1000);
    auto shell=box.shelled(null,-1);enforce(shell.isManifold());near(shell.volume(),488,1e-2);
    auto offset=box.offset(1);enforce(offset.isManifold()&&offset.volume()>box.volume());
    auto mesh=allFillet.tessellate(TessellationOptions(0.02,15,15,0,0));
    auto arrays=mesh.arrays();auto faces=allFillet.counts().faces;
    mesh.close();allFillet.close();enforce(arrays.points.length>0&&arrays.faceSizes.length>0);
    size_t total;foreach(size;arrays.faceSizes){enforce(size>=3);total+=size;}
    enforce(total==arrays.indices.length&&total==arrays.cornerNormals.length);
    foreach(index;arrays.indices)enforce(index<arrays.points.length);
    foreach(source;arrays.sourceFaces)enforce(source<faces);
    // Empty options are defaults; all-zero D doubles must not become NaN.
    enforce(TessellationOptions.init.curve_angle_degrees==25);
    auto line=Curve.line(Vec3(0,0,0),Vec3(10,0,0));auto iv=line.interval();near(line.pointAt((iv.min+iv.max)/2).x,5);
    expectError({line.pointAt(iv.max+100);});
    auto spline=Curve.interpolate([Vec3(0,0,0),Vec3(1,2,0),Vec3(2,2,0),Vec3(3,0,0)]);
    auto si=spline.interval();near(spline.pointAt(si.min).x,0);near(spline.pointAt(si.max).x,3);
    Curve[1] profile;profile[0]=Curve.circle(Vec3(0,0,0),2);
    auto extrusion=Body.extrude(profile,Vec3(0,0,1),5);near(extrusion.volume(),PI*4*5,1e-3);
    profile[0].close();enforce(extrusion.isManifold());
    // Revolve a rectangular wire in XZ about Z: annular solid.
    Curve[4] rectangle;
    rectangle[0]=Curve.line(Vec3(2,0,0),Vec3(4,0,0));
    rectangle[1]=Curve.line(Vec3(4,0,0),Vec3(4,0,3));
    rectangle[2]=Curve.line(Vec3(4,0,3),Vec3(2,0,3));
    rectangle[3]=Curve.line(Vec3(2,0,3),Vec3(2,0,0));
    auto revolution=Body.revolve(rectangle,Vec3(0,0,0),Vec3(0,0,1),360);
    near(revolution.volume(),PI*(16-4)*3,1e-3);
    const path=".build/roundtrip.smb";scope(exit)if(exists(path))remove(path);
    box.writeSmb(path);auto loaded=Body.readSmb(path);near(loaded.volume(),1000);enforce(loaded.isManifold());
    expectError({box.writeSmb("bad\0path");});
    expectError({auto absent=Body.readSmb(".build/does-not-exist.smb");});
    // Explicit moves transfer one owner; lexical destruction remains deterministic.
    import std.algorithm.mutation : move;
    auto transferred=move(loaded);enforce(!loaded.valid()&&transferred.valid());near(transferred.volume(),1000);
    // Native diagnostics survive high-level exception creation.
    try {auto invalid=box.filleted(selected,1e-8);enforce(false);}
    catch(BrepException e){enforce(e.status==DB_KERNEL_ERROR&&e.kernelStatus!=0&&e.msg.canFind("fillet"));}
    near(box.volume(),1000);

    auto boundary=box.topology(.01);auto boundaryArrays=boundary.arrays();
    enforce(boundaryArrays.vertices.length==8&&boundaryArrays.edges.length==12&&boundaryArrays.faces.length==6);
    auto labelsV=new ComponentLabel[8],labelsE=new ComponentLabel[12],labelsF=new ComponentLabel[6];
    foreach(i,ref v;labelsV)v=ComponentLabel(100+i,34567);
    foreach(i,ref v;labelsE)v=ComponentLabel(200+i,34567);
    foreach(i,ref v;labelsF)v=ComponentLabel(300+i,34567);
    auto labeled=box.withComponentLabels(labelsV,labelsE,labelsF);auto labeledTopology=labeled.topology(.02);auto labeledArrays=labeledTopology.arrays();
    labeled.close();labeledTopology.close();enforce(!labeledTopology.valid());
    foreach(v;labeledArrays.vertices)enforce(v.label.second==34567&&v.label.first>=100&&v.label.first<108);
    foreach(v;boundaryArrays.vertices)enforce(v.label.first==0&&v.label.second==0);
    expectError({auto invalid=box.withComponentLabels(labelsV[0..1],labelsE,labelsF);});
    expectError({auto invalid=box.topology(-1);});
    writeln("D contracts: passed");
    return 0;
}
