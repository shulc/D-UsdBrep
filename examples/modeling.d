// SPDX-License-Identifier: Apache-2.0
import usdbrep;
import std.math : abs, PI;
import std.stdio : writeln;

int main() {
    initialize();
    auto plate=Body.box(Vec3(0,0,0),Vec3(20,20,5));
    auto drill=Body.cylinder(Vec3(10,10,-1),2,7);
    auto drilled=plate.booleanWith(drill,BooleanOperation.subtract);
    assert(drilled.isManifold());
    assert(abs(drilled.volume()-(2000-PI*4*5))<1e-3);
    assert(abs(plate.volume()-2000)<1e-6); // Boolean preserves both inputs.
    auto rounded=plate.filletedAll(0.5);
    auto mesh=rounded.tessellate(TessellationOptions(0.02,15,15,0,0));
    auto arrays=mesh.arrays();
    auto originalFaces=rounded.counts().faces;
    mesh.close();rounded.close(); // arrays no longer depend on either handle.
    writeln("Upstream: ",upstreamCommit());
    writeln("Drilled volume: ",drilled.volume());
    writeln("Rounded mesh: ",arrays.points.length," points, ",arrays.faceSizes.length," polygons");
    writeln("Source BRep faces: ",originalFaces);
    writeln("OK");
    return 0;
}
