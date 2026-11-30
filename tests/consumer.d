// SPDX-License-Identifier: Apache-2.0
// Compiled as a separate DUB package to qualify transitive native linkage.
import usdbrep;
import std.exception : enforce;
import std.math : abs;
import std.stdio : writeln;
void main(){
    auto body=Body.box(Vec3(0,0,0),Vec3(2,3,4));
    enforce(abs(body.volume()-24)<1e-6&&body.isManifold());
    auto mesh=body.tessellate();auto arrays=mesh.arrays();
    body.close();mesh.close();enforce(arrays.points.length>0);
    writeln("DUB consumer: passed");
}
