"""Doosan MJCF (metres, wxyz) to USD. Articulated factory arm."""

from geometry import *
from pxr import UsdGeom, UsdPhysics, Gf, PhysxSchema, Vt


def qf(R):
    return Gf.Quatf(*np.roll(Rot.from_matrix(R).as_quat(), 1).tolist())


def arm(stage, base="/World/Doosan", origin=np.eye(4)):
    UsdPhysics.ArticulationRootAPI.Apply(UsdGeom.Xform.Define(stage, base).GetPrim())
    t = origin.copy()
    for i, link in enumerate([XML, *XML.iter("body")]):
        path = base + ("/flange_link" if i == 6 else f"/link_{i}")
        if i:
            offset = frames[ARM[i - 1]][0]
            t = t @ offset
        body = UsdGeom.Xform.Define(stage, path)
        body.AddTranslateOp().Set(Gf.Vec3d(*xyz(t).tolist()))
        body.AddOrientOp().Set(qf(t[:3, :3]))
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        mass = UsdPhysics.MassAPI.Apply(body.GetPrim())
        if i:
            inertia = link.find("inertial")
            mass.CreateMassAttr(float(inertia.get("mass")))
            mass.CreateCenterOfMassAttr(Gf.Vec3f(*vec(inertia, "pos").tolist()))
            mass.CreateDiagonalInertiaAttr(
                Gf.Vec3f(*vec(inertia, "diaginertia").tolist())
            )
            mass.CreatePrincipalAxesAttr(qf(matrix(inertia)))
            j = UsdPhysics.RevoluteJoint.Define(stage, base + "/" + ARM[i - 1])
            j.CreateBody0Rel().SetTargets([prev])
            j.CreateAxisAttr("Z")
            j.CreateLocalPos0Attr(Gf.Vec3f(*xyz(offset).tolist()))
            j.CreateLocalRot0Attr(qf(offset[:3, :3]))
            j.CreateLowerLimitAttr(float(joints[ARM[i - 1]][-1][0]))
            j.CreateUpperLimitAttr(float(joints[ARM[i - 1]][-1][1]))
            UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
        else:
            mass.CreateMassAttr(2.0)
            mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.01))
            j = UsdPhysics.FixedJoint.Define(stage, base + "/anchor")
            j.CreateLocalPos0Attr(Gf.Vec3f(*xyz(origin).tolist()))
            j.CreateLocalRot0Attr(qf(origin[:3, :3]))
        j.CreateBody1Rel().SetTargets([path])
        prev = path
        for g in link.findall("geom"):
            name = g.get("mesh")
            f = ROOT / "isaac_sim/m1013/assets" / (name + ".stl")
            tri = np.fromfile(
                f,
                dtype=[("normal", "<f4", 3), ("xyz", "<f4", (3, 3)), ("attr", "<u2")],
                offset=84,
            )
            points, idx = np.unique(
                tri["xyz"].reshape(-1, 3), axis=0, return_inverse=True
            )
            mesh = UsdGeom.Mesh.Define(stage, path + "/" + name)
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points * 0.001))
            mesh.CreateFaceVertexIndicesAttr(
                Vt.IntArray.FromNumpy(idx.flatten().astype(np.int32))
            )
            mesh.CreateFaceVertexCountsAttr(
                Vt.IntArray.FromNumpy(np.full(len(tri), 3, np.int32))
            )
            mesh.CreateSubdivisionSchemeAttr("none")
            mesh.CreateDisplayColorAttr(
                [
                    Gf.Vec3f(
                        *(
                            (0.77, 0.82, 0.87)
                            if g.get("material") == "white"
                            else (0.06, 0.13, 0.21)
                        )
                    )
                ]
            )
            UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
            UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(
                "convexHull"
            )
            PhysxSchema.PhysxCollisionAPI.Apply(mesh.GetPrim()).CreateContactOffsetAttr(
                0.001
            )
