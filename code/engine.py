from fixtures import *
from station import arm
from isaacsim.core.api import World
from isaacsim.core.prims import Articulation, XFormPrim
from isaacsim.sensors.camera import Camera
from isaacsim.core.utils.viewports import set_camera_view
import omni.usd, omni.replicator.core as rep
import cv2
from pxr import PhysxSchema

DT = 1 / 240


def require(v, msg):
    if not v:
        raise ValueError(msg)


def pose(obj):
    p, q = obj.get_world_poses()
    return T(p[0], Rot.from_quat(np.roll(q[0], -1)).as_matrix())


class Robot:
    def __init__(self, s, i):
        self.spec = shop_arm() if s.shop else roof_arm(i)
        self.home = (
            np.array([-0.944, -1.36, 1.488])
            if s.shop
            else np.array([MID, 1.04 * i, 2.154])
        )
        self.p = self.home.copy()
        self.q = initial(self.spec, self.p)
        self.n = "ServiceArm" if s.shop else ("North" if i == 1 else "South")
        root = "/World/" + self.n
        arm(s.stage, root, self.spec[0])
        mount(self.n, self.spec, s.shop)
        for name in ARM:
            drive = UsdPhysics.DriveAPI.Apply(
                s.stage.GetPrimAtPath(root + "/" + name), "angular"
            )
            drive.CreateStiffnessAttr(9700)
            drive.CreateDampingAttr(64)
            drive.CreateMaxForceAttr(1100)
        p = PhysxSchema.PhysxArticulationAPI.Apply(s.stage.GetPrimAtPath(root))
        p.CreateSolverPositionIterationCountAttr(32)
        p.CreateSolverVelocityIterationCountAttr(8)
        p.CreateEnabledSelfCollisionsAttr(False)
        self.robot = s.world.scene.add(Articulation(root, name=self.n))
        self.flange = XFormPrim(root + "/flange_link", name=self.n + "End")

    def start(self):
        self.ids = np.array([self.robot.dof_names.index(n) for n in ARM])
        self.robot.set_joint_positions(self.q[None, :], joint_indices=self.ids)
        self.robot.set_joint_position_targets(self.q[None, :], joint_indices=self.ids)

    def tip(self):
        return project(pose(self.flange), [0, 0, self.spec[2]])

    def prep(self, dest):
        self.dest = np.array(dest)
        self.curve = route(self.spec, self.q, self.p, self.dest)

    def advance(self, t):
        self.q = self.curve(smooth(t))
        self.robot.set_joint_position_targets(self.q[None, :], joint_indices=self.ids)
        if t == 1:
            self.p = self.dest


class Cell:
    def __init__(self, args):
        self.args = args
        self.shop = args.cell == "wheel"
        self.out = args.out.resolve()
        for key in ["videos", "results", "isaac_sim", "documentation/images"]:
            (self.out / key).mkdir(parents=True, exist_ok=True)
        self.rng = np.random.default_rng(args.seed)
        self.dx, self.dy = self.rng.uniform(-0.008, 0.008, 2)
        self.angle = (
            self.rng.uniform(-0.41, 0.41)
            if self.shop
            else self.rng.uniform(-0.012, 0.012)
        )
        self.world = World(
            stage_units_in_meters=1.0,
            physics_dt=DT,
            rendering_dt=1 / 30,
            backend="numpy",
        )
        self.stage = omni.usd.get_context().get_stage()
        init(self.stage)
        hall(self.shop)
        camera_mount(self.shop)
        if self.shop:
            a = UsdLux.RectLight.Define(self.stage, "/World/ServiceLight")
            a.AddTranslateOp().Set(v([-1.78, -3.05, 1.91]))
            a.AddOrientOp().Set(orient(rot("x", 1.21)))
            a.CreateIntensityAttr(360)
            a.CreateWidthAttr(1.24)
            a.CreateHeightAttr(0.57)
        self.arms = [Robot(self, i) for i in ([0] if self.shop else [-1, 1])]
        if self.shop:
            garage(self)
        else:
            cover(self)
        self.step = 0
        self.log = []
        self.stats = {}
        self.vac = not self.shop
        self.speed = np.zeros(3)
        if not self.shop:
            self.headpos = self.source.copy()
            self.headrot = 0
        self.video = None
        self.scan_img = None
        self.frame = 0
        self.rows = []
        self.progress = 0
        self.title = "Start"
        self.desc = ""
        self.thumb = ""
        self.alert = False
        self.world.reset()
        for a in self.arms:
            a.start()
        self.cam = Camera(
            "/World/Measure",
            resolution=(960, 960) if self.shop else (1280, 960),
            frequency=30,
        )
        self.eye = (
            np.array([-1.34, -2.52, 1.035]) if self.shop else np.array([MID, 0, 3.40])
        )
        self.C = FACING if self.shop else np.diag([1.0, -1.0, -1.0])
        self.point(self.cam, self.eye, self.C)
        self.cam.set_clipping_range(0.027, 14.0)
        self.cam.initialize()
        self.cam.set_focal_length(3.61 if self.shop else 1.422)
        self.cam.set_horizontal_aperture(2.0955)
        self.K = self.cam.get_intrinsics_matrix().astype(float)
        self.zz = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        self.zz.attach([self.cam.get_render_product_path()])
        self.studio = Camera("/World/Director", resolution=(1280, 720), frequency=30)
        self.studio.initialize()
        self.studio.set_focal_length(2.10)
        self.studio.set_horizontal_aperture(2.0955)
        self.studio.set_clipping_range(0.025, 30.0)
        self.wide()

    def point(self, c, p, R):
        c.set_world_pose(p, np.roll(Rot.from_matrix(R).as_quat(), 1), camera_axes="ros")

    def view(self, eye, target):
        eye = np.array(eye, dtype=float)
        target = np.array(target, dtype=float)
        z = target - eye
        z /= np.linalg.norm(z)
        x = np.cross(z, [0, 0, 1])
        x /= np.linalg.norm(x)
        self.point(self.studio, eye, np.column_stack([x, np.cross(z, x), z]))
        if self.args.screen:
            set_camera_view(eye, target)
        self.render(5)

    def wide(self):
        self.view(
            [-4.88, -5.37, 2.96], [-0.32, -0.28, 1.22]
        ) if self.shop else self.view([-3.08, -5.01, 3.85], [0.16, 0, 1.56])

    def render(self, n):
        for _ in range(n):
            self.world.render()

    def event(self, key, **values):
        row = dict(t=round(self.step * DT, 5), event=key, **values)
        self.log.append(row)
        print("EVENT", str(row)[:300], flush=True)

    def tick(self):
        if self.vac:
            ref = self.headpos
            observed = pose(self.panel)
            vel = self.panel.get_velocities()[0]
            errvec = ref - xyz(observed)
            F = 26400 * errvec + 540 * (self.speed - vel[:3]) + [0, 0, 6.4 * 9.81]
            M = (
                3300
                * Rot.from_matrix(
                    rot("z", self.headrot) @ observed[:3, :3].T
                ).as_rotvec()
                - 104 * vel[3:]
            )
            require(
                np.linalg.norm(errvec) < 0.012 and np.linalg.norm(F) < 245,
                "Vacuum overload " + str((errvec, F)),
            )
            self.panel.apply_forces_and_torques_at_pos(
                forces=F[None, :].astype("f"), torques=M[None, :].astype("f")
            )
        self.world.step(render=False)
        self.step += 1
        if self.video and self.step % 20 == 0:
            self.render(1)
            self.video.update(self)

    def wait(self, seconds):
        for _ in range(round(seconds / DT)):
            self.tick()

    def move(self, targets, duration, cb=None):
        for bot, d in zip(self.arms, targets):
            if d is not None:
                bot.prep(d)
        count = round(duration / DT)
        for k in range(1, count + 1):
            for bot, d in zip(self.arms, targets):
                if d is not None:
                    bot.advance(k / count)
            self.tick()
            if cb:
                cb(k, count)
        self.wait(0.15)
        for bot, d in zip(self.arms, targets):
            if d is not None:
                e = np.linalg.norm(bot.tip() - d)
                self.stats["max_stop_mm"] = max(
                    self.stats.get("max_stop_mm", 0), e * 1000
                )
                require(e < 0.003, f"{bot.n}: TCP {bot.tip()} vs {d}")

    def snap(self, key):
        self.render(10)
        rgb = self.cam.get_rgba()[:, :, :3].copy()
        d = np.array(self.zz.get_data()).copy()
        require(rgb.std() > 7 and np.isfinite(d).sum() > 300, "No RGB-D frame")
        self.scan_img = rgb
        np.savez_compressed(
            self.out / "results" / f"{key}.npz",
            rgb=rgb,
            d=d,
            K=self.K,
            eye=self.eye,
            C=self.C,
            t=self.step * DT,
        )
        self.image(key + "_rgb", rgb)
        return rgb, d, self.K, self.eye, self.C

    def image(self, key, rgb=None):
        if rgb is None:
            self.render(7)
            rgb = self.studio.get_rgba()[:, :, :3]
        cv2.imwrite(
            str(self.out / "documentation/images" / f"{key}.jpg"),
            rgb[:, :, ::-1],
            [cv2.IMWRITE_JPEG_QUALITY, 96],
        )

    def phase(self, n, title, desc, rows=(), alert=False):
        self.progress = n
        self.title = title
        self.desc = desc
        self.rows = rows
        self.alert = alert
        self.event("phase", name=title)

    def run(self):
        self.wait(0.6)
        self.render(12)
        for a in self.arms:
            self.event("home", arm=a.n, tip=a.tip().tolist())
            require(np.linalg.norm(a.home - a.tip()) < 0.003, "Home error")
        self.image("overview")
        self.stage.GetRootLayer().Export(str(self.out / "isaac_sim/start.usdc"))
        if self.args.probe:
            self.snap("probe")
            return
        if self.args.record or self.args.screen:
            from record import Recorder

            self.video = Recorder(self)
        if self.shop:
            from service import cycle
        else:
            from bonding import cycle
        cycle(self)
        self.stage.GetRootLayer().Export(str(self.out / "isaac_sim/completed.usdc"))
        self.event("COMPLETE", **self.stats)

    def close(self):
        (self.out / "results/events.json").write_text(json.dumps(self.log, indent=2))
        if self.video:
            self.video.close()
        self.zz.detach()
        self.cam.pause()
        self.studio.pause()
