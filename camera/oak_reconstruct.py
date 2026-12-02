"""Build a 3D model of a space with a Luxonis OAK-D Lite, live in Rerun.

    python oak_reconstruct.py                          # walk the camera around; Ctrl+C when done
    python oak_reconstruct.py --out room               # also writes room.ply (mesh) + room_points.ply
    python oak_reconstruct.py --voxel 0.01 --depth-max 2   # finer detail for a desk / small object
    python oak_reconstruct.py --save scan.rrd          # record the session instead of opening a viewer

How it works: the camera gives colour + stereo depth aligned to it (synced on the device). Each frame
is aligned (colour + depth odometry) to the latest keyframe, then fused into a TSDF voxel volume
(Open3D). No IMU needed. When you stop, the volume is meshed and saved.

Scanning tips: move slowly and smoothly, keep textured surfaces 0.3-3 m away in view, avoid pointing
at a bare wall or the sky. If tracking is lost (shown in the viewer), go back to somewhere already
scanned (where it last tracked) and hold still - it relocks once the view matches again.

Rerun entities (timeline "frame"):
  world/map             fused, coloured point cloud (refreshed every --map-every seconds)
  world/mesh            final mesh, logged once at the end
  world/trajectory      camera path
  world/camera          live camera pose with its rgb / depth images
  stats/                per-frame motion, tracking lost, frame rate, voxel blocks in use
"""
import argparse
import time
from datetime import timedelta

import cv2
import numpy as np
import open3d as o3d
import open3d.core as o3c
import rerun as rr
import rerun.blueprint as rrb

W, H = 640, 480  # colour + aligned depth, as streamed by the camera


def _angle_deg(R: np.ndarray) -> float:
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


class Reconstructor:
    """Keyframe RGB-D tracking + TSDF fusion.

    Each frame is aligned (Open3D RGB-D odometry: colour + depth, coarse-to-fine) to the current
    keyframe; a new keyframe is taken once the camera has moved --kf-dist / --kf-deg from it. Tracking
    against a keyframe instead of the previous frame stops small errors piling up every frame.
    Frames are fused into a TSDF voxel volume (tensor VoxelBlockGrid), which is meshed at the end.

    (Open3D's own frame-to-model tracker would be nicer but needs Intel IPP filters that its macOS/ARM
    builds lack; tracking against a raycast of the model with this odometry tested worse than keyframes.)
    """

    def __init__(self, K: np.ndarray, width: int, height: int, voxel: float, depth_min: float,
                 depth_max: float, block_count: int, device: str = "CPU:0", track_scale: float = 0.5,
                 kf_dist: float = 0.10, kf_deg: float = 8.0):
        self.depth_min, self.depth_max = depth_min, depth_max
        self.dev = o3c.Device(device)
        self.K = o3c.Tensor(K, o3c.float64)
        self.vbg = o3d.t.geometry.VoxelBlockGrid(
            attr_names=("tsdf", "weight", "color"), attr_dtypes=(o3c.float32, o3c.float32, o3c.float32),
            attr_channels=((1), (1), (3)), voxel_size=voxel, block_resolution=16,
            block_count=block_count, device=self.dev)
        self.trunc_vox = 4.0  # TSDF truncation, in voxels

        # tracking runs on a downscaled copy of each frame
        self.s = track_scale
        self.tw, self.th = int(round(width * track_scale)), int(round(height * track_scale))
        self.pin = o3d.camera.PinholeCameraIntrinsic(self.tw, self.th, K[0, 0] * track_scale, K[1, 1] * track_scale,
                                                     K[0, 2] * track_scale, K[1, 2] * track_scale)
        self.odo_opt = o3d.pipelines.odometry.OdometryOption(
            iteration_number_per_pyramid_level=o3d.utility.IntVector([20, 10, 5]),
            depth_diff_max=max(0.05, 2 * voxel), depth_min=depth_min, depth_max=depth_max)
        self.jacobian = o3d.pipelines.odometry.RGBDOdometryJacobianFromHybridTerm()
        self.kf_dist, self.kf_deg = kf_dist, kf_deg

        self.pose = np.eye(4)  # camera -> world (world = first camera frame)
        self.kf = None  # keyframe RGBD (tracking size)
        self.kf_pose = np.eye(4)
        self.T_kf = np.eye(4)  # current camera relative to keyframe (last accepted)
        self.n_fused = 0
        self.n_keyframes = 0
        self.step_cm = 0.0  # motion since the previous accepted frame

    def _small(self, rgb: np.ndarray, depth_mm: np.ndarray) -> o3d.geometry.RGBDImage:
        if self.s != 1.0:
            rgb = cv2.resize(rgb, (self.tw, self.th), interpolation=cv2.INTER_AREA)
            depth_mm = cv2.resize(depth_mm, (self.tw, self.th), interpolation=cv2.INTER_NEAREST)
        return o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(np.ascontiguousarray(rgb)), o3d.geometry.Image(np.ascontiguousarray(depth_mm)),
            depth_scale=1000.0, depth_trunc=self.depth_max, convert_rgb_to_intensity=True)

    def step(self, rgb: np.ndarray, depth_mm: np.ndarray) -> bool:
        """Track + fuse one frame (rgb uint8 HxWx3, depth uint16 mm). False = tracking failed, frame skipped.

        While lost, the keyframe is kept, so pointing the camera back at it relocks tracking."""
        cur = self._small(rgb, depth_mm)
        if self.kf is not None:
            ok, T, _ = o3d.pipelines.odometry.compute_rgbd_odometry(
                cur, self.kf, self.pin, self.T_kf, self.jacobian, self.odo_opt)
            D = np.linalg.inv(self.T_kf) @ T  # motion since the last accepted frame
            self.step_cm = float(np.linalg.norm(D[:3, 3]) * 100)
            # Real motion between frames at 10-30 fps is a few cm / degrees; reject failed or wild solutions.
            if not ok or self.step_cm > 8 or _angle_deg(D[:3, :3]) > 6:
                return False
            self.T_kf = T
            self.pose = self.kf_pose @ T

        extrinsic = o3c.Tensor(np.linalg.inv(self.pose), o3c.float64)  # world -> camera
        depth = o3d.t.geometry.Image(o3c.Tensor(np.ascontiguousarray(depth_mm))).to(self.dev)
        color = o3d.t.geometry.Image(o3c.Tensor(np.ascontiguousarray(rgb))).to(self.dev)
        blocks = self.vbg.compute_unique_block_coordinates(depth, self.K, extrinsic, 1000.0, self.depth_max,
                                                           self.trunc_vox)
        self.vbg.integrate(blocks, depth, color, self.K, extrinsic, 1000.0, self.depth_max, self.trunc_vox)
        self.n_fused += 1

        if (self.kf is None or np.linalg.norm(self.T_kf[:3, 3]) > self.kf_dist
                or _angle_deg(self.T_kf[:3, :3]) > self.kf_deg):
            self.kf, self.kf_pose, self.T_kf = cur, self.pose.copy(), np.eye(4)
            self.n_keyframes += 1
        return True

    def pose_np(self) -> np.ndarray:
        return self.pose

    def blocks(self) -> int:
        return int(self.vbg.hashmap().size())

    def point_cloud(self, weight: float = 3.0) -> o3d.geometry.PointCloud:
        return self.vbg.extract_point_cloud(weight).to_legacy()

    def mesh(self, weight: float = 3.0) -> o3d.geometry.TriangleMesh:
        return self.vbg.extract_triangle_mesh(weight).to_legacy()


# ---- camera --------------------------------------------------------------------------------------
def open_camera(fps: float, preset: str, device_id: str | None):
    """Start the OAK and return (device, pipeline, queue of synced rgb+depth groups, K at W x H)."""
    import depthai as dai

    device = dai.Device(dai.DeviceInfo(device_id)) if device_id else dai.Device()
    print(f"Connected: {device.getDeviceName()} ({device.getDeviceId()}), USB {device.getUsbSpeed().name}")
    K = np.array(device.readCalibration().getCameraIntrinsics(dai.CameraBoardSocket.CAM_A, W, H))

    pipeline = dai.Pipeline(device)
    rgb_out = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A) \
        .requestOutput((W, H), dai.ImgFrame.Type.NV12, fps=fps)
    left = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B).requestOutput((640, 480), fps=fps)
    right = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C).requestOutput((640, 480), fps=fps)

    stereo = pipeline.create(dai.node.StereoDepth).build(
        left, right, presetMode=dai.node.StereoDepth.PresetMode.__members__[preset])
    stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
    stereo.setOutputSize(W, H)
    stereo.setLeftRightCheck(True)  # drops occluded / mismatched pixels - important for clean fusion
    stereo.setSubpixel(True)

    sync = pipeline.create(dai.node.Sync)
    sync.setSyncThreshold(timedelta(milliseconds=int(500 / fps)))
    rgb_out.link(sync.inputs["rgb"])
    stereo.depth.link(sync.inputs["depth"])
    queue = sync.out.createOutputQueue(maxSize=2, blocking=False)  # always process the newest pair

    pipeline.start()
    return device, pipeline, queue, K


# ---- rerun ---------------------------------------------------------------------------------------
def setup_rerun(args, K: np.ndarray) -> None:
    bp = rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial3DView(origin="world", name="Model"),
            rrb.Vertical(
                rrb.Spatial2DView(origin="world/camera/rgb", name="RGB"),
                rrb.Spatial2DView(origin="world/camera/depth", name="Depth"),
                rrb.TimeSeriesView(origin="stats", name="Tracking"),
            ),
            column_shares=[3, 1],
        ),
        collapse_panels=True,
    )
    rr.init("oak_reconstruct")
    if args.save:
        rr.save(args.save, default_blueprint=bp)
    elif args.connect:
        rr.connect_grpc(f"rerun+http://{args.connect}/proxy", default_blueprint=bp)
    else:
        rr.spawn(default_blueprint=bp)
    rr.send_blueprint(bp, make_active=True, make_default=True)  # override any layout the viewer remembers
    rr.log("world", rr.ViewCoordinates.RDF, static=True)  # world = first camera frame: x right, y down, z fwd
    rr.log("world/camera", rr.Pinhole(image_from_camera=K, resolution=[W, H],
                                      camera_xyz=rr.ViewCoordinates.RDF, image_plane_distance=0.15), static=True)


def log_cloud(path: str, pcd: o3d.geometry.PointCloud, max_points: int) -> None:
    pts = np.asarray(pcd.points)
    cols = np.asarray(pcd.colors)
    if len(pts) > max_points:
        idx = np.random.default_rng(0).choice(len(pts), max_points, replace=False)
        pts, cols = pts[idx], cols[idx] if len(cols) else cols
    rr.log(path, rr.Points3D(pts, colors=cols if len(cols) else None, radii=rr.Radius.ui_points(2.0)))


def log_mesh(path: str, mesh: o3d.geometry.TriangleMesh) -> None:
    mesh.compute_vertex_normals()
    rr.log(path, rr.Mesh3D(vertex_positions=np.asarray(mesh.vertices),
                           triangle_indices=np.asarray(mesh.triangles),
                           vertex_normals=np.asarray(mesh.vertex_normals),
                           vertex_colors=np.asarray(mesh.vertex_colors) if mesh.has_vertex_colors() else None))


def finish(recon: Reconstructor, out: str | None, max_points: int) -> None:
    if recon.n_fused == 0:
        print("Nothing was fused - no model to save.")
        return
    print(f"\nExtracting model from {recon.n_fused} fused frames ...")
    pcd = recon.point_cloud()
    mesh = recon.mesh()
    print(f"  {len(pcd.points):,} points, {len(mesh.triangles):,} triangles")
    log_cloud("world/map", pcd, max_points)
    log_mesh("world/mesh", mesh)
    if out:
        o3d.io.write_triangle_mesh(f"{out}.ply", mesh)
        o3d.io.write_point_cloud(f"{out}_points.ply", pcd)
        print(f"  saved {out}.ply and {out}_points.ply (open in MeshLab / Blender / CloudCompare)")


def main() -> None:
    import depthai as dai

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", metavar="NAME", help="save NAME.ply (mesh) and NAME_points.ply when you stop")
    ap.add_argument("--voxel", type=float, default=0.02, help="voxel size in m (default 0.02; 0.01 for small scenes)")
    ap.add_argument("--depth-min", type=float, default=0.25, help="ignore depth nearer than this, m (default 0.25)")
    ap.add_argument("--depth-max", type=float, default=3.0, help="ignore depth beyond this, m (default 3.0)")
    ap.add_argument("--blocks", type=int, default=20000, help="initial voxel-block capacity (default 20000)")
    ap.add_argument("--fps", type=float, default=15, help="camera fps (default 15; slower = less to process)")
    ap.add_argument("--preset", default="DEFAULT", choices=list(dai.node.StereoDepth.PresetMode.__members__),
                    help="stereo preset (default DEFAULT; HIGH_DETAIL / ROBOTICS are worth trying)")
    ap.add_argument("--map-every", type=float, default=2.0, help="seconds between map refreshes in the viewer")
    ap.add_argument("--map-points", type=int, default=300_000, help="max points sent per map refresh")
    ap.add_argument("--track-scale", type=float, default=0.5,
                    help="resolution scale used for tracking (default 0.5; 1.0 = more accurate, ~4x slower)")
    ap.add_argument("--kf-dist", type=float, default=0.10, help="new keyframe after moving this far, m (default 0.10)")
    ap.add_argument("--kf-deg", type=float, default=8.0, help="... or turning this much, degrees (default 8)")
    ap.add_argument("--o3d-device", default="CUDA:0" if o3d.core.cuda.is_available() else "CPU:0",
                    help="Open3D device for fusion (default CUDA:0 if available, else CPU:0)")
    ap.add_argument("--save", metavar="FILE.rrd", help="record to a file instead of opening a viewer")
    ap.add_argument("--connect", metavar="HOST:PORT", help="send to a viewer on another machine")
    ap.add_argument("--device", metavar="ID", help="OAK device id/IP when more than one is connected")
    args = ap.parse_args()

    device, pipeline, queue, K = open_camera(args.fps, args.preset, args.device)
    setup_rerun(args, K)
    recon = Reconstructor(K, W, H, args.voxel, args.depth_min, args.depth_max, args.blocks, args.o3d_device,
                          args.track_scale, args.kf_dist, args.kf_deg)
    print(f"Open3D on {args.o3d_device}, voxel {args.voxel * 100:.1f} cm, depth {args.depth_min}-{args.depth_max} m")
    print("Scanning - move slowly. Ctrl+C to stop and build the mesh.")

    trajectory = []
    frame = lost = 0
    last_map = t_rate = time.monotonic()
    n_rate = 0
    try:
        with pipeline:
            while pipeline.isRunning():
                group = queue.tryGet()  # non-blocking so Ctrl+C is always honoured
                if group is None:
                    time.sleep(0.002)
                    continue
                rgb = np.ascontiguousarray(group["rgb"].getCvFrame()[:, :, ::-1])  # BGR -> RGB
                depth = group["depth"].getFrame()  # uint16, mm
                if depth.shape != (H, W):
                    continue

                ok = recon.step(rgb, depth)
                frame += 1; n_rate += 1
                lost = 0 if ok else lost + 1
                rr.set_time("frame", sequence=frame)

                P = recon.pose_np()
                rr.log("world/camera", rr.Transform3D(translation=P[:3, 3], mat3x3=P[:3, :3]))
                rr.log("world/camera/rgb", rr.Image(rgb).compress(jpeg_quality=75))
                rr.log("world/camera/depth", rr.DepthImage(depth, meter=1000.0, colormap="turbo",
                                                            depth_range=[args.depth_min * 1000, args.depth_max * 1000]))
                if ok:
                    trajectory.append(P[:3, 3].copy())
                    if len(trajectory) > 1:
                        rr.log("world/trajectory", rr.LineStrips3D([trajectory], colors=[255, 210, 0]))
                rr.log("stats/step_cm", rr.Scalars(recon.step_cm))
                rr.log("stats/tracking_lost", rr.Scalars(0.0 if ok else 1.0))

                now = time.monotonic()
                if now - t_rate >= 1.0:
                    fps = n_rate / (now - t_rate)
                    rr.log("stats/fps", rr.Scalars(fps))
                    rr.log("stats/voxel_blocks_k", rr.Scalars(recon.blocks() / 1000))
                    state = "TRACKING" if lost == 0 else f"LOST ({lost} frames) - return to a scanned area"
                    print(f"  {fps:4.1f} fps  fused {recon.n_fused:5d}  step {recon.step_cm:4.1f}cm  "
                          f"temp {device.getChipTemperature().average:4.1f}C  {state}      ", end="\r")
                    t_rate, n_rate = now, 0
                if now - last_map >= args.map_every and recon.n_fused:
                    log_cloud("world/map", recon.point_cloud(), args.map_points)
                    last_map = time.monotonic()  # extraction can take a while; don't count it
    except KeyboardInterrupt:
        pass
    finish(recon, args.out, args.map_points)


if __name__ == "__main__":
    main()
