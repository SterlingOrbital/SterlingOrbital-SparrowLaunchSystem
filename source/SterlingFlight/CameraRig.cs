// Webcast cameras: where each camera sits and what it looks at, plus ownership of the game viewports that show them.
//
// The main viewport is put in Fixed camera mode while the director runs, and two of the game's secondary viewports
// (normally docking cameras) are borrowed for the split view and picture-in-picture. Hook:
//   FixedController.OnFrame prefix - for cameras we own we set the pose ourselves and SKIP the game's code (on the main
//   viewport that code runs with a zero CameraRotation and crashed with a DivideByZeroException in the v1.1 spike).
using System.Reflection;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace SterlingFlight
{
    internal enum Mount { None, PadTrack, FarTrack, LzTrack, ShipTrack, Wb57, BoosterDown, InterstageUp, S2Aft }

    /// one camera: its mount, what it tracks, and the anchor fixed when the shot started
    internal sealed class Cam
    {
        public Mount M;
        public Vehicle? T;
        public Celestial? Body;
        public double3 AnchorCcf;     // ground cams: unit direction (planet fixed); WB-57: position (planet fixed)
        public double3 AirVelCcf;     // WB-57 drift, m/s planet fixed
        public double AnchorSim;      // sim time the anchor was set
        public double Len = 70;       // tracked vehicle length, m (auto framing)
        public double Fov = 50;
        public bool Same(Mount m, Vehicle? t) => M == m && ReferenceEquals(T, t);
    }

    internal sealed class PanelOwner : IViewportOwner { }

    internal sealed class Panel
    {
        public readonly PanelOwner Owner = new();
        public IGameViewport? Vp;
        public readonly Cam Cam = new();
    }

    internal static class CameraRig
    {
        public const double MastM = 60;             // ground cameras sit this far above the terrain / sea (30 m was still in the trees at LC-39A)
        public const double WbAltM = 15000;         // WB-57 altitude
        public static readonly Cam Main = new();
        public static readonly Panel[] Panels = { new(), new() };
        public static bool Engaged;
        static CameraMode _prevMode;
        static float _prevFovDeg = 50;
        static readonly PropertyInfo OptFlags = AccessTools.Property(typeof(ViewportBase), "OptionFlags");
        static readonly System.Diagnostics.Stopwatch Clock = System.Diagnostics.Stopwatch.StartNew();

        // ------------------------------------------------------------------ viewport ownership
        public static void EngageMain()
        {
            if (Engaged) return;
            var vp = Program.MainViewport;
            _prevMode = vp.Mode == CameraMode.Fixed ? CameraMode.Orbit : vp.Mode;
            _prevFovDeg = (float)(vp.BaseCamera.GetFieldOfView() * 180 / Math.PI);
            vp.SetCameraMode(CameraMode.Fixed);
            Engaged = true;
            Main.M = Mount.None; Main.T = null;
            Log.Info($"cameras: took the main camera (was {_prevMode}, fov {_prevFovDeg:0})");
        }

        public static void ReleaseAll()
        {
            foreach (var p in Panels) ReleasePanel(p);
            if (!Engaged) return;
            Engaged = false;
            try
            {
                var vp = Program.MainViewport;
                vp.BaseCamera.SetFieldOfView(_prevFovDeg);
                var follow = Program.ControlledVehicle;
                if (follow != null && !follow.IsDisposed) vp.BaseCamera.SetFollow(follow, tidalLocking: false, changeControl: false, alert: false);
                vp.SetCameraMode(_prevMode);
            }
            catch (Exception e) { Log.Info("cameras: release skipped (" + e.Message + ")"); }   // e.g. no main viewport while a save loads
            Main.M = Mount.None; Main.T = null;
            Log.Info("cameras: main camera handed back");
        }

        /// make a panel visible at the given pixel size (claims a secondary viewport the first time)
        public static bool ShowPanel(Panel p, int w, int h)
        {
            if (p.Vp == null)
            {
                if (!ViewportRegistry.TryClaimSecondaryViewport(p.Owner, out var vp)) { Log.ErrorOnce("panel-claim", "cameras: no free secondary viewport"); return false; }
                vp.SetCameraMode(CameraMode.Fixed);
                vp.SetName("Sterling webcast");
                if (vp is ViewportBase vb)
                {
                    var f = (ViewportOptionFlags)OptFlags.GetValue(vb)!;
                    OptFlags.SetValue(vb, f & ~(ViewportOptionFlags.HasUi | ViewportOptionFlags.HasInput | ViewportOptionFlags.RenderGizmos
                                                | ViewportOptionFlags.RenderOrbitLines | ViewportOptionFlags.RenderWorldUi));
                }
                p.Vp = vp;
                p.Cam.M = Mount.None; p.Cam.T = null;
            }
            if (!p.Vp.Visible) p.Vp.SetVisible(true);
            if (w > 16 && h > 16 && (Math.Abs(p.Vp.Size.X - w) > 2 || Math.Abs(p.Vp.Size.Y - h) > 2)) p.Vp.RequestResize(new int2(w, h));
            return true;
        }

        public static void HidePanel(Panel p) { if (p.Vp != null && p.Vp.Visible) p.Vp.SetVisible(false); }

        static void ReleasePanel(Panel p)
        {
            if (p.Vp == null) return;
            try { ViewportRegistry.ReleaseSecondaryViewport(p.Owner); } catch { }
            p.Vp = null;
            p.Cam.M = Mount.None; p.Cam.T = null;
        }

        /// point a camera at a new shot (anchors are fixed here; the pose is updated every frame)
        public static void Aim(Cam c, Mount m, Vehicle? t, Camera cam)
        {
            if (c.Same(m, t)) return;
            c.M = m; c.T = t;
            c.Body = t?.Orbit?.Parent as Celestial ?? Program.FindNearbyCelestial(cam);
            c.Len = t != null ? VehicleLength(t) : 70;
            c.AnchorSim = Autopilot.Now;
            if (t != null && !t.IsDisposed) cam.SetFollow(t, tidalLocking: false, changeControl: false, alert: false);
            if (c.Body == null || t == null) return;
            var cel = c.Body;
            double3 pad = Autopilot.PadCcf;
            if (V.Len(pad) < 1) pad = ToCcf(cel, t.GetPositionEcl());
            switch (m)
            {
                case Mount.PadTrack: c.AnchorCcf = GroundDir(cel, pad, -150, -550); break;        // close, beside the pad
                case Mount.FarTrack: c.AnchorCcf = GroundDir(cel, pad, 2500, -7000); break;       // side-on, a little downrange
                case Mount.LzTrack: c.AnchorCcf = GroundDir(cel, pad, -300, 650); break;          // landing zone (RTLS lands on the pad)
                case Mount.Wb57:
                {
                    // aircraft 30 km to the side, slightly behind, at 15 km, drifting downrange at 160 m/s
                    var tCcf = ToCcf(cel, t.GetPositionEcl());
                    var (up, down, cross) = Enu(tCcf);
                    var ground = V.Mul(up, cel.MeanRadius);
                    var pos = V.Add(V.Add(ground, V.Mul(down, -8000)), V.Mul(cross, -30000));
                    c.AnchorCcf = V.Mul(V.Norm(pos), cel.MeanRadius + WbAltM);
                    c.AirVelCcf = V.Mul(down, 160);
                    break;
                }
            }
        }

        // ------------------------------------------------------------------ per-frame pose
        /// returns false when the shot cannot be shown (target gone)
        public static bool Pose(Cam c, Camera cam)
        {
            var t = c.T;
            if (c.M == Mount.None || t == null || t.IsDisposed) return false;
            double3 p = t.GetPositionEcl();
            double3 pos, target, up;
            double fov;
            switch (c.M)
            {
                case Mount.PadTrack:
                case Mount.FarTrack:
                case Mount.LzTrack:
                {
                    if (c.Body == null) return false;
                    var dirCce = Double3Ex.Transform(c.AnchorCcf, c.Body.GetCcf2Cce());
                    pos = GroundPoint(c.Body, c.AnchorCcf, dirCce) + dirCce * MastM;
                    target = TrackPoint(t, c.Len);
                    up = dirCce;
                    double dist = (target - pos).Length();
                    double fill = c.M == Mount.FarTrack ? 0.30 : 0.45;
                    fov = AutoFov(c.Len, dist, fill, 1.0, 40);
                    break;
                }
                case Mount.ShipTrack:
                {
                    var ship = DroneShip.Ship;
                    if (ship == null || ship.IsDisposed || c.Body == null) return false;
                    double3 sp = ship.GetPositionEcl();
                    double3 upS = double3.Normalize(sp - c.Body.GetPositionEcl());
                    double3 pole = Double3Ex.Transform(new double3(0, 0, 1), c.Body.GetCcf2Cce());
                    double3 east = double3.Normalize(double3.Cross(pole, upS));
                    pos = sp + upS * 20 + east * 44;                    // on the ship's edge, 20 m up
                    target = TrackPoint(t, c.Len);
                    up = upS;
                    fov = AutoFov(c.Len, (target - pos).Length(), 0.45, 2.0, 60);
                    break;
                }
                case Mount.Wb57:
                {
                    if (c.Body == null) return false;
                    var posCcf = V.Add(c.AnchorCcf, V.Mul(c.AirVelCcf, Autopilot.Now - c.AnchorSim));
                    pos = c.Body.GetPositionEcl() + Double3Ex.Transform(posCcf, c.Body.GetCcf2Cce());
                    target = TrackPoint(t, c.Len);
                    up = double3.Normalize(pos - c.Body.GetPositionEcl());
                    double dist = (target - pos).Length();
                    fov = AutoFov(c.Len, dist, 0.40, 0.2, 20);
                    // pod following the target: slow, small wander (about 1.5 % of the frame)
                    double rt = Clock.Elapsed.TotalSeconds, j = 0.015 * fov * Math.PI / 180 * dist;
                    var fwd = double3.Normalize(target - pos);
                    var right = double3.Normalize(double3.Cross(fwd, up));
                    var camUp = double3.Cross(right, fwd);
                    target += right * j * (Math.Sin(rt * 0.21) + 0.35 * Math.Sin(rt * 0.47 + 1.3))
                            + camUp * j * (Math.Sin(rt * 0.17 + 2.1) + 0.30 * Math.Sin(rt * 0.39));
                    break;
                }
                case Mount.BoosterDown:
                {
                    // side of the first stage just below the interstage, looking down the stack at the engines
                    double topX = PartX(t, Parts.Interstage) ?? t.CenterOfMassAsmb.X + 12;
                    var k = Autopilot.P.CamBoosterDown;
                    pos = Ecl(t, new double3(topX + k[0], k[1], 0));
                    target = Ecl(t, new double3(topX + k[2], k[3], 0));
                    up = Dir(t, new double3(0, 1, 0));
                    fov = 70;
                    break;
                }
                case Mount.InterstageUp:
                {
                    // inside the interstage, looking up at the departing second stage
                    double topX = PartX(t, Parts.Interstage) ?? t.CenterOfMassAsmb.X + 12;
                    var k = Autopilot.P.CamInterstageUp;
                    pos = Ecl(t, new double3(topX + k[0], k[1], 0));
                    target = Ecl(t, new double3(topX + k[2], k[3], 0));
                    up = Dir(t, new double3(0, 0, 1));
                    fov = 75;
                    break;
                }
                case Mount.S2Aft:
                {
                    // bottom of the second-stage tank, looking back along the Anvil Vac nozzle
                    double eX = PartX(t, Parts.VacEngine) ?? t.CenterOfMassAsmb.X - 6;
                    var k = Autopilot.P.CamS2Aft;
                    pos = Ecl(t, new double3(eX + k[0], k[1], 0));
                    target = Ecl(t, new double3(eX + k[2], k[3], 0));
                    up = Dir(t, new double3(0, 1, 0));
                    fov = 72;
                    break;
                }
                default: return false;
            }
            // camera shake: the ground at liftoff, the landing cams as the booster comes down (none on onboard cams)
            double shake = ShakeDeg(c.M, Finite(pos) && Finite(target) ? (target - pos).Length() : 1e9);
            if (shake > 0 && Finite(pos) && Finite(target))
            {
                double rt = Clock.Elapsed.TotalSeconds, dist = (target - pos).Length(), a = shake * Math.PI / 180 * dist;
                var fwd = double3.Normalize(target - pos);
                var right = double3.Normalize(double3.Cross(fwd, up));
                var camUp = double3.Cross(right, fwd);
                double nx = 0.55 * Math.Sin(rt * 71.0) + 0.30 * Math.Sin(rt * 113.0 + 1.7) + 0.15 * Math.Sin(rt * 29.0 + 0.4);
                double ny = 0.55 * Math.Sin(rt * 83.0 + 2.3) + 0.30 * Math.Sin(rt * 127.0 + 0.9) + 0.15 * Math.Sin(rt * 37.0 + 2.9);
                target += right * a * nx + camUp * a * ny;
            }
            if (!Finite(pos) || !Finite(target) || !Finite(up) || (target - pos).Length() < 1e-3 || !double.IsFinite(fov))
            {
                Log.ErrorOnce("cam-nan-" + c.M, $"cameras: bad pose for {c.M}, frame skipped");
                return true;
            }
            cam.PositionEcl = pos;
            cam.LocalRotation = Camera.LookAtRotation(target - pos, up);
            cam.SetFieldOfView((float)fov);
            c.Fov = fov;
            return true;
        }

        /// shake amplitude in degrees for this camera right now
        static double ShakeDeg(Mount m, double camDist)
        {
            string ph = Autopilot.StackPhase;
            double sincePh = Autopilot.Now - Autopilot.PhaseStart;
            switch (m)
            {
                case Mount.PadTrack:
                    // the ground rumbles for the first seconds after ignition (camera is ~600 m from the pad)
                    if (ph == "IGNITION") return 0.01;
                    if (ph == "ASCENT" && sincePh < 12) return 0.015 * (1 - sincePh / 12);
                    return 0;
                case Mount.ShipTrack:
                case Mount.LzTrack:
                {
                    // builds up gently as the booster comes down onto the ship / pad (from ~1.5 km), small touchdown bump
                    double a = 0;
                    if (ph is "AERO" or "ENTRY BURN" or "LANDING BURN")
                    {
                        double k = Math.Clamp(1 - camDist / 1500.0, 0, 1);
                        a = 0.05 * k * k;
                    }
                    if (ph == "LANDED" && sincePh < 1.5) a = 0.08 * (1 - sincePh / 1.5);
                    return a;
                }
                default: return 0;   // onboard cameras: no shake (user preference)
            }
        }

        // ------------------------------------------------------------------ helpers
        static double AutoFov(double len, double dist, double fill, double min, double max) =>
            Math.Clamp(2 * Math.Atan(len / (2 * Math.Max(dist, 1) * fill)) * 180 / Math.PI, min, max);

        /// aim a little below the centre of mass so the plume stays in frame
        static double3 TrackPoint(Vehicle v, double len) => v.GetPositionEcl() - Dir(v, new double3(1, 0, 0)) * (0.12 * len);

        static double3 Ecl(Vehicle v, double3 asmb) => v.GetPositionEcl() + Double3Ex.Transform(v.PosAsmbToBody(asmb), v.Body2Cce);
        static double3 Dir(Vehicle v, double3 asmbDir) => Double3Ex.Transform(asmbDir, v.Body2Cce);

        static double? PartX(Vehicle v, string idPrefix)
        {
            foreach (var p in v.Parts.Parts)
                if (p.Template?.Id is string id && id.StartsWith(idPrefix, StringComparison.Ordinal)) return p.PositionVehicleAsmb.X;
            return null;
        }

        static double VehicleLength(Vehicle v)
        {
            double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
            foreach (var p in v.Parts.Parts) { double x = p.PositionVehicleAsmb.X; lo = Math.Min(lo, x); hi = Math.Max(hi, x); }
            return double.IsInfinity(lo) ? 40 : Math.Clamp(hi - lo + 8, 12, 90);
        }

        static double3 ToCcf(Celestial cel, double3 ecl) => Double3Ex.Transform(ecl - cel.GetPositionEcl(), cel.GetCcf2Cce().Inverse());

        /// local up / downrange (launch azimuth) / cross-range (right of downrange) at a planet-fixed point
        static (double3 up, double3 down, double3 cross) Enu(double3 ccf)
        {
            var up = V.Norm(ccf);
            var east = V.Norm(V.Cross(new double3(0, 0, 1), up));   // CCF z = north pole
            var north = V.Cross(up, east);
            double az = Autopilot.Cfg.HeadingDeg * Math.PI / 180;
            var down = V.Add(V.Mul(north, Math.Cos(az)), V.Mul(east, Math.Sin(az)));
            return (up, down, V.Cross(down, up));
        }

        /// unit planet-fixed direction of a ground point `downM` downrange and `crossM` to the right of the pad
        static double3 GroundDir(Celestial cel, double3 padCcf, double downM, double crossM)
        {
            var (up, down, cross) = Enu(padCcf);
            return V.Norm(V.Add(V.Mul(up, cel.MeanRadius), V.Add(V.Mul(down, downM), V.Mul(cross, crossM))));
        }

        /// terrain under a ground camera, never below the sea surface
        static double3 GroundPoint(Celestial cel, double3 dirCcf, double3 dirCce)
        {
            var c = cel.GetPositionEcl();
            var surf = cel.GetSurfacePositionEclFromDirCce(dirCce);
            double r = (surf - c).Length();
            try { r = Math.Max(r, DroneShip.SeaRadius(cel, dirCcf)); } catch { }
            return c + dirCce * r;
        }

        static bool Finite(double3 v) => double.IsFinite(v.X) && double.IsFinite(v.Y) && double.IsFinite(v.Z);
    }

    [HarmonyPatch(typeof(FixedController), nameof(FixedController.OnFrame))]
    internal static class CameraRigFixedPatch
    {
        [HarmonyPrefix]
        static bool Prefix(FixedController __instance)
        {
            try
            {
                if (CameraRig.Engaged && ReferenceEquals(__instance, Program.MainViewport.FixedController))
                {
                    CameraRig.Pose(CameraRig.Main, __instance.Camera);
                    return false;
                }
                foreach (var p in CameraRig.Panels)
                    if (p.Vp != null && ReferenceEquals(__instance, p.Vp.FixedController)) { CameraRig.Pose(p.Cam, __instance.Camera); return false; }
            }
            catch (Exception e) { Log.ErrorOnce("cam-pose", "cameras: " + e); return false; }
            return true;
        }
    }
}
