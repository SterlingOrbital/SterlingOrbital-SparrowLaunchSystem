// Webcast director: picks the shot from the mission phase and cuts between cameras like a launch broadcast.
//
// Sequence (designed with the user, 2026-11-27):
//   countdown -> ~1 km     pad tracking cam (beside the pad, above the tree line)
//   ascent                 far tracking cam, with a short booster onboard cut every so often
//   above the cloud deck   WB-57 IR, held until MECO
//   MECO                   booster onboard looking down
//   stage separation       inside the interstage looking up at the second stage
//   second engine start    split view: stage 1 onboard | stage 2 looking back at the Anvil Vac
//   booster flip           WB-57 IR on the booster, then back to the split view
//   landing burn           drone ship (or landing zone) tracking cam full screen + booster onboard picture-in-picture
//   landed                 hold, then stage 2 until orbit
// Cuts only, minimum 4 s per shot (phase cuts at MECO / separation / landing burn are immediate).
// Runs only while the webcast is showing. Ctrl+Shift+C turns the cameras on/off, Ctrl+Shift+E the lens effects.
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace SterlingFlight
{
    internal static class Director
    {
        public static bool Enabled { get => SterlingShared.Toggles[0]; set => SterlingShared.Toggles[0] = value; }   // webcast cameras on/off (saved, shared)
        public static bool Active;                  // currently driving the cameras

        enum Layout { Single, Split, SinglePip }

        readonly struct Plan
        {
            public readonly Layout L; public readonly Mount A, B; public readonly Vehicle? Ta, Tb; public readonly int Fx; public readonly string Name;
            public Plan(string name, Layout l, Mount a, Vehicle? ta, Mount b = Mount.None, Vehicle? tb = null, int fx = LensFx.ModeLens)
            { Name = name; L = l; A = a; Ta = ta; B = b; Tb = tb; Fx = fx; }
            public bool SameAs(Plan o) => L == o.L && A == o.A && B == o.B && ReferenceEquals(Ta, o.Ta) && ReferenceEquals(Tb, o.Tb);
        }

        static Plan _cur;
        static bool _hasPlan;
        static double _cutSim = -1e9;               // sim time of the last cut
        static string _lastStack = "", _lastUpper = "";
        static double _stackPhaseSim, _upperPhaseSim, _farSinceSim, _flipUntilSim, _sepSim;
        static bool _flipShown, _flipSeen, _wbAscentShown;
        static Vehicle? _mission;
        static double _cloudTopM = double.NaN;
        const double MinHold = 4.0;

        // ------------------------------------------------------------------ per frame (from Webcast.Frame)
        public static void Tick()
        {
            bool want = Enabled && Webcast.Showing && (Autopilot.Active || Autopilot.AwaitingRecovery) && Autopilot.Stack != null;
            if (!want) { if (Active) Stop(); LensFx.Want = 0; return; }
            if (!Active) Start();

            double now = Autopilot.Now;
            if (Autopilot.StackPhase != _lastStack) { _lastStack = Autopilot.StackPhase; _stackPhaseSim = now; }
            if (Autopilot.UpperPhase != _lastUpper) { _lastUpper = Autopilot.UpperPhase; _upperPhaseSim = now; }

            var plan = Choose(now, out bool urgent);
            if (!_hasPlan || (!plan.SameAs(_cur) && (urgent || now - _cutSim >= MinHold)))
            {
                if (!_hasPlan || !plan.SameAs(_cur)) Log.Info($"director: {plan.Name} ({_lastStack} / {_lastUpper})");
                _cur = plan; _hasPlan = true; _cutSim = now;
                if (plan.A == Mount.FarTrack && _farSinceSim <= 0) _farSinceSim = now;
            }
            Apply(_cur);
            LensFx.Want = LensFx.Enabled ? _cur.Fx : 0;
        }

        static void Start()
        {
            Active = true; _hasPlan = false; _cutSim = -1e9;
            _lastStack = _lastUpper = "";
            // a new mission resets the one-off shots; turning the cameras off and on mid-flight does not replay them
            if (!ReferenceEquals(_mission, Autopilot.Stack) || Autopilot.StackPhase is "IDLE" or "COUNTDOWN")
            {
                _mission = Autopilot.Stack;
                _flipShown = _flipSeen = _wbAscentShown = false; _farSinceSim = 0; _flipUntilSim = 0;
            }
            CameraRig.EngageMain();
            try { _cloudTopM = CloudDeckTop(); }
            catch (Exception ex) { _cloudTopM = 3000.0; Log.ErrorOnce("cloudtop", "director: cloud deck lookup failed: " + ex.Message); }
            Log.Info($"director: on (cloud deck top {_cloudTopM:0} m)");
        }

        public static void Stop()
        {
            Active = false; _hasPlan = false;
            CameraRig.ReleaseAll();
            LensFx.Want = 0;
            Log.Info("director: off");
        }

        // ------------------------------------------------------------------ the shot list
        static Plan Choose(double now, out bool urgent)
        {
            urgent = false;
            var stack = Autopilot.Stack;
            var booster = Autopilot.Booster ?? stack;
            var upper = Autopilot.Upper;
            bool ds = Autopilot.Cfg.Droneship;
            string ph = _lastStack, up = _lastUpper;
            double inPh = now - _stackPhaseSim;

            switch (ph)
            {
                case "IDLE": case "COUNTDOWN": case "IGNITION":
                    return new Plan("pad tracking", Layout.Single, Mount.PadTrack, stack);
                case "ASCENT":
                {
                    double alt = Altitude(stack);
                    if (alt < 1000) return new Plan("pad tracking", Layout.Single, Mount.PadTrack, stack);
                    if (!double.IsNaN(_cloudTopM) && alt > _cloudTopM + 300 || _wbAscentShown)
                    {
                        _wbAscentShown = true;
                        return new Plan("WB-57 IR", Layout.Single, Mount.Wb57, stack, fx: LensFx.ModeIr);
                    }
                    // far tracker, with a 6 s onboard cut every 25 s
                    double t = _farSinceSim > 0 ? now - _farSinceSim : 0;
                    if (t > 12 && (t - 12) % 25 < 6) return new Plan("onboard (ascent)", Layout.Single, Mount.BoosterDown, stack);
                    return new Plan("far tracking", Layout.Single, Mount.FarTrack, stack);
                }
                case "MECO":
                    urgent = true;
                    return new Plan("onboard (MECO)", Layout.Single, Mount.BoosterDown, stack);
                case "STAGE SEP":
                    urgent = inPh < 0.5;
                    _sepSim = _stackPhaseSim;
                    return Interstage(booster, upper, now);
                case "LANDING BURN":
                    urgent = inPh < 0.5;
                    return Landing(booster, ds);
                case "LANDED":
                case "BOOSTER DONE":
                    if (inPh < 8 || ph == "LANDED") return new Plan(ds ? "drone ship cam (landed)" : "landing zone cam (landed)", Layout.Single,
                                                                    ds && DroneShip.Alive ? Mount.ShipTrack : Mount.LzTrack, booster);
                    if (upper != null && !upper.IsDisposed) return new Plan("stage 2", Layout.Single, Mount.S2Aft, upper);
                    return new Plan("landing zone", Layout.Single, ds && DroneShip.Alive ? Mount.ShipTrack : Mount.LzTrack, booster);
                case "ABORTED":
                    return new Plan("far tracking (abort)", Layout.Single, Mount.FarTrack, stack);
            }

            // after separation: COAST / FLIP / BOOSTBACK / ENTRY BURN / AERO
            // cut to the landing camera ~2 s before the landing burn lights (live prediction from the guidance)
            if (ph is "AERO" or "ENTRY BURN" && booster != null)
            {
                double tb = Webcast.SecondsUntil("LANDBURN");
                if (_cur.A is Mount.ShipTrack or Mount.LzTrack || (!double.IsNaN(tb) && tb <= LandingLead))
                {
                    urgent = _cur.A is not (Mount.ShipTrack or Mount.LzTrack);
                    return Landing(booster, ds);
                }
            }
            if (upper == null || upper.IsDisposed) return new Plan("onboard", Layout.Single, Mount.BoosterDown, booster);
            // the flip: RTLS has its own FLIP phase; drone ship flips during the first part of COAST
            if (ph == "FLIP" || (ds && ph == "COAST" && inPh < 20)) _flipSeen = true;
            // the interstage shot runs at least 8 s from separation (the second stage lights ~3 s after sep)
            if (_cur.A == Mount.InterstageUp && now - _sepSim < 8) return Interstage(booster, upper, now);
            // flip shot once, held 15 s from the moment we cut to it
            if (_flipSeen && !_flipShown) { _flipShown = true; _flipUntilSim = now + 15; }
            if (now < _flipUntilSim) return new Plan("WB-57 IR (flip)", Layout.Single, Mount.Wb57, booster, fx: LensFx.ModeIr);
            return new Plan("split view", Layout.Split, Mount.BoosterDown, booster, Mount.S2Aft, upper);
        }

        const double LandingLead = 2.0;   // seconds before the landing burn

        static Plan Landing(Vehicle? booster, bool ds) =>
            new Plan(ds ? "drone ship cam + PiP" : "landing zone cam + PiP", Layout.SinglePip,
                     ds && DroneShip.Alive ? Mount.ShipTrack : Mount.LzTrack, booster, Mount.BoosterDown, booster);

        static Plan Interstage(Vehicle? booster, Vehicle? upper, double now) =>
            booster != null && upper != null && !upper.IsDisposed
                ? new Plan("interstage looking up", Layout.Single, Mount.InterstageUp, booster)
                : new Plan("onboard", Layout.Single, Mount.BoosterDown, booster);

        // ------------------------------------------------------------------ cameras for the plan
        static void Apply(Plan p)
        {
            var mainCam = Program.MainViewport.BaseCamera;
            switch (p.L)
            {
                case Layout.Single:
                    CameraRig.Aim(CameraRig.Main, p.A, p.Ta, mainCam);
                    CameraRig.HidePanel(CameraRig.Panels[0]);
                    CameraRig.HidePanel(CameraRig.Panels[1]);
                    break;
                case Layout.SinglePip:
                    CameraRig.Aim(CameraRig.Main, p.A, p.Ta, mainCam);
                    ShowPanel(0, PipRect(), p.B, p.Tb);
                    CameraRig.HidePanel(CameraRig.Panels[1]);
                    break;
                case Layout.Split:
                    // the main view is covered; keep it on something sensible behind the panels
                    CameraRig.Aim(CameraRig.Main, p.B, p.Tb, mainCam);
                    ShowPanel(0, LeftRect(), p.A, p.Ta);
                    ShowPanel(1, RightRect(), p.B, p.Tb);
                    break;
            }
        }

        static void ShowPanel(int i, (float x0, float y0, float x1, float y1) r, Mount m, Vehicle? t)
        {
            var pnl = CameraRig.Panels[i];
            var (s, _, _) = Frame();
            if (!CameraRig.ShowPanel(pnl, (int)((r.x1 - r.x0) * s), (int)((r.y1 - r.y0) * s))) return;
            CameraRig.Aim(pnl.Cam, m, t, pnl.Vp!.FixedController.Camera);
        }

        // ------------------------------------------------------------------ drawing (Webcast.Draw, under the HUD)
        // design frame 1920x1080, centred and pinned to the bottom like the rest of the webcast
        static (float x0, float y0, float x1, float y1) LeftRect() => (40, 96, 955, 828);
        static (float x0, float y0, float x1, float y1) RightRect() => (965, 96, 1880, 828);
        static (float x0, float y0, float x1, float y1) PipRect() => (1300, 40, 1880, 366);

        static (float s, float ox, float oy) Frame()
        {
            var vp = ImGui.GetMainViewport();
            float s = Math.Min(vp.Size.Y / 1080f, vp.Size.X / 1920f);
            return (s, vp.Pos.X + (vp.Size.X - 1920f * s) * 0.5f, vp.Pos.Y + vp.Size.Y - 1080f * s);
        }

        public static void Draw(ImDrawListPtr dl, float alpha)
        {
            if (!Active || !_hasPlan || _cur.L == Layout.Single) return;
            var vp = ImGui.GetMainViewport();
            var (s, ox, oy) = Frame();
            float2 P(float x, float y) => new(ox + x * s, oy + y * s);
            byte A(float a) => (byte)Math.Clamp(a * alpha * 255, 0, 255);

            if (_cur.L == Layout.Split)
            {
                // studio backdrop: near-black with a faint grid
                dl.AddRectFilled(vp.Pos, vp.Pos + vp.Size, new ImColor8(9, 11, 14, A(1f)));
                var grid = new ImColor8(255, 255, 255, A(0.035f));
                for (float x = 0; x <= 1920; x += 64) dl.AddLine(P(x, 0), P(x, 1080), grid, 1f);
                for (float y = 0; y <= 1080; y += 64) dl.AddLine(P(0, y), P(1920, y), grid, 1f);
                DrawPanel(dl, CameraRig.Panels[0], LeftRect(), P, A);
                DrawPanel(dl, CameraRig.Panels[1], RightRect(), P, A);
            }
            else DrawPanel(dl, CameraRig.Panels[0], PipRect(), P, A);
        }

        static void DrawPanel(ImDrawListPtr dl, Panel p, (float x0, float y0, float x1, float y1) r, Func<float, float, float2> P, Func<float, byte> A)
        {
            if (p.Vp == null || !p.Vp.Visible) return;
            var a = P(r.x0, r.y0); var b = P(r.x1, r.y1);
            dl.AddRectFilled(a, b, new ImColor8(0, 0, 0, A(1f)));
            dl.AddImage(p.Vp.ImGuiTexture, a, b, null, null, new ImColor8(255, 255, 255, A(1f)));
            dl.AddRect(a, b, new ImColor8(70, 74, 80, A(0.9f)), 0f, ImDrawFlags.None, 1.5f);
        }

        // ------------------------------------------------------------------ helpers
        static double Altitude(Vehicle? v)
        {
            if (v?.Orbit?.Parent is not Celestial cel) return 0;
            return (v.GetPositionEcl() - cel.GetPositionEcl()).Length() - cel.MeanRadius;
        }

        /// top of the lowest cloud layer of the launch planet (NaN = no clouds: skip straight to the far tracker)
        static double CloudDeckTop()
        {
            try
            {
                if (Autopilot.Stack?.Orbit?.Parent is not Celestial cel) return 3000;
                if (!GameSettings.ShowClouds()) return 3000;
                var cr = cel.BodyTemplate?.CloudsReference;
                if (cr == null || cr.Layers.Count == 0) return 3000;
                CloudLayerReference? low = null;
                foreach (var l in cr.Layers) if (low == null || (double)l.BottomAltitude < (double)low.BottomAltitude) low = l;
                double top = low!.TopAltitude;
                return double.IsFinite(top) && top > 0 && top < 40000 ? top : 3000;
            }
            catch { return 3000; }
        }
    }
}
