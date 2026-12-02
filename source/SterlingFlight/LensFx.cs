// Webcast camera look: lens flare from the plume and the WB-57 infrared view, done in the game's final composite pass.
//
// The game compiles its shaders from GLSL at runtime. At load (AllModsLoaded = right after ModLibrary.LoadAll, before
// the composite renderer is built) we read the game's own composite.frag, inline its #includes, inject calls to our
// effect functions (Shaders/sterling_fx.glsl) and point the "CompositeFrag" shader asset at the generated file.
// No game shader code ships with the mod, and if a game update changes the shader we detect it and leave it alone.
//
// Effect selection rides in spare bits of the tonemapper index push constant; the shader masks them off again:
//   bits 0-7 game tonemapper, 8-10 mode (1 lens, 2 IR, 4 black-hot), 11-15 frame counter (sensor noise),
//   16-23 highlight threshold (log2 * 16 + 128), 24-31 flare intensity * 64.
// CMAA2 anti-aliasing tonemaps in its own shader: with CMAA2 on, the effects stay off (cameras still work).
using System.Reflection;
using System.Text;
using System.Text.RegularExpressions;
using Brutal.ImGuiApi;
using HarmonyLib;
using KSA;

namespace SterlingFlight
{
    internal static class LensFx
    {
        public const int ModeLens = 1, ModeIr = 2, ModeBlackHot = 4;
        public static bool Enabled { get => SterlingShared.Toggles[1]; set => SterlingShared.Toggles[1] = value; }   // lens effects on/off (saved, shared by all Sterling mods)
        public static int Want;                     // set by the director each frame
        public static float ThresholdLog2 = 3.5f;   // what counts as "plume bright" (exposed HDR luminance 2^x)
        public static float Intensity = 0.8f;
        public static bool Ok;
        public static string Status = "not run";
        static uint _frame;
        static readonly Regex Inc = new(@"^\s*#include\s+""([^""]+)""", RegexOptions.Compiled);

        // ------------------------------------------------------------------ shader swap (once, at load)
        public static void InstallShader()
        {
            try
            {
                var sr = ModLibrary.Get<ShaderReference>("CompositeFrag");
                // another Sterling mod already swapped in the effect shader (same uniforms, same bits): use it as is
                if ((sr.LocalPath ?? "").EndsWith("sterling_composite.generated.frag", StringComparison.OrdinalIgnoreCase) && sr.IsLoaded())
                { Ok = true; Status = "installed (shared with another Sterling mod)"; Log.Info("lens fx: " + Status); return; }
                string stock = sr.ModPath;
                string fxPath = ModPaths.File("Shaders", "sterling_fx.glsl");
                if (!File.Exists(fxPath)) { Status = "Shaders/sterling_fx.glsl missing"; Log.Info("lens fx: " + Status); return; }
                string fx = File.ReadAllText(fxPath);
                string text = Expand(stock, new HashSet<string>(StringComparer.OrdinalIgnoreCase), top: true);

                const string aColor = "vec3 color = texture(offscreenTexture, inUV).rgb;";
                const string aTone = "tonemapSwitch(tonemapperIndex,";
                const string aOut = "outFragColor = vec4(color, 1.0f);";
                const string aMain = "void main()";
                const string aPush = "float peakNits;";   // last push-constant field (ends at byte 116 of the 128-byte block)
                foreach (var a in new[] { aColor, aTone, aOut, aMain, aPush })
                {
                    int n = Count(text, a);
                    if (n != 1) { Status = $"game shader changed ('{a}' x{n}), effects off"; Log.Info("lens fx: " + Status); return; }
                }
                text = text.Replace(aPush, aPush + "\n    float sfxLightX;\n    float sfxLightY;\n    float sfxLightR;")
                           .Replace(aColor, aColor + "\n    color = sfxPre(color, inUV);")
                           .Replace(aTone, "tonemapSwitch(tonemapperIndex & 0xFFu,")
                           .Replace(aOut, "if (outputMode == COMPOSITE_OUTPUT_SDR) color = sfxPost(color, inUV);\n    " + aOut)
                           .Replace(aMain, fx + "\n" + aMain);
                string outPath = ModPaths.File("Shaders", "sterling_composite.generated.frag");
                File.WriteAllText(outPath, "// Generated at load by SterlingFlight from the game's " + stock + " - not part of the mod download\n" + text);

                string oldLocal = sr.LocalPath;
                sr.LocalPath = outPath;   // Mod.GetPath = Path.Combine(modDir, absolute) -> our absolute path
                try { AccessTools.Method(typeof(ShaderReference), "DoLoad").Invoke(sr, null); }
                catch (Exception e)
                {
                    sr.LocalPath = oldLocal;
                    try { AccessTools.Method(typeof(ShaderReference), "DoLoad").Invoke(sr, null); } catch { }
                    Status = "compile failed, effects off: " + (e.InnerException?.Message ?? e.Message);
                    Log.Error("lens fx: " + Status);
                    return;
                }
                Ok = sr.IsLoaded();
                bool built = Program.Instance != null && AccessTools.Field(typeof(Program), "_compositeRenderer").GetValue(Program.Instance) != null;
                Status = Ok ? "installed" + (built ? " (composite renderer was already built: effects may need a restart)" : "") : "shader did not load";
                Log.Info("lens fx: " + Status);
            }
            catch (Exception e) { Status = "error: " + e.Message; Log.Error("lens fx: " + e); }
        }

        static int Count(string s, string a) { int n = 0, i = 0; while ((i = s.IndexOf(a, i, StringComparison.Ordinal)) >= 0) { n++; i += a.Length; } return n; }

        static string Expand(string path, HashSet<string> seen, bool top)
        {
            string full = Path.GetFullPath(path);
            if (!seen.Add(full)) return "// (already inlined) " + Path.GetFileName(full) + "\n";
            var sb = new StringBuilder();
            foreach (var line in File.ReadAllLines(full))
            {
                var m = Inc.Match(line);
                if (m.Success) { sb.Append(Expand(Path.Combine(Path.GetDirectoryName(full)!, m.Groups[1].Value), seen, false)); continue; }
                string t = line.TrimStart();
                if (!top && (t.StartsWith("#version") || t.StartsWith("#pragma once"))) continue;
                sb.Append(line).Append('\n');
            }
            return sb.ToString();
        }

        // ------------------------------------------------------------------ per frame
        public static string Blocked => !Ok ? Status : GameSettings.IsCmaa2Enabled() ? "CMAA2 anti-aliasing is on" : "";

        static readonly AccessTools.FieldRef<Program, CompositeData> DataRef = AccessTools.FieldRefAccess<Program, CompositeData>("_compositePushConstantData");
        const int LightOffset = 116;   // spare bytes 116..127 of the 128-byte CompositeData push constant block

        /// once per frame: frame counter + clear the effect bits when nothing wants them
        public static void Apply()
        {
            if (Program.Instance == null) return;
            // several Sterling mods drive the same shader bits: only the one whose webcast is running writes them
            if (Want != 0) { SterlingShared.FxOwner = SterlingShared.Me; _frame++; }
            else
            {
                if (SterlingShared.FxOwner == SterlingShared.Me) SterlingShared.FxOwner = null;
                if (!SterlingShared.OtherOwnsFx) Write(0, 0, 0, 0);
            }
        }

        /// before the game composites viewport `slot` (Program.RenderFinalComposite prefix): its mode and light
        public static void PrepareSlot(int slot)
        {
            if (Program.Instance == null) return;
            if (Want == 0 && SterlingShared.OtherOwnsFx) return;                   // the other Sterling mod's webcast
            if (Want == 0 || !Ok || GameSettings.IsCmaa2Enabled()) { Write(0, 0, 0, 0); return; }
            Camera? cam = null; int mode = 0;
            if (CameraRig.Engaged && Program.MainViewport.ShaderSlot == slot) { cam = Program.MainViewport.BaseCamera; mode = Want; }
            else
                foreach (var p in CameraRig.Panels)
                    if (p.Vp != null && p.Vp.Visible && p.Vp.ShaderSlot == slot) { cam = p.Vp.BaseCamera; mode = ModeLens; }
            if (cam == null) { Write(0, 0, 0, 0); return; }
            float lx = 0, ly = 0, lr = 0;
            if ((mode & ModeLens) != 0) FindLight(cam, out lx, out ly, out lr);
            Write(mode, lx, ly, lr);
        }

        static void Write(int mode, float lx, float ly, float lr)
        {
            ref CompositeData d = ref DataRef(Program.Instance);
            uint baseIdx = d.TonemapperIndex & 0xFFu, want = baseIdx;
            if (mode != 0)
            {
                uint thr = (uint)Math.Clamp(Math.Round(ThresholdLog2 * 16 + 128), 0, 255);
                uint inten = (uint)Math.Clamp(Math.Round(Intensity * 64), 0, 255);
                want = baseIdx | ((uint)(mode & 7) << 8) | ((_frame & 31u) << 11) | (thr << 16) | (inten << 24);
            }
            d.TonemapperIndex = want;
            ref byte b = ref System.Runtime.CompilerServices.Unsafe.As<CompositeData, byte>(ref d);
            System.Runtime.CompilerServices.Unsafe.WriteUnaligned(ref System.Runtime.CompilerServices.Unsafe.Add(ref b, LightOffset), lx);
            System.Runtime.CompilerServices.Unsafe.WriteUnaligned(ref System.Runtime.CompilerServices.Unsafe.Add(ref b, LightOffset + 4), ly);
            System.Runtime.CompilerServices.Unsafe.WriteUnaligned(ref System.Runtime.CompilerServices.Unsafe.Add(ref b, LightOffset + 8), lr);
        }

        /// the burning engine plume this camera sees best: screen position (uv) and core radius (uv), or r = 0
        static void FindLight(Camera cam, out float x, out float y, out float r)
        {
            float bx = 0, by = 0, br = 0;
            string ph = Autopilot.StackPhase;
            bool boosterBurn = ph is "IGNITION" or "ASCENT" or "BOOSTBACK" or "ENTRY BURN" or "LANDING BURN" or "COUNTDOWN";
            bool upperBurn = Autopilot.UpperPhase == "SES-1";
            double best = double.MaxValue;
            void Try(Vehicle? v, string enginePart, double below, double coreM)
            {
                if (v == null || v.IsDisposed) return;
                double ex = double.NaN;
                foreach (var p in v.Parts.Parts)
                    if (p.Template?.Id is string id && id.StartsWith(enginePart, StringComparison.Ordinal)) { ex = p.PositionVehicleAsmb.X; break; }
                if (double.IsNaN(ex)) return;
                var pos = v.GetPositionEcl() + Double3Ex.Transform(v.PosAsmbToBody(new Brutal.Numerics.double3(ex - below, 0, 0)), v.Body2Cce);
                double dist = (pos - cam.PositionEcl).Length();
                if (dist < 0.5 || dist >= best) return;
                var s = cam.EclToScreen(pos);
                if (float.IsNaN(s.X) || cam.ScreenSize.X < 1) return;
                float u = s.X / cam.ScreenSize.X, w = s.Y / cam.ScreenSize.Y;
                if (u < -0.2f || u > 1.2f || w < -0.2f || w > 1.2f) return;
                best = dist;
                bx = u; by = w;
                br = (float)Math.Clamp(coreM / (dist * Math.Tan(cam.GetFieldOfView() * 0.5)) * 0.5, 0.003, 0.15);
            }
            if (boosterBurn)
            {
                var b = Autopilot.Booster ?? Autopilot.Stack;
                Try(b, Parts.Octaweb, 4.0, 3.0);
            }
            if (upperBurn) Try(Autopilot.Upper, Parts.VacEngine, 8.0, 2.0);
            x = bx; y = by; r = br;
        }

        // ------------------------------------------------------------------ settings + hotkeys
        static string SettingsPath => ModPaths.File("WebcastCameras.txt");

        public static void LoadSettings()
        {
            try
            {
                if (!File.Exists(SettingsPath)) return;
                foreach (var line in File.ReadAllLines(SettingsPath))
                {
                    var kv = line.Split('=', 2);
                    if (kv.Length != 2) continue;
                    bool on = kv[1].Trim() != "0";
                    if (kv[0].Trim() == "cameras") Director.Enabled = on;
                    if (kv[0].Trim() == "effects") Enabled = on;
                }
            }
            catch (Exception e) { Log.Error("webcast camera settings: " + e.Message); }
        }

        public static void SaveSettings()
        {
            try { File.WriteAllText(SettingsPath, $"cameras={(Director.Enabled ? 1 : 0)}\neffects={(Enabled ? 1 : 0)}\n"); }
            catch (Exception e) { Log.Error("webcast camera settings: " + e.Message); }
        }

        /// every frame (Webcast.Frame): Ctrl+Shift+C cameras on/off, Ctrl+Shift+E effects on/off
        public static void Hotkeys()
        {
            if (!SterlingMenu.IsHost) return;                                     // one Sterling mod handles the keys
            var io = ImGui.GetIO();
            if (!io.KeyCtrl || !io.KeyShift) return;
            if (ImGui.IsKeyPressed(ImGuiKey.C, repeat: false)) { Director.Enabled = !Director.Enabled; SaveSettings(); Log.Info("webcast cameras " + (Director.Enabled ? "on" : "off")); }
            if (ImGui.IsKeyPressed(ImGuiKey.E, repeat: false)) { Enabled = !Enabled; SaveSettings(); Log.Info("lens effects " + (Enabled ? "on" : "off")); }
        }
    }

    /// per viewport, right before the game runs its composite pass: that camera's effect mode and engine light
    [HarmonyPatch(typeof(Program), "RenderFinalComposite")]
    internal static class LensFxCompositePatch
    {
        [HarmonyPrefix]
        static void Prefix(int shaderSlot)
        {
            try { LensFx.PrepareSlot(shaderSlot); } catch (Exception e) { Log.ErrorOnce("lensfx-slot", "lens fx: " + e); }
        }
    }

    /// The game's own sun lens flare splits its ghosts into red / green / blue copies (chromatic shift 0.37), which
    /// reads as a cheap lens on the webcast. While the webcast cameras run we hand its renderer a tighter shift and
    /// slightly fainter ghosts for this one call and put the game's values straight back, so normal play is unchanged.
    [HarmonyPatch(typeof(SunbloomRenderer), nameof(SunbloomRenderer.UpdateShaderPass))]
    internal static class WebcastSunFlarePatch
    {
        const float Shift = 0.06f, GhostScale = 0.7f;
        static readonly AccessTools.FieldRef<SunbloomRenderer, float> ShiftRef = AccessTools.FieldRefAccess<SunbloomRenderer, float>("_sunGlowChromaticShift");
        static readonly AccessTools.FieldRef<SunbloomRenderer, float> GhostRef = AccessTools.FieldRefAccess<SunbloomRenderer, float>("_sunGlowGhostOrbMultiplier");

        [HarmonyPrefix]
        static void Prefix(SunbloomRenderer __instance, out (bool on, float shift, float ghost) __state)
        {
            __state = default;
            try
            {
                if (!Director.Active || !LensFx.Enabled) return;
                __state = (true, ShiftRef(__instance), GhostRef(__instance));
                ShiftRef(__instance) = Math.Min(__state.shift, Shift);
                GhostRef(__instance) = __state.ghost * GhostScale;
            }
            catch (Exception e) { Log.ErrorOnce("sunflare", "sun flare: " + e.Message); }
        }

        [HarmonyPostfix]
        static void Postfix(SunbloomRenderer __instance, (bool on, float shift, float ghost) __state)
        {
            if (!__state.on) return;
            ShiftRef(__instance) = __state.shift;
            GhostRef(__instance) = __state.ghost;
        }
    }
}
