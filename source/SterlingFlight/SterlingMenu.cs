// "Sterling Orbital" menu in the game's top menu bar, shared by every installed Sterling mod.
// The game calls an empty Program.DrawProgramMenusHook() at that spot; an empty method can be inlined by the JIT, so
// DrawMenuBar's call to it is rewritten into a call to Draw() below. Every Sterling mod does this; the transpiler also
// accepts a call another Sterling mod already put there (a static Draw(Program, IGameViewport) in a *Menu class) and
// chains it. The mod that replaced the game's own hook is the HOST: it draws the whole menu - every mod's vehicle
// entry (SterlingShared.Vehicles, in order), then one pair of webcast toggles - and handles the webcast hotkeys.
using System.Reflection;
using System.Reflection.Emit;
using Brutal.ImGuiApi;
using HarmonyLib;
using KSA;

namespace SterlingFlight
{
    [HarmonyPatch(typeof(Program), nameof(Program.DrawMenuBar))]
    internal static class SterlingMenu
    {
        static readonly MethodInfo HookMethod = AccessTools.Method(typeof(Program), nameof(Program.DrawProgramMenusHook));
        static readonly MethodInfo DrawMethod = AccessTools.Method(typeof(SterlingMenu), nameof(Draw));
        static MethodInfo? _prev;      // another Sterling mod's Draw that was in the call slot before us
        static bool _patched;
        /// this mod draws the shared menu and handles the shared hotkeys
        public static bool IsHost => _patched && _prev == null;

        /// called once at load: this mod's entries in the shared menu
        public static void Register() => SterlingShared.AddVehicle(0, DrawVehicleItem);

        static void DrawVehicleItem()
        {
            if (ImGui.MenuItem("Sparrow Mission Control"u8, "Ctrl+Shift+F"u8, AutopilotWindow.Open))
                AutopilotWindow.Open = !AutopilotWindow.Open;
            if (ImGui.IsItemHovered())
                ImGui.SetTooltip("Shows while you control a Sparrow (a vehicle with the octaweb)."u8);
        }

        static bool IsSterlingDraw(MethodInfo m)
        {
            if (!m.IsStatic || m.Name != "Draw" || m == DrawMethod) return false;
            var ps = m.GetParameters();
            return ps.Length == 2 && ps[0].ParameterType == typeof(Program) && typeof(IGameViewport).IsAssignableFrom(ps[1].ParameterType)
                   && (m.DeclaringType?.Name.EndsWith("Menu", StringComparison.Ordinal) ?? false);
        }

        [HarmonyTranspiler]
        static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> code)
        {
            bool done = false;
            foreach (var ins in code)
            {
                if (!done && (ins.opcode == OpCodes.Call || ins.opcode == OpCodes.Callvirt) && ins.operand is MethodInfo mi)
                {
                    if (mi == HookMethod)
                    {
                        // stack holds 'this' (Program): add the viewport (arg 1) and call Draw(Program, IGameViewport)
                        _prev = null; _patched = true;
                        yield return new CodeInstruction(OpCodes.Ldarg_1).WithLabels(ins.ExtractLabels());
                        yield return new CodeInstruction(OpCodes.Call, DrawMethod);
                        done = true;
                        continue;
                    }
                    if (IsSterlingDraw(mi))
                    {
                        // another Sterling mod got here first: same (Program, viewport) on the stack, chain it
                        _prev = mi; _patched = true;
                        yield return new CodeInstruction(OpCodes.Call, DrawMethod).WithLabels(ins.ExtractLabels());
                        done = true;
                        continue;
                    }
                }
                yield return ins;
            }
            if (!done) Log.Error("Sterling Orbital menu: DrawProgramMenusHook call not found in Program.DrawMenuBar");
        }

        static void Draw(Program self, IGameViewport viewport)
        {
            try { if (_prev != null) _prev.Invoke(null, new object[] { self, viewport }); else self.DrawProgramMenusHook(); }
            catch (Exception e) { Log.ErrorOnce("menuchain", e.ToString()); }
            if (!IsHost) return;                                   // the host draws everything once
            try
            {
                if (!ImGuiHelper.BeginMenu("Sterling Orbital"u8)) return;
                ((IGameViewportLifecycle)viewport).SetMenuBarInUse(inValue: true);   // clicks in the menu don't reach the world
                foreach (var v in SterlingShared.Vehicles.ToArray())
                    try { v.Item2(); } catch (Exception e) { Log.ErrorOnce("menuitem", e.ToString()); }
                ImGui.Separator();
                if (ImGui.MenuItem("Webcast Cameras"u8, "Ctrl+Shift+C"u8, Director.Enabled))
                { Director.Enabled = !Director.Enabled; LensFx.SaveSettings(); }
                if (ImGui.IsItemHovered())
                    ImGui.SetTooltip("During the launch webcast, cut between tracking, onboard and WB-57 cameras automatically."u8);
                if (ImGui.MenuItem("Webcast Lens Effects"u8, "Ctrl+Shift+E"u8, LensFx.Enabled))
                { LensFx.Enabled = !LensFx.Enabled; LensFx.SaveSettings(); }
                if (ImGui.IsItemHovered())
                    ImGui.SetTooltip(LensFx.Blocked.Length > 0 ? "Not available: " + LensFx.Blocked : "Lens flare from the engines and the infrared WB-57 view.");
                ImGui.EndMenu();
            }
            catch (Exception e) { Log.ErrorOnce("sterlingmenu", e.ToString()); }
        }
    }
}
