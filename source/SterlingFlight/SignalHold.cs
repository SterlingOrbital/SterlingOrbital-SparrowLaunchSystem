// Keeps the flight computer flying when the vehicle has no signal (KSA 2026.12.16: Require Signal rule, on by default).
//
// A drone ship landing is below the ground stations' horizon (5 deg minimum elevation: about 60 km up at 480 km
// downrange), and by then the upper stage that relayed for the booster is over the horizon too. With no signal KSA runs
// Vehicle.HoldWithoutSignal every frame: it shuts the main engine down, drops the attitude target and rebuilds the
// flight computer's configuration. That is right for a player's commands, but this autopilot runs on board. So the
// lockout is skipped for a vehicle this mod is flying, and only for that one; the player's own held inputs are still
// cleared, and every other rule about signal (no commands from the ground, the COMMS light) stays as the game has it.
using HarmonyLib;
using KSA;

namespace SterlingFlight
{
    [HarmonyPatch(typeof(Vehicle), "HoldWithoutSignal")]
    internal static class SignalHold
    {
        static readonly Dictionary<string, double> _lastLost = new();   // vehicle id -> last frame without signal (sim s)

        /// is the autopilot flying this vehicle right now? Upper is checked first: it can be the same vehicle as Stack
        static bool Flying(Vehicle v)
        {
            if (!Autopilot.Active) return false;
            if (ReferenceEquals(v, Autopilot.Upper)) return Autopilot.UpperPhase != "ORBIT";
            return ReferenceEquals(v, Autopilot.Booster) || ReferenceEquals(v, Autopilot.Stack);
        }

        [HarmonyPrefix]
        static bool Prefix(Vehicle __instance)
        {
            try
            {
                if (!Flying(__instance)) return true;            // not ours: the game's own lockout
                __instance.ClearHeldPlayerInput();
                var id = __instance.Id ?? "";
                double now = Autopilot.Now;
                if (!_lastLost.TryGetValue(id, out var last) || Math.Abs(now - last) > 5)
                    Autopilot.Event("no signal on " + id + ": flight computer keeps flying on board");
                _lastLost[id] = now;
                return false;
            }
            catch (Exception e) { Log.ErrorOnce("signal-hold", e.ToString()); return true; }
        }
    }
}
