// Vehicle profiles for the mission autopilot. Everything that differs between the Sterling Orbital launchers lives
// here: which parts are which, engine sets, engine and body numbers, mission design numbers, the panel title and the
// pad save. Autopilot.P is the profile of the current / selected mission.
//   Sparrow: the values the autopilot had hard-coded before profiles (flights 1-6) - Sparrow flies exactly as before.
//   (Other Sterling vehicles ship their own flight code, e.g. the Condor's CondorFlight, built on the same profile idea.)
using Brutal.Numerics;
using KSA;

namespace SterlingFlight
{
    internal sealed class VehicleProfile
    {
        public string Name = "", PanelTitle = "", SaveName = "";
        // parts
        public string BoosterKey = "";            // marks the booster (octaweb / aft module); also its engine bells' reference
        public string S1Tank = "", SepPart = "", S2Tank = "", UpperEngine = "", Fairing = "";
        public string? FinDeployAnim;             // grid fins deploy at staging (null: fins are always out)
        public string LegAnim = "";
        public HashSet<string> BoosterParts = new();
        // engines (booster engine numbers are per engine; MeasureThrust replaces them with what KSA reports at liftoff)
        public int EnginesAll = 9, EnginesBoostback = 3, EnginesEntry = 3, EnginesLandStart = 1, EnginesLandFinal = 1;
        public double EngineSlN = 845e3, Ve = 2950;
        public bool MeasureThrust;
        public double UpperIsp = 348, UpperThrustFallbackN = 981e3;
        public Func<Vehicle, int, bool> SetEngines = (v, n) => false;
        // body
        public double CdA = 10.5;                  // m^2: mass / CdA = fallback ballistic coefficient
        public double BellsBelowKey = 1.35;        // engine bells below the booster key part's origin (m)
        public double LegClearance = 4.1;          // bells -> deployed leg pads (m)
        public double LegDeployDelay = 1.5;        // s after landing-burn ignition
        public double LegDeployBelow = 600;        // ...or by this height of the pads above the ground
        public double LandSwitchSpeed = 0;         // landing burn: drop from EnginesLandStart to EnginesLandFinal by this sink speed (max)
        public double LandFinalPhaseM = 150;       // ...the final set flies roughly this last stretch (switch speed adapts to the mass)
        // aerodynamic descent
        public double AeroMaxTiltDeg = 15;         // most body tilt the aero steering asks for
        public double AeroGainHigh = 40, AeroGainLow = 12;   // metres of predicted miss per degree of tilt (high / low air)
        public bool AeroGainBlend;                 // blend high -> low between 15 and 5 km (Sparrow: step at 10 km)
        public double AeroTiltTau = 0;             // s, low-pass on the wanted attitude (0 = off)
        public char StrakeLiftAxis = ' ';          // body axis the strakes' lift acts along ('Z': strakes along +-Y); ' ' = none
        public bool AlignShipAtMeco;               // drone ship: at MECO move the ship sideways onto the predicted impact
        // mission design defaults (copied into the mission config when this profile is selected)
        public float SepAltKm = 85f, ShipKm = 480f, ShipKmMin = 250f, ShipKmMax = 700f, OvershootKm = 1.5f, AsdsOvershootKm = 3f;
        public string UpperEngineName = "Anvil Vac";
        // onboard cameras (CameraRig.cs), metres in the vehicle's assembly frame: { dx, radius, target dx, target radius }
        //   BoosterDown: relative to the separation part's origin, on the side of the first stage looking down
        //   InterstageUp: relative to the separation part's origin, inside it looking up at the second stage
        //   S2Aft: relative to the upper engine part's origin, beside the second stage's aft end looking back
        public double[] CamBoosterDown = { -2.0, 2.6, -100, 8.6 };
        public double[] CamInterstageUp = { 1.0, 1.1, 60, -1.5 };
        public double[] CamS2Aft = { 1.2, 2.3, -5.0, -0.4 };

        public double EngineAccel(double mass, int engines) => engines * EngineSlN / Math.Max(mass, 1000);
        public bool IsBooster(Vehicle v) => Autopilot.HasPart(v, BoosterKey);
        public bool IsUpper(Vehicle v) => Autopilot.HasPart(v, UpperEngine) && !Autopilot.HasPart(v, BoosterKey);
        /// this profile's panel shows for this vehicle (whole stack, booster alone, or upper stage alone)
        public bool Owns(Vehicle v) => Autopilot.HasPart(v, BoosterKey) || Autopilot.HasPart(v, S2Tank);
    }

    internal static class Profiles
    {
        public static readonly VehicleProfile Sparrow = new()
        {
            Name = "Sparrow", PanelTitle = "Sparrow Mission Control", SaveName = "Sparrow_RTLS_Pad",
            BoosterKey = "SparrowOctawebPart", S1Tank = "SparrowS1TankPart", SepPart = "SparrowInterstagePart",
            S2Tank = "SparrowS2TankPart", UpperEngine = "AnvilVacEnginePart", Fairing = "SparrowFairingHalfPart",
            FinDeployAnim = "SparrowGridFinDeploy", LegAnim = "SparrowLandingLegDeploy",
            BoosterParts = new() { "SparrowOctawebPart", "SparrowS1TankPart", "SparrowInterstagePart", "SparrowGridFinPart", "SparrowLandingLegPart" },
            EnginesAll = 9, EnginesBoostback = 3, EnginesEntry = 3, EnginesLandStart = 1, EnginesLandFinal = 1,
            EngineSlN = 845e3, Ve = 2950, MeasureThrust = false,
            UpperIsp = 348, UpperThrustFallbackN = 981e3,
            SetEngines = OctawebSet,
            CdA = 10.5, BellsBelowKey = 1.35, LegClearance = 4.1, LegDeployDelay = 1.5, LegDeployBelow = 600,
            SepAltKm = 85f, ShipKm = 480f, ShipKmMin = 250f, ShipKmMax = 700f, OvershootKm = 1.5f, AsdsOvershootKm = 3f,
            UpperEngineName = "Anvil Vac",
        };

        public static readonly VehicleProfile[] All = { Sparrow };

        public static VehicleProfile? For(Vehicle? v)
        {
            if (v == null) return null;
            foreach (var p in All) if (p.Owns(v)) return p;
            return null;
        }

        /// Sparrow octaweb engine set (9 / 3 / 1); lights the groups if needed
        static bool OctawebSet(Vehicle v, int n)
        {
            foreach (var p in v.Parts.Parts)
            {
                if (p.Template?.Id != Sparrow.BoosterKey) continue;
                if (!EngineSets.Find(p, out var c, out var pair, out var outer)) continue;
                EngineSets.Mode[c!.InstanceId] = n;
                if (!c.IsActive) c.SetIsActive(v, true);
                EngineSets.Enforce(v, c, pair!, outer!);
                return true;
            }
            return false;
        }

    }
}
