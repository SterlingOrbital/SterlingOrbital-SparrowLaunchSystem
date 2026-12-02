// Shared between the Sterling Orbital mods (SterlingFlight for the Sparrow, CondorFlight for the Condor, ...). Each mod
// is its own DLL, so the only common ground is the AppDomain: one "Sterling Orbital" menu (vehicle entries from every
// installed mod, then one pair of webcast toggles that applies to all of them), and which mod's webcast currently owns
// the lens / IR effect in the game's composite shader.
namespace SterlingFlight
{
    internal static class SterlingShared
    {
        const string VehKey = "SterlingOrbital.MenuVehicles", TogKey = "SterlingOrbital.WebcastToggles", FxKey = "SterlingOrbital.LensFxOwner";
        static readonly object Gate = typeof(AppDomain);            // same object in every DLL
        public static string Me => typeof(SterlingShared).Assembly.GetName().Name ?? "?";

        /// vehicle entries of the shared menu: (sort order, draw the menu item)
        public static List<Tuple<int, Action>> Vehicles
        {
            get
            {
                lock (Gate)
                {
                    if (AppDomain.CurrentDomain.GetData(VehKey) is not List<Tuple<int, Action>> l)
                    { l = new List<Tuple<int, Action>>(); AppDomain.CurrentDomain.SetData(VehKey, l); }
                    return l;
                }
            }
        }

        public static void AddVehicle(int order, Action draw) { lock (Gate) { Vehicles.Add(Tuple.Create(order, draw)); Vehicles.Sort((a, b) => a.Item1.CompareTo(b.Item1)); } }

        /// [0] webcast cameras, [1] lens effects - one setting for every Sterling mod (the first one to load seeds it)
        public static bool[] Toggles
        {
            get
            {
                lock (Gate)
                {
                    if (AppDomain.CurrentDomain.GetData(TogKey) is not bool[] t)
                    { t = new[] { true, true }; AppDomain.CurrentDomain.SetData(TogKey, t); }
                    return t;
                }
            }
        }

        /// the mod whose webcast is drawing the lens / IR effect right now (null: nobody)
        public static string? FxOwner
        {
            get => AppDomain.CurrentDomain.GetData(FxKey) as string;
            set => AppDomain.CurrentDomain.SetData(FxKey, value);
        }
        public static bool OtherOwnsFx { get { var o = FxOwner; return o != null && o != Me; } }
    }
}
