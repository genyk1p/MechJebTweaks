using KSP.Localization;

namespace MechJebTweaks
{
    /// <summary>Units of our windows in the language of the game.</summary>
    internal static class Units
    {
        public static string M => Localizer.Format("#LOC_MJTweaks_U_M");
        public static string Km => Localizer.Format("#LOC_MJTweaks_AR_Km");
        public static string Ms => Localizer.Format("#LOC_MJTweaks_U_Ms");

        public static string Distance(double metres) => metres < 10000 ? $"{metres:F0} {M}" : $"{metres / 1000:F1} {Km}";
    }
}
