using MuMech;

namespace MechJebTweaks.Ascent
{
    /// <summary>
    /// The ascent settings an altitude range overrides: what moves the vessel (thrust limiters, roll, AoA,
    /// corrective steering, autostaging, overheat guards). Field types mirror MechJeb's own, so the range window
    /// uses MechJeb's text boxes and the same units (km, %). Solar panels, antennas, warp, orbit and the path itself
    /// stay common to the whole flight.
    /// </summary>
    internal class RangeSettings
    {
        public bool PreventEngineOverheats;
        public bool PartOverheatGuard;

        public bool LimitQ;
        public readonly EditableDouble MaxQ = 20000.0;
        public bool LimitAcceleration;
        public readonly EditableDouble MaxAcceleration = 40.0;
        public bool LimitThrottle;
        public readonly EditableDoubleMult MaxThrottle = new EditableDoubleMult(1.0, 0.01);
        public bool MinThrottleOn = true;
        public readonly EditableDoubleMult MinThrottle = new EditableDoubleMult(0.05, 0.01);
        public bool Electric;
        public readonly EditableDoubleMult ElectricLo = new EditableDoubleMult(0.05, 0.01);
        public readonly EditableDoubleMult ElectricHi = new EditableDoubleMult(0.15, 0.01);

        public bool ForceRoll = true;
        public readonly EditableDouble VerticalRoll = 0.0;
        public readonly EditableDouble TurnRoll = 0.0;
        public readonly EditableDouble RollAltitude = 50.0;
        public bool LimitAoA = true;
        public readonly EditableDouble MaxAoA = 5.0;
        public readonly EditableDoubleMult AoAFadeout = new EditableDoubleMult(2500.0);
        public bool CorrectiveSteering;
        public readonly EditableDouble CorrectiveGain = 3.0;
        public bool Autostage = true;

        /// <summary>Engine groups this range runs, stops or switches, by group key. Applied once on entering the range.</summary>
        public readonly System.Collections.Generic.Dictionary<string, EngineChoice> Engines =
            new System.Collections.Generic.Dictionary<string, EngineChoice>();

        /// <summary>Takes MechJeb's current settings (and this mod's overheat guard).</summary>
        public static RangeSettings Capture(MechJebCore core)
        {
            var s = new RangeSettings();
            MechJebModuleThrustController t = core.Thrust;
            MechJebModuleAscentSettings a = core.AscentSettings;

            s.PreventEngineOverheats = t.LimitToPreventOverheats;
            s.PartOverheatGuard = OverheatGuard.Enabled;
            s.LimitQ = t.LimitDynamicPressure;
            s.MaxQ.Val = t.MaxDynamicPressure.Val;
            s.LimitAcceleration = t.LimitAcceleration;
            s.MaxAcceleration.Val = t.MaxAcceleration.Val;
            s.LimitThrottle = t.LimitThrottle;
            s.MaxThrottle.Val = t.MaxThrottle.Val;
            s.MinThrottleOn = t.LimiterMinThrottle;
            s.MinThrottle.Val = t.MinThrottle.Val;
            s.Electric = t.ElectricThrottle;
            s.ElectricLo.Val = t.ElectricThrottleLo.Val;
            s.ElectricHi.Val = t.ElectricThrottleHi.Val;

            s.ForceRoll = a.ForceRoll;
            s.VerticalRoll.Val = a.VerticalRoll.Val;
            s.TurnRoll.Val = a.TurnRoll.Val;
            s.RollAltitude.Val = a.RollAltitude.Val;
            s.LimitAoA = a.LimitAoA;
            s.MaxAoA.Val = a.MaxAoA.Val;
            s.AoAFadeout.Val = a.AOALimitFadeoutPressure.Val;
            s.CorrectiveSteering = a.CorrectiveSteering;
            s.CorrectiveGain.Val = a.CorrectiveSteeringGain.Val;
            s.Autostage = a.Autostage;
            return s;
        }

        /// <summary>The values the player has changed in MechJeb's windows since <paramref name="put"/> went in: taken from <paramref name="live"/> into this set.</summary>
        public void TakeChanges(RangeSettings put, RangeSettings live)
        {
            foreach (System.Reflection.FieldInfo field in typeof(RangeSettings).GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public))
            {
                object was = field.GetValue(put), now = field.GetValue(live);
                if (was is bool a && now is bool b)
                {
                    if (a != b)
                        field.SetValue(this, b);
                }
                else if (was is EditableDoubleMult x && now is EditableDoubleMult y && System.Math.Abs(x.Val - y.Val) > 1e-6 * System.Math.Max(1e-3, System.Math.Abs(x.Val)))
                    ((EditableDoubleMult)field.GetValue(this)).Val = y.Val;
            }
        }

        /// <summary>Puts these values into MechJeb's live settings (and switches this mod's overheat guard).</summary>
        public void Apply(MechJebCore core)
        {
            OverheatGuard.SetQuietly(PartOverheatGuard);
            Put(core);
            // MechJeb ties staging to the ascent autopilot only when it starts; mid-flight switch it here.
            if (core.Ascent != null && core.Ascent.Enabled)
            {
                if (Autostage)
                    core.Staging.Users.Add(core.Ascent);
                else
                    core.Staging.Users.Remove(core.Ascent);
            }
        }

        /// <summary>MechJeb's own fields the values go into: a value set rewrites the text of the field, also one the player is typing.</summary>
        public static EditableDoubleMult[] Fields(MechJebCore core)
        {
            MechJebModuleThrustController t = core.Thrust;
            MechJebModuleAscentSettings a = core.AscentSettings;
            return new[]
            {
                t.MaxDynamicPressure, t.MaxAcceleration, t.MaxThrottle, t.MinThrottle, t.ElectricThrottleLo, t.ElectricThrottleHi,
                a.VerticalRoll, a.TurnRoll, a.RollAltitude, a.MaxAoA, a.AOALimitFadeoutPressure, a.CorrectiveSteeringGain
            };
        }

        /// <summary>The values alone, with nothing switched: also for the moment MechJeb writes its files.</summary>
        public void Put(MechJebCore core)
        {
            MechJebModuleThrustController t = core.Thrust;
            MechJebModuleAscentSettings a = core.AscentSettings;

            t.LimitToPreventOverheats = PreventEngineOverheats;
            t.LimitDynamicPressure = LimitQ;
            t.MaxDynamicPressure.Val = MaxQ.Val;
            t.LimitAcceleration = LimitAcceleration;
            t.MaxAcceleration.Val = MaxAcceleration.Val;
            t.LimitThrottle = LimitThrottle;
            t.MaxThrottle.Val = MaxThrottle.Val;
            t.LimiterMinThrottle = MinThrottleOn;
            t.MinThrottle.Val = MinThrottle.Val;
            t.ElectricThrottle = Electric;
            t.ElectricThrottleLo.Val = ElectricLo.Val;
            t.ElectricThrottleHi.Val = ElectricHi.Val;

            a.ForceRoll = ForceRoll;
            a.VerticalRoll.Val = VerticalRoll.Val;
            a.TurnRoll.Val = TurnRoll.Val;
            a.RollAltitude.Val = RollAltitude.Val;
            a.LimitAoA = LimitAoA;
            a.MaxAoA.Val = MaxAoA.Val;
            a.AOALimitFadeoutPressure.Val = AoAFadeout.Val;
            a.CorrectiveSteering = CorrectiveSteering;
            a.CorrectiveSteeringGain.Val = CorrectiveGain.Val;
            a._autostage = Autostage;   // the property also switches the staging
        }

        public void Save(ConfigNode node)
        {
            node.AddValue("PreventEngineOverheats", PreventEngineOverheats);
            node.AddValue("PartOverheatGuard", PartOverheatGuard);
            node.AddValue("LimitQ", LimitQ);
            node.AddValue("MaxQ", MaxQ.Val);
            node.AddValue("LimitAcceleration", LimitAcceleration);
            node.AddValue("MaxAcceleration", MaxAcceleration.Val);
            node.AddValue("LimitThrottle", LimitThrottle);
            node.AddValue("MaxThrottle", MaxThrottle.Val);
            node.AddValue("MinThrottleOn", MinThrottleOn);
            node.AddValue("MinThrottle", MinThrottle.Val);
            node.AddValue("Electric", Electric);
            node.AddValue("ElectricLo", ElectricLo.Val);
            node.AddValue("ElectricHi", ElectricHi.Val);
            node.AddValue("ForceRoll", ForceRoll);
            node.AddValue("VerticalRoll", VerticalRoll.Val);
            node.AddValue("TurnRoll", TurnRoll.Val);
            node.AddValue("RollAltitude", RollAltitude.Val);
            node.AddValue("LimitAoA", LimitAoA);
            node.AddValue("MaxAoA", MaxAoA.Val);
            node.AddValue("AoAFadeout", AoAFadeout.Val);
            node.AddValue("CorrectiveSteering", CorrectiveSteering);
            node.AddValue("CorrectiveGain", CorrectiveGain.Val);
            node.AddValue("Autostage", Autostage);
            foreach (EngineChoice c in Engines.Values)
            {
                if (!c.DoesSomething)
                    continue;
                ConfigNode e = node.AddNode("ENGINE");
                e.AddValue("key", c.Key);
                e.AddValue("title", c.Title);
                e.AddValue("run", c.Run.ToString());
                if (c.Mode != null)
                    e.AddValue("mode", c.Mode);
            }
        }

        public static RangeSettings Load(ConfigNode node)
        {
            var s = new RangeSettings();
            node.TryGetValue("PreventEngineOverheats", ref s.PreventEngineOverheats);
            node.TryGetValue("PartOverheatGuard", ref s.PartOverheatGuard);
            node.TryGetValue("LimitQ", ref s.LimitQ);
            Read(node, "MaxQ", s.MaxQ);
            node.TryGetValue("LimitAcceleration", ref s.LimitAcceleration);
            Read(node, "MaxAcceleration", s.MaxAcceleration);
            node.TryGetValue("LimitThrottle", ref s.LimitThrottle);
            Read(node, "MaxThrottle", s.MaxThrottle);
            node.TryGetValue("MinThrottleOn", ref s.MinThrottleOn);
            Read(node, "MinThrottle", s.MinThrottle);
            node.TryGetValue("Electric", ref s.Electric);
            Read(node, "ElectricLo", s.ElectricLo);
            Read(node, "ElectricHi", s.ElectricHi);
            node.TryGetValue("ForceRoll", ref s.ForceRoll);
            Read(node, "VerticalRoll", s.VerticalRoll);
            Read(node, "TurnRoll", s.TurnRoll);
            Read(node, "RollAltitude", s.RollAltitude);
            node.TryGetValue("LimitAoA", ref s.LimitAoA);
            Read(node, "MaxAoA", s.MaxAoA);
            Read(node, "AoAFadeout", s.AoAFadeout);
            node.TryGetValue("CorrectiveSteering", ref s.CorrectiveSteering);
            Read(node, "CorrectiveGain", s.CorrectiveGain);
            node.TryGetValue("Autostage", ref s.Autostage);
            foreach (ConfigNode e in node.GetNodes("ENGINE"))
            {
                var c = new EngineChoice { Key = e.GetValue("key"), Title = e.GetValue("title") ?? e.GetValue("key"), Mode = e.GetValue("mode") };
                if (string.IsNullOrEmpty(c.Key))
                    continue;
                if (System.Enum.TryParse(e.GetValue("run") ?? "Keep", out EngineRun run))
                    c.Run = run;
                s.Engines[c.Key] = c;
            }
            return s;
        }

        private static void Read(ConfigNode node, string name, EditableDoubleMult target)
        {
            double value = target.Val;
            if (node.TryGetValue(name, ref value))
                target.Val = value;
        }

        public RangeSettings Clone()
        {
            var node = new ConfigNode();
            Save(node);
            return Load(node);
        }

        /// <summary>A text form of all values, to notice edits made through MechJeb's text boxes.</summary>
        public string Signature()
        {
            var node = new ConfigNode();
            Save(node);
            return node.ToString();
        }
    }
}
