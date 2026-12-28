# MechJeb Tweaks

Small additions to [MechJeb2](https://github.com/MuMech/MechJeb2). MechJeb's own files are not modified; each feature can be switched off in `Settings.cfg`.

Forum thread: https://forum.kerbalspaceprogram.com/topic/231955-112x-mechjeb-tweaks-020-landing-autopilot-ascent-ranges-safe-rendezvous-and-docking-for-mechjeb/

Video (8 min): safe automatic rendezvous from a 3,000 × 93,400 km orbit 36° off the station's plane, then the docking autopilot — https://youtu.be/Z6sDFio8I0U

## 1. Warp guard

### The problem

Many engines (for example in KSP Interstellar Extended) do not shut down instantly: after the throttle is cut, their thrust decays over several seconds (`engineDecelerationSpeed`). MechJeb only commands zero throttle and never checks the actual thrust, so it can switch to on-rails warp while the engine is still pushing. The thrust tail is lost and the orbit ends up slightly off.

### What it does

Before MechJeb raises **on-rails** time warp, the guard checks the actual thrust of every engine of the vessel. Warp is held back while any engine still produces thrust, and for 2 more seconds after the last one goes silent. Lowering warp is never blocked. A burnt-out solid motor does not count.

Engine throttle decays exponentially and never reaches zero by itself. Once no engine is commanded to burn and the remaining tail is negligible (below 0.001 m/s² by default), the guard sets those engines' throttle to exactly zero. A commanded burn is never cut.

This matters most for KSP Interstellar Extended: its engines keep any leftover throttle as thrust through the **whole** warp, so without the guard a few percent of throttle at warp start silently changes the orbit for hours. The guard only uses stock engine data and works with any engines; KSPIE is not required.

This covers every place MechJeb warps, because all of them go through one method (`MechJebModuleWarpController.SetTimeWarpRate`):

- maneuver node executor ("execute next / all nodes"), including warp to the next node after a burn;
- landing autopilot (deorbit, coast to deceleration, deceleration burn, plane change);
- ascent autopilot (warp to launch);
- rendezvous autopilot, Warp Helper, rover autopilot;
- the "resume warp" button.

Physics warp is not blocked by default: it still simulates thrust, and MechJeb's classic ascent throttles on purpose while physics-warping through its coast. You can enable it in `Settings.cfg`.

**Landing autopilot stuck at 1x before a low-orbit deorbit burn.** In the step "moving to low deorbit burn point" MechJeb asks for warp only while the vessel turns slower than 0.001 rad/s. Holding retrograde, the vessel turns with its orbit, and low orbits of small bodies turn faster than that (JNSQ Mun below ~210 km, stock Mun below ~200 km), so MechJeb coasted at 1x until the player warped by hand. The mod asks for the same warp under MechJeb's other conditions when the vessel turns about as fast as the orbit and points where MechJeb wants.

## 2. Rendezvous with offset

A new window in MechJeb's window list, next to the Rendezvous Planner, called "Rendezvous with offset (Geny)" so it is not taken for MechJeb's own rendezvous windows.

### The problem

The Rendezvous Planner's "Hohmann transfer" aims at the target's center (a planned miss of a few meters), and "Match velocities at closest approach" places the braking burn exactly at the closest approach. MechJeb centers each burn on its node, so the braking burn ends at the closest approach point — a few meters from the target. Any execution error or a weak engine means a collision course.

### What it does

The window has an **offset distance** (100 m by default, saved by MechJeb; from centre to centre, so never less than half of both vessels' sizes and 50 m — the window says so) and three maneuvers:

| Button | What it plans |
|---|---|
| **Hohmann transfer with offset** | MechJeb's Hohmann transfer, corrected by a tiny extra burn (usually well under 1 m/s) so the planned closest approach equals the offset distance. Even if braking never happens, the trajectory passes the target at that distance. |
| **Course correction with offset** | MechJeb's cheapest course correction, corrected the same way. Use it after the transfer burn, when the real miss differs from the plan. |
| **Match velocities at offset distance** | A velocity-matching burn moved earlier so that it **ends** at the offset distance from the target instead of at the closest approach point. Same timing as MechJeb's rendezvous autopilot uses. |

All three buttons plan from the orbit after the last planned maneuver node and append the new node, the same way MechJeb's Maneuver Planner chains maneuvers — so you can plan circularization and plane change elsewhere and continue here. Use "Remove last node" to undo a step.

The correction direction (prograde, radial or normal) is chosen automatically as the one that moves the miss distance most for the least Δv. "Closest approach" in the window turns red while it is below the offset distance.

The window also shows the relative inclination and has **Match planes with target** (MechJeb's math, but at whichever of the ascending and descending node comes first — MechJeb always takes the ascending one) and **New orbit relative to target** (phasing orbit), both chained after the planned nodes like the rest. The phasing orbit is MechJeb's "Establish new orbit at N km", but N km is counted from the target's orbit (its average altitude), not from the surface: 200 puts you 200 km above the target, −200 puts you 200 km below; an orbit below the surface is refused.

Typical use: **Match planes with target** → **New orbit relative to target** → **Hohmann transfer with offset** → (optionally) **Course correction with offset** → **Match velocities at offset distance**. You end up stopped about 100 m from the target.

**Start safe automatic rendezvous** does all of that by itself (the button turns into **Stop safe automatic rendezvous** while it runs). It never plans the whole route at once: each maneuver is computed from the orbit the previous burn actually gave and executed by MechJeb's node executor (auto warp on), so the errors of long burns do not pile up. Before every burn it picks the first step that applies:

0. From an eccentric orbit, or one in another plane, the whole route is chosen once at the start, every candidate estimated in dV and time until the velocities are matched: circularize at apoapsis or at periapsis first, or **one burn at a node** with the target's plane that turns the plane and puts the opposite apsis at a waiting orbit next to the target (at an apsis, keeping the plane, when the planes are close). High up on an eccentric orbit the vessel is slow, so turning the plane there is cheap: from 3,000 × 93,400 km with the planes 36° apart the node route took 1,450 m/s where circularizing at apoapsis would take 2,615. The cheapest route wins unless it is more than 2× slower than the fastest while the fastest costs at most 10% more. The window lists every route; the autopilot's choice is ticked and marked "recommended", tick another one to fly it instead;
1. our orbit eccentric → circularize at the apsis nearest the chosen radius;
2. planes differ by more than 5° → match planes at the nearest node;
3. no waiting orbit yet and our orbit too close in size to the target's, or so far away that braking after a transfer straight onto the target would last more than 12% of the target's orbit (one burn then curves far off the approach line) → waiting orbit next to the target (raise or lower, then circularize). Candidates from 0.5% to 25% of the target's radius above and below it are each timed from the actual phase of the target; the cheapest one that takes at most 2× as long as the 25% orbit is taken. A waiting orbit closer to the target than 3× the expected miss of the circularization burn is not used (a 12-minute circularization of a weak engine ended 30 km off); if the orbit reached misses the waiting orbit anyway, a new one is chosen from the orbit reached;
4. otherwise the safe Hohmann transfer. MechJeb's solver searches from two starting times, now and shortly before the transfer window, and the cheaper transfer plus braking is taken (between close orbits the search from "now" alone found 78 m/s instead of 22). A transfer far dearer than expected, or one whose braking would be too long, is refused before the burn.

Then a mid-course correction halfway to the target **with RCS only** (skipped without RCS or propellant; the axes RCS does not push along are left out, and it ends before the braking begins), and the final braking — one steady burn tail-first against the relative velocity, not a maneuver node. A node is an impulse that MechJeb spreads around its time; with a weak engine the burn lasts minutes, the approach curves and the vessel passes the target still fast (test: 550 m/s at ~2 m/s², passed at 92 m doing 55 m/s, stopped 1 km behind — MechJeb's own "match velocities" does the same). Here the start is found by simulating the whole finite burn (thrust, mass flow, gravity, the target's orbit) so that it ends the offset distance short of the target; during the burn the rest is re-simulated every 2 s from the actual state and only the throttle is trimmed (5% less thrust than expected would otherwise mean passing the target by km), so the vessel does not turn. The engine stops at 1 m/s, RCS takes the rest; engines that answer the throttle slowly are planned for and cut earlier. MechJeb's thrust limits do not count in this burn (its guard of overheating engines does). A burn that would end more than 2 km aside (engine too weak) is refused, before the transfer already. It refuses moons and planets, targets in eccentric orbits (above 0.01), and routes on which a moon, the border of the sphere of influence or a periapsis in the atmosphere or under the ground comes before the first burn, shows the estimated dV of the whole route next to the game's dV figure, removes planned nodes when it starts, stops when a step repeats three times without result, and logs every step to KSP.log (`rendezvous autopilot:`). Thresholds in `RENDEZVOUS_AUTOPILOT` in Settings.cfg.

**Small maneuvers on RCS, up to N m/s** (checkbox and dV field above the start button, off by default, 5 m/s): with it on, a burn of at most N m/s, and the final braking when the speed at the target is at most N m/s, go on RCS without turning the vessel instead of starting the main engine — with engine ignition limits (Kerbalism engine failures) every small correction otherwise costs a start. A burn steers the velocity onto the orbit its node would give, like the mid-course correction; the braking is planned by the same simulation at 70% of the weakest RCS direction and trimmed the same way. The main engine is used as before when RCS would take more than 120 s, would use more than half of the propellant there was at the start (the rest is kept for docking), or cannot push in every direction (`RcsMaxSeconds`, `RcsPropellantShare`, `RcsBrakeThrottle`).

## 3. Docking

A "Docking (Geny)" window in MechJeb's window list with a docking autopilot that approaches in short RCS corrections with coasting and time warp between checkpoints, instead of MechJeb's continuous thrusting. The window shows:

- distance, closing and lateral speed to the target;
- for both vessels: pointing error towards each other's target, rotation rate, SAS mode;
- start conditions: the vessels target each other, the other vessel is loaded by the game (within 2.5 km), both can use SAS target hold (SAS level 3), both can turn 90° with reaction wheels within 60 s, RCS with its propellant pushes forward and back, the ports are open, free and of one size;
- parts of all vessels within 2.5 km and the warp limit that follows from it, total mass.
- RCS acceleration (forward / braking / sideways, computed from the thrusters even with RCS off) and the speeds that follow from it: far approach speed (braking to touchdown speed fits into 100 m), touchdown speed (stopping fits into 10 m), both with a 2x margin and capped at 5 and 0.5 m/s; where to start braking at the current closing speed; time to cancel sideways drift.

In orbit KSP only simulates (unpacks) another vessel within about 200 m of the active one; farther away it is loaded but frozen and its SAS cannot turn it. The window says so. With "Keep target hold on both vessels" on, the other vessel starts aiming itself as soon as it unfreezes.

**Docking autopilot** (RCS only; start within 2250 m — beyond that KSP unloads the target):

- **Far approach** (beyond 250 m): MechJeb's Lambert solver gives the velocity needed to meet the target in distance / far approach speed seconds — orbital curvature included, so sideways drift does not build up — and RCS steers towards it until the predicted closest approach (from the orbits, as in MechJeb's rendezvous info) is within 15 m. Then one coast, in warp, straight to the point where braking for 100 m must begin — on rails the closest approach does not change — and the near approach takes over.
- **Near approach** (within 250 m, or after the far approach): at the checkpoints 100, 50 and 20 m (those still ahead) both vessels aim at each other with SAS target hold while RCS sets the velocity straight at the target point; then RCS goes off and the vessel coasts — in time warp, limited by the parts nearby, when the leg is long — to where braking for the next point must begin. Beyond 100 m it flies at the far approach speed, from 100 m on at the touchdown speed. After 20 m RCS stays off except one short sideways check at 8 m, and SAS alone holds the aim until the ports latch. Within 100 m the vessel stays at rest while the target looks more than 10° aside. Ports that dock only at some angles: before the last leg the autopilot waits until the player has rolled the vessel (Q and E); the window tells the degrees.
- Braking is triggered by distance in every phase. KSP drops SAS target hold on vessel switches and when leaving warp; the autopilot re-engages it on both vessels.
- Stops on: player's Stop, vessel switch, target lost, out of RCS propellant, closing too fast while coasting, the vessels do not aim at each other within 180 s, no contact on the final approach.
- Smart A.S.S. of both vessels is switched off for the docking: it has the last word after SAS.

Buttons: **Start docking** / **Stop docking**, **Point both vessels at each other** (SAS target hold on both vessels, the other one included, no switching needed) and **Keep target hold on both vessels** (re-engages it if KSP drops it, e.g. on vessel switch; for this pair of vessels, until the scene is left).

Before starting: on both vessels "Control From Here" on the docking port you will dock with, and each vessel targets the other one's port. The window says what is missing. In career and science mode the window opens with the tech node advUnmanned, where stock probe cores get SAS target hold.

## 4. RCS and reaction wheel check

An "RCS and reaction wheel check" window in MechJeb's window list, in the VAB/SPH (the ship being built; the nose is taken from the root part) and in flight (the active vessel). It grades, with the docking autopilot's own calculations:

- **reaction wheels**: torque and 90° turn time in pitch, yaw and roll; grade (excellent ≤ 15 s, fine ≤ 30 s, slow ≤ 60 s, too little beyond — the docking autopilot refuses); the torque missing for a 30 s turn;
- **RCS**: acceleration forward, back and sideways (from the real nozzle directions), the approach speeds that follow; grade (very weak < 0.02, weak < 0.05, strong > 0.5 m/s²); the thrust missing in the weakest direction;
- **RCS propellant**: amount and delta-v (thrust-weighted vacuum Isp); grade (too little < 10, tight < 20, a lot > 100 m/s); a note when engines burn the same propellant.

Moments of inertia treat parts as point masses, like the docking autopilot, so turns come out slightly faster than in reality. All thresholds are in `Settings.cfg`, node `CONTROL_CHECK`.

## 5. Waypoints as landing sites

MechJeb's landing guidance has a landing site drop-down with a "Set" button, shown only when the current body has a site — MechJeb knows the launch sites and its own config, so over other bodies it never appears. The game's waypoints are added to that list every couple of seconds: custom ones (made in SCANsat or on the stock map) and contract ones, under their names. MechJeb's own window is not changed; only entries added by this mod are ever removed again. Switch off with `LANDING_SITES / FromWaypoints = false`.

## 6. Thrust of KSP Interstellar Extended thermal nozzles

MechJeb takes an engine's available thrust the way the game computes thrust: maxFuelFlow × Isp at the current pressure × g, times the thrust limiter. That is exact for engines whose thrust is proportional to the throttle (stock, chemical, jets). KSPIE thermal nozzles (`ThermalEngineController`) rewrite maxFuelFlow every physics frame from the reactor state and give more than their share at low throttle: the Lightbulb gave 15.4 kN at 5% and 174.8 kN at 100%, so at MechJeb's minimum throttle of 5% MechJeb saw 308 kN. The landing autopilot planned the deceleration burn for that thrust, started it at 32 km instead of ~62 km on the JNSQ Mun and hit the ground at 280 m/s.

For engines on parts with one of the listed modules only, the mod measures the thrust while the engine runs at full throttle (≥ 95%), and MechJeb then sees exactly that thrust at any throttle. It sets the thrust, not the fuel flow: at low throttle KSPIE raises the flow and lowers Isp, and a first version that capped only the flow left MechJeb at 102 kN — the landing came down 22 km short. In an atmosphere KSPIE takes its `pressureThreshold` (exit area × static pressure) off the vacuum thrust, and so does the mod. Before the first full-throttle run the part's passport thrust is a cap only. The engine's own value is changed only during MechJeb's calculation and restored right after. KSP.log: `thrust cap:`; the flight recorder adds `mjmax=` (MechJeb's available thrust). Node `THRUST_CAP` in `Settings.cfg`.

### Start of a long burn ("Execute next node")

MechJeb starts half of the burn time before the node and takes that time from its stage statistics. They light every engine of the stage, also those you have switched off, and drop at once what is to be staged later: a
vessel with two of its five ion engines on and four satellites ahead was counted with five engines and without the satellites. A burn of four hours began 22 minutes before the node instead of 1 h 54 min.

With the fix the time is counted by the engines that are lit, with their thrust limiters, and by the mass the vessel has; when their propellant does not last, the rest goes by MechJeb's stages. It agrees with the game's own
burn time. "Burn time" in MechJeb's windows is the same number. No engine lit, or "RCS burn": MechJeb's own figure. So switch on the engines you want before you press the button. A burn that begins over a minute late is told
of on the screen; the maneuver goes on. `BURN_TIME` in `Settings.cfg`.

## 7. Auto physics warp for maneuver nodes

One global choice **Auto physics warp: off / ×2 / ×3 / ×4**, shown right under MechJeb's own "Auto-warp" checkbox in the maneuver planner and the node editor (a Harmony transpiler adds the row) and in the "Rendezvous with offset" window. It is the same value everywhere and is remembered for all vessels (`PluginData/AutoPhysicsWarp.cfg`).

For every node MechJeb's node executor burns (its own buttons, the planner, the node editor, the safe rendezvous autopilot):

- the turn to the node runs in physics warp while the nose is more than 5° off; the last degrees at 1x, so MechJeb can settle the vessel and warp on rails to the node;
- the burn runs in physics warp while more than max(0.5 m/s, TailSeconds (0) × full acceleration) is left; the tail at 1x. MechJeb throttles down in proportion to what is left, so a physics step at ×4 takes only a few percent of the rest — no overshoot (with 3 m/s the 1x tail still took 12 s, it is MechJeb's exponential throttle-down);
- MechJeb's own warp to the node is left alone; mode and rate are set in the same physics tick (otherwise KSP switches back to on-rails mode in vacuum before the rate rises).

Even with the choice off, physics warp the player switched on is dropped for the last 5° of the turn: MechJeb warps to the node only once the vessel points within 1° **and** turns slower than 0.001 rad/s, which the coarse attitude control at ×4 never reaches — the executor sat on the node until the player dropped physics warp by hand. The black box logs MechJeb's aim error and the vessel's rotation rate (`aim off=… w=…`). Node `AUTO_PHYSICS_WARP` in `Settings.cfg`.

**An event that stops time** — a stock alarm with «stop time warp» or «pause», an autopause of Homestead — stops it for MechJeb and this mod's autopilots as well: they do not raise the warp again until you do, or until nothing flies the vessel any more. The windows say so. Another mod can ask for the same: `MechJebTweaks.WarpGuard.WarpHold.Stopped(string)`, a public static method, by reflection.

## 8. Black box

A "Black box" window in MechJeb's window list with one checkbox. While it is on, a status line of the active vessel goes to `KSP.log` every second (warp, SAS, RCS, thrust, MechJeb's available thrust and aim error, running MechJeb modules, target) plus events (warp changes, vessel switches, SAS/RCS/target changes, staging, docking). Lines start with `[MechJebTweaks] rec:`. Meant for bug reports: if an autopilot misbehaves, record the flight and attach `KSP.log`.

With engines burning it adds a line with the real thrust acceleration, mass, dynamic pressure, Mach and MechJeb's active throttle limiter, and a line per engine (throttle, real thrust, MechJeb's figure, KSPIE thermal nozzle internals, FLAMEOUT). Inside an atmosphere an `aero:` line: air density, the angle between the vessel's axis and its surface velocity, drag and lift, the aerodynamic torque against the torque MechJeb can steer with, and the intake air for air-breathers. The status line also has MechJeb's heading, pitch and roll, each KSPIE reactor's temperature, the WasteHeat fill and the deployed radiators. On a suborbital path or in the atmosphere, a `land:` line with the landing prediction of section 10.

## 9. Ascent: altitude ranges, profiles, part overheat guard, KSPIE radiators

Four additions to MechJeb's classic ascent. Each has its own checkbox; with them off MechJeb's ascent is exactly its own.

### Altitude ranges

An **Altitude ranges (Geny)** checkbox under the ascent path editor. The climb is cut into ranges by altitude above the surface: range 1 runs from the pad to the turn start, each next one up to its own top. Each range has its own **Settings** window, laid out like MechJeb's Ascent Settings: thrust limiters (acceleration, dynamic pressure, throttle), the overheat guards, roll, AoA limit, corrective steering and autostaging. While the ascent autopilot flies, the settings of the range the vessel is in are put into MechJeb; above the last range, and when the autopilot stops, MechJeb's own settings come back.

- With ranges on, the gravity turn starts by altitude only (MechJeb's speed condition is switched off), so range 1 always ends where the turn begins.
- A range swallowed by a higher turn start or a lower top set in the editor is removed. A vessel that turns later for another reason passes over it.
- What you change in MechJeb's own windows during the ascent stays after it; MechJeb's files always get your settings, not a range's.
- The ascent path graph shows the ranges as coloured bands, the current one brighter.
- **Engines per range:** the range window lists the vessel's engine groups (an engine with its symmetry counterparts) — keep / on / off — and the propellant mode for stock multi-mode engines and KSPIE thermal nozzles, offering only the modes this vessel can actually use (KSPIE's own check plus tanks or intakes for every propellant). Applied once on entering the range; range 1 right after the launch staging. Above the last range the engines stay as they are. Engine settings that do not fit the vessel (a profile from another vessel) are listed in red with a reset button, and the ascent autopilot refuses to start until then; in flight only the ranges ahead count.
- Ranges are shared by every vessel (`PluginData/AscentRanges.cfg`) and saved in ascent profiles.

### Ascent profiles

An **Ascent profiles (Geny)** block at the bottom of MechJeb's ascent window saves everything the ascent uses under a name: the ascent settings with orbit and path, the thrust limiters, autostaging, the overheat guard and the altitude ranges. Load it back on any vessel and in any save (`PluginData/AscentProfiles/`). Loading is locked while the ascent autopilot runs; deleting asks once more.

### Part overheat guard

A **Prevent part overheats (Geny)** checkbox in Ascent Settings, under MechJeb's own "Prevent engine overheats". MechJeb only looks at engines, by internal temperature, from 95 %; this guard watches the hottest part of the vessel, by internal and by skin temperature, and caps the throttle:

| Hottest part, % of its limit | Throttle cap |
|---|---|
| below 70 | none |
| 70 → 85 | 100 % → 5 % |
| 85 → 90 | 5 % → 0 |
| from 90 | engines off until the part cools down |

With Kerbalism engine failures, «engines off» does not put a running rocket engine to 0: it keeps `IGNITION_SAVER / IdleThrottle` of Settings.cfg (0.2 %), so the engine stays lit and no ignition of its rated count is spent on relighting (a first stage may have only one). A line under the checkbox says so with the ignitions left. 0 switches it off.

The cap bypasses MechJeb's minimum throttle. KSPIE reactors and generators are judged by skin only (their core runs hot by design). Only while the ascent autopilot is on. The line under the checkbox shows the hottest part; the black box logs it (`overheat guard:`).

### KSPIE radiators folded in atmosphere

A **KSPIE radiators: folded in atmosphere (Geny)** checkbox under "Auto-deploy antennas" in Ascent Settings. While on, every deployable KSPIE radiator of the active vessel is kept retracted inside an atmosphere and deployed outside it (500 m above its top), in any flight phase, not only during the ascent. KSPIE's own automation goes by dynamic pressure and loses the race on a powerful vessel; a radiator deployed in the air is broken off by KSPIE at 0.25 kPa. Logged as `radiators by atmosphere:`.

### Circularization of a polar ascent

MechJeb's classic ascent folds an inclination fix into its circularization node and reads +90° as "going north". When a polar ascent's apoapsis comes after the pole the vessel goes south there, and the node turned the orbit round (−6935 m/s instead of +168 in a test). The fix now takes the way the vessel goes at the apoapsis, and is left out where it would turn the velocity far for a small error (an apoapsis near the highest latitude: MechJeb burnt 384 m/s, 354 of them sideways, for 0.2°): the node is then a plain circularization. Always on; one `circularization:` line in KSP.log per node. The maneuver planner's "change inclination" is not touched (there the sign is your choice of north- or south-going).

## 10. Landing on a body with an atmosphere: "Landing (Geny)" window

A **Landing (Geny)** window in MechJeb's window list, with an own landing autopilot for vessels that fall **tail first** through the atmosphere and land **on their engines** on a chosen point (a rocket, or a spaceplane that stands on its tail). MechJeb's own landing autopilot is meant for airless bodies and does not handle reentry heating or air-breathing engines. On a body without an atmosphere the window says so.

Tested on JNSQ Kerbin and Duna; on Kerbin with a 73 t vessel: KSPIE metastable helium rockets for the vacuum part, four KSPIE "Phoenix" thermal turbo ramjets in the air, from a circular 88 km orbit. Five test landings came down 0–1 m from the target at 1.0–1.2 m/s, one of them on a target 6.6° off the orbit's plane.

### Target

The target is MechJeb's position target, set right in the window (no need to open MechJeb's landing guidance):

- **latitude and longitude** typed in, decimal degrees (`5.25` or `5,25`; south and west with a minus or a trailing `S`/`W`), then **Set**;
- **Pick on the map** (MechJeb's map picker);
- **Landing sites** of the body in one drop-down: MechJeb's list (its config, launch sites, Kerbal Konstructs statics, the game's waypoints — see section 5) and your own points, marked ★;
- **Move by 10 m** north / south / west / east (east and west are 10 m on the ground at any latitude);
- **Own point:** a name and **Remember target**; a selected own point can be deleted. Own points are per body and shared by every save (`PluginData/LandingSites.cfg`).

Under the target its altitude and biome are shown, or a warning when it is in the sea. A landed vessel can be the target too: the autopilot lands beside it, short of it by half of both vessels' sizes and 50 m (the window says how far). MechJeb forgets a point target on load; this window keeps it with the vessel in the save and puts it back on load, and after a switch to another vessel, and also offers **Last target** with one button. The autopilot goes to the point it was started for; another target chosen on the way counts after «Stop».

### Prediction and vessel check

- **Prediction:** where the vessel comes down if it falls tail first without thrust from now on, and the miss from the target (long/short, left/right). The fall is simulated in the frame turning with the body, with the game's drag model of every part (deployed panels and radiators taken as folded), the game's air (pressure, temperature with the sun and latitude, density, speed of sound) and the terrain. Also: the atmosphere entry, the speeds 5 km above the target, the peak dynamic pressure and deceleration ahead. **Include braking against heating (plan)** adds a second prediction with the rocket engines braking at a set throttle between two altitudes.
- **Vessel check** (button **Check**; also in the VAB/SPH for a chosen body): does the air turn the vessel back to tail first when 5–45° off, with full and empty tanks, against its reaction wheels and gimbals; rocket thrust along the axis, as the air at the ground leaves it, against the weight; intakes facing the flow; the parts meeting the flow; landing legs, parts reaching below them and the slope the vessel can stand on; plasma blackout without crew. Each line is OK / warning / bad.

### Autopilot: Deorbit to the target

Needs an orbit above the atmosphere and a target. **Deorbit to the target** flies everything to touchdown:

1. **Entry orbit:** circular at 1.1 × the atmosphere's top (88 km on JNSQ Kerbin), by MechJeb's node executor.
2. **Plane turn** if the target is off the track (below).
3. **Deorbit burn:** periapsis to 0.45 × the atmosphere's top. The moment is found by simulating the whole fall with the braking plan, so that the predicted landing is the set **overshoot** (25 km) beyond the target; up to two periapsis trims after it.
4. **Coast:** tail first with the set roll, warp to the top of the atmosphere.
5. **Led entry** (checkbox, on by default): tail first, RCS off, MechJeb's thrust limiters do not count. The vacuum engines brake at the larger of two throttles: the steady throttle that puts the predicted fall onto the target (solved every second) and a heat floor that rises from **85 %** of the hottest part's limit to full throttle at **95 %**. Down to the bottom of the braking plan the fall is aimed 20 km beyond the target (room for the final burn), nearer if the final cannot take that much off; a heavy vessel of a low thrust in thin air brakes as hard as the final needs to stop it above the ground, and the deorbit is planned for that. Below the plan only the heat floor, until the vessel cools off. Without this checkbox the vessel is handed back at the top of the atmosphere with SAS on retrograde.
6. **Atmosphere engines** light below an altitude set for each body (**0 = auto**: where the air is as dense as on Kerbin at 40 km, and below Mach 8; on Kerbin about 38 km). The vacuum engines go off for good once the atmosphere engines have run 3 s and give as much thrust as the vacuum engines gave; only a dead atmosphere engine (a flameout counts after 1 s and when it lasts 0.5 s; a breakdown, an explosion) brings the vacuum engines back, with the other atmosphere engines off. If no vacuum engine can take over (one group chosen for both parts, no propellant), the whole atmosphere engines go on. Air-breathers keep at least 2 % throttle while running.
7. **Led final** (checkbox, on by default): above 150 m/s, or while it is fast sideways, tail first and a late braking burn whose predicted stop is the target; then thrust up, tilted up to 15° towards the target (up to 35° where the air hardly presses, 5° below 100 m), descending at most 50 m/s on air-breathers (100 m/s straight over the target) along a stopping profile — 5 m/s at 50 m, 1 m/s at touchdown; legs out at 1 km. After touchdown SAS holds the vessel upright.
8. **Hover** (optional checkbox and height, 200 m by default): the descent stops at that height, thrust straight up holds it, the vessel moves over the target (main engines tilted up to 10° beyond 30 m, RCS closer), then goes straight down at up to 6 m/s. After 3 minutes far from the target it stops and lands where it is.

The window shows the current step, the time to the next burn and the deorbit plan. **Stop** hands the vessel back at any moment.

### Plane turns

When the target is off the orbit's track, the window lists the ways to turn the orbit's plane, each with its price in m/s (the burns to the entry orbit not counted, the time they take is), the time to the landing, the turn angle and the burn time:

- **Turn on the entry orbit** for a landing within the normal wait, half a day, 1, 2 or 4 days of the body, 80 orbits at most (only those clearly cheaper than the previous one): the pass whose landing point comes abeam the target is found, and the plane is turned about the axis a quarter orbit before that landing point. A longer wait lets the body turn the target closer to the track.
- **Turn via a raised apoapsis** (3, 6, 12 or 24 × the orbit's radius, below 0.8 of the sphere of influence): raise the apoapsis, turn the plane there where the vessel is slow, lower it again at the periapsis. Offered when clearly cheaper than the cheapest low turn — for targets far from the track.

You tick one, the autopilot refuses to start until then. A target within 10 km of the track gets its small turn without asking. After every burn the pass is computed again on the orbit actually reached and corrected, up to 3 turns, until the target is within 1 km of the plane. A burn longer than 1/10 of an orbit is marked: it is one maneuver node, less accurate, the correction after it fixes most of the error.

### Landing engines

The **Landing engines** block lists the vessel's engine groups (by symmetry, as in the ascent ranges). For each: **Vacuum: yes/no** and **Atmosphere: yes/no**, each with its propellant mode. Above the light-up altitude only the vacuum part runs, and the deorbit and the braking plan are computed on it; below it the atmosphere part lights (rockets or air-breathers — your choice, the autopilot does not guess). Nothing ticked: the autopilot's own split (rockets along the axis in vacuum, air-breathers in the air). A group or mode missing on the vessel, or an empty vacuum part, blocks the start.

### Profiles

**Landing profiles** keep everything above per body — deorbit, entry, final and hover settings, the light-up altitude, the braking plan and the landing engines — under a name, shared by every save (`PluginData/LandingProfiles/`). **Default for this body** derives the settings from its atmosphere. The current settings are kept in `PluginData/LandingDeorbit.cfg` and `LandingBrake.cfg`.

### Limits

- The autopilot does not start with a KSP Interstellar Extended engine nearly empty (below 5 %): an empty KSPIE engine, even shut down, keeps the whole vessel's throttle at zero.
- There is no WasteHeat guard on the autopilot's burns. A long burn of KSPIE engines at full throttle can overheat the vessel: a 3,000 m/s plane turn blew the test vessel up after 20 s.
- No check that the vessel has the Δv for the chosen plane turn; no slope check at the target and no backup site.
- Log lines (always, even without the black box): `landing autopilot:`, `landing plane:`, `landing target:`, `engine groups: landing …`; with the black box also `land:`.

## 11. MechJeb's texts written in its code

A few MechJeb texts are written in its code rather than in its dictionary, so a translated game shows them in English: the maneuver planner's "RCS Burn", "Kill Rotation" and the "s" after the lead time, the "change eccentricity" operation with its "New eccentricity:" box, the bi-impulsive transfer's "Plan insertion burn", "Rendezvous", "Transfer" and "sec". They go through this mod's dictionary (en-us is MechJeb's English, so an English game sees no change). The target's eccentricity in the info windows is a number instead of a time ("0s"), and the info windows MechJeb made in an English game ("Orbit Info", "Target Orbit Info", …) show the name in the game's language. A string a newer MechJeb no longer has stays as it is, with a warning in KSP.log (`MechJeb texts:`).

## Settings

`GameData/MechJebTweaks/Settings.cfg`:

The windows that open with a tech node (`UnlockTech` below) are also told in the tech tree, as MechJeb tells its own: a
«features» part in that node (never in the VAB) says what the window does. The part follows the setting — the first node listed that can be researched in the game's tech tree;
a window switched off or opening without a node has none (`Parts/Features.cfg`, set at the main menu).

**Other tech trees.** The nodes below are the stock tree's. A tree mod may move the parts into nodes of its own and leave the
stock ones hidden and empty, never to be researched (Gradual Progression Tech Tree). When every node of a window's `UnlockTech` is like that,
the window opens with the node this tree gives to MechJeb's own window of the kind (docking, rendezvous, landing; read from
MechJeb's `unlockTechs` after ModuleManager), else with any node of a probe core with a full SAS, else without a node (KSP.log, `unlocks:`).
Your own nodes in `UnlockTech` still come first; an empty node that the tree shows counts, it can be researched.

| Node / key | Default | Meaning |
|---|---|---|
| `BURN_TIME / Enabled` | `true` | "Execute next node" counts the burn by the lit engines and the present mass. |
| `WARP_GUARD / Enabled` | `true` | Switch the warp guard on or off. |
| `WARP_GUARD / SnapAcceleration` | `0.001` | When no engine is commanded to burn and the remaining thrust is below this acceleration (m/s²), the leftover throttle is set to zero. |
| `WARP_GUARD / SettleSeconds` | `2.0` | Extra wait after the last engine stops. |
| `WARP_GUARD / GuardPhysicsWarp` | `false` | Also hold back physics warp. |
| `WARP_GUARD / ShowMessages` | `true` | On-screen message while warp is held back. |
| `LANDING_WARP / Enabled` | `true` | Landing autopilot warps towards a low-orbit deorbit burn (see below). |
| `LANDING_WARP / AimAngle`, `ExtraRate` | `2`, `0.002` | The nose must point within this many degrees of MechJeb's direction and turn at most this much (rad/s) faster than the orbit. |
| `RENDEZVOUS_OFFSET / Enabled` | `true` | Show the "Rendezvous with offset" window in MechJeb's list. |
| `AUTO_PHYSICS_WARP / DefaultRate` | `4` | Auto physics warp until the player picks one (0 = off, 2, 3, 4). |
| `AUTO_PHYSICS_WARP / AimAngle`, `Hysteresis` | `5`, `2` | Turns in physics warp while more than AimAngle degrees off; back into it only beyond AimAngle + Hysteresis. |
| `AUTO_PHYSICS_WARP / MinBurnDv`, `TailSeconds` | `0.5`, `0` | Burns in physics warp while more than max(MinBurnDv m/s, TailSeconds × full acceleration) is left. |
| `DOCKING / Enabled` | `true` | Show the "Docking" window. |
| `DOCKING / MaxRange` | `2500` | The other vessel must be closer than this, m. |
| `DOCKING / MaxTurnTime90` | `60` | Each vessel must turn 90° with reaction wheels within this time, s. |
| `DOCKING / AlignedAngle` | `0.5` | Aimed at each other below this pointing error, degrees. |
| `DOCKING / Warp50MaxParts`, `Warp10MaxParts`, `Warp5MaxParts` | `150`, `400`, `800` | Warp limit by parts within MaxRange: 50x, 10x, 5x, more — no warp. |
| `DOCKING / FarSpeedMax`, `TouchSpeedMax` | `5`, `0.5` | Caps of the recommended speeds, m/s. |
| `DOCKING / BrakeDistance`, `TouchStopDistance`, `SafetyFactor` | `100`, `10`, `2` | Braking room for the far approach and for touchdown, m, and the margin. |
| `ASCENT_MENU / UnlockTech` | `unmannedTech` | Tech node(s) that unlock MechJeb's ascent window (empty = MechJeb's own behaviour). For vessels built before MechJeb 2.15.4, which keep the window from the start; in a tech tree where nobody gets to the node MechJeb decides. |
| `LANDING_GENY / Enabled`, `UnlockTech` | `true`, `largeUnmanned` | Show the "Landing (Geny)" window; tech node(s) that unlock it (empty = always). |
| `LANDING_GENY / GateAltitude` | `5000` | The prediction shows the speeds this high above the target, m. |
| `LANDING_GENY / Check…` | | Thresholds of the vessel check (pressure, Mach, angles, thrust to weight, slope). |

The ascent additions and the landing autopilot are switched by their own checkboxes and buttons; their settings live in `GameData/MechJebTweaks/PluginData/`.

## Requirements

- KSP 1.12.x
- MechJeb2 2.15.3.1 or newer
- Harmony 2.2.1 or newer (`000_Harmony`)
- KSP Interstellar Extended is optional: the KSPIE parts (thrust cap, radiators, engine modes) simply do nothing without it.

The rendezvous window is built on MechJeb's own classes, so KSP does not load this mod at all without MechJeb 2.15.3+. If a future MechJeb changes the functions the window uses, the buttons report an error instead of planning a maneuver, and the warp guard keeps working on its own. The warp guard finds MechJeb's warp controller at runtime; if that changes, it logs a warning to `KSP.log` and does nothing.

## Installation

- **CKAN:** not there — CKAN does not take add-ons to mods with open source.
- **By hand:** download the zip from [Releases](https://github.com/genyk1p/MechJebTweaks/releases) and copy `GameData/MechJebTweaks` into the game's `GameData` folder. Install MechJeb2 and Harmony 2 as well.

Safe to add to or remove from an existing save: the mod adds no part modules. The offset distance is saved by MechJeb with its own settings, the auto physics warp choice in `GameData/MechJebTweaks/PluginData/`.

## Similar mods

MechJeb itself has a rendezvous autopilot, a rendezvous planner and a docking autopilot. This mod does not replace them, it adds windows next to them: MechJeb's rendezvous aims at the target and ends its braking at the closest approach point, its docking autopilot thrusts continuously; here the rendezvous keeps a set distance from the target all the way, and the docking autopilot flies short RCS corrections with coasting and time warp between checkpoints. No other mod with the warp guard, the KSPIE thrust fix or auto physics warp for MechJeb nodes is known.

## Building

Requires the .NET SDK (any recent version; the project targets .NET Framework 4.8 through reference assemblies, like MechJeb itself).

```
dotnet build src -c Release
```

The KSP install path defaults to the Steam location; override it with the `KSPDIR` environment variable or `-p:KSPDIR=...`. The DLL is written to `GameData/MechJebTweaks/Plugins/`.

## AI disclosure

This mod was written in collaboration with **[Claude Code](https://claude.com/claude-code)** (Anthropic), models **Claude Opus 5.5 and 5.6**. The code, configs and documentation were generated by the AI; the author defined the idea and requirements, reviewed the design and tested it in game.

## License

GPL v3, see [LICENSE](LICENSE) (MechJeb2 is GPL v3 too). Author: Geny.

---

## По-русски

Небольшие доработки MechJeb, файлы самого MechJeb не изменяются. Каждую часть можно выключить в `Settings.cfg`. Окна, которые
открываются узлом дерева технологий, названы в дереве, как свои называет MechJeb: в узле стоит «деталь-возможность» (в VAB её
нет) с описанием окна; узел — первый из `UnlockTech` окна, который можно изучить. С чужим деревом технологий, где эти узлы пусты и недоступны, окна открываются узлом таких же окон MechJeb, а нет и его —
любым узлом зонда с полным SAS.

1. **Защита варпа.** MechJeb не включает ускорение времени (on-rails варп), пока двигатели ещё дают тягу, и ждёт ещё 2 секунды после того, как погаснет последний. Остаток дросселя, когда он уже ничтожен, обнуляет сам. Особенно важно для KSPIE: его двигатели продолжают тянуть весь варп с тем дросселем, что был при входе в варп. KSPIE для мода не обязателен. Работает во всех автопилотах MechJeb. Заодно исправлено зависание автопилота посадки на 1x перед сходом с низкой орбиты: MechJeb ждал, пока корабль перестанет вращаться, а корабль, держащий ретроград, вращается вместе с орбитой (на низких орбитах Муны быстрее порога MechJeb).
2. **Окно «Планировщик осторожного сближения (Geny)»** в списке окон MechJeb. Задаёшь дистанцию (по умолчанию 100 м), и три кнопки строят манёвры с безопасным запасом: «Гомановский переход с промахом» (траектория проходит мимо цели на этой дистанции), «Коррекция курса с промахом» и «Совместить скорости на дистанции» (торможение заканчивается на этой дистанции, а не в точке сближения). Манёвры считаются от орбиты после последнего запланированного манёвра и добавляются в конец, как в планировщике манёвров MechJeb. Ещё в окне есть относительное наклонение, кнопка «Выровнять плоскости» (в ближайшем узле) и «Новая орбита от цели на N км». Это круговая орбита на N км выше орбиты цели, а при минусе — ниже (MechJeb считает такую высоту от поверхности). Если орбита уходит под поверхность, окно выдаёт ошибку.

   Кнопка «Начать автоматическое безопасное сближение» делает всё это сама. Пока она работает, на её месте кнопка «Остановить…». Маршрут не планируется заранее целиком: каждый манёвр считается от орбиты, которая получилась после предыдущего прожига, поэтому погрешность не накапливается. Шаги:
   - выбор маршрута. С вытянутой орбиты или из другой плоскости автопилот при старте считает все варианты целиком, с Δv и временем: округление в апоцентре или в перицентре либо **один импульс в узле** с плоскостью цели, который поворачивает плоскость и опускает противоположный апсид на орбиту ожидания рядом с целью (если плоскости почти совпали — импульс в апсиде без поворота). Высоко на вытянутой орбите корабль летит медленно, и поворот плоскости там дешёвый: с 3000 × 93 400 км при наклоне 36° маршрут через узел стоил 1450 м/с против 2615 у округления в апоцентре. Берётся самый дешёвый, если он не медленнее самого быстрого вдвое при разнице в Δv до 10 %. Все варианты видны в окне, выбранный отмечен «рекомендован»; можно отметить другой, и автопилот полетит по нему;
   - округление в апсиде, ближайшем к выбранной высоте;
   - выравнивание плоскостей, если расхождение больше 5°;
   - орбита ожидания, если наша орбита слишком близка к орбите цели или так далеко, что торможение после прямого перехода длилось бы больше 12 % витка цели. Перебираются орбиты от 0,5 до 25 % радиуса цели выше и ниже её; для каждой по нынешнему положению цели считается, сколько ждать окна и сколько это стоит. Берётся самая дешёвая из тех, что не дольше вдвое, чем орбита на 25 % выше. Слишком близкие к цели (ближе трёх ожидаемых промахов длинного скругления) не берутся, а если орбита ожидания всё же не попала, она выбирается заново;
   - безопасный гомановский переход. Решатель MechJeb ищет его дважды — от «сейчас» и незадолго до окна перехода, — берётся вариант дешевле вместе с торможением. Слишком дорогой переход или такой, после которого торможение было бы слишком долгим, отклоняется до прожига;
   - коррекция курса на полпути, только на RCS (без RCS шаг пропускается);
   - торможение одним ровным прожигом кормой вперёд. Обычный манёвр «совместить скорости» на слабом двигателе проскакивает цель, MechJeb тоже. Поэтому момент старта находится расчётом всего прожига, с тягой, расходом топлива и кривизной орбиты, так чтобы корабль остановился в 100 м от цели. По ходу прожига расчёт повторяется, и подстраивается только дроссель, корабль не крутится. Остаток скорости гасится на RCS.

   Цель с вытянутой орбитой (эксцентриситет больше 0,01) автопилот не берёт. Перед стартом окно показывает оценку Δv на весь маршрут. Пороги задаются в разделе `RENDEZVOUS_AUTOPILOT` файла Settings.cfg.

   Галочка **«Мелкие манёвры на RCS, до N м/с»** над кнопкой старта (по умолчанию выключена, 5 м/с): импульсы не больше N м/с и торможение у цели, если скорость там не больше N м/с, идут на RCS без поворота корабля, а не запуском главного двигателя. С лимитом запусков двигателя (отказы Kerbalism) иначе каждая мелкая коррекция съедает запуск. Главный двигатель включается, как раньше, если RCS не справится за 120 с, уйдёт больше половины его топлива (остаток — на стыковку) или RCS толкает не во все стороны.
3. **Окно «Автопилот ступенчатой стыковки (Geny)»** с автопилотом стыковки только на RCS (старт ближе 2250 м). Дальше 250 м — дальний подход по курсу перехвата MechJeb (задача Ламберта) с варпом кусками и проверкой промаха; ближе — контрольные точки 100, 50, 20 м: на них оба корабля наводятся друг на друга и RCS выставляет скорость точно на цель, между точками — полёт по инерции и варп, после 20 м RCS выключается и стыкует одна стабилизация. Скорости считаются от мощности RCS. Также: состояние обоих кораблей, проверка условий, подсказки скоростей для ручной стыковки, кнопка «Навести оба корабля друг на друга» и удержание режима «на цель».
4. **Окно «Экспертиза RCS и маховиков»** (название подобрано так, чтобы стоять последним среди окон MechJeb, перед инфо-окнами) — в VAB/SPH (строящийся корабль, нос — по корневой детали) и в полёте. Время разворота на 90° на маховиках, ускорение от RCS вперёд/назад/вбок и скорости подхода, ΔV на топливе RCS — каждое с оценкой и тем, сколько не хватает (кН·м момента, кН тяги). Считается теми же формулами, что и автопилот стыковки; пороги — в `Settings.cfg`, узел `CONTROL_CHECK`.
5. **Вейпоинты как места посадки.** В «Помощнике посадки» MechJeb появляется выпадающий список мест посадки с кнопкой «Set»: в него добавляются вейпоинты игры — свои (созданные в SCANsat или на карте) и контрактные, по названиям.
6. **Тяга тепловых сопел KSPIE.** MechJeb считает доступную тягу по расходу топлива, как сама игра, — это точно для двигателей, у которых тяга пропорциональна дросселю. Ядерные сопла KSPIE на малом дросселе дают больше своей доли («Лампочка»: 15,4 кН на 5 %, 174,8 кН на 100 %), и MechJeb на 5 % видел 308 кН — автопилот посадки начинал торможение слишком поздно. Только для таких двигателей мод замеряет тягу на полном дросселе, и MechJeb видит ровно её при любом дросселе (в атмосфере — за вычетом потерь по формуле самого KSPIE); до первого замера паспортная тяга детали служит потолком. Остальные двигатели не затрагиваются.
7. **Авто-физварп для манёвров.** Один общий выбор «Авто-физварп: выкл / ×2 / ×3 / ×4» под галочкой «Авто-варп» в планировщике манёвров и редакторе узлов MechJeb и в окне сближения. Значение одно на все корабли и запоминается. Для любого узла, который выполняет MechJeb: разворот на физварпе, пока нос дальше 5° от узла, последние градусы на 1x, чтобы MechJeb успокоил корабль и ушёл в обычный варп. Прожиг на физварпе, пока осталось больше 0,5 м/с, хвост на 1x. Даже при выключенном выборе физварп, включённый вручную, на последних 5° разворота сбрасывается: иначе MechJeb стоит на узле и не варпит.
8. **Окно «Чёрный ящик»** с одной галочкой: пока она включена, в KSP.log раз в секунду пишется состояние корабля (варп, SAS, RCS, тяга, работающие модули MechJeb, цель) и события. Для отчётов об ошибках автопилотов. При работающих двигателях — ускорение, напор, ограничитель MechJeb и строка на каждый двигатель; в атмосфере — строка `aero:` (сопротивление, угол к потоку, моменты, воздух для воздушных двигателей); на спуске — строка `land:` с прогнозом посадки (п. 10).
9. **Подъём: диапазоны высот, профили, защита от перегрева деталей, радиаторы KSPIE.** Четыре дополнения к классическому подъёму MechJeb, у каждого своя галочка; выключены — подъём ровно как у MechJeb.
   - **Диапазоны высот (Geny)** — галочка под редактором траектории. Подъём делится на диапазоны по высоте над поверхностью: первый — от стола до начала поворота, следующие — до своего верха. У каждого своё окно «Настройки», как Ascent Settings: ограничения тяги, защита от перегрева, крен, предел угла атаки, подруливание, автоступени — и **двигатели**: группы по симметрии «как есть / вкл / выкл» и режим топлива (только те режимы, что этот корабль реально может использовать). Пока летит автопилот подъёма, в MechJeb стоят настройки текущего диапазона; выше последнего и после остановки — свои MechJeb. Поворот начинается только по высоте. Диапазоны видны цветными полосами на графике траектории. Общие для всех кораблей, сохраняются в профилях.
   - **Профили подъёма (Geny)** — блок внизу окна подъёма: всё, чем пользуется подъём (настройки с орбитой и траекторией, ограничения тяги, автоступени, защита, диапазоны), сохраняется под именем и загружается на любом корабле и в любом сейве.
   - **Защита от перегрева деталей (Geny)** — галочка в Ascent Settings под «Prevent engine overheats». Смотрит самую горячую деталь корабля по внутренней температуре и по обшивке: до 70 % от предела газ не трогает, 70→85 % — потолок газа 100→5 %, 85→90 % — 5→0, с 90 % двигатели выключены, пока деталь не остынет. Реакторы и генераторы KSPIE — только по обшивке. Работает, пока включён автопилот подъёма.
   - **Радиаторы KSPIE сложены в атмосфере (Geny)** — галочка под «Auto-deploy antennas». Раскладные радиаторы KSPIE в атмосфере убраны, выше неё на 500 м раскрыты — в любой фазе полёта. Своя автоматика KSPIE не успевает на мощном корабле, а раскрытый в воздухе радиатор KSPIE отрывает при 0,25 кПа.
10. **Окно «Посадка (Geny)»** — свой автопилот посадки на тела с атмосферой для кораблей, которые падают хвостом вперёд и садятся на двигателях в выбранную точку. Проверено на Кербине JNSQ (73 т, гелиевые ракетные KSPIE в вакууме и четыре «Phoenix» в воздухе): пять заходов сели в 0–1 м от цели на 1,0–1,2 м/с, один из них с поворотом плоскости на 6,6°.
    - **Цель** задаётся прямо в окне: широта и долгота руками (градусы дробью, юг и запад — минусом или буквой Ю/З, S/W), «Выбрать на карте», выпадающий список точек тела (точки MechJeb, стартовые площадки, вейпоинты и свои — со звёздочкой), сдвиг на 10 м по сторонам света, «Запомнить цель» под своим именем. Под целью — высота и биом или «это море». Цель сохраняется в сейве вместе с кораблём (MechJeb её забывает).
    - **Прогноз**: куда упадёт корабль хвостом вперёд без тяги и промах от цели (плюс второй — с планом торможения). **Проверка корабля** (и в VAB/SPH): разворачивает ли воздух хвостом вперёд, тяга против веса, заборники, опоры и уклон, на котором устоит.
    - **«Сход к цели»** делает всё до касания: круговая орбита захода (1,1 высоты атмосферы), при необходимости поворот плоскости, импульс схода с перелётом 25 км по прогнозу, хвостом вперёд до атмосферы; **вход** — торможение на цель и против нагрева (газ растёт с 85 % предела самой горячей детали до полного на 95 %); ниже высоты поджига тела (0 = авто, у Кербина ~38 км) — двигатели атмосферной части, вакуумные гаснут, когда те дадут ту же тягу; **финал** — тормозной импульс на цель, снижение с наклоном до 15°, 1 м/с у земли, опоры на 1 км, SAS вверх после касания; по желанию **висение** на 200 м и подводка на RCS.
    - **Поворот плоскости**, если цель в стороне от трассы: окно показывает варианты с ценой в м/с и временем до посадки — на орбите захода (посадка в пределах обычного ожидания, полсуток, суток, 2 или 4 суток) и через поднятый апоцентр (для далёких целей); игрок отмечает один. Цель ближе 10 км к трассе — поворот без вопросов. После каждого импульса виток пересчитывается и доводится до 1 км.
    - **Двигатели посадки**: для каждой группы «Вакуум: да/нет» и «Атмосфера: да/нет» с режимом топлива; ничего не выбрано — автопилот делит сам (ракетные в вакууме, воздушные в воздухе).
    - **Профили посадки** по телам: все настройки, высота поджига, план торможения и двигатели — под именем, общие для всех сейвов.
    - Ограничения: не стартует, если у двигателя KSPIE топлива меньше 5 % (пустой двигатель KSPIE запирает газ всему кораблю); защиты от WasteHeat на импульсах нет — долгий импульс KSPIE на полном газе может перегреть корабль (поворот за 3000 м/с взорвал тестовый корабль через 20 с); запас Δv на поворот и уклон в точке посадки не проверяются.
11. **Округление полярного подъёма** (автопилот подъёма MechJeb): после полюса узел больше не идёт против хода, а у самой северной точки орбиты не тратит Δv вбок ради малой ошибки наклонения. **Тексты MechJeb из его кода** («RCS Burn», «Kill Rotation», «change eccentricity» и др.) идут через словарь мода — в русской игре по-русски; эксцентриситет цели — числом, а не «0s»; окна «Orbit Info» и т. п., созданные английской игрой, — с русскими именами.

Мод можно ставить и убирать в идущую игру: он не добавляет модулей деталям.

Мод написан в соавторстве с **Claude Code** (Anthropic), модели **Claude Opus 5.5 и 5.6**: код, конфиги и документацию сгенерировал ИИ, автор задал идею и требования, проверил архитектуру и протестировал в игре.
