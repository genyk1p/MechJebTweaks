# Changelog

## 0.2.4 — 2026-12-28

- «Execute next node» starts the burn in time: it is counted by the engines that are lit, with their thrust limiters, and by the mass the vessel has now. MechJeb counts it by all engines of the stage, lit or
  not, and without what is to be dropped later: with two of five ion engines on and four satellites ahead, a burn of four hours began an hour and a half late. The windows of MechJeb show the same time.
  When the propellant of the lit engines does not last, the rest goes by MechJeb's stages, as before. Switch on the engines you want before you press the button. Can be switched off in `Settings.cfg`
  (`BURN_TIME`).
- A burn that begins over a minute later than it should have is told of on the screen, with how late it is.

## 0.2.3 — 2026-12-27

The landing autopilot was tuned on one vessel at Kerbin. Its braking works now by the body and the thrust it has:

- Thin air (Duna): the vessel no longer goes over to the slow descent with 40–90 m/s sideways still on. It goes over when it is slow sideways, leans more where the air hardly
  presses (up to 35°), and keeps some thrust to steer with.
- A vessel that cannot brake at 12 m/s² brakes for the target too. It used not to brake for it at all.
- Thick air (Kerbin): on a low thrust the vessel no longer leans towards the target all the way down: the air pushed it the other way, from 25 m off the target to 130. A target out of reach near the ground is
  given up, the touchdown is without a slide.
- A heavy vessel of a low thrust, which the final alone could not stop above the ground, brakes harder during the entry, and the deorbit is planned for that.
- An engine that did not light for a burn (its ignitions are spent): the autopilot stops and says so. It used to wait at the maneuver node for ever.
- A vessel no throttle can stop above the ground: the window says so before the start, and the entry does not burn its propellant for nothing.
- The entry aims no further beyond the target than the final can take off: vessels that did not have to brake against heating came down 1.4–11 km long.
- Kerbalism counts every lighting of an engine: once lit on the way down, the engines stay on the idle throttle (0.2 %) to the ground instead of going out. A lander over its target at 11 km found its engine dead
  when it needed it again.
- The hover ran out of time far from the target: the vessel stops and goes straight down there. It used to go on leaning towards the target, down to a touchdown at up to 20 m/s sideways.
- A landed vessel as the target: the autopilot lands beside it, short of it by half of both vessels' sizes and 50 m; the window says how far. It used to land on it. A vessel in orbit
  is no landing target any more (the window counted the plane turns every frame for it).
- An orbit below the entry orbit is raised to it. The autopilot used to stop with «the burn was not executed».
- Started on the way down, the autopilot no longer asks for a plane turn it cannot make: it says how far to the side of the target the vessel comes down, and does not start
  over 10 km.
- From a higher orbit the plane turns are counted with the time the vessel needs to come down to the entry orbit: the picked one is there when it arrives, at the price shown. If
  a turn costs over 20 % more than promised, the autopilot stops and asks.
- A target right under the track no longer needs a «turn of 0 m/s» to be picked when the pass is near. The search for turns covers 80 orbits at most: at bodies with days of weeks
  the open window froze the game for a second every two minutes.
- MechJeb's thrust limiters (acceleration, dynamic pressure, overheating…) are not switched off for a landing any more, they just do not count while the autopilot brakes. A quickload
  in the middle of a landing left them off for every vessel.
- An engine of the atmosphere part broke or blew up: the vacuum part comes back on, and the window says so. The autopilot went on as if the dead engine pushed, with the vacuum part shut down, to the
  ground. The engines picked in the window stay picked when one of their group is gone.
- Auto rendezvous no longer starts for a moon or a planet: it led the vessel into its centre. The manual buttons are not shown for one either.
- An engine that is not staged or does not light: auto rendezvous says so and stops, as the landing does. Both used to wait at the node for ever; both see now whether the burn gives anything, whatever holds the
  engine.
- MechJeb's «RCS Burn» left on no longer makes the autopilots burn everything on RCS, and «Auto-warp» is not changed any more: a quickload in the middle left it on for every vessel. RCS switched off for an
  entry comes back after a load.
- A start that is refused says why. The window went on showing the result of the last run. The nodes you planned stay until there is a new plan.
- «Stop» stops the time warp the autopilot started.
- A landing profile is saved for its body: one of the same name for another body no longer overwrites it. Old files are read as before.
- «The engines cannot hold the vessel» is told in red and on the screen; the window used to say that the entry was over.
- No maneuver nodes (a Tracking Station of the first level): the autopilot says so instead of failing.
- The landing keeps the point it was started for: another target chosen on the way used to leave it without a final. The window says when the target is another one now. A point set by hand comes back after a
  switch to a vessel nearby or a spacewalk, and a burn waited for goes on.
- Thrust is counted with the air at the ground: a «Poodle» at Kerbin gives a quarter there. The vessel check says how much the air takes.
- A comma in the fields of our windows is a point: «88,5» was read as 885.
- Marks of contracts on your own vessels are no landing sites. The points of the target move by whole seconds of arc, as MechJeb keeps them: at small bodies «Move by 10 m» did nothing.
- The count of plane turns gets old by the game's time too, and is made anew when the autopilot finds it wrong.
- The window no longer takes a third of the frames of a big vessel. The thrust of a thermal nozzle is measured anew after a change of propellant. A profile name with «//» or braces is kept.
- Auto rendezvous, the braking: MechJeb's limits of throttle and acceleration do not count in it (at 50 % the vessel passed its station at 81 m/s); engines that answer slowly (Halberd, LR87) are planned
  for, and «done» comes when their thrust is gone.
- Auto rendezvous, the distance: at least half of both vessels' sizes and 50 m; the window tells the number.
- Auto rendezvous, the route: refused while a moon, the border of the sphere of influence or a periapsis in the atmosphere comes before the first burn. «Stop» is always there.
- Auto rendezvous, the transfer: the braking is counted by the full model before it, so a weak vessel stays on its own orbit. A burn without an end in the model is no plan any more.
- Auto rendezvous, RCS: a correction leaves out the axes RCS does not push along and never lasts into the braking; half of the propellant aboard at the start is kept for the docking, whatever the number of burns.
- Auto rendezvous at small moons (Gilly): transfers of 1–2 m/s are flown. Reasons and units are in the language of the game.
- A burnt-out solid motor left on the vessel no longer keeps MechJeb from time warp for ever.
- An event that stops time (the stock alarm clock, an autopause of Homestead) stops it for MechJeb and our autopilots too: they wait until you speed time up yourself. The warp used to come back in two seconds.
- Docking and auto rendezvous stop when you switch to another vessel, as promised. Close to the target it waits at rest until the target has turned, and one count of 180 s covers the whole approach. Smart A.S.S. of either vessel
  is switched off for the docking.
- Docking says when a port is closed, taken or of another size, and when RCS cannot push forward or back. Ports that dock only at some angles (APAS 75-A, MOS-DM): the window tells how far to roll the vessel, and
  the autopilot waits for it before the last leg.
- «Keep target hold on both vessels» is for those two vessels and that flight: it turned any vessel with a target, also a rocket on the pad.
- Ascent ranges: a vessel lost in its ascent no longer leaves the settings of a range to every vessel. What you change in MechJeb's windows during the ascent stays after it.
- Ascent ranges: the autopilot starts again after a lower stage with engine settings is gone, and a refused start leaves the throttle alone.
- Ascent ranges are removed only by an edit in the path editor; a vessel that turns later passes over them. A range is put in again after a switch of vessels.
- Engine modes have the names of the part menu. «Off» is not offered for solid fuel; the window says when an engine does not light again.

## 0.2.2 — 2026-12-22

- Other tech trees: the docking, the rendezvous with offset and the landing windows waited for a node of the stock tree by its name. A
  tree mod that moves the parts into nodes of its own and leaves the stock ones hidden and empty (Gradual Progression Tech Tree) locked them
  for good. Now a node nobody can get to does not count: the window opens with the node the tree gives to MechJeb's own window of the kind, else
  with any node of a probe core with a full SAS, else without a node (`unlocks:` in KSP.log). The «features» in the tech tree stand in
  those nodes too. The stock tree and your own `UnlockTech` work as before.
- MechJeb's own ascent window is not locked by this mod in such a tree: MechJeb decides.
- Built against MechJeb 2.15.4.1.

## 0.2.1 — 2026-12-05

- Fix (MechJeb's classic ascent): the circularization node of a polar ascent pointed against the motion when the
  apoapsis came after the pole (−6935 m/s instead of +168 m/s in a test to 390 km at 90°). MechJeb folds an
  inclination fix into that burn and reads +90° as "going north" there, so on the southbound half it turned the orbit
  round. Now the fix takes the way the vessel goes at the apoapsis (the cheaper of +i and −i, as MechJeb does for the
  launch heading). Where the fix would turn the velocity by more than twice the inclination error plus 0.5° (an
  apoapsis near the highest latitude of the orbit), it is left out and the node is a plain circularization: an error of
  0.2° there made MechJeb burn 384 m/s (354 of them sideways) instead of 168. The maneuver planner's "change
  inclination" keeps MechJeb's meaning of the sign. One `circularization:` line in KSP.log per node; a left-out fix of
  more than 0.5° is also told on screen (the error stays after the burn: a node near the equator fixes it cheaper). If the
  fix cannot be counted, the node is a plain circularization too (a warning in the log), never MechJeb's own.
- MechJeb's texts written in its code, not in its dictionary, go through this mod's dictionary (a Russian game showed them in
  English; an English game sees no change): the maneuver planner's "RCS Burn", "Kill Rotation" and the "s" after the lead
  time, the "change eccentricity" operation and its "New eccentricity:" box, the bi-impulsive transfer's "Plan insertion
  burn", "Rendezvous", "Transfer" and "sec". A string a newer MechJeb no longer has stays as it is, with a warning.
- The target's eccentricity in MechJeb's info windows is a number (0.017) instead of a time ("0s").
- MechJeb's info windows made by an English game ("Orbit Info", "Target Orbit Info", …) show the name of the game's language
  (menu, window title, button tooltip); the name saved in MechJeb's settings is not changed.
- Russian: «РСУ» instead of «RCS» in the mod's texts, as in the stock Russian game and in MechJeb.
- The warnings "not installed" / "no checkbox" / "no row" of the mod's Harmony patches name the real cause (Harmony
  wraps it; the log said "Exception has been thrown by the target of an invocation").

## 0.2.0 — 2026-11-29

Highlights (details below):
- "Landing (Geny)": an own landing autopilot for bodies with an atmosphere — deorbit to a chosen point, entry tail first
  with braking, the final on the engines (or air-breathers), optional hover on RCS, plane turns, profiles per body.
- Ascent: altitude ranges with their own settings and engines, ascent profiles, a part overheat guard, KSPIE radiators
  folded in the atmosphere, saving engine ignitions with Kerbalism engine failures.
- Black box: a flight log for bug reports (off by default).
- Rendezvous and docking fixes; small maneuvers of the rendezvous on RCS; windows unlocked by the tech tree, like MechJeb's.

- Fix: the line "seconds of burn left without risk" under the overheat guard's row takes the failure moment Kerbalism engine failures already drew for the engine (it draws it once, at the first burn, and keeps it till the repair) when that comes earlier than the formula: after the failure chance of the difficulty or the rated burn time changed, the formula alone could promise more seconds than the engine has.
- Tech tree: the mod's windows that open with a tech node are told there, as MechJeb tells its own — a «features» part (never in the VAB, MechJeb's AR202 model) for "Docking (Geny)", "Rendezvous with offset (Geny)" and "Landing (Geny)", with what the window does and that it also appears on vessels already flying. Its node is the window's `UnlockTech` of Settings.cfg (the first one listed), set at the main menu; a window switched off or opening without a node has no part. These parts and MechJeb's own feature parts are kept out of the VAB part list by an editor filter (Filter Extensions listed MechJeb's under "Surface Attach Only", and the search found them).
- Fix: "KSPIE radiators by atmosphere" counted a radiator as deployed when KSPIE kept it shut (shielded from the airstream by a fairing or a closed bay: its Deploy returns at once) and wrote "deployed 1 of 1" to the log twice a second. Now only a radiator that opened counts; one that stays shut is asked again each tick as before (it opens when the fairing goes), with one log line when their number changes.
- Burn time while the idle is held: with Kerbalism engine failures an engine's rated burn time is counted too, and the idle throttle spends it. A second line under the guard's row says how many seconds of burn are left without risk (KEF's earliest failure: 0.4 x the rated burn time, with quality, / the burn failure chance of the difficulty, minus the time already burnt; the fewest of the held engines), and past it how many seconds over the window. Only a line: the guard does not cut the idle for it. The black box logs it.
- Fix: the stage event of the altitude ranges was never subscribed (a static handler made KSP's GameEvents throw at every flight scene load); staging on the pad while a range waits to set its engines is seen now.
- Docking window: the "how to start" hint is three numbered steps on lines of their own instead of one paragraph.
- Saving ignitions: with Kerbalism engine failures an engine throttled to 0 and lit again uses one more ignition of its rated count, and past it a start may fail. Where the part overheat guard would cut the throttle below `IGNITION_SAVER / IdleThrottle` (0.002 = 0.2 %) while MechJeb asks for more, a running rocket engine is held at that idle instead of 0 (almost no fuel; the engine stays lit). Only engines with Kerbalism engine failures switched on (and failures on in the difficulty settings), not broken, counted running by Kerbalism, with a rated count above 0, not air-breathing, no minimum thrust, not KSP Interstellar Extended. MechJeb's own 0 (the coast of the classic ascent) is not raised. While held, a line under the guard's row says so with the ignitions left; the black box logs `ign saver:` lines. `IdleThrottle = 0` switches it off.
- Safe rendezvous autopilot: "Small maneuvers on RCS, up to N m/s" (a checkbox and a dV field in the "Rendezvous with offset" window, on by default, 5 m/s). A burn of at most N m/s, and the braking at the target when the speed there is at most N m/s, go on RCS without turning the vessel instead of starting the main engine (each start counts against its ignition limit with Kerbalism engine failures). A burn steers the velocity onto the orbit its node would give, like the mid-course correction (the node stays on the map meanwhile); the braking is planned by the same finite-burn simulation at 70 % of the weakest RCS direction and trimmed the same way. The main engine as before when RCS would need more than 120 s, would use more than half of its propellant (the rest is kept for docking), or cannot push every way. Settings: `RENDEZVOUS_AUTOPILOT / RcsMaxSeconds, RcsPropellantShare, RcsBrakeThrottle`.
- Tech tree: MechJeb's ascent window appears in career/science only with unmannedTech researched, like MechJeb's landing guidance; the "Landing (Geny)" window only with largeUnmanned, the tier after rendezvous and docking (advUnmanned), as the hardest of the autopilots. MechJeb 2.15 meant the same for its ascent window, but its config names the window by its old class (MechJebModuleAscentGuidance), so the window was there from the start. Settings: `ASCENT_MENU / UnlockTech`, `LANDING_GENY / UnlockTech`.
- KSPIE thrust cap: engines running on intake air (KSPIE's air-breathing mode, e.g. the "Phoenix" turbo ramjet hybrid) are left to MechJeb's own figure, which is exact there (thrust = throttle × MechJeb's figure), and the cap does not learn from them. Before, the cap held MechJeb at the passport thrust or at a figure measured at liftoff while the real thrust grew several times with speed, so "Limit acceleration to 15 m/s²" let the ascent reach 65–105 m/s². Now it holds 25.0–25.3 m/s² with a 25 m/s² limit up to Mach 2.6.
- Part overheat guard for the ascent autopilot: a "Prevent part overheats (Geny)" checkbox in Ascent Settings, under MechJeb's own "Prevent engine overheats". It watches the hottest part by internal and skin temperature (MechJeb's own looks only at internal, from 95%) and caps the throttle: none below 70%, 100% → 5% between 70 and 85%, 5% → 0 between 85 and 90%, engines off from 90% until the part cools. The cap bypasses MechJeb's minimum throttle. KSPIE reactors and generators: only the skin is watched. Only while the ascent autopilot is on. The line below the checkbox shows the hottest part; the black box logs it.
- Ascent profiles: an "Ascent profiles (Geny)" block at the bottom of MechJeb's ascent window saves everything the ascent uses (ascent settings with orbit and path, thrust limiters, autostaging settings, the overheat guard) under a name and loads it back, on any vessel and in any save (GameData/MechJebTweaks/PluginData/AscentProfiles). Loading is locked while the ascent autopilot runs; deleting asks once more.
- Altitude ranges for the classic ascent: an "Altitude ranges (Geny)" checkbox under the ascent path editor. Range 1 runs from the pad to the turn start, each next one up to its own top (above the surface); each has its own thrust limiters, overheat guards, roll, AoA limit, corrective steering and autostaging (its "Settings" window, laid out like Ascent Settings). While the ascent autopilot flies, the range's settings are put into MechJeb and MechJeb's own are put back above the last range and when the autopilot stops. With the ranges on the turn starts by altitude only; a range swallowed by a higher turn start or a lower top is removed. Colored bands on the path graph, the current one brighter. Ranges are shared by every vessel and saved in ascent profiles.
- Engines in altitude ranges: the range window lists the vessel's engine groups (an engine with its symmetry counterparts) — keep / on / off, and the propellant mode for stock multi-mode engines and KSPIE thermal nozzles, offering only modes this vessel can use (KSPIE's own test plus tanks or intakes for every propellant). Applied once on entering the range, range 1 right after the launch staging (or after liftoff); above the last range engines stay as they are. Engine settings not fitting the vessel (a profile from another vessel) are listed in red under the ranges and in the profiles block, with a reset button; until then the ascent autopilot refuses to start.
- KSPIE radiators by atmosphere: a "KSPIE radiators: folded in atmosphere (Geny)" checkbox under "Auto-deploy antennas" in Ascent Settings. While on, every deployable KSPIE radiator of the active vessel is kept retracted inside an atmosphere and deployed outside it (500 m above its top), in any flight phase. KSPIE's own automation goes by dynamic pressure and on a powerful vessel loses the race; a radiator deployed by hand is broken off by KSPIE at 0.25 kPa.
- Black box: the status line has MechJeb's heading, pitch and roll, each KSPIE reactor's temperature, the WasteHeat fill and how many deployable radiators are open.
- Black box: while engines burn, a line with real thrust acceleration, mass, dynamic pressure, Mach, MechJeb's min/max thrust acceleration and its active throttle limiter, and a line per engine (throttle, real thrust, MechJeb's thrust figure, the cap's state, KSPIE thermal nozzle internals).
- Black box: inside an atmosphere, an "aero:" line every interval:
  - dynamic pressure, Mach, air density;
  - the angle between the vessel's axis and its surface velocity (0° nose first, 180° tail first);
  - total drag (and as deceleration) and lift;
  - the aerodynamic torque about the centre of mass, split into the part turning the vessel towards tail first, the rest of pitch/yaw, and roll, next to the torque MechJeb can steer with;
  - with air intakes: intake air flowing in against what the burning air-breathers take, the stored air, and how many air-breathers flamed out.

  Engine lines are marked FLAMEOUT. Groundwork for a landing autopilot that falls tail first.
- "Landing (Geny)" window: an own landing autopilot for bodies with an atmosphere (falling tail first, braking with the engines over the target), from orbit to touchdown:
  - in flight, where the vessel comes down if it falls tail first without thrust from now on, and how far that is from MechJeb's landing target (long/short, left/right). The fall is simulated in the frame turning with the body: the game's drag model of every part, the game's air (pressure, temperature with the sun and latitude, density, speed of sound) and the terrain. Also the atmosphere entry, the speeds 5 km above the target (`GateAltitude`), the peak dynamic pressure and deceleration ahead;
  - in flight and in the editor, a vessel check: does the air turn it back to tail first when 5–45° off, with full and empty tanks, against the reaction wheels and gimbals; rocket thrust along the axis against the weight on the body; intakes facing the flow; the parts meeting the flow; landing legs, parts reaching below them and the slope it can stand on. Each line is marked OK / warning / bad.
  - a braking plan against heating (from / down to altitude, throttle of the rocket engines along the axis; kept in PluginData) and a second prediction with it: braking on the way down moves the landing point by hundreds of km (2026-10-18: 20 % throttle from 58 km brought wolf_cree_kerbin down 342 km short);
  - the check warns when the vessel has no crew and the game's plasma blackout is on (no control on the way down), and has a Hide button.
  - the prediction and the check take deployed solar panels and radiators as folded (as they are in the air): a sun-tracking KSPIE radiator made the prediction jump by tens of km in orbit and by 200 km when it folded at the top of the atmosphere;
  - deorbit autopilot ("Deorbit to the target"): a circular entry orbit just above the atmosphere, then the deorbit burn at the moment found by trying the fall (with the braking plan) so that it ends the chosen overshoot beyond the target, up to two periapsis trims, then tail first with the chosen roll to the top of the atmosphere, where the vessel goes back to the player with SAS on retrograde;
  - plane turns before the deorbit: when the target is off the orbit's track the window offers the ways with their price in m/s and the time to the landing — a turn on the entry orbit for landings within longer and longer waits (a pass whose landing point comes abeam the target, the plane turned a quarter orbit before it), and a turn at a raised apoapsis where the vessel is slow — and the player picks one; after each burn the pass is planned again and corrected until the target is within 1 km of the plane. A target within 10 km gets its small turn without asking;
  - led entry ("Lead the entry", on by default): from the top of the atmosphere tail first with the roll, no RCS, MechJeb's thrust limiters off; the rocket engines brake at the larger of the steady throttle that puts the predicted fall onto the target (solved every second) and a heat floor (from 70 % of the hottest part's limit up to full at 85 %), down to the braking plan's bottom (the fall aimed 10 km beyond the target, a margin for the final burn), then the heat floor alone until the vessel cools off or slows to 300 m/s; heat thresholds in the window (85 → 95 % by default);
  - led final ("Lead the final", on by default): above 150 m/s tail first, a late braking burn whose predicted stop is the target, the vertical speed held to a stopping profile; below 150 m/s thrust up tilted by up to 15° towards the target, 5 m/s at 50 m, 1 m/s at touchdown, legs out at 1 km; the air-breathers are lit at the start of the final and take over from the rockets once spooled (the rockets back on if one flames out or the thrust runs short), descending at most 50 m/s on them so there is thrust to steer with; after touchdown SAS holds the vessel upright; the entry now aims 20 km beyond the target to leave room for the braking burn. First test: down 1 m from the target at 1 m/s;
  - the window remembers the last point target and offers it back with one button (MechJeb does not keep it in the save);
  - the target is set in the window itself, as in MechJeb's landing guidance: latitude and longitude typed in (decimal degrees, south and west with a minus or a trailing S/W), a pick on the map, MechJeb's landing sites of the body (with the waypoints) and the own points in one drop-down, 10 m nudges north/south/west/east; the target line shows its altitude and biome, or that it is in the sea; the point target is kept with the vessel in the save and comes back on load (MechJeb itself forgets it);
  - air-breathers in the entry too: lit below an altitude set in the window for each body and kept in its landing profiles (0 = auto: where the air is as dense as on Kerbin at 40 km, and below Mach 8); a flameout counts only 1 s after the lighting and when it lasts 0.5 s;
  - landing engines in the profile: for each engine group (by symmetry, as in the ascent ranges) whether it runs in the vacuum part and/or the atmosphere part, with a propellant mode for each. Above the light-up altitude only the vacuum part runs, and the deorbit and the braking are planned on it; below it the atmosphere part lights (rockets or air-breathers), and the vacuum engines go off once it gives as much thrust. Nothing chosen: the autopilot's own split as before;
  - landing profiles per body (all the deorbit, entry, final and hover settings and the braking plan, shared by every save; a default for any body from its atmosphere) and own landing points per body (remember the target under a name, set it back from the target block);
  - optional hover on RCS before touchdown (a profile checkbox and height): the descent stops at the hover height, thrust straight up holds it, RCS moves the vessel over the target, then straight down;
  - over the target on the air-breathers the descent goes up to 100 m/s instead of 50;
  - the rockets go off for good once the air-breathers have run 3 s and give the thrust the rockets gave when they were lit; only a flameout brings them back (with all the air-breathers off), never an empty one; the air-breathers keep 2 % throttle while running; the autopilot does not start with a KSP Interstellar Extended engine nearly empty (an empty one locks the throttle of the whole vessel);
- Black box: a "land:" line with that prediction (and the one with the braking plan) every interval on a suborbital path or in the atmosphere, plus the drag now by the model, for comparing with the real drag on the "aero:" line.
- Docking autopilot: touchdown speed capped at 0.5 m/s instead of 1 (`DOCKING / TouchSpeedMax`). A 345 t vessel with strong RCS touched a Konstruction port at 0.95 m/s and bounced off at 0.45 m/s; the second try at 0.49 m/s latched.
- Safe automatic rendezvous: a waiting orbit that ends up "round" but with its near apsis at the target's height (a 6-minute circularization 11 km above the target ended at 605.5 x 627.7 km with the target at 605 km) is circularized once more at the apsis away from the target. Before, MechJeb's transfer from such an orbit cost 58 m/s instead of 4 and the autopilot stopped.
- The expected miss of a long circularization is estimated from two real flights instead of one (miss ≈ 0.0115 r (n T)^1.34): waiting orbits for burns of a few minutes are kept further from the target (about 33 km instead of 11 in the case above).

## 0.1.1 — 2026-10-17
- Safe automatic rendezvous, route from an eccentric orbit or one in another plane: besides circularizing at either apsis first, it now considers one burn at a node with the target's plane (at an apsis when the planes are close) that turns the plane and puts the opposite apsis at a waiting orbit next to the target, and takes the cheapest route unless it is much slower. From 3,000 x 93,400 km with planes 36° apart: 1,450 m/s instead of 2,615. Nodes are offered at any plane difference, since a few degrees left for the low orbit cost far more than turning them high up.
- From far away the transfer no longer goes straight onto the target when the braking there would be too long for one burn (more than 12% of the target's orbit, `BrakeMaxOrbitShare`): the route goes via a waiting orbit next to the target. The Hohmann transfer itself is checked before the burn, not after it.
- A waiting orbit is no closer to the target than 3 expected misses of the circularization burn that leads to it (`WaitingMissMargin`; a 12-minute burn of a weak engine ended 30 km off). If the orbit reached misses the waiting orbit anyway, a new one is chosen from the orbit reached.
- MechJeb's transfer solver is started both now and shortly before the transfer window; the cheaper transfer plus braking is taken (between close orbits the search from "now" alone gave 78 m/s instead of 22). A transfer far dearer than expected is refused before the burn.
- Tested from eccentric orbits with planes 5° and 36° apart, from a round orbit at 20,000 km and from 300 km, with a 1.8 m/s² nuclear engine and an 11.4 m/s² chemical one: 94–99 m from the target at 0.05 m/s every time, dV as planned.
- The window lists every route considered as radio buttons: the autopilot's choice is ticked and marked "recommended", ticking another one makes the autopilot fly that one instead.
- The "Flight recorder" window is now called "Black box" in English, so it no longer looks like MechJeb's own "Flight Recorder".
- The rendezvous and docking windows carry "(Geny)" in their names, so they are not taken for MechJeb's own Rendezvous / Docking Autopilot in MechJeb's window list.

## 0.1.0 — 2026-10-16
First public release.
- Warp guard: MechJeb does not raise on-rails time warp while any engine of the vessel still gives thrust, and waits 2 s after the last one goes silent; a negligible leftover throttle is set to zero, so KSP Interstellar Extended engines cannot carry it through the warp.
- Landing autopilot no longer coasts at 1x before a low-orbit deorbit burn (the vessel holding retrograde turns with the orbit, faster than MechJeb's warp threshold on low orbits of small bodies).
- "Rendezvous with offset" window: Hohmann transfer, course correction and velocity matching that keep a set distance (100 m by default) from the target; match planes at the nearest node; new orbit N km above or below the target's orbit.
- Safe automatic rendezvous in the same window: circularize, match planes, waiting orbit chosen by cost and time, safe Hohmann transfer, RCS mid-course correction and one simulated, throttle-trimmed braking burn that stops the offset distance from the target; each maneuver planned from the orbit actually reached.
- "Docking" window with a docking autopilot on RCS (start within 2250 m): far approach on MechJeb's intercept course, checkpoints at 100/50/20 m with coasting and time warp between them, final approach on SAS; start conditions, recommended speeds, both vessels aimed at each other.
- "RCS and reaction wheel check" window in the editor and in flight.
- Waypoints (custom, SCANsat, contract) as landing sites in MechJeb's landing guidance.
- MechJeb sees the real full thrust of KSP Interstellar Extended thermal nozzles at any throttle (it overestimated it at low throttle, and landings braked too late).
- Auto physics warp (off / x2 / x3 / x4) for every node MechJeb's node executor burns, under MechJeb's "Auto-warp" checkbox.
- "Flight recorder" window: status line and events to KSP.log for bug reports.
- English and Russian localization; tech tree unlocks in career/science; every feature can be switched off in Settings.cfg.
