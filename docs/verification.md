# Verification

`cargo test --release -p engine-sim` runs the physics tests, in `crates/engine-sim/tests/`. The
simulation is pure code with no audio device, so they run headless. They run the web app's own
engine presets, from `tests/fixtures/presets.json`. Each item below says what is checked and why it
matters.

The tests build as one test binary, `physics`, so they all share the machine's cores. A module's name
after `--`, as in `-- afterfire::`, runs that area alone. A check below that runs on every preset
runs on three, the LT6, the 3S-GTE and the 6CT: one naturally aspirated, one turbocharged and one
diesel. Two readouts in `tests/idle.rs` print how the speed settles and assert
nothing; `-- idle:: --ignored --nocapture` runs them.

- **Shock capturing.** [Sod's shock tube](glossary.md#sod-shock-tube) (a standard test: a tube with high pressure on one side
  and low on the other, suddenly opened) is compared to its exact solution. The result must
  converge as cells get finer, with **[zero overshoot](glossary.md#slope-limiter)** for all three limiters. This proves the
  gradient limiting works.
- **Nonlinear steepening.** A loud travelling wave must steepen (1.9x a sine wave after 0.8 m),
  while a quiet one stays a sine wave. Steepening must grow with both loudness and distance.
  This is measured in the middle half of a long duct so no reflection can reach it. A short
  burst in a closed tube does not work, because wall reflections create harmonics of their own
  at any loudness.
- **Cavity stability and [well-balancedness](glossary.md#well-balanced).** A duct with still air must stay still whatever
  its shape (maximum velocity under 1e-6 m/s). A cavity between two changes in pipe width must
  not start pumping by itself. Both guard the [predictor](glossary.md#muscl-hancock) details described in
  [Acoustics](acoustics.md#stability).
- **Wave speed.** A duct closed at one end and open at the other must resonate at odd multiples
  of `c/4L` (the [quarter-wave resonance](glossary.md#quarter-wave-resonance)). Also: halving the length doubles the lowest note, a chamber lowers the tuning,
  and hot gas raises it.
- **Conservation.** Mass and energy are conserved to 1e-9 in a sealed duct.
- **Open-end reflection.** High resonances must fade much faster than low ones. The implied
  reflection strength |R| must land within 0.1 of [Levine-Schwinger](glossary.md#levineschwinger) (the standard result for
  sound leaving an open pipe). A wider mouth must lose treble sooner. As a regression guard,
  the fade rate must not depend on the number of [CFL](glossary.md#cfl-condition) substeps (smaller solver steps inside one
  audio sample).
- **Cylinder integration.** Emptying the cylinder at constant outside pressure, where the exact
  answer is known, must converge as the timestep shrinks. No operating point from full throttle
  down to 0.1 may clamp the gas temperature. Exhaust gas flowing back in must arrive at port
  temperature. A free wind-down from full throttle to closed must stay clean. Tracking
  temperature instead of energy as the cylinder's state fails three of these.
- **Combustion.** The laminar flame speed must match the correlation at room conditions, rise
  with temperature, fall with pressure and leftover exhaust, and be zero outside the flammability
  limits. The burn duration must equal the reference at the reference state, lengthen with rpm by
  much less than a burn taking a fixed time would, and come out longer at part throttle and lean
  in the running engine. The advance map must retard the spark at low rpm and advance it at high
  rpm and part throttle. An inline four bogged down under load must pull away on full throttle.
  Lean mixtures must release less heat, rich ones no more than stoichiometric, and λ 2 must
  misfire. With the fuel cut, a shut throttle at 3200 rpm must leave no fuel in the manifold and
  fire no cycles, and opening the throttle must bring every cycle back.
- **Afterfire.**
  - Pockets: air alone, or fuel with no air, must never light, and neither must a pocket leaner
    than the lean limit. A charge in a cold header must wait there and light within milliseconds of
    hot gas reaching it. A pocket must wash out in proportion to the gas pushed in behind it. A burn
    must release its fuel's heating value, including heat the pipe takes late. Ignition must come
    at irregular moments, the same ones every run.
  - The pipe: heat released in the leading cells must all appear in the gas's energy, and no cell
    may take more than a quarter of its energy at once or pass 2600 K.
  - The running engine: the LT6's launch control and the LT2's rev limiter must pop. With the
    crackle map, a lift above 2500 rpm must pop, and more at full intensity. Without it, the fuel
    cut must leave the pipe silent. The map must fire the spark after top dead centre, skip between
    a fifth and a half of the cycles at full intensity, end within its window and re-arm when the
    throttle opens. Every preset held steady at part and full throttle, and rich, must never
    afterfire.
- **The diesel.**
  - The correlations: the ignition delay must be 0.3 to 1.2 ms in a running diesel's air at top dead
    centre, and shorten in hotter or denser air. The premixed share must grow with the delay, shrink
    with the fuel, and stay within 0 to 0.9.
  - The Cummins 6CT: its intake must carry no fuel, and with the pedal up its plenum must sit within
    5% of the atmosphere. On 30% pedal at 1500 rpm, past λ 2.5, every cycle must light, 2° to 15° after
    the injection. On 10% pedal much more of the fuel must burn premixed than on full. At 19:1 it must
    light sooner than at 14:1. Full pedal must never be richer than its smoke limit nor more than its
    full delivery, and off boost at 900 rpm the smoke limit must be what holds it. It must never
    afterfire. Free, on full pedal with no load, the governor must hold it between 2200 and 2500 rpm,
    within 60 rpm, with no limiter. With the pedal up above its idle it must get no fuel. Held at full
    pedal it must make within 10% of 920 N·m at 1500 rpm and 250 hp at 2200.
  - The clatter: the chamber must ring at `c alpha / (pi bore)`, near 3.2 kHz on its first mode in
    the 6CT's bore at 1000 K, as the square root of the temperature and inversely as the bore. Idling
    at 815 rpm the 6CT must make more than 5 times the 2–8 kHz sound it makes with its mechanical
    and turbo sound off, and its firings' clatter peaks must differ by more than 5%. Its casing's
    sound, averaged over 8192-sample windows, must stand less than 24 dB proud at its harmonics between
    200 and 1500 Hz, and have more than 25 dB less from 40 to 180 Hz than from 500 Hz to 4 kHz.
- **Intake runners.** Left on auto, a runner's bore must follow the valves and its length the rev
  limit, and set values must be used as given. On a 6.2 litre V8, the tuned runner must fill the
  cylinder to over 95% at its tuned speed. That must be more than 10 points above an 80 mm stub, and
  more than it fills either side of that speed. An 800 mm runner must make more torque than a 250 mm
  one at 3500 rpm and less at 6450.
- **The dyno, as the app runs it.** With each preset's exhaust seated on the engine as it is drawn, its
  plenum the size it is drawn, and the Dyno section's pull on auto, through the Wasm build: the LT2
  must make 490 to 500 hp above 6300 rpm and 465 to 475 lb·ft within 150 rpm of 5150, and the LT6 665
  to 680 hp above 8200. The simulation's own tests run the exhaust as compiled, which the drawing can
  reshape. The Superquadro Mono, whose crank speed swings by more than the hold's 100 rpm band within
  every cycle, must still hold at the start speed and pull to past 9200 rpm.
- **A smooth torque curve.** Held at each 400 rpm from 4400 to 8400, the LT6 at full throttle must
  fall by under 3% from one speed to the next on its way up to its peak, and rise by under 4% on its
  way down, so its runners' resonance does not build from one cycle to the next into dips and humps.
- **Variable valve timing.** On the LT6 its cam map must lift the torque at 4500 rpm by more than
  10%, and change nothing at 8400, where the map takes its high-speed settings. The cams must sit at rest at
  idle, move under load, and return to rest when the map is set to nothing.
- **Cam profile switching.** On the F20C at 3000 rpm, switching must make more than 20% more torque
  than its high-speed cam alone, and the same at 8000, where it is on that cam. It must switch at its
  switch speed, stay switched inside the 150 rpm below it, and switch back below that, and the valves
  must open to each lobe's own lift.
- **Two-stage intake.** On the LT6 just below its switch speed, the two-stage intake must
  make more than 0.3% more torque than its short runners alone, and the same at 8400, where it is on them. It must switch at its switch
  speed, stay switched inside the 150 rpm below it, switch back below that, and change the torque by
  less than 10% across the switch, with no solver recoveries.
- **Turbocharger.** On the RB26 preset, the boost must stay under 0.5 bar at 1500 rpm and hold within
  0.06 bar of its 0.7 bar target at 4000 and 6500 rpm, read over a tenth of a second as a gauge reads
  it, with the wastegate open at both. Opened
  from part throttle at 3500 rpm, it must take between 0.2 and 2.5 s to reach 90% of its boost. It must
  make within 10% of the real engine's 368 N·m at 4400 rpm, less friction, and between 280 and 350 PS
  at 6800. The 3S-GTE, four cylinders on one turbo, on its 0.7 bar must make within 10% of the Japanese
  engine's rated 304 N·m at 5000 rpm, once on boost, and 225 PS at 6000, the 1.5 EcoBoost Dragon, three
  on one turbo, on its 1.15 bar within 10% of the real engine's rated 290 N·m at 3000 rpm, once on boost,
  and 200 PS at 6000, the Mazda BPT, four on one small turbo, on its 0.5 bar within 10% of the real
  engine's rated 225 N·m at 4500 rpm and 178 hp at 6000, and the EA855 EVO, five on one
  turbo, on its 1.35 bar within 10% of the real engine's rated 480 N·m at 4500 rpm and 400 PS at 5850
  and 7000; with compressors too small for it, passing 0.12 kg/s each, it must make less power at 7900
  than at 7000, where they are at their choke. With
  the throttle shut on boost, an atmospheric blow-off valve must open and let the boost go without the
  compressor flow ever reversing; with none, the compressor must surge at between 5 and 60 cycles a
  second. A
  naturally aspirated engine must have no turbo, and taking the turbos out must leave no boost behind. The
  six must have two turbines, in its exhaust, passing the valves' flow within 3%, with the pressure at
  their inlets more than 0.2 bar above their outlets; the pressure past them must swing by less than 70%
  of what arrives; and there must be no solver recoveries. A single with its pipe drawn into a turbo must
  make boost, and a turbo with nothing attached must do nothing.
  The strongest tone of what the compressor radiates must be within 3% of its blade-pass frequency.
  On the six, left on the engine's settings, the two turbos must turn at one speed with one wastegate
  opening, without surging; its second given a bigger compressor, 0.22 kg/s, on the same boost, it must
  turn more than 10% slower than the first, their wastegates within 5% of each other, without surging;
  given 0.1 bar more boost, its wastegate must be at least 20% less open than the first's; with its
  blow-off valve taken off, lifting off on boost must open the first's past 90% and leave it shut. Giving a
  turbo its own settings must leave the gas in the pipes and the turbos' speed as they were.
- **Spark retard.** On the LT2 at 5150 rpm on a fixed spark, retarding it 10° from its best must cost
  2.5 to 6% of its torque, and 20° 12 to 22%, its burn more than 5° longer.
- **The 2GR.** It must make within 5% of the Evora's rated 350 N·m at 4700 rpm and 276 hp at 6400.
- **Knock.** The end gas's ignition delay must shorten as it is hotter or more compressed, and lengthen
  as the octane rises. On 98 RON the 2GR at 6400 rpm, the FA20D at 7000 and the LT6 at 8400, wide open,
  must be retarded less than 1°. The 2GR blown to 9 psi at 6000 rpm must be retarded more than 3° on
  98 RON, more than 2° further on 91, and less with direct injection; with its knock control off it must
  knock more than 100 times in half a second.
- **Positive-displacement blowers.** A Roots blower's work on each pocket must be `V (p_out - p_in)`, and
  a pocket shrunk to the outlet's pressure must take the isentropic work. A twin-screw must do less work
  than a Roots blower near its design boost and more far below it. On the same 9 psi a twin-screw's
  outlet must be more than 6 K cooler than a Roots blower's, taking less than 92% of its power. The Roots
  blower's outlet must be more than 1.15 times the isentropic temperature rise, and under twice it. Its
  delivery against 0.6 bar must be 85 to 97% of its sweep at 6000 rpm, and more than 10 points less at
  1500. The bypass valve must be fully open with the throttle below 20% and shut above 80%, closing
  smoothly between. On the LT4 the Roots blower's boost at 3200 rpm must be more than 70% of its boost at
  6400, where a centrifugal blower in its place makes less than half. The LT4 must make within 5% of
  881 N·m at 3600 rpm and within 8% of 650 hp at 6400, on 7.5 to 11 psi, the blower taking 40 to 120 hp,
  with no solver recoveries. On a 12% throttle at 2500 rpm the plenum must be more than 0.2 bar below
  the atmosphere, the blower taking under 3 hp. Run free, it must settle within 120 rpm of its idle. Its
  whine must be at eight pockets a turn of its rotors, standing out of the spectrum at 3000 and 5000 rpm.
  Switching blower kinds while it runs must keep the plenum's pressure finite and the output quiet.
  On the RB26's turbos, a Roots blower behind the throttle must lift the torque at 2000 rpm by more than
  20% and hold the manifold within 15% of the boost target at 3000 and 6800 rpm, the turbos' shafts
  under their limit. Ahead of the turbos it must lift their inlets more than 0.15 bar at 2000 rpm, for
  more than 20% more torque, and by 6800 rpm leave them within 0.05 bar of the atmosphere with the
  manifold within 15% of the target. With its clutch at 3500 rpm it must turn and take power at 2500
  rpm, and at 5000 be let go, taking nothing, its bypass more than 95% open. A turbo too small for the
  engine at 7900 rpm must reach its speed limit with its wastegate more than 20% open, held under the
  limit's top. Moving the blower ahead of the turbos and back while it runs must keep the plenum's
  pressure finite and the output quiet, the blower in one place or the other.
  A 1.74 L Roots blower's leak must be 60 to 70% past its end plates, 20 to 30% between its lobes and 5
  to 10% past its tips. At 13,045 rpm against a pressure ratio of 1.57 it must deliver within 7% of the
  0.40 kg/s Eaton's TVS1740 map shows, and at 12,000 to 18,000 rpm against 1.4 to 1.6 slip 2 to 15% of
  its sweep. The Evora 400 must make within 5% of its rated 400 bhp at 7000 rpm, on within 10% of
  8.41 psi, its bypass valve open. A Roots blower on the LT2 that makes over 6.5 psi by itself at 6000 rpm
  must, with boost control, be held within 8% of 5 psi, its valve open; at 1000 rpm, under the target,
  its valve must stay nearly shut. Drawing 60 °C air, the Evora 400's blower must move 82 to 95% of what it
  moves at 20 °C. With its torque limit of 409 N·m, the Evora 400 must hold within 3% of it at 3500, 5000
  and 7000 rpm, and make more than 480 N·m at 3500 without it. On the dyno's pull from 2000 rpm at 500 rpm a second,
  its peak torque must be within 5% of 409 N·m and its peak power within 5% of 400 bhp. On its launch,
  launch control holding it on the line first, its torque must stay within 10% of 409 N·m. It must reach
  60 mph in 3.9 to 4.25 s, about the 4.1 s Lotus claims.
  As drawn, a Roots blower's or a twin-screw's casing must take the plenum's place, with no plenum drawn
  apart from it. The case must reach over the plenum's top. Its housing must hold the whole of the
  plenum's section and every runner's start, down to the plenum's underside. The pulley must be on the front end plate, on the axis of the rotor it
  drives. The throttle body must be beside it on the rotors' axis, over the other rotor or further out,
  clear of the pulley's rim and inside the case's width. This holds for the LT4 and the Evora 400. The
  airbox and its tube must stay clear of the whole casting.
- **Placing turbos.** A turbo put down on an open pipe end must attach it and add nothing at its outlet,
  in a graph the solver accepts, the solver alone given a vent to the air at its outlet flange; the pipe
  must meet its inlet flange and a pipe drawn from its outlet start at its outlet flange, with no junction
  fitting drawn; its inlet must be offered to draw to, its outlet to draw from until a pipe is drawn from
  it, and its node not as a junction; tidying must leave its pipes as they are; taking it out must leave the
  pipe open again; moved, the pipe must follow it and still meet its inlet; and it must survive a link, with its own settings if it has them.
- **A T into a placed pipe.** A runner drawn into the side of a loose pipe must give the solver the half
  before the junction turned round, from the junction to its open end with its taper reversed, in a graph
  it accepts with two mouths, and the gas must reach both halves in the Wasm build.
- **A square T.** A runner drawn into the side of a wider loose pipe with Shift held must, its bend fitted,
  end on the pipe's axis arriving at right angles to it, at the pipe's bore, and keep that through a link;
  with the pipe's bore changed and the bend fitted again, it must end at the new bore, still square. Without
  Shift it must arrive along the pipe's flow, at the pipe's bore.
  Heard through the Wasm build it must make boost, with a pipe drawn from its outlet or
  without. The RB26, its exhaust compiled, must have one turbo with every cylinder through it. Turned a
  quarter turn about an axis, a turbo's outlet must turn by that, with its pipe still meeting its inlet.
- **Turbos a layout seats.** Switched to any layout of one or two banks, with headers or manifolds and
  one turbo or two, the engine must have one turbo for each bank, its outlet facing rearwards, halfway
  along the engine and out from its bank's ports the way they point, with every port of the bank piped
  straight into its inlet and meeting it. Each must be clear of the engine's outline, of every pipe but its
  own where they meet its flanges, and of the other turbo; and a turbo that has been put somewhere must be
  left there.
- **Pipes into a turbo.** A pipe fitted to a turbo's inlet must run straight in when the inlet is on
  its own line. Off to one side but facing the same way, it must be one smooth bend, an S, ending on the
  flange, leaving the way the pipe was going and meeting the flange square, with no two stations along
  it turning more than 3 degrees, and as long as the bend is. It must curve round to meet an inlet facing
  another way, and survive a link. Moving the turbo must fit only the bend again, leaving the pipe as
  drawn and the bend marked as not editable; moving it back must put the pipe back as it was; changing
  the pipe drawn up to it must bring the bend along; and taking the turbo out must take the bend with it.
- **Pipes drawn to join another.** A pipe joined onto another's open end must finish in one smooth bend,
  marked as not editable, that meets the junction and arrives along the pipe it joins; lengthening either
  pipe must bring the bend along; and taking it off again must take the bend with it.
- **Deleting.** A pipe in the middle must be deleted, what carried on from it left loose where it lay, or
  still fed where another pipe feeds its junction; a turbo whose outlet pipe has pipes after it must not be
  taken out, and a refused delete must change nothing; a pipe
  with nothing after it must still be deleted. Across every preset, deleting any junction or segment that
  is allowed must leave a graph the solver accepts, with no untouched pipe moving.
- **Diameters.** A pipe must taper in a straight line between its two ends, and one given only its inlet
  must be the same all the way along. A bend fitted to a pipe it joins must start at the bore the pipe
  before it ends at and end at the bore of the pipe it joins; a bend into a turbo must end at its inlet's
  bore, and the pipe leaving it start at its outlet's.
- **Loose pipes.** A loose pipe must be where it was put down, in a graph the app accepts, without the
  solver being given it, and must survive a link. Drawn into, it must stay where it was, be fed and given
  to the solver, and the pipe drawn into it must meet its start in a fitted bend.
- **Editing the exhaust while it runs.** Idling free, the F20C, the LT2 and the RB26, their tailpipe made
  5 mm longer, must rev no more than 30 rpm higher over the next second than the same engine left alone:
  the intake keeps its gas when only the exhaust is rebuilt. An edit the solver would build the same, the
  pipes' headings and a turbo's place changed as placing a loose pipe changes them, must leave the gas in
  the pipes as it was.
- **Turning a loose pipe round.** Drawn into at its far end, a loose pipe must lie exactly where it did,
  corner for corner, running the other way, with the same lengths and each bore swapped end for end; and
  attached there it must meet the pipe drawn into it with no pipe added.
- **Joining a pipe's end.** It must make a junction and nothing after it, fixed where the pipe ends; with
  a second pipe into it the app must accept it, and the solver must be given both pipes ending in open air
  until a pipe is drawn on from it, which must carry on the way the joined pipe was going.
- **Moving a junction.** Moved, a junction must be where it was put, the pipe leaving it must start
  there, and both pipes into it must meet it in fitted bends arriving along the pipe leaving; and it must
  survive a link.
- **Swinging a pipe.** Turned about where it starts, a pipe of three bent segments must end up exactly
  where turning it as one piece puts it, every segment keeping its length.
- **The triad.** It must read how far along an arrow the pointer is from any view but straight down
  the axis, land in a square's plane, accumulate a turn past half a revolution without wrapping, and
  still read a ring seen edge on. Its axes must turn with the part, a pipe segment's x running along it
  with its y as near up as it can be. A snapped turn must land on 15-degree steps from the engine's axes,
  squaring up a part set at an odd angle, and a snapped move on 5 mm steps.
- **Switching off.** Idling with the throttle shut, the F20C's manifold must be more than 50 kPa below
  the atmosphere, and switched off, back within 1.5 kPa of it less than 2.5 s after the crank stops.
- **The inlet tract.** On the F20C at 6000 rpm, the snorkel must draw between 0.8 and 1.2 litres a
  revolution, and the flow out of its mouth must stand at least 10 dB higher at the firing frequency
  than in the band above it. A longer snorkel must ring the tract at least 15% lower. The noise of the
  jet past the throttle must be centred at least 1.5 times higher at 5% throttle than wide open. A
  turbocharged engine must have no tract. On every preset, the intake must be heard from the mouth of
  the tract the view draws, in front of the engine, and the Wasm build's snapshot must carry one
  pressure for each of the tract's cells, and none on a turbocharged engine.
- **The cams.** Through the whole cycle, every overhead cam lobe on the F20C, the LT6 and the single
  must stay on its valve's bucket, and every lobe of the LT2's camshaft under its tappet, to 0.2 mm.
  With cam profile switching, each side of the F20C's heads must carry a high-speed lobe beside its two,
  and three finger rockers: below the switch speed the middle one swinging further than the other two at
  peak lift, its pin inside it, and above it all three moving as one, the pin out through them.
- **Where the sound comes from.** On every preset, the app must place every mouth the solver radiates
  from, by its duct, with the intake and casing; the default single's tailpipe must be at the end of
  its megaphone, out to the side, and the LT6's two within 0.25 m of each other in the middle. Through
  the Wasm build, a listener twice as far away must hear the engine half as loud.
- **The room's modes.** A click in a corner of the garage, heard in the opposite one, must ring at its
  first modes along its length, across it and up it, each within 0.6 Hz of `c / 2 L` and above the
  spectrum's middle. A source at the middle of its length must drive its first length mode less than a
  twentieth as hard as one at its end. A tunnel, a street and an underpass must have none. Idling in the
  garage, the 6CT's strongest harmonic between 50 and 200 Hz must stand more than 40 dB above the noise.
- **The casing's surfaces.** On every preset, the app must give one outer side and one head a bank on
  a vee or a boxer, and both sides and one head on an inline, each facing out of the engine, the heads
  above the deck, the oil pan under the crankcase and the front cover on the block's front end. A
  surface must be five times as loud ahead as behind and radiate, over every direction, the power of a
  source alike every way. Spread over its surfaces, the LT2's and the 6CT's casings must be within
  5 dB of their one place's level from the front, both sides, above and the rear. From the LT2's side,
  its casing's 1-2.5 kHz band must be at least 3 dB more of its sound against the front than it is from
  one place.
- **Headers.** On the LT6 at 8400 rpm, equal-length headers must fill the cylinder more than 1.5
  points past a manifold along the ports.
- **Port injection.** With the fuel cut, neither the manifold nor a runner may hold more than a
  hundredth of a stoichiometric charge's fuel.
- **Valves per cylinder.** The Subaru FA20D's torque at full throttle must hold from 3600 to 6200
  rpm on its four-valve head, and fall well away with one valve of each. It must make within 10% of the
  real engine's rated 205 N·m at 6500 rpm and 200 hp at 7000, and the Porsche Mezger 4.0 within 10% of
  its rated 460 N·m at 5750 and 500 PS at 8250. Each valve must open along its own stem
  in the 3D view, with two per side on a four-valve head.
- **Thermal.** The pipe wall must warm steadily and slowly from cold: two seconds must not get
  close to equilibrium. It must be cooler downstream than at the flange, sit between gas and
  outside air temperature, cool when airflow rises, and warm more slowly when thicker. Editing
  the geometry must keep the wall temperature rather than reset it.
- **Friction split.** Steady flow through the pipe must change by under 15% whether the
  acoustic damping coefficient is 0 or 150. A sound wave must still fade by more than 1 dB per
  pass, and at least 3x faster than the solver's own numerical loss. This checks that damping
  affects sound but not the steady flow.
- **Firing frequency.** At 1800, 3200 and 4800 rpm, every low spectral peak must be a multiple
  of `rpm/120`, and the half-order component must be missing. This confirms a four-stroke
  cycle.
- **Crank algebra.** `crank_at` computes piston position, both its derivatives and the
  cylinder volume from one sin/cos/sqrt. It must match the separate formulas to 12 decimal
  places over the whole cycle, including a connecting rod only just longer than the crank throw,
  and the piston the 3D view draws must sit where it says. Without this, the fast version (used by
  the physics) and the readable one (used by the renderer) could drift apart unnoticed.
- **Thermodynamics.** Mass is conserved with the valves shut. Peak compression pressure is below
  the ideal no-heat-loss ([isentropic](glossary.md#adiabatic-and-isentropic)) limit but within 15% of it. The [polytropic exponent](glossary.md#polytropic-exponent) (how
  pressure scales with volume during compression) is 1.28–1.36. [Choked flow](glossary.md#choked-flow) through a valve
  stops responding to the pressure downstream.
- **Robustness.** No pipe at all, a 10 mm stub, a 400 mm chamber, closed throttle, zero valve
  lift, valves that never close, 12,000 rpm and cold exhaust must all stay finite and within
  full scale.
- **Timbre.** The loudest [octave](glossary.md#octave) must be between 125 and 500 Hz. Energy must fall steadily from
  1 kHz upward. 4 kHz must be at least 14 dB below the peak. Turning throat noise from 0 to full
  must change 4 kHz by under 6 dB and leave 250 Hz alone. These catch an engine whose firing
  frequency and resonances are all correct but whose tonal balance is wrong.
- **Realism.** Consecutive cycles must differ by more than 24% [RMS](glossary.md#rms), and by 1.4x more with
  combustion scatter on than off. Scatter must grow as load falls. Crank speed must ripple
  within each cycle *and*, held at a set speed as a dynamometer holds it, keep that average
  speed to 1% at every throttle.
  Reciprocating inertia must add up to zero work over a cycle. The ground reflection must
  cancel at the frequencies the path-length difference predicts. Twice as far from the engine, the
  ear must hear it half as loud, to within 7.5%. Moving the ear mid-run must not step the output by
  more than 1.5 times as much from one sample to the next as the steady note does, so a turn of the
  view does not click. A mouth the sources do not place must still be heard. Cycle-to-cycle *correlation*
  is deliberately not used: it ignores amplitude, so turning scatter on only moves it
  0.991 → 0.967, where the RMS difference goes 14% → 28%.
- **The twin.** The firing interval must follow `360 + vAngle`, and the override must break
  that link. Both cylinders must fire, stay a fixed number of degrees apart over thousands of
  cycles, and report one snapshot entry each. An evenly firing twin must have almost no half
  order, an uneven one must have some, and 90° must have more than 45°. Through a shared
  collector, moving bank 1's timing must change bank 0's port pressure. Through separate pipes
  with a rigid crank, it must not, to 1e-6. The junction must pass a pulse from one primary
  into the other and into the collector, and conserve mass and energy to 1e-3. The Milwaukee-Eight
  121 must make within 10% of the real engine's rated 189 N·m at 3500 rpm and 115 hp at 5020, and its
  cam map must lift the torque at 1750 rpm by more than 2 N·m over the cam fixed at rest. The RC51
  must make within 15% of the real engine's rated 105 N·m at 8000 rpm and within 10% of its 133 hp at
  9500. The Triumph 1200 must make within 10% of the real engine's rated 112.5 N·m at 4250 rpm and
  103.5 hp at 7750. The Superquadro Mono must make within 10% of the real engine's rated 63 N·m at 8000 rpm and
  77.5 hp at 9750. Every engine preset must run clean, and switching layout or cylinder count mid-run
  must stay finite. A three with a manifold drawn by hand, three junctions a few centimetres apart along a pipe of one runner's bore, must
  rev to its limiter at 32 kHz with nothing diverging, no junction clamping, and no pipe left above three
  atmospheres: gas racing back into a junction faster than sound, from below the junction's pressure, must
  meet a shock rather than pour in without end, and a junction must fill the pipe after it no faster than
  sound, choked. Its note must be within 25% of the level at 48 kHz as it revs through the top half of its
  range.
- **The launch.** The Honda F20C in the S2000, with its own gears and weight, must slip the clutch off
  the line, pull through all six gears, and run 0–60 mph in 4 to 8 s and the quarter mile in 12 to 17 s,
  around the real car's 5.5 s and 14 s; it runs 5.6 s and 14.1 s at 100 mph. The clock must not start
  until the car has moved. A final drive 30% shorter must go into second at a road speed 30% lower, a
  three-speed must stop in third, and a gearbox without gears must not start. A 900 kg car with an LT2
  has far more torque than its tyres can take: traction control must get it to 60 quicker than spinning
  them, and no quicker than 2.4 s, what their grip allows. The engines from real cars must launch through
  those cars' gearboxes, the Milwaukee-Eight through the CVO Road Glide's six-speed, primary chain and
  belt to its overall ratios, the RC51, the Speed Twin 1200 and the Hypermotard 698 through their six-speeds, primary gears
  and chains, and the Skyline through all four wheels must be quicker to 60 than through the rear. The
  RS 3 must run 0–60 mph in 3.1 to 4.1 s, around the 3.6 s road tests time it at; it runs 3.5 s and the quarter mile in 11.7 s at 120 mph. The Fiesta ST must run 0–60 mph in 5.7 to 6.9 s,
  around the 6.5 s Ford gives it to 62; it runs 6.1 s and the quarter mile in 14.5 s at 99 mph. Through
  the rear wheels rather than the front it must be quicker to 60 by more than a tenth. The Mazdaspeed MX-5
  must run 0–60 mph in 5.6 to 7.2 s, around the 6.5–6.9 s road tests time it at; it runs 5.9 s and the
  quarter mile in 14.5 s at 97 mph, a few tenths quick, its turbo on boost a little sooner than the real
  one's. The Toyota 86 must
  run 0–60 mph in 5.8 to 7.2 s, around the 6.2–6.8 s road tests time the manual at; it runs 6.6 s and
  the quarter mile in 14.9 s at 95 mph. The GT3 RS 4.0 must run 0–60 mph in 3.2 to 4.4 s, around the
  3.5–4.0 s road tests time it at; it runs 3.7 s and the quarter mile in 11.8 s at 124 mph.

## The reference renders

The tests above check the physics. `tests/parity.rs` checks that the simulation computes exactly what
it computed before, down to the last bit of every sample. `tests/fixtures/scenarios.json` holds a
few dozen scenarios: every preset held at one operating point and idling free, every exhaust preset,
a throttle blip into the rev limiter and back onto the fuel cut, a launch through a cam switch,
edits to a running engine including a change of layout, a drawn exhaust, and another sample rate.
For each it holds the audio as a hash per 10 ms block, and every snapshot taken.

So a change meant to be a refactor or an optimisation is proven to be one, and a change meant to
alter the sound shows exactly where it does. When it is meant to, `PARITY_BLESS=1` writes the new
results into the fixture.

In the web app, `npm test` replays the same file through the Wasm build, through the same `Sim` the
AudioWorklet uses. That is what keeps the web app and the desktop app sounding the same: both builds
must produce these samples exactly. The rest of `npm test` covers the interface: the pipe editor, the
exhaust layout drawn in 3D, and the drawn engine.

## Against a recording

The tests check the physics piece by piece. To check the sound as a whole against a real engine, the
`compare` example holds a preset at one speed and throttle and sets its sound against a recording:

```
cargo run --release -p engine-sim --example compare -- \
    --preset F20C --rpm 6000 --throttle 1 \
    --reference s2000_6000.wav --ref-start 1.5 --ref-seconds 4
```

Both sounds are reduced to two views, each normalised so the recording's gain and distance drop out:

- **Engine orders.** The level of every half order up to 3 kHz, in dB against the firing order.
  This shows whether the right harmonics are there, and in the right balance.
- **Third-octave bands.** Band levels from 25 Hz to 16 kHz, in dB against their total. This shows
  the tonal balance, including broadband noise between the orders.

It also prints each sound's spectral tilt, in dB per octave from 100 Hz to 8 kHz, and its spectral
centroid, along with the RMS and mean absolute difference over each view. `--csv` writes the tables
and `--wav` writes the simulation's render.

The recording's speed is refined from `--rpm` by finding where the firing order's first eight
harmonics are strongest, within 7%, so a tachometer reading a few percent out does not misplace every
order. `--ref-rpm-fixed` turns this off.

### A dyno pull

With `--sweep`, the recording is a pull rather than a hold, and `--rpm` is its speed where the part
used starts:

```
cargo run --release -p engine-sim --example compare -- \
    --preset LT6 --sweep --rpm 2100 \
    --reference z06_dyno.wav --ref-start 36.3 --ref-seconds 10.6
```

The recording is cut into 0.17 s frames, and its speed is tracked from frame to frame: found within 7%
of `--rpm` in the first, then within 3% of the frame before, and median-filtered over five frames.
The speed it found is printed once a second, so it can be checked against a spectrogram. Seeded at the
wrong speed, it follows the wrong lines. The simulation is then pulled on its dyno over the same range
at the same average rate.

Each frame's orders are taken at its own speed, so frames pool by order. The two sounds are compared
over each band of speed, 500 rpm wide by default (`--bin`): each band's overall level against the
pull's mean, the RMS difference of its orders and of its third-octave bands, and its tilt and
centroid. Then they are compared over the whole pull, with the same tables as a hold.

Fed its own pull, rendered with `--wav`, as the recording, the simulation matches itself to 0.3 dB in
its orders and 0.1 dB in its bands. The tracked speed is within 0.2% of the crank's through the
middle of the pull and within 2% at its ends.

The recording must be WAV (PCM 16, 24 or 32-bit, or float) at any sample rate. Stereo is mixed to
mono. A useful recording is steady: a dyno or a held throttle at one speed for a few seconds, out of
the wind, with the speed and throttle written down. By default the simulated listener stands 1.5 m
from the middle of the tailpipes, 45 degrees off the car's rear axis, with the ear 1.2 m above the
ground, and the ground reflection puts notches in the spectrum that depend on those distances. So
place the microphone the same way, or put the simulation's ear where the microphone was with
`--listener x,y,z`, in metres in the drawn engine's frame: x across the crank, y up from it, z along
it, rearwards. A recording from inside the car has no counterpart in the simulation.

## Sources

- Shock tube: [Sod 1978](references.md#sod1978). Open-end reflection:
  [Levine and Schwinger 1948](references.md#levine1948). Pipe resonance:
  [Kinsler et al. 2000](references.md#kinsler2000).
- Thermodynamics, compression and choked valve flow: [Heywood 2018](references.md#heywood2018).
