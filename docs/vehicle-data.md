# Vehicle data

How Flywheel knows what each vehicle's engine and gearing are. Every car and bike drives from the
game's stock handling alone; an *entry* replaces the derived numbers with authored ones.

## Layers

For a vehicle model, each layer is over the one before, field by field:

1. **Derived** from the stock handling (`flywheel-drivetrain`'s `resolve`): ratios so that each gear
   tops out at its stock speed at the redline, an engine scaled to the stock first-gear pull, drag
   so that the stock top speed is a ceiling.
2. **Archetype**: a kind of vehicle (wheel size, final drive, optionally an engine).
3. **The vehicle's engine**, from the engine catalogue.
4. **The vehicle's own** ratios and wheel size.

An engine's `voice` names the preset of the gas sound model it is heard as (`muscle-v8`,
`boxer-four-turbo`, `semi-truck-diesel` and so on: the list is `GasPreset::all` in `flywheel-audio`),
and `litres` is its displacement. The preset takes the engine's `cylinders`, `idle_rpm`, `redline_rpm`
and whether it has a turbo, so a V6 can start from a V12's preset. Without `voice`, the preset is
chosen by the cylinder count; without `litres`, the preset's size is kept, scaled to the cylinders.
A diesel preset is always turbocharged. A test checks that every engine shipped names a preset and
is heard.

A `mass` entry (kg) sets the mass the simulation moves. Bikes use it: the game gives them 350 to
800 kg for its physics, and the game only takes the velocity change back, so the simulation can
use the bike and its rider.

An engine that gives a torque curve is used **as it is**: the vehicle pulls away as hard as that
engine does, not as hard as the stock game. The top speed stays a ceiling at the stock one unless
the entry gives a `top_speed` (km/h, on an archetype or a vehicle): the drag is then chosen so that
full throttle settles there, which is how a car goes faster than the game lets it. The gearing has
to reach it: the top gear's redline speed is the limit, so a fast car needs a tall enough top gear
(the supercars, the sport coupes and the sport bikes have an overdrive for it). Every built-in
archetype has a real-world figure, and the vehicles with a notable one (supercars, police cars,
trucks that are speed-limited, the rotaries) their own.

A `differential` (on an archetype or a vehicle) is the one of the driven axles: `open`, the
default, `limited_slip` or `locked`. It only matters where each wheel turns by itself, with the
[vehicle physics](vehicle-physics-plan.md) on. All-wheel drives have a limited slip one between
their axles.

## Engine braking and the pedal

With the throttle shut, an engine that has `litres` holds back with a mean pressure on its pistons
of 0.7 bar at rest rising by 1.5 bar to the redline, so its size decides and a turbo's extra torque
does not brake. Where an engine breathes as another size, `breathing_litres` says which (a turbo
goes by it too): the rotaries count as 2.6 litres. An engine without `litres` (the stock ones) holds back with a share of its
peak torque instead, 7 % at rest and 25 % at the redline.

A stopped engine also resists being turned over: pushing it past a compression takes five times
the torque of motoring it at rest. That is what holds a car stalled in gear on a slope.

`intake` is how the pedal becomes torque:

- `throttle` (petrol): a throttle plate. A small pedal is most of the torque at low revs and much
  less of it near the redline, and the manifold takes two crankshaft turns to fill (0.02 to 0.15 s).
- `fuel-metered` (diesel): the torque follows the pedal straight and at once.

Without it, a diesel vehicle gets `fuel-metered` and any other `throttle`; the shipped diesel
engines name theirs, so that they keep it in any vehicle.

## Turbos

An engine can have an `[engine.turbo]` table. Its `torque_curve` is then the torque at **full
boost**, the table gives the curve with none (`unboosted_curve`), and the pressure the turbo has
built blends the two. The turbo itself is worked out from its size:

| Key | What it is | Without it |
|---|---|---|
| `boost_bar` | the pressure at which the wastegate opens, bar | what the two curves imply: how much more torque the peak makes with boost |
| `wheel_mm` | the compressor wheel's diameter, mm: a bigger one is heavier, so slower to spin up, and flows more | 32 × (litres per turbo)^0.33 |
| `turbine_flow` | the turbine's size, kg/s of exhaust that doubles the pressure ahead of it: a smaller one comes in at lower revs | 0.07 per litre behind it for petrol, 0.015 for a diesel |
| `count` | how many turbos share the engine | 1 |

The shaft speeds up on what the turbine takes from the exhaust and slows on what the compressor
puts into the air and what the bearings lose. So the lag, the revs the boost comes in at, how much
a part throttle makes and how it falls on a lift-off are results, not numbers in the data:

- The exhaust carries more the faster the engine turns and the more it breathes, so there is little
  boost at low revs or on a small opening.
- An engine that drives nothing (neutral, the clutch down) sends the turbine 15 % as much, so a
  free rev makes little boost.
- Lifting off a petrol engine lets the pressure out through the blow-off valve while the shaft
  keeps turning, so it is back quickly after a shift. A diesel has no throttle plate: its pressure
  falls with the shaft, which the compressor soon slows.

The drivetrain's output has the boost (0 to 1), and the shaft speed in rpm (`turbo_rpm`, in the log
line) and as a share of the speed for full boost (the engine sound's whistle follows that one). The
HUD's gauge reads the pressure in bar.

Seven engines have a turbo. The petrol ones' `boost_bar` is the figure usually quoted for the engine
they follow (Subari 0.9, Nissen RB26 0.9, Ferrero 2.9 1.1, twin-turbo rotary 0.7); the truck
diesels' are estimates (1.5, 1.8, 2.5). Every wheel and turbine size was chosen to reproduce the lag
the engines had before the turbo was worked out this way; they are near real sizes, but none is a
real part's. The rotary's and the Ferrero's pairs run side by side: a sequential pair, which brings
the second turbo in later, is not modelled.

## Files

Built-in data is in `crates/flywheel-sa/data/` (`engines.toml`, `archetypes.toml`,
`vehicles.toml`) and is compiled into the plugin. The user's own files go in a `flywheel` folder
next to the game's exe: every `*.toml` in it, in name order. An engine or archetype with the same
`id`, or a vehicle with the same `model`, replaces the earlier one. A bad entry is skipped with a
warning in `FlywheelSA.log` and the rest still loads. The format is documented at the top of
`crates/flywheel-drivetrain/src/catalog.rs`; units are N·m, rpm, metres, kg·m².

An entry is keyed by the game's **model id** (400 to 611), which is what the plugin reads from the
running car. `name` is for the log.

## Checking the data

`cargo xtask report [name...|all]` prints, for every vehicle with an entry (or the ones named, or
all 160 stock cars and bikes), the engine, the peak torque, 0 to 100 km/h and top speed at full
throttle with an automatic, against the same vehicle derived from the stock handling alone. It
flags a 0 to 100 that is more than 1.6 times off the stock one. It reads `data/handling.cfg` and
`data/vehicles.ide` from `GTASA_DIR`; the stock figures it works out are good to about 1 %.

The report's run is a simple one (a flat road, a tyre grip cap, the automatic, whose converter
locks in the upper gears), so it is for comparing entries, not a measure of the game.

## What the entries are modelled on

The names in the files are fictional. The figures are indicative net torque curves for an engine
of that kind. The peak torque of 24 of the 28 engines was checked against published figures for the
real engine each stands in for (spec sites and wikis, not manufacturer sheets, and ratings differ by
market and by gross or net): most were within about 10 %, and five were corrected: the Lampone 5.7
(580 Nm @ 5200), the Porsh 3.6 (330 Nm @ 5000), the Bow-Tie 305 (350 Nm @ 2400, fuel-injected era),
the Bow-Tie 350 (peak 375 Nm moved to 3000 and the top end cut to the 1970s net rating of about
190 hp; a restore to about 215 hp was tried and reverted, since only the 190 hp figure has a
source and slower than stock is wanted) and the Tidy 1.6 (peak moved to 5200). The Navistan DT466 was moved from a low rating (870 Nm) to the
top published one (about 860 lb-ft at 1300 rpm and 300 hp at 2200 rpm). Batch 3 engines checked
against a published figure: the Kummins 15 (about 2240 Nm at 1200), the Bow-Tie 5.4 supercharged
(about 680 Nm at 3750 to 4500) and the Rotor 1.3 (216 Nm at 5500, 9000 rpm redline); the scooter's
3.8 Nm at 8000 is a typical 50 cc figure, not a checked one. Not checked: the Bow-Tie race 358 (an
estimate), the Rotor 1.3 twin-turbo (294 Nm from memory), the Honka 400 single (no source found) and
the Suzook 900 (no clear real engine; about 13 % above a 1993 CBR900RR). The Subari 2.0 turbo's
350 Nm sits between a US WRX (294 Nm) and a JDM STI (373 to 422 Nm). Only the peak and the
position of the peak were compared; the shape of each curve around it is still an estimate. The real-world pairings of the game's
cars come from fan wikis, which disagree, so most entries are filled in by the vehicle's role and
its stock performance (a mid-size family sedan, a 70s V8 coupe, a turbo sport coupe) and not by a
claimed model. Archetypes carry an engine and the ratios, so most vehicles are a few lines.

The first six, with a source in mind:

| Entry | Engine | After |
|---|---|---|
| Sabre | Bow-Tie Jet 396 V8 | a late-60s 6.5 L big-block V8, 4-speed manual ratios |
| Regina | Bulick 3800 V6 | a 3.8 L V6 of the 90s, 4-speed automatic ratios |
| Infernus | Lampone 5.7 V12 | an early-90s 5.7 L V12 supercar engine |
| Picador | Kummins 5.9 Turbodiesel I6 | a 5.9 L inline-6 turbodiesel pickup engine, 5-speed |
| Bus | Navistan DT466 Diesel I6 | a 7.6 L inline-6 truck diesel, 4-speed automatic |
| HPV1000 | Honka 1100 V4 | an 1100 cc V4 sport-touring bike engine |

Batch 2 adds about 60 more by archetype: American sedans and coupes (small-block V8s), family
sedans (a 3.8 L V6), compact hatchbacks (a 1.6 L four), turbo sport coupes (a 2.0 L turbo flat-four,
a twin-turbo six for the Elegy), four supercars, 4x4s and diesel pickups, and seven bikes.

Batch 3 fills in what a player meets in Los Santos, 70 more entries (138 of the 160 in all): the rest
of the sedans, sports cars and 4x4s, taxis, the limousine, the hearse, the police cars and the
other emergency vehicles, vans, step vans, box and flatbed trucks, the coach, the trucks that are
road trains (the tanker, the Linerunner, the Roadtrain) and the two scooters. New engines: a heavy
15 L diesel, a supercharged V8, a stock-car V8, a 1.3 L rotary (and a twin-turbo one), and a 50 cc
scooter. New archetypes: van, V6 pickup, medium truck, heavy truck, rotary coupe, stock racer, buggy
and scooter.

Left without an entry (22): the quad, the karts, the mowers, the farm, airport and construction
vehicles, the military vehicles, the monster trucks, the dune rider, the RC vehicles, the caddy and
the bicycles.

A vehicle with a top speed near 100 km/h in the stock game (the heavier trucks and vans) reports a
long or "never" 0 to 100 in the table. The drag is set so that the top speed is a ceiling at the
stock one, so a truck whose authored engine is weaker than the stock handling asks for creeps up
to that ceiling and takes long to cover its last few km/h. The scooters top out at 76 km/h, which
is a real 50 cc figure.
