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

A `mass` entry (kg) sets the mass the simulation moves. Bikes use it: the game gives them 350 to
800 kg for its physics, and the game only takes the velocity change back, so the simulation can
use the bike and its rider.

An engine that gives a torque curve is used **as it is**: the vehicle pulls away as hard as that
engine does, not as hard as the stock game. The top speed stays a ceiling at the stock one.

## Turbos

An engine can have an `[engine.turbo]` table. Its `torque_curve` is then the torque at **full
boost**, and the table gives the curve with none (`unboosted_curve`), the engine speeds where boost
starts to build and where it is full (`boost_rpm`), and three time constants: `spool_time` for
boost building (at the full-boost speed; up to three times slower below it, because there is less
exhaust flow), `release_time` for it falling with the throttle open, and `vent_time` for it falling
with the throttle closed (the blow-off valve).

Boost is a level from 0 to 1 that blends the two curves. Its target is the throttle times a smooth
rise with engine speed times a smooth rise with engine load, so a part throttle gives less boost,
the engine has to be turning for the boost to come, and it has to be pushing something. Load is the
share of the engine's torque that the clutch passes to the wheels: a free-revving engine in
neutral, or one cut off by the clutch during a shift, has none, so the boost falls even with the
pedal down. The two loads where boost starts and is full are `boost_load` (default `[0.1, 0.5]`):
a small turbo reaches full boost at a low load, a big one needs the engine pushed harder. It then follows the target with those delays: floored at 2500 rpm in a high gear
there is little to start with, and the torque arrives as the revs climb. The level is in the
drivetrain's output (`boost`) and in the log line, for the engine sound to use later.

Three engines have one so far: the Subari 2.0 (a moderate lag), the Nissen RB26 (twin turbos,
quick) and the Ferrero 2.9 (big turbos, a long lag and then all at once).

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
of that kind. The peak torque of 21 of the 22 engines was checked against published figures for the
real engine each stands in for (spec sites and wikis, not manufacturer sheets, and ratings differ by
market and by gross or net): most were within about 10 %, and five were corrected: the Lampone 5.7
(580 Nm @ 5200), the Porsh 3.6 (330 Nm @ 5000), the Bow-Tie 305 (350 Nm @ 2400, fuel-injected era),
the Bow-Tie 350 (peak 375 Nm moved to 3000 and the top end cut to the 1970s net rating of about
190 hp; a restore to about 215 hp was tried and reverted, since only the 190 hp figure has a
source and slower than stock is wanted) and the Tidy 1.6 (peak moved to 5200). Not checked: the Honka 400 single (no source found) and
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
