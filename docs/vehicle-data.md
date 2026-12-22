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

The report's run is a simple one (a flat road, a tyre grip cap, the automatic's converter that
never locks), so it is for comparing entries, not a measure of the game.

## What the entries are modelled on

The names in the files are fictional. The figures are indicative net torque curves for an engine
of that kind, from memory and not checked against a source. The real-world pairings of the game's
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
