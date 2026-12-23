//! The running engine: its gas, its pipes and everything that turns with it.

use core::f64::consts::PI;

use super::{
    DT, GAM, PATM, RGAS, SR,
    biquad::Biquad,
    clamp,
    cylinder::Cylinder,
    exhaust::{Bank, Header},
    gas_spec::GasSpec,
    lowpass_coefficient,
    one_pole::OnePole,
    pipe::{Pipe, PipeShape},
    rng::Rng,
    valve::{ValveGas, valve_flow},
};

/// Speed of sound, m/s, and density in the exhaust and in the intake.
const EXHAUST_SPEED: f64 = 575.0;
const EXHAUST_DENSITY: f64 = 0.40;
const INTAKE_SPEED: f64 = 345.0;
const INTAKE_DENSITY: f64 = 1.19;

/// What one step of the simulation is heard as.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Signals {
    pub(crate) left: f64,
    pub(crate) right: f64,
    pub(crate) intake: f64,
    pub(crate) mechanical: f64,
}

#[derive(Debug)]
pub(crate) struct GasCore {
    pub(crate) spec: GasSpec,
    pub(crate) rng: Rng,
    cylinders: Vec<Cylinder>,
    pub(crate) headers: Vec<Header>,
    pub(crate) banks: Vec<Bank>,
    pub(crate) duct: Pipe,
    pub(crate) duct_tip: OnePole,
    pub(crate) intake_noise: OnePole,

    // Geometry: m3, m and m2.
    pub(crate) swept: f64,
    pub(crate) clearance: f64,
    pub(crate) crank_radius: f64,
    pub(crate) rod: f64,
    pub(crate) piston_area: f64,
    pub(crate) exhaust_area: f64,
    pub(crate) intake_area: f64,
    pub(crate) throttle_area: f64,
    pub(crate) plenum_volume: f64,

    // Turned from outside.
    /// Crank speed, rad/s.
    pub(crate) omega: f64,
    /// Where the pedal is being pushed to, 0 to 1.
    pub(crate) pedal_target: f64,
    /// The boost the game says its turbo makes, 0 to 1.
    pub(crate) given_boost: f64,
    /// And how fast its shaft turns, as a share of the speed that makes full boost.
    pub(crate) given_shaft: f64,
    pub(crate) ignition: bool,
    pub(crate) cranking: bool,
    pub(crate) limiting: bool,
    /// The gear engaged, 0 for none.
    pub(crate) gear: u8,
    /// The car's speed, m/s.
    pub(crate) speed: f64,

    /// Crank angle, degrees into the cycle.
    pub(crate) theta: f64,
    pub(crate) pedal: f64,
    pub(crate) throttle: f64,
    pub(crate) pedal_filtered: f64,
    pub(crate) idle_trim: f64,
    pub(crate) idle_air: f64,
    pub(crate) idle_spark: f64,
    pub(crate) rate: f64,
    pub(crate) last_rpm: f64,
    pub(crate) plenum: f64,
    pub(crate) boost: f64,
    pub(crate) turbo: f64,
    pub(crate) exhaust_mass_flow: f64,
    pub(crate) full_exhaust_flow: f64,
    pub(crate) runner_flow: f64,
    torque: f64,
    knock: f64,
    /// How hot the exhaust is, 0 to 1.
    pub(crate) warmth: f64,
    pub(crate) net_torque: f64,
    pub(crate) peak_torque: f64,
    pub(crate) fuel_cut: f64,
    pub(crate) overrun: bool,
    pub(crate) spark: bool,
    /// Held at full load to set the levels.
    pub(crate) calibrating: bool,
    pub(crate) open_rate: f64,
    pub(crate) close_rate: f64,

    // Turbo, supercharger, propeller.
    pub(crate) relief_time: f64,
    pub(crate) relief_strength: f64,
    pub(crate) relief_phase: f64,
    pub(crate) throttle_before: f64,
    pub(crate) wobble: f64,
    pub(crate) turbo_phase: f64,
    pub(crate) blower_phase: f64,
    pub(crate) prop_phase: f64,
    pub(crate) whistle_filter: OnePole,
    pub(crate) relief_low: OnePole,
    pub(crate) relief_high: OnePole,
    pub(crate) prop_low: OnePole,
    pub(crate) prop_high: OnePole,

    // Loose flap.
    pub(crate) push: f64,
    pub(crate) gut: f64,
    pub(crate) tank: f64,
    pub(crate) flap_at: f64,
    pub(crate) flap_speed: f64,
    pub(crate) flow_before: f64,
    pub(crate) leak: f64,
    pub(crate) grip: f64,
    pub(crate) sway: OnePole,
    pub(crate) soft: OnePole,
    pub(crate) wet: OnePole,
    pub(crate) cheeks: Biquad,

    // Valve train, block, starter and gears.
    pub(crate) block: [Biquad; 3],
    pub(crate) tick: f64,
    pub(crate) tick_filter: OnePole,
    pub(crate) knock_filter: OnePole,
    pub(crate) block_filter: OnePole,
    pub(crate) clunk: f64,
    pub(crate) starter_phase: f64,
    pub(crate) gear_phase: f64,
    /// Crank radians per metre in top gear.
    pub(crate) top_gear: f64,

    exhaust_gain: f64,
    intake_gain: f64,
    pub(crate) mechanical_gain: f64,
}

impl GasCore {
    /// An engine at rest, with its microphones set to the same level.
    pub(crate) fn new(spec: GasSpec) -> Self {
        let mut core = Self::build(spec);
        core.calibrate();
        core
    }

    pub(crate) fn rpm(&self) -> f64 {
        self.omega * 60.0 / (2.0 * PI)
    }

    fn build(spec: GasSpec) -> Self {
        let cycle = spec.cycle;
        let n = spec.cylinders.len().max(1);
        let swept = cycle.swept(spec.litres, n);
        let bore = (4.0 * swept * spec.bore_stroke / PI).cbrt();
        let piston_area = PI * bore * bore / 4.0;
        let crank_radius = swept / piston_area / 2.0;
        let breathers = cycle.breathers(n).max(1) as f64;
        // Few cylinders share a throttle poorly (their intake strokes do not overlap), so it
        // must be larger.
        let throttle_area = 0.085
            * piston_area
            * breathers
            * spec.breath
            * (4.0 / breathers).max(1.0).powf(0.7)
            * cycle.throttle_scale();

        let shown = spec.litres * cycle.displacement_factor();
        let per_cycle = cycle.power_per_cycle();
        let peak_torque = 95.0 * shown * per_cycle * (1.0 + 0.8 * spec.boost_bar);
        let full_exhaust_flow = shown * 1e-3 * per_cycle * 1.1 * spec.redline / 120.0 * 0.42;
        let top_gear = spec.redline * 2.0 * PI / 60.0 / (spec.vmax / 3.6);
        let block = [
            Biquad::bandpass(spec.block[0], 2.2, SR),
            Biquad::bandpass(spec.block[1], 3.0, SR),
            Biquad::bandpass(spec.block[2], 3.0, SR),
        ];
        let duct = Pipe::new(PipeShape {
            length: spec.duct_length,
            area: throttle_area * 1.7,
            speed: INTAKE_SPEED,
            density: INTAKE_DENSITY,
            loss_cutoff: 7000.0,
            gain: 0.97,
            steepness: 0.0,
        });
        let duct_tip = OnePole::new(
            clamp(
                0.18 * INTAKE_SPEED / (throttle_area * 1.7 / PI).sqrt(),
                500.0,
                6000.0,
            ),
            SR,
        );
        let close_rate = lowpass_coefficient(if spec.shift_time < 0.1 { 18.0 } else { 11.0 }, SR);

        let mut core = Self {
            rng: Rng::default(),
            cylinders: Vec::with_capacity(n),
            headers: Vec::new(),
            banks: Vec::new(),
            duct,
            duct_tip,
            intake_noise: OnePole::new(3500.0, SR),
            swept,
            clearance: swept / (spec.compression - 1.0),
            crank_radius,
            rod: crank_radius * 2.0 * spec.rod_ratio,
            piston_area,
            exhaust_area: 0.120 * piston_area * spec.breath,
            intake_area: 0.155 * piston_area * spec.breath,
            throttle_area,
            plenum_volume: spec.plenum * 1e-3,
            omega: 0.0,
            pedal_target: 0.0,
            given_boost: 0.0,
            given_shaft: 0.0,
            ignition: false,
            cranking: false,
            limiting: false,
            gear: 0,
            speed: 0.0,
            theta: 0.0,
            pedal: 0.0,
            throttle: 0.0,
            pedal_filtered: 0.0,
            idle_trim: 0.02,
            idle_air: 0.0,
            idle_spark: 1.0,
            rate: 0.0,
            last_rpm: 0.0,
            plenum: PATM,
            boost: 0.0,
            turbo: 0.0,
            exhaust_mass_flow: 0.0,
            full_exhaust_flow,
            runner_flow: 0.0,
            torque: 0.0,
            knock: 0.0,
            warmth: 0.4,
            net_torque: 0.0,
            peak_torque,
            fuel_cut: 0.0,
            overrun: false,
            spark: false,
            calibrating: false,
            open_rate: lowpass_coefficient(25.0, SR),
            close_rate,
            relief_time: 0.0,
            relief_strength: 0.0,
            relief_phase: 0.0,
            throttle_before: 0.0,
            wobble: 0.0,
            turbo_phase: 0.0,
            blower_phase: 0.0,
            prop_phase: 0.0,
            whistle_filter: OnePole::new(9000.0, SR),
            relief_low: OnePole::new(5200.0, SR),
            relief_high: OnePole::new(900.0, SR),
            prop_low: OnePole::new(700.0, SR),
            prop_high: OnePole::new(60.0, SR),
            push: 0.0,
            gut: 0.0,
            tank: 1.0,
            flap_at: -1.0,
            flap_speed: 0.0,
            flow_before: 0.0,
            leak: 0.0,
            grip: 1.0,
            sway: OnePole::new(2.5, SR),
            soft: OnePole::new(2600.0, SR),
            wet: OnePole::new(3500.0, SR),
            cheeks: Biquad::bandpass(250.0, 1.1, SR),
            block,
            tick: 0.0,
            tick_filter: OnePole::new(5500.0, SR),
            knock_filter: OnePole::new(700.0, SR),
            block_filter: OnePole::new(9000.0, SR),
            clunk: 0.0,
            starter_phase: 0.0,
            gear_phase: 0.0,
            top_gear,
            exhaust_gain: 1.0,
            intake_gain: 1.0,
            mechanical_gain: 1.0,
            spec,
        };
        core.plumb();
        core
    }

    /// Makes the cylinders and the pipes.
    fn plumb(&mut self) {
        let spec = self.spec.clone();
        let bank_count = spec.cylinders.iter().map(|c| c.bank + 1).max().unwrap_or(1);
        self.banks = vec![Bank::default(); bank_count];
        let header_area = PI * spec.header_diameter * spec.header_diameter / 4.0;
        for cylinder in &spec.cylinders {
            let mut c = Cylinder {
                fire_degrees: cylinder.fire_degrees,
                bank: cylinder.bank,
                ..Cylinder::default()
            };
            c.trim = 1.0 + 0.012 * self.rng.bi();
            c.v = spec.cycle.volume(self, 0.0);
            c.m = PATM * c.v / (RGAS * 400.0);
            c.runner = Pipe::new(PipeShape {
                length: spec.runner_length * (1.0 + 0.008 * self.rng.bi()),
                area: 0.28 * self.piston_area * spec.breath,
                speed: INTAKE_SPEED,
                density: INTAKE_DENSITY,
                loss_cutoff: 6500.0,
                // No broadband loss: it would act as an air leak.
                gain: 1.0,
                steepness: 0.0,
            });
            let header = cylinder.header.unwrap_or(self.headers.len());
            if header >= self.headers.len() {
                self.headers.resize_with(header + 1, Header::default);
                self.headers[header].pipe = Pipe::new(PipeShape {
                    length: cylinder.header_length * (1.0 + 0.004 * self.rng.bi()),
                    area: header_area,
                    speed: EXHAUST_SPEED * 1.06,
                    density: EXHAUST_DENSITY,
                    loss_cutoff: 14_000.0,
                    gain: 0.985,
                    steepness: spec.steepness,
                });
                self.banks[cylinder.bank].headers.push(header);
            }
            c.header = header;
            self.cylinders.push(c);
        }
        for (b, bank) in self.banks.iter_mut().enumerate() {
            for p in &spec.exhaust {
                bank.pipes.push(Pipe::new(PipeShape {
                    // Small left and right differences keep the two tips from sounding cloned.
                    length: p.length * (1.0 + 0.035 * b as f64 / bank_count as f64),
                    area: PI * p.diameter * p.diameter / 4.0,
                    speed: EXHAUST_SPEED * 0.95,
                    density: EXHAUST_DENSITY,
                    loss_cutoff: p.loss_cutoff,
                    gain: p.gain,
                    steepness: spec.steepness,
                }));
            }
            let tip_radius = spec.exhaust.last().map_or(0.03, |p| p.diameter / 2.0);
            bank.tip = OnePole::new(clamp(0.18 * EXHAUST_SPEED / tip_radius, 800.0, 9000.0), SR);
            bank.noise_high = OnePole::new(3200.0, SR);
            bank.noise_low = OnePole::new(260.0, SR);
            bank.air = OnePole::new(spec.air_cutoff, SR);
            let pan = if bank_count == 1 {
                0.0
            } else {
                (2.0 * b as f64 / (bank_count - 1) as f64 - 1.0) * 0.55
            };
            bank.pan = (
                ((pan + 1.0) * PI / 4.0).cos(),
                ((pan + 1.0) * PI / 4.0).sin(),
            );
        }
    }

    /// Runs a copy on a virtual dyno for a moment and sets each microphone to the same level,
    /// so that the levels mean the same thing for every engine.
    fn calibrate(&mut self) {
        let mut spec = self.spec.clone();
        spec.ex_level = 1.0;
        spec.in_level = 1.0;
        spec.mech_level = 1.0;
        let mut t = Self::build(spec);
        t.ignition = true;
        t.calibrating = true;
        t.pedal_target = 1.0;
        t.pedal = 1.0;
        t.given_boost = 1.0;
        t.given_shaft = 1.0;
        t.warmth = 1.0;
        t.turbo = 1.0;
        t.omega = self.spec.redline * 0.7 * 2.0 * PI / 60.0;
        let (mut exhaust, mut intake, mut mechanical) = (0.0, 0.0, 0.0);
        let mut counted = 0_u32;
        let mut high = [OnePole::new(35.0, SR); 3];
        let warm = (SR * 0.45) as usize;
        let total = (SR * 0.85) as usize;
        for step in 0..total {
            let s = t.step();
            let left = high[0].hp(s.left);
            let right = high[1].hp(s.right);
            let inlet = high[2].hp(s.intake);
            if step > warm {
                exhaust += left * left + right * right;
                intake += inlet * inlet;
                mechanical += s.mechanical * s.mechanical;
                counted += 1;
            }
        }
        let gain = |energy: f64| 1.0 / (energy / f64::from(counted) + 1e-12).sqrt();
        self.exhaust_gain = gain(exhaust);
        self.intake_gain = gain(intake);
        self.mechanical_gain = gain(mechanical);
    }

    /// One step of [`DT`](super::DT).
    pub(crate) fn step(&mut self) -> Signals {
        self.pedals();
        self.controls();
        // Crank radians this step.
        let turned = self.omega * DT;
        self.theta += turned * (180.0 / PI);
        let cycle = self.spec.cycle;
        if self.theta >= cycle.degrees() {
            self.theta -= cycle.degrees();
        }

        let gas_speed = 0.86 + 0.18 * self.warmth;
        for header in &mut self.headers {
            header.pipe.arrive(gas_speed);
            header.flow = 0.0;
        }
        for bank in &mut self.banks {
            for pipe in &mut bank.pipes {
                pipe.arrive(gas_speed);
            }
        }

        self.torque = 0.0;
        self.knock = 0.0;
        self.runner_flow = 0.0;
        let mut cylinders = core::mem::take(&mut self.cylinders);
        for cylinder in &mut cylinders {
            cycle.step(self, cylinder, turned);
        }
        self.cylinders = cylinders;

        let mut intake = self.step_intake();
        let mut exhaust = self.step_exhaust();
        let extra = self.spec.extra;
        extra.replace_exhaust(self, &mut exhaust);
        self.step_crank();
        let mechanical = self.step_mechanical(self.knock);

        exhaust.0 *= self.exhaust_gain * self.spec.ex_level;
        exhaust.1 *= self.exhaust_gain * self.spec.ex_level;
        intake *= self.intake_gain * self.spec.in_level;
        if !self.calibrating {
            let aspiration = self.spec.aspiration;
            intake += aspiration.sound(self);
        }
        extra.add(self, &mut exhaust);
        Signals {
            left: exhaust.0,
            right: exhaust.1,
            intake,
            mechanical,
        }
    }

    /// The torque left after friction. Only the idle governor wants it: the game turns the crank.
    fn step_crank(&mut self) {
        let cycle = self.spec.cycle;
        let n = self.rpm() / self.spec.redline;
        let litres = self.spec.litres * 1e-3 * cycle.displacement_factor();
        let friction = (0.55 + 0.45 * n + 0.75 * n * n) * 1e5 * self.spec.friction;
        let radians = cycle.friction_radians();
        let drag =
            friction * litres / radians + self.spec.aspiration.drag(self.boost, litres, radians);
        let torque = self.torque
            - if self.omega > 0.5 {
                drag
            } else {
                drag * self.omega * 2.0
            };
        self.net_torque += (torque - self.net_torque) * DT * 14.0;
    }

    /// Crank degrees since the cylinder fired, on the scale of a four-stroke.
    pub(crate) fn phase_of(&self, c: &Cylinder) -> f64 {
        let mut since = self.theta - c.fire_degrees;
        if since < 0.0 {
            since += self.spec.cycle.degrees();
        }
        since * self.spec.cycle.scale()
    }

    pub(crate) fn arm(&mut self, c: &mut Cylinder) {
        let combustion = self.spec.combustion;
        combustion.arm(self, c);
    }

    /// The gas of a four-stroke or rotary cylinder, `phase` 0 to 720 and `at` -360 to 360
    /// degrees from firing.
    pub(crate) fn four_stroke_gas(&mut self, c: &mut Cylinder, phase: f64, at: f64, turned: f64) {
        let cycle = self.spec.cycle;
        let volume = cycle.volume(self, phase);
        self.compress(c, volume, at, turned, PATM);
        let area = self.exhaust_area * cycle.opening(phase, self.spec.evo, self.spec.evc);
        self.exhaust_flow(c, area);

        c.runner.arrive(1.0);
        let mut up = 0.0;
        let area = self.intake_area * cycle.opening(phase, self.spec.ivo, self.spec.ivc);
        if area > 1e-9 {
            let (flow, into) = valve_flow(
                ValveGas {
                    pressure: c.p,
                    temperature: c.t,
                    volume: c.v,
                    pipe_pressure: PATM + 2.0 * c.runner.out_near,
                    pipe_temperature: 315.0,
                    pipe_impedance: c.runner.z,
                },
                area,
            );
            up = into;
            self.intake_mass(c, flow);
        }
        self.finish_runner(c, up);
    }

    /// The share of the charge's heat that comes out at `at` degrees from firing.
    fn burn_heat(&self, c: &mut Cylinder, at: f64) -> f64 {
        if !c.burning || at < c.burn_start {
            return 0.0;
        }
        let u = (at - c.burn_start) / c.burn_degrees;
        let out = if u >= 1.0 {
            c.burning = false;
            1.0
        } else {
            self.spec.combustion.burnt(u, self.throttle)
        };
        let heat = c.heat * (out - c.burnt_share).max(0.0);
        c.burnt_share = c.burnt_share.max(out);
        heat
    }

    /// Compression and expansion, heat release, wall losses and crank torque.
    pub(crate) fn compress(
        &mut self,
        c: &mut Cylinder,
        volume: f64,
        at: f64,
        turned: f64,
        under: f64,
    ) {
        let before = c.p;
        let r = (volume - c.v) / volume;
        c.p *= 1.0 - GAM * r + 0.5 * GAM * (GAM - 1.0) * r * r;
        let mut heat = self.burn_heat(c, at);
        c.t = c.p * volume / (c.m * RGAS);
        let wall = 1500.0 * self.piston_area * (0.25 + c.p * 4e-7) * (0.4 + self.omega * 2.2e-3);
        heat -= wall * (c.t - 460.0) * DT * 2.2;
        c.p += (GAM - 1.0) * heat / volume;
        if c.p < 3000.0 {
            c.p = 3000.0;
        }
        if turned > 1e-7 {
            self.torque += (0.5 * (before + c.p) - under) * (volume - c.v) / turned;
        }
        self.knock += c.p - before;
        c.v = volume;
    }

    pub(crate) fn exhaust_flow(&mut self, c: &mut Cylinder, area: f64) {
        if area <= 1e-9 {
            c.exhaust_flow = 0.0;
            return;
        }
        let header = &self.headers[c.header];
        let (flow, into) = valve_flow(
            ValveGas {
                pressure: c.p,
                temperature: c.t,
                volume: c.v,
                pipe_pressure: PATM
                    + 2.0 * header.pipe.out_near
                    + header.pipe.z * (header.last_flow - c.exhaust_flow),
                pipe_temperature: 850.0,
                pipe_impedance: header.pipe.z,
            },
            area,
        );
        self.move_mass(c, flow, 850.0, 0.0);
        // Turbulent jet at the valve.
        let into = into * (1.0 + 0.04 * self.spec.exhaust_noise * self.rng.bi());
        c.exhaust_flow = into;
        self.headers[c.header].flow += into;
        self.exhaust_mass_flow += flow.max(0.0) * DT * 6.0;
    }

    /// Moves mass across a cylinder's boundary (`flow` above 0 leaves). `fresh` is the share of
    /// incoming gas that can burn.
    fn move_mass(&mut self, c: &mut Cylinder, flow: f64, temperature: f64, fresh: f64) {
        let mass = flow * DT;
        if mass >= 0.0 {
            let share = (mass / c.m).min(0.5);
            c.p -= GAM * RGAS * c.t * mass / c.v;
            let lost = self.spec.cycle.lost_charge();
            c.m *= 1.0 - share;
            c.fresh = (c.fresh * (1.0 - share * lost)).min(c.m * 0.97);
        } else {
            c.p -= GAM * RGAS * temperature * mass / c.v;
            c.m -= mass;
            c.fresh -= mass * fresh;
        }
        c.p = c.p.max(3000.0);
        c.t = c.p * c.v / (c.m * RGAS);
    }

    pub(crate) fn intake_mass(&mut self, c: &mut Cylinder, flow: f64) {
        if flow >= 0.0 {
            c.back += flow * DT * (1.0 - c.fresh / c.m);
            self.move_mass(c, flow, 315.0, 1.0);
        } else {
            // It breathes its own exhaust again first.
            let burnt = c.back.min(-flow * DT);
            c.back -= burnt;
            let share = burnt / (-flow * DT).max(1e-12);
            self.move_mass(c, flow, 315.0 + 250.0 * share, 1.0 - share);
        }
    }

    pub(crate) fn finish_runner(&mut self, c: &mut Cylinder, into: f64) {
        let pressure = self.plenum - PATM;
        let forward = c.runner.out_near + c.runner.z * into;
        let backward = pressure - c.runner.out_far;
        self.runner_flow += (c.runner.out_far - backward) * c.runner.y;
        c.runner.send(forward, backward);
    }
}
