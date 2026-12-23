use super::{boost_gauge, tachometer::dial_end, *};

#[derive(Default)]
struct Recorder {
    quads: Vec<([Point; 4], Color)>,
    texts: Vec<(Point, String, TextStyle)>,
}

impl Canvas for Recorder {
    fn quad(&mut self, corners: [Point; 4], color: Color) {
        self.quads.push((corners, color));
    }

    fn text(&mut self, at: Point, text: &str, style: TextStyle) {
        self.texts.push((at, text.to_owned(), style));
    }
}

const SCREEN: (f32, f32) = (1920.0, 1080.0);

fn dashboard() -> Dashboard {
    Dashboard {
        rpm: 4000.0,
        redline_rpm: 6500.0,
        gear: "3".to_owned(),
        speed: 87.4,
        throttle: 0.6,
        clutch: Some(0.0),
        limiter: false,
        boost: Some(Boost {
            bar: 0.62,
            full_bar: 0.94,
        }),
        gearbox: "MANUAL".to_owned(),
        message: Some("Engine stalled".to_owned()),
    }
}

fn drawn(settings: &HudSettings, dashboard: &Dashboard, seconds: f64) -> Recorder {
    let mut recorder = Recorder::default();
    draw(&mut recorder, settings, dashboard, SCREEN, seconds);
    recorder
}

fn texts(recorder: &Recorder) -> Vec<&str> {
    recorder.texts.iter().map(|(_, t, _)| t.as_str()).collect()
}

fn count(recorder: &Recorder, color: Color) -> usize {
    recorder.quads.iter().filter(|(_, c)| *c == color).count()
}

#[test]
fn it_shows_the_gear_the_speed_and_the_message() {
    let recorder = drawn(&HudSettings::default(), &dashboard(), 0.0);
    let texts = texts(&recorder);
    for wanted in ["3", "87", "km/h", "MANUAL", "Engine stalled", "C", "T"] {
        assert!(texts.contains(&wanted), "{wanted} in {texts:?}");
    }
}

#[test]
fn it_stays_on_the_screen_in_every_corner() {
    for position in Corner::ALL {
        for scale in [0.5, 1.0, 1.5] {
            let settings = HudSettings {
                position,
                scale,
                ..HudSettings::default()
            };
            let recorder = drawn(&settings, &dashboard(), 0.0);
            for (corners, _) in &recorder.quads {
                for &(x, y) in corners {
                    assert!(
                        (0.0..=SCREEN.0).contains(&x) && (0.0..=SCREEN.1).contains(&y),
                        "({x}, {y}) in {position:?} at {scale}"
                    );
                    // And on the side it was asked for, unless it is so big that it
                    // reaches past the middle.
                    if scale > 1.0 {
                        continue;
                    }
                    assert_eq!(x > SCREEN.0 / 2.0, position.right(), "{x} {position:?}");
                    assert_eq!(y > SCREEN.1 / 2.0, position.bottom(), "{y} {position:?}");
                }
            }
        }
    }
}

#[test]
fn a_gearbox_without_a_clutch_pedal_has_no_clutch_bar() {
    let automatic = Dashboard {
        clutch: None,
        ..dashboard()
    };
    let recorder = drawn(&HudSettings::default(), &automatic, 0.0);
    assert!(!texts(&recorder).contains(&"C"));
}

#[test]
fn only_a_turbo_has_a_boost_gauge() {
    let with = drawn(&HudSettings::default(), &dashboard(), 0.0);
    for wanted in ["0.6", "bar", "BOOST"] {
        assert!(texts(&with).contains(&wanted), "{wanted}");
    }
    let without = Dashboard {
        boost: None,
        ..dashboard()
    };
    let without = drawn(&HudSettings::default(), &without, 0.0);
    assert!(!texts(&without).contains(&"BOOST"));
    assert!(with.quads.len() > without.quads.len());
    assert_eq!(boost_gauge::dial_end(0.94), 1.5);
    assert_eq!(boost_gauge::dial_end(2.5), 3.0);
}

#[test]
fn the_shift_lights_come_on_with_the_revs_and_flash_at_the_top() {
    let at = |rpm: f64, seconds: f64| {
        let dashboard = Dashboard { rpm, ..dashboard() };
        let recorder = drawn(&HudSettings::default(), &dashboard, seconds);
        count(&recorder, Color::LIGHT_OFF)
    };
    assert_eq!(at(3000.0, 0.0), 5);
    assert_eq!(at(0.82 * 6500.0, 0.0), 3);
    assert_eq!(at(0.93 * 6500.0, 0.0), 0);
    // At the top they blink together.
    let blink: Vec<usize> = (0..8).map(|i| at(6400.0, f64::from(i) / 14.0)).collect();
    assert!(blink.contains(&0) && blink.contains(&5), "{blink:?}");
}

#[test]
fn the_rev_band_reaches_the_redline_colour_only_past_it() {
    let red = |rpm: f64| {
        let dashboard = Dashboard { rpm, ..dashboard() };
        count(
            &drawn(&HudSettings::default(), &dashboard, 0.0),
            Color::REDLINE,
        )
    };
    assert_eq!(red(6000.0), 0);
    assert!(red(6700.0) > 0);
}

#[test]
fn the_dial_ends_past_the_redline_on_a_round_thousand() {
    assert_eq!(dial_end(6500.0), 8000.0);
    assert_eq!(dial_end(2800.0), 4000.0);
    assert_eq!(dial_end(13_500.0), 15_000.0);
}

#[test]
fn the_settings_are_read_and_bad_ones_reported() {
    let (settings, warnings) = HudSettings::parse(
        "[hud]\nshow = false\nposition = \"top-left\"\nscale = 2\ntext = true\n",
    );
    assert!(warnings.is_empty(), "{warnings:?}");
    assert_eq!(
        settings,
        HudSettings {
            show: false,
            position: Corner::TopLeft,
            scale: 2.0,
            text: true,
        }
    );
    let (settings, warnings) =
        HudSettings::parse("[hud]\nposition = \"middle\"\nscale = 9\nshine = 1\n");
    assert_eq!(settings, HudSettings::default());
    assert_eq!(warnings.len(), 3, "{warnings:?}");
    assert_eq!(HudSettings::parse("not toml").0, HudSettings::default());
    assert_eq!(HudSettings::parse("").0, HudSettings::default());
}
