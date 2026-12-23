//! Draws the HUD as SVG files in a given folder, to look at it without the game:
//!
//! ```sh
//! cargo run -p flywheel-sa --example hud_preview -- /tmp/hud
//! ```

use std::{env, fmt::Write as _, fs, path::PathBuf};

use flywheel_sa::hud::{
    self, Align, Boost, Canvas, Color, Dashboard, Font, HudSettings, Point, TextStyle,
};

const SCREEN: (f32, f32) = (1280.0, 720.0);

struct Svg(String);

fn paint(color: Color) -> String {
    format!(
        "fill=\"rgb({},{},{})\" fill-opacity=\"{:.3}\"",
        color.r,
        color.g,
        color.b,
        f32::from(color.a) / 255.0
    )
}

impl Canvas for Svg {
    fn quad(&mut self, corners: [Point; 4], color: Color) {
        let points: Vec<String> = corners.iter().map(|(x, y)| format!("{x},{y}")).collect();
        let _ = writeln!(
            self.0,
            "<polygon points=\"{}\" {}/>",
            points.join(" "),
            paint(color)
        );
    }

    fn text(&mut self, (x, y): Point, text: &str, style: TextStyle) {
        let anchor = match style.align {
            Align::Left => "start",
            Align::Centre => "middle",
            Align::Right => "end",
        };
        let font = match style.font {
            Font::Plain => "font-family=\"sans-serif\" font-weight=\"bold\"",
            Font::Digits => "font-family=\"DejaVu Sans Condensed\" font-weight=\"bold\"",
        };
        let _ = writeln!(
            self.0,
            "<text x=\"{x}\" y=\"{}\" font-size=\"{}\" text-anchor=\"{anchor}\" {font} {}>{text}</text>",
            y + style.size * 0.8,
            style.size,
            paint(style.color)
        );
    }
}

fn main() -> std::io::Result<()> {
    let folder = PathBuf::from(env::args().nth(1).unwrap_or_else(|| "hud".to_owned()));
    fs::create_dir_all(&folder)?;
    let driving = Dashboard {
        rpm: 3400.0,
        redline_rpm: 6000.0,
        gear: "3".to_owned(),
        speed: 72.0,
        throttle: 0.55,
        clutch: Some(0.0),
        limiter: false,
        boost: Some(Boost {
            bar: 0.3,
            full_bar: 0.94,
        }),
        gearbox: "MANUAL".to_owned(),
        message: None,
    };
    let shift = Dashboard {
        rpm: 5350.0,
        gear: "2".to_owned(),
        speed: 68.0,
        throttle: 1.0,
        boost: Some(Boost {
            bar: 0.94,
            full_bar: 0.94,
        }),
        ..driving.clone()
    };
    let stalled = Dashboard {
        rpm: 0.0,
        gear: "1".to_owned(),
        speed: 0.0,
        throttle: 0.0,
        clutch: Some(1.0),
        message: Some("STALLED: hold F8 to start".to_owned()),
        ..driving.clone()
    };
    for (name, dashboard) in [("driving", driving), ("shift", shift), ("stalled", stalled)] {
        let mut svg = Svg(format!(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{}\" height=\"{}\">\n\
             <rect width=\"100%\" height=\"100%\" fill=\"#7d8a6e\"/>\n",
            SCREEN.0, SCREEN.1
        ));
        hud::draw(&mut svg, &HudSettings::default(), &dashboard, SCREEN, 0.0);
        svg.0.push_str("</svg>\n");
        fs::write(folder.join(format!("{name}.svg")), svg.0)?;
    }
    Ok(())
}
