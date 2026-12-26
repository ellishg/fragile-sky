pub(crate) use super::error::Result;
use crate::arrivals::{RouteState, StopState};
use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    channel::{Channel, Receiver},
    signal::Signal,
};
use embedded_graphics::{
    draw_target::DrawTarget,
    image::Image,
    mono_font::{
        ascii::{FONT_10X20, FONT_9X18},
        MonoTextStyle, MonoTextStyleBuilder,
    },
    pixelcolor::Rgb888,
    prelude::*,
    text::Text,
};
use epd_waveshare::{
    color::*,
    epd1in54_v2::{Display1in54, Epd1in54, HEIGHT, WIDTH},
    prelude::*,
};
use esp_backtrace as _;
use esp_hal::{delay::Delay, gpio, spi::master::Spi, Blocking};
use esp_println::println;
use tinybmp::Bmp;

pub enum FrameState {
    Startup,
    Arrivals(Vec<StopState>),
    PowerOff {
        done: &'static Signal<CriticalSectionRawMutex, ()>,
        battery_level: u8,
    },
    Error {
        message: String,
    },
}

type SpiT = embedded_hal_bus::spi::ExclusiveDevice<
    Spi<'static, Blocking>,
    gpio::Output<'static>,
    embedded_hal_bus::spi::NoDelay,
>;
type Epd =
    Epd1in54<SpiT, gpio::Input<'static>, gpio::Output<'static>, gpio::Output<'static>, Delay>;

static DISPLAY_CHANNEL: Channel<CriticalSectionRawMutex, FrameState, 3> = Channel::new();

pub async fn send_display_frame(frame_state: FrameState) {
    DISPLAY_CHANNEL.sender().send(frame_state).await;
}

pub fn spawn_display_task(
    spawner: embassy_executor::Spawner,
    epd: Epd,
    spi: SpiT,
    delay: Delay,
) -> Result<()> {
    let display = Display1in54::default();
    spawner.spawn(display_task(
        epd,
        spi,
        display,
        delay,
        DISPLAY_CHANNEL.receiver(),
    )?);
    Ok(())
}

#[embassy_executor::task]
async fn display_task(
    mut epd: Epd,
    mut spi: SpiT,
    mut display: Display1in54,
    mut delay: super::Delay,
    receiver: Receiver<'static, CriticalSectionRawMutex, FrameState, 3>,
) {
    loop {
        let frame_state = receiver.receive().await;
        println!("draw frame");
        draw_frame(&mut epd, &mut spi, &mut display, &mut delay, frame_state).unwrap();
    }
}

fn draw_frame(
    epd: &mut Epd,
    spi: &mut SpiT,
    display: &mut Display1in54,
    delay: &mut esp_hal::delay::Delay,
    frame_state: FrameState,
) -> Result<()> {
    display.clear(Color::White)?;
    match &frame_state {
        FrameState::Startup => draw_startup(display)?,
        FrameState::Arrivals(next_arrivals) => draw_next_arrivals(display, next_arrivals)?,
        FrameState::PowerOff { battery_level, .. } => draw_power_off(display, *battery_level)?,
        FrameState::Error { message } => draw_error(display, message)?,
    };
    epd.update_and_display_frame(spi, display.buffer(), delay)?;
    if let FrameState::PowerOff { done, .. } = frame_state {
        println!("Power off done, signaling");
        // TODO: Need an async wait so we don't busy wait the CPU.
        epd.wait_until_idle(spi, delay)?;
        done.signal(());
    }
    Ok(())
}

fn draw_error(display: &mut Display1in54, message: &str) -> Result<()> {
    let title_style = MonoTextStyleBuilder::new()
        .font(&FONT_10X20)
        .text_color(Color::Black)
        .build();
    let message_style = MonoTextStyleBuilder::new()
        .font(&FONT_9X18)
        .text_color(Color::Black)
        .build();

    Text::new("Error", Point::new(5, 20), title_style).draw(display)?;

    let mut y = 45;
    let mut line = String::new();
    for word in message.split_whitespace() {
        if !line.is_empty() && line.len() + 1 + word.len() > 21 {
            Text::new(&line, Point::new(5, y), message_style).draw(display)?;
            y += 18;
            line.clear();
        }
        if !line.is_empty() {
            line.push(' ');
        }
        line.push_str(word);
        if y > 195 {
            break;
        }
    }
    if y <= 195 && !line.is_empty() {
        Text::new(&line, Point::new(5, y), message_style).draw(display)?;
    }
    Ok(())
}

fn draw_startup(display: &mut Display1in54) -> Result<()> {
    let bmp = Bmp::<Rgb888>::from_slice(include_bytes!(concat!(env!("OUT_DIR"), "/rust-logo.bmp")))
        .map_err(|error| anyhow::anyhow!("invalid startup logo: {:?}", error))?;
    let size = bmp.bounding_box().size;
    let offset = Point::new(
        (WIDTH as i32 - size.width as i32) / 2,
        (HEIGHT as i32 - size.height as i32) / 2,
    );
    Image::new(&bmp, offset).draw(&mut display.color_converted())?;
    Ok(())
}

fn draw_next_arrivals(display: &mut Display1in54, next_arrivals: &[StopState]) -> Result<()> {
    enum TextLine<'a> {
        Stop(&'a str),
        // TODO: Avoid allocating a string for each route line.
        Route(String),
    }

    let mut lines = Vec::new();
    for stop in next_arrivals {
        let routes = closest_routes(stop);
        if routes.is_empty() {
            continue;
        }
        lines.push(TextLine::Stop(stop.name));
        for route in routes {
            let mut line = route.name.clone();
            if let Some(direction) = route.direction {
                line.push_str(&format!(" ({})", direction));
            }
            line.push(':');
            for minutes in route.arrivals.iter().take(3) {
                let time = format!(" {}", minutes);
                if line.len() + time.len() + " mins".len() > 21 {
                    break;
                }
                line.push_str(&time);
            }
            line.push_str(" mins");
            lines.push(TextLine::Route(line));
        }
    }

    let mut y = 0;
    for line in &lines {
        let (text, height, style) = match line {
            TextLine::Stop(text) => (*text, 18, MonoTextStyle::new(&FONT_10X20, Color::Black)),
            TextLine::Route(text) => (
                text.as_str(),
                15,
                MonoTextStyle::new(&FONT_9X18, Color::Black),
            ),
        };
        y += height;
        if y > 195 {
            break;
        }
        Text::new(text, Point::new(5, y), style).draw(display)?;
    }
    Ok(())
}

fn closest_routes(stop: &StopState) -> Vec<&RouteState> {
    let mut routes: Vec<_> = stop
        .routes
        .iter()
        .filter(|route| !route.arrivals.is_empty())
        .collect();
    routes.sort_by(|a, b| a.arrivals.first().cmp(&b.arrivals.first()));
    routes.truncate(2);
    routes
}

fn draw_power_off(display: &mut Display1in54, battery_level: u8) -> Result<()> {
    let style = MonoTextStyleBuilder::new()
        .font(&FONT_10X20)
        .text_color(Color::Black)
        .build();
    Text::new("Hold power button", Point::new(5, 15), style).draw(display)?;
    Text::new("to turn on", Point::new(5, 35), style).draw(display)?;
    Text::new(
        &format!("Battery: {}%", battery_level),
        Point::new(5, 195),
        style,
    )
    .draw(display)?;
    Ok(())
}
