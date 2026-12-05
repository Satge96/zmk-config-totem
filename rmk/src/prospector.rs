//! Prospector screen for the TOTEM dongle.
//!
//! Hardware (same as carrefinho's Prospector):
//!   Waveshare 1.69" IPS LCD (ST7789V2, 240x280) on SPIM3
//!     D8  (P1.13) SCK      D10 (P1.15) MOSI     D9 (P1.14) CS
//!     D7  (P1.12) DC       D3  (P0.29) RST      D6 (P1.11) backlight (PWM)
//!
//! The screen runs in landscape (280x240), same orientation as the ZMK
//! Prospector module. It shows the active layer, layer position, modifiers,
//! Caps Lock and both halves' connection + battery.
//!
//! Only the parts of the screen that changed are redrawn and sent, so typing
//! does not cause any SPI traffic unless a layer/modifier/battery changes.

use core::fmt::Write as _;

use embassy_nrf::gpio::{Level, Output, OutputDrive};
use embassy_nrf::interrupt::typelevel::Binding;
use embassy_nrf::peripherals::{P0_29, P1_11, P1_12, P1_13, P1_14, P1_15, PWM2, SPI3};
use embassy_nrf::pwm::{DutyCycle, SimpleConfig, SimplePwm};
use embassy_nrf::{Peri, interrupt, spim};
use embassy_time::Delay;
use embedded_graphics::mono_font::{MonoFont, MonoTextStyle};
use embedded_graphics::pixelcolor::Rgb565;
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::{Circle, PrimitiveStyle, PrimitiveStyleBuilder, Rectangle, RoundedRectangle};
use embedded_graphics::text::{Alignment, Baseline, Text, TextStyleBuilder};
use embedded_hal_bus::spi::ExclusiveDevice;
use rmk::core_traits::Runnable;
use rmk::display::drivers::lcd_async::LcdAsyncDisplay;
use rmk::display::lcd_async::interface::SpiInterface;
use rmk::display::lcd_async::models::ST7789;
use rmk::display::lcd_async::options::{ColorInversion, ColorOrder, Orientation, Rotation};
use rmk::display::lcd_async::{Builder, Display};
use rmk::display::{DisplayProcessor, DisplayRenderer, RenderContext};
use rmk::event::EventSubscriber;
use rmk::processor::Processor;
use rmk::types::battery::BatteryStatus;
use static_cell::ConstStaticCell;

// ───────────────────────── Settings ─────────────────────────

/// Backlight brightness in percent (1-100). Prospector's default fixed value is 50.
const BRIGHTNESS_PERCENT: u16 = 60;

/// Layer names, in the same order as the [[keymap.layer]] entries in keyboard.toml.
/// Keep this list in sync when you add, remove or rename layers.
const LAYER_NAMES: [&str; 8] = [
    "c_base", "brackets", "sym_rest", "sym_top", "f_and_arr", "numpad", "qwerty", "viewer",
];

/// Screen size in landscape.
const W: usize = 280;
const H: usize = 240;

// Colours (Rgb565).
const BG: Rgb565 = Rgb565::BLACK;
const FG: Rgb565 = Rgb565::WHITE;
const DIM: Rgb565 = Rgb565::new(10, 20, 10); // dark grey
const MUTED: Rgb565 = Rgb565::new(18, 36, 18); // mid grey
const ACCENT: Rgb565 = Rgb565::new(4, 50, 28); // teal
const WARN: Rgb565 = Rgb565::new(31, 40, 0); // amber
const LOW: Rgb565 = Rgb565::new(31, 12, 8); // red

const BIG: MonoFont<'static> = profont::PROFONT_24_POINT;
/// Small text (battery %, L/R, modifier chips): built-in embedded-graphics font,
/// clearer % sign than ProFont at this size.
const SMALL: MonoFont<'static> = embedded_graphics::mono_font::ascii::FONT_9X15_BOLD;

// ───────────────────────── Types ─────────────────────────

type Spi = ExclusiveDevice<spim::Spim<'static>, Output<'static>, Delay>;
type Iface = SpiInterface<Spi, Output<'static>>;
type Lcd = LcdAsyncDisplay<Iface, ST7789, Output<'static>, &'static mut [u8; W * H * 2], W, H>;
type Inner = DisplayProcessor<Lcd, ProspectorRenderer>;

/// Framebuffer (W*H*2 = 134 400 bytes). Zero-initialised static, so it lives
/// in .bss and is never built on the stack.
static FRAMEBUFFER: ConstStaticCell<[u8; W * H * 2]> = ConstStaticCell::new([0; W * H * 2]);

/// The screen processor registered in `dongle.rs`.
///
/// Wraps RMK's `DisplayProcessor` so that `process_loop()` (what
/// `#[register_processor(event)]` calls) runs the display's own loop, which
/// also draws the first frame on boot and flushes rate-limited redraws.
pub struct Screen {
    inner: Inner,
    // Keeps the backlight PWM running; dropping it would turn the backlight off.
    _backlight: SimplePwm<'static>,
}

#[allow(clippy::too_many_arguments)]
pub async fn init(
    spi: Peri<'static, SPI3>,
    irq: impl Binding<interrupt::typelevel::SPIM3, spim::InterruptHandler<SPI3>> + 'static,
    sck: Peri<'static, P1_13>,
    mosi: Peri<'static, P1_15>,
    cs: Peri<'static, P1_14>,
    dc: Peri<'static, P1_12>,
    rst: Peri<'static, P0_29>,
    backlight: Peri<'static, P1_11>,
    pwm: Peri<'static, PWM2>,
) -> Screen {
    // Backlight: 1 kHz PWM, high = on.
    let mut bl = SimplePwm::new_1ch(pwm, backlight, &SimpleConfig::default());
    let max = bl.max_duty();
    let pct = BRIGHTNESS_PERCENT.clamp(1, 100);
    // "inverted" duty = output high while the counter is below the value.
    bl.set_duty(0, DutyCycle::inverted((max as u32 * pct as u32 / 100) as u16));

    // SPI bus, 32 MHz (SPIM3 is the only instance that can do it; Prospector runs 31 MHz).
    let mut cfg = spim::Config::default();
    cfg.frequency = spim::Frequency::M32;
    cfg.mode = spim::MODE_0;
    let bus = spim::Spim::new_txonly(spi, irq, sck, mosi, cfg);
    let cs = Output::new(cs, Level::High, OutputDrive::Standard);
    let spi_dev = ExclusiveDevice::new(bus, cs, Delay).unwrap(); // CS pin is infallible
    let dc = Output::new(dc, Level::Low, OutputDrive::Standard);
    let rst = Output::new(rst, Level::High, OutputDrive::Standard);

    // Same panel settings as the ZMK Prospector driver: 240x280 with a 20 px
    // offset, colour inversion on, RGB order, rotated to landscape.
    // SPI writes cannot fail, so init only errors on a programming mistake.
    let display: Display<Iface, ST7789, Output<'static>> = Builder::new(ST7789, SpiInterface::new(spi_dev, dc))
        .reset_pin(rst)
        .display_size(240, 280)
        .display_offset(0, 20)
        .orientation(Orientation::new().rotate(Rotation::Deg90))
        .invert_colors(ColorInversion::Inverted)
        .color_order(ColorOrder::Rgb)
        .init(&mut Delay)
        .await
        .unwrap();

    let lcd: Lcd = LcdAsyncDisplay::new(display, FRAMEBUFFER.take());
    Screen {
        inner: DisplayProcessor::with_renderer(lcd, ProspectorRenderer::default()),
        _backlight: bl,
    }
}

impl Runnable for Screen {
    async fn run(&mut self) -> ! {
        self.inner.run().await
    }
}

impl Processor for Screen {
    type Event = <Inner as Processor>::Event;

    fn subscriber() -> impl EventSubscriber<Event = Self::Event> {
        <Inner as Processor>::subscriber()
    }

    async fn process(&mut self, event: Self::Event) {
        self.inner.process(event).await
    }

    async fn process_loop(&mut self) -> ! {
        self.inner.run().await
    }
}

// ───────────────────────── Renderer ─────────────────────────

#[derive(Clone, Copy, PartialEq, Eq)]
struct Half {
    connected: bool,
    level: Option<u8>,
    charging: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct Snapshot {
    layer: u8,
    /// ctrl, shift, alt, gui, caps
    mods: [bool; 5],
    halves: [Half; 2],
}

impl Snapshot {
    fn from_ctx(ctx: &RenderContext) -> Self {
        let m = ctx.modifiers;
        let half = |i: usize| {
            let connected = ctx.peripherals_connected.get(i).copied().unwrap_or(false);
            let (level, charging) = match ctx.peripheral_batteries.get(i).map(|b| b.0) {
                Some(BatteryStatus::Available { charge_state, level }) => (
                    level,
                    matches!(charge_state, rmk::types::battery::ChargeState::Charging),
                ),
                _ => (None, false),
            };
            Half {
                connected,
                level,
                charging,
            }
        };
        Self {
            layer: ctx.layer,
            mods: [
                m.left_ctrl() || m.right_ctrl(),
                m.left_shift() || m.right_shift(),
                m.left_alt() || m.right_alt(),
                m.left_gui() || m.right_gui(),
                ctx.caps_lock,
            ],
            halves: [half(0), half(1)],
        }
    }
}

/// Draws the Prospector screen. Remembers what is on screen and only redraws
/// the sections whose state changed.
#[derive(Default)]
pub struct ProspectorRenderer {
    shown: Option<Snapshot>,
}

// Layout (landscape 280x240)
const LAYER_Y: i32 = 62; // centre of the layer name
const DOTS_Y: i32 = 104;
const MODS_Y: i32 = 128; // top of the modifier chips
const MODS_H: u32 = 28;
const HALVES_Y: i32 = 176; // top of the battery panels
const HALVES_H: u32 = 56;

impl DisplayRenderer<Rgb565> for ProspectorRenderer {
    fn render<D: DrawTarget<Color = Rgb565>>(&mut self, ctx: &RenderContext, d: &mut D) {
        let now = Snapshot::from_ctx(ctx);
        let prev = self.shown;
        if prev == Some(now) {
            return; // nothing changed -> nothing drawn -> nothing sent
        }
        if prev.is_none() {
            d.clear(BG).ok();
        }

        if prev.map(|p| p.layer) != Some(now.layer) {
            draw_layer(d, now.layer);
        }
        if prev.map(|p| p.mods) != Some(now.mods) {
            draw_mods(d, &now.mods);
        }
        for i in 0..2 {
            if prev.map(|p| p.halves[i]) != Some(now.halves[i]) {
                draw_half(d, i, &now.halves[i]);
            }
        }
        self.shown = Some(now);
    }
}

fn fill<D: DrawTarget<Color = Rgb565>>(d: &mut D, x: i32, y: i32, w: u32, h: u32, c: Rgb565) {
    Rectangle::new(Point::new(x, y), Size::new(w, h))
        .into_styled(PrimitiveStyle::with_fill(c))
        .draw(d)
        .ok();
}

fn text<D: DrawTarget<Color = Rgb565>>(d: &mut D, s: &str, at: Point, font: &MonoFont<'static>, c: Rgb565, align: Alignment) {
    let style = MonoTextStyle::new(font, c);
    let ts = TextStyleBuilder::new().alignment(align).baseline(Baseline::Middle).build();
    Text::with_text_style(s, at, style, ts).draw(d).ok();
}

fn draw_layer<D: DrawTarget<Color = Rgb565>>(d: &mut D, layer: u8) {
    fill(d, 0, 0, W as u32, (MODS_Y - 6) as u32, BG);

    let mut buf: heapless_str::Buf<16> = heapless_str::Buf::new();
    let name = match LAYER_NAMES.get(layer as usize) {
        Some(n) => *n,
        None => {
            let _ = write!(buf, "layer {}", layer);
            buf.as_str()
        }
    };
    text(d, name, Point::new(W as i32 / 2, LAYER_Y), &BIG, FG, Alignment::Center);

    // One dot per layer, the active one filled.
    let n = LAYER_NAMES.len() as i32;
    let gap = 18;
    let x0 = W as i32 / 2 - (n - 1) * gap / 2;
    for i in 0..n {
        let c = Point::new(x0 + i * gap, DOTS_Y);
        let style = if i == layer as i32 {
            PrimitiveStyle::with_fill(ACCENT)
        } else {
            PrimitiveStyle::with_stroke(DIM, 2)
        };
        Circle::with_center(c, 9).into_styled(style).draw(d).ok();
    }
}

fn draw_mods<D: DrawTarget<Color = Rgb565>>(d: &mut D, mods: &[bool; 5]) {
    const LABELS: [&str; 5] = ["CTRL", "SHFT", "ALT", "GUI", "CAPS"];
    let chip_w: u32 = 50;
    let gap: i32 = 4;
    let total = 5 * chip_w as i32 + 4 * gap;
    let x0 = (W as i32 - total) / 2;
    fill(d, 0, MODS_Y - 2, W as u32, MODS_H + 4, BG);
    for (i, label) in LABELS.iter().enumerate() {
        let x = x0 + i as i32 * (chip_w as i32 + gap);
        let on = mods[i];
        let on_colour = if i == 4 { WARN } else { ACCENT };
        let style = if on {
            PrimitiveStyleBuilder::new().fill_color(on_colour).build()
        } else {
            PrimitiveStyleBuilder::new().stroke_color(DIM).stroke_width(1).build()
        };
        RoundedRectangle::with_equal_corners(
            Rectangle::new(Point::new(x, MODS_Y), Size::new(chip_w, MODS_H)),
            Size::new(6, 6),
        )
        .into_styled(style)
        .draw(d)
        .ok();
        text(
            d,
            label,
            Point::new(x + chip_w as i32 / 2, MODS_Y + MODS_H as i32 / 2),
            &SMALL,
            if on { BG } else { MUTED },
            Alignment::Center,
        );
    }
}

fn draw_half<D: DrawTarget<Color = Rgb565>>(d: &mut D, i: usize, h: &Half) {
    let panel_w: u32 = 128;
    let x = if i == 0 { 8 } else { W as i32 - 8 - panel_w as i32 };
    fill(d, x, HALVES_Y, panel_w, HALVES_H, BG);

    let side = if i == 0 { "L" } else { "R" };
    text(d, side, Point::new(x + 4, HALVES_Y + 12), &SMALL, if h.connected { FG } else { MUTED }, Alignment::Left);

    let mut buf: heapless_str::Buf<16> = heapless_str::Buf::new();
    let (status, colour) = if !h.connected {
        ("offline", MUTED)
    } else if let Some(l) = h.level {
        let _ = write!(buf, "{}%{}", l, if h.charging { " +" } else { "" });
        (buf.as_str(), if l <= 15 { LOW } else { FG })
    } else {
        ("connected", FG)
    };
    text(d, status, Point::new(x + panel_w as i32 - 4, HALVES_Y + 12), &SMALL, colour, Alignment::Right);

    // Battery bar
    let bar_y = HALVES_Y + 30;
    let bar_w = panel_w - 8;
    RoundedRectangle::with_equal_corners(
        Rectangle::new(Point::new(x + 4, bar_y), Size::new(bar_w, 14)),
        Size::new(4, 4),
    )
    .into_styled(PrimitiveStyle::with_stroke(DIM, 1))
    .draw(d)
    .ok();
    if h.connected {
        if let Some(l) = h.level {
            let inner = (bar_w - 4) * l.min(100) as u32 / 100;
            if inner > 0 {
                let c = if l <= 15 { LOW } else { ACCENT };
                fill(d, x + 6, bar_y + 2, inner, 10, c);
            }
        }
    }
}

/// Tiny fixed-capacity string for formatting without a heap.
mod heapless_str {
    pub struct Buf<const N: usize> {
        data: [u8; N],
        len: usize,
    }

    impl<const N: usize> Buf<N> {
        pub const fn new() -> Self {
            Self { data: [0; N], len: 0 }
        }
        pub fn as_str(&self) -> &str {
            core::str::from_utf8(&self.data[..self.len]).unwrap_or("")
        }
    }

    impl<const N: usize> core::fmt::Write for Buf<N> {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let b = s.as_bytes();
            let n = b.len().min(N - self.len);
            self.data[self.len..self.len + n].copy_from_slice(&b[..n]);
            self.len += n;
            Ok(())
        }
    }
}
