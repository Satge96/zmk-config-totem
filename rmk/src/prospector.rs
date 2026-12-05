//! Prospector screen for the TOTEM dongle.
//!
//! Hardware (same as carrefinho's Prospector):
//!   Waveshare 1.69" IPS LCD (ST7789V2, 240x280) on SPIM2 at 8 MHz
//!     D8  (P1.13) SCK      D10 (P1.15) MOSI     D9 (P1.14) CS
//!     D7  (P1.12) DC       D3  (P0.29) RST      D6 (P1.11) backlight (PWM)
//!
//! The screen runs in landscape (280x240), same orientation as the ZMK
//! Prospector module. It shows the active layer, layer position, modifiers,
//! Caps Lock and both halves' connection + battery.
//!
//! Only the parts of the screen that changed are redrawn and sent, so typing
//! does not cause any SPI traffic unless a layer/modifier/battery changes.
//!
//! The backlight dims after a minute without typing, turns off after five,
//! and turns off sooner when neither half is connected. Any key, layer change
//! or a half reconnecting turns it back on (see `backlight_target`).
//!
//! The framebuffer stores 4 bits per pixel (a 16-colour palette, 33.6 KB)
//! instead of Rgb565 (134.4 KB). With flip-link the stack gets whatever RAM
//! the statics leave over; a full Rgb565 framebuffer left about 49 KB, which
//! the RMK main task overflows at boot (CPU lockup, endless resets).

use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_nrf::gpio::{Level, Output, OutputDrive};
use embassy_nrf::interrupt::typelevel::Binding;
use embassy_nrf::peripherals::{P0_29, P1_11, P1_12, P1_13, P1_14, P1_15, PWM2, SPI2};
use embassy_nrf::pwm::{DutyCycle, SimpleConfig, SimplePwm};
use embassy_nrf::{Peri, interrupt, spim};
use embassy_futures::join::join;
use embassy_futures::select::select;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Delay, Duration, Instant, Timer};
use embedded_graphics::mono_font::{MonoFont, MonoTextStyle};
use embedded_graphics::pixelcolor::Rgb565;
use embedded_graphics::pixelcolor::raw::RawU16;
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::{Circle, PrimitiveStyle, PrimitiveStyleBuilder, Rectangle, RoundedRectangle};
use embedded_graphics::text::{Alignment, Baseline, Text, TextStyleBuilder};
use embedded_hal_bus::spi::ExclusiveDevice;
use rmk::core_traits::Runnable;
use rmk::display::lcd_async::interface::SpiInterface;
use rmk::display::lcd_async::models::ST7789;
use rmk::display::lcd_async::options::{ColorInversion, ColorOrder, Orientation, Rotation};
use rmk::display::lcd_async::{Builder, Display};
use rmk::display::{DisplayDriver, DisplayProcessor, DisplayRenderer, RenderContext};
use rmk::event::EventSubscriber;
use rmk::processor::Processor;
use rmk::types::battery::BatteryStatus;
use static_cell::ConstStaticCell;

// ───────────────────────── Settings ─────────────────────────

/// Backlight brightness in percent (1-100) while in use. Prospector's default fixed value is 50.
const BRIGHTNESS_PERCENT: u16 = 20;

/// Backlight while idle, in percent (0 = off).
const DIM_PERCENT: u16 = 10;
/// No key or layer change for this long: dim the backlight.
const DIM_AFTER_MS: u32 = 60_000;
/// No key or layer change for this long: backlight off.
const OFF_AFTER_MS: u32 = 5 * 60_000;
/// Neither half connected for this long: backlight off. Long enough for the
/// halves to reconnect after the dongle boots or a half restarts.
const OFFLINE_OFF_AFTER_MS: u32 = 30_000;
/// Length of the fade when dimming or turning off. Waking is instant.
const FADE_MS: u32 = 400;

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
type Lcd = PaletteLcd;
type Inner = DisplayProcessor<Lcd, ProspectorRenderer>;

/// Framebuffer: 4 bits per pixel, two pixels per byte (W*H/2 = 33 600 bytes).
/// Zero = palette entry 0 = BG. Zero-initialised static, so it lives in .bss.
static FRAMEBUFFER: ConstStaticCell<[u8; W * H / 2]> = ConstStaticCell::new([0; W * H / 2]);

/// Rows converted to Rgb565 per SPI transfer when flushing.
const STAGING_ROWS: usize = 8;
static STAGING: ConstStaticCell<[u8; W * STAGING_ROWS * 2]> = ConstStaticCell::new([0; W * STAGING_ROWS * 2]);

/// The screen processor registered in `dongle.rs`.
///
/// Wraps RMK's `DisplayProcessor` so that `process_loop()` (what
/// `#[register_processor(event)]` calls) runs the display's own loop, which
/// also draws the first frame on boot and flushes rate-limited redraws.
pub struct Screen {
    inner: Inner,
    /// Backlight PWM, driven by `backlight_loop`.
    backlight: SimplePwm<'static>,
}

#[allow(clippy::too_many_arguments)]
pub async fn init(
    spi: Peri<'static, SPI2>,
    irq: impl Binding<interrupt::typelevel::SPI2, spim::InterruptHandler<SPI2>> + 'static,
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
    set_backlight(&mut bl, BRIGHTNESS_PERCENT);
    LAST_ACTIVITY_MS.store(now_ms(), Ordering::Relaxed);
    OFFLINE_SINCE_MS.store(now_ms(), Ordering::Relaxed);

    // SPI bus on SPIM2 at 8 MHz, its maximum. Not SPIM3 (32 MHz): nRF52840
    // anomaly 198 corrupts SPIM3 transmit data when the CPU touches the same
    // RAM block during the DMA fetch, and with the BLE radio busy that
    // happens. A corrupted address command draws a section at the wrong
    // place (e.g. a battery panel at the top). Nordic's fix is a RAM block
    // reserved for the SPIM3 buffer, which flip-link's layout (stack in the
    // first 64 KB) rules out. At 8 MHz a full frame takes ~135 ms, a layer
    // change ~70 ms, a battery update ~15 ms.
    let mut cfg = spim::Config::default();
    cfg.frequency = spim::Frequency::M8;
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

    let lcd: Lcd = PaletteLcd::new(display, FRAMEBUFFER.take(), STAGING.take());
    Screen {
        inner: DisplayProcessor::with_renderer(lcd, ProspectorRenderer::default()),
        backlight: bl,
    }
}

impl Runnable for Screen {
    async fn run(&mut self) -> ! {
        let Self { inner, backlight } = self;
        join(inner.run(), backlight_loop(backlight)).await.0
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
        self.run().await
    }
}

// ───────────────────────── Backlight ─────────────────────────

/// Last key press, layer change or half reconnecting (ms since boot, wrapping).
static LAST_ACTIVITY_MS: AtomicU32 = AtomicU32::new(0);
/// Whether at least one half is connected.
static ANY_CONNECTED: AtomicBool = AtomicBool::new(false);
/// When the last half disconnected (ms since boot, wrapping).
static OFFLINE_SINCE_MS: AtomicU32 = AtomicU32::new(0);
/// Wakes `backlight_loop` early when any of the above changes.
static BACKLIGHT_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

fn now_ms() -> u32 {
    Instant::now().as_millis() as u32
}

/// Backlight level for the current state, and how many ms until that level
/// would change on its own (`None`: only an event can change it).
///
/// `idle_ms`: time since the last key press, layer change or reconnect.
/// `offline_ms`: time since the last half disconnected, `None` while at
/// least one half is connected.
pub fn backlight_target(idle_ms: u32, offline_ms: Option<u32>) -> (u16, Option<u32>) {
    let mut next: Option<u32> = None;
    let mut soonest = |deadline: u32, elapsed: u32| {
        if elapsed < deadline {
            let left = deadline - elapsed;
            next = Some(next.map_or(left, |n: u32| n.min(left)));
        }
    };
    if let Some(off) = offline_ms {
        soonest(OFFLINE_OFF_AFTER_MS, off);
    }
    soonest(DIM_AFTER_MS, idle_ms);
    soonest(OFF_AFTER_MS, idle_ms);

    let pct = if offline_ms.is_some_and(|off| off >= OFFLINE_OFF_AFTER_MS) || idle_ms >= OFF_AFTER_MS {
        return (0, None); // fully off: only an event can change it
    } else if idle_ms >= DIM_AFTER_MS {
        DIM_PERCENT
    } else {
        BRIGHTNESS_PERCENT
    };
    (pct, next)
}

fn set_backlight(bl: &mut SimplePwm<'static>, pct: u16) {
    let max = bl.max_duty() as u32;
    // "inverted" duty = output high while the counter is below the value,
    // so 0 keeps the pin low (backlight off).
    bl.set_duty(0, DutyCycle::inverted((max * pct.min(100) as u32 / 100) as u16));
}

async fn backlight_loop(bl: &mut SimplePwm<'static>) -> ! {
    let mut current = BRIGHTNESS_PERCENT;
    loop {
        let now = now_ms();
        let idle = now.wrapping_sub(LAST_ACTIVITY_MS.load(Ordering::Relaxed));
        let offline = (!ANY_CONNECTED.load(Ordering::Relaxed))
            .then(|| now.wrapping_sub(OFFLINE_SINCE_MS.load(Ordering::Relaxed)));
        let (target, next) = backlight_target(idle, offline);

        if target > current {
            // Waking up: no fade, the screen should be there right away.
            set_backlight(bl, target);
            current = target;
        } else if target < current {
            const STEPS: u32 = 20;
            let from = current as u32;
            for step in 1..=STEPS {
                let pct = from - (from - target as u32) * step / STEPS;
                set_backlight(bl, pct as u16);
                if select(Timer::after(Duration::from_millis((FADE_MS / STEPS) as u64)), BACKLIGHT_WAKE.wait())
                    .await
                    .is_second()
                {
                    // Activity during the fade: stop fading and re-evaluate.
                    current = pct as u16;
                    BACKLIGHT_WAKE.signal(());
                    break;
                }
                current = pct as u16;
            }
        }

        match next {
            Some(ms) => {
                select(Timer::after(Duration::from_millis(ms as u64)), BACKLIGHT_WAKE.wait()).await;
            }
            None => BACKLIGHT_WAKE.wait().await,
        }
    }
}

/// Called from the renderer on every redraw.
fn note_screen_state(key_pressed: bool, layer_or_mods_changed: bool, any_connected: bool) {
    let was_connected = ANY_CONNECTED.swap(any_connected, Ordering::Relaxed);
    let reconnected = any_connected && !was_connected;
    if !any_connected && was_connected {
        OFFLINE_SINCE_MS.store(now_ms(), Ordering::Relaxed);
        BACKLIGHT_WAKE.signal(());
    }
    if key_pressed || layer_or_mods_changed || reconnected {
        LAST_ACTIVITY_MS.store(now_ms(), Ordering::Relaxed);
        BACKLIGHT_WAKE.signal(());
    }
}

// ───────────────────────── 4-bit framebuffer driver ─────────────────────────

/// ST7789 driver with a 16-colour palette framebuffer.
///
/// Colours get a palette slot the first time they are drawn (slot 0 is BG);
/// once all 16 slots are taken, further colours map to the nearest one.
/// Changed areas are tracked and only those are converted to Rgb565 and sent.
pub struct PaletteLcd {
    display: Display<Iface, ST7789, Output<'static>>,
    buf: &'static mut [u8; W * H / 2],
    staging: &'static mut [u8; W * STAGING_ROWS * 2],
    palette: [Rgb565; 16],
    used: usize,
    /// Changed area, inclusive: (x0, y0, x1, y1).
    dirty: Option<(usize, usize, usize, usize)>,
}

impl PaletteLcd {
    fn new(
        display: Display<Iface, ST7789, Output<'static>>,
        buf: &'static mut [u8; W * H / 2],
        staging: &'static mut [u8; W * STAGING_ROWS * 2],
    ) -> Self {
        let mut palette = [BG; 16];
        palette[0] = BG;
        Self {
            display,
            buf,
            staging,
            palette,
            used: 1,
            dirty: None,
        }
    }

    fn index_of(&mut self, c: Rgb565) -> u8 {
        if let Some(i) = self.palette[..self.used].iter().position(|p| *p == c) {
            return i as u8;
        }
        if self.used < self.palette.len() {
            self.palette[self.used] = c;
            self.used += 1;
            return (self.used - 1) as u8;
        }
        // Palette full: nearest colour (green has 6 bits, red/blue 5).
        let dist = |p: &Rgb565| {
            let dr = (p.r() as i32 - c.r() as i32) * 2;
            let dg = p.g() as i32 - c.g() as i32;
            let db = (p.b() as i32 - c.b() as i32) * 2;
            dr * dr + dg * dg + db * db
        };
        let mut best = 0;
        for i in 1..self.palette.len() {
            if dist(&self.palette[i]) < dist(&self.palette[best]) {
                best = i;
            }
        }
        best as u8
    }

    fn set(&mut self, x: usize, y: usize, i: u8) {
        let n = y * W + x;
        let b = &mut self.buf[n / 2];
        *b = if n % 2 == 0 { (*b & 0xF0) | i } else { (*b & 0x0F) | (i << 4) };
    }

    fn mark(&mut self, x0: usize, y0: usize, x1: usize, y1: usize) {
        self.dirty = Some(match self.dirty {
            None => (x0, y0, x1, y1),
            Some((a, b, c, d)) => (a.min(x0), b.min(y0), c.max(x1), d.max(y1)),
        });
    }
}

impl OriginDimensions for PaletteLcd {
    fn size(&self) -> Size {
        Size::new(W as u32, H as u32)
    }
}

impl DrawTarget for PaletteLcd {
    type Color = Rgb565;
    type Error = core::convert::Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Rgb565>>,
    {
        let mut last: Option<(Rgb565, u8)> = None;
        let (mut x0, mut y0, mut x1, mut y1) = (usize::MAX, usize::MAX, 0, 0);
        for Pixel(p, c) in pixels {
            if p.x < 0 || p.y < 0 || p.x as usize >= W || p.y as usize >= H {
                continue;
            }
            let i = match last {
                Some((lc, li)) if lc == c => li,
                _ => {
                    let i = self.index_of(c);
                    last = Some((c, i));
                    i
                }
            };
            let (x, y) = (p.x as usize, p.y as usize);
            self.set(x, y, i);
            x0 = x0.min(x);
            y0 = y0.min(y);
            x1 = x1.max(x);
            y1 = y1.max(y);
        }
        if x0 <= x1 && y0 <= y1 {
            self.mark(x0, y0, x1, y1);
        }
        Ok(())
    }

    fn fill_solid(&mut self, area: &Rectangle, color: Rgb565) -> Result<(), Self::Error> {
        let area = area.intersection(&self.bounding_box());
        let Some(br) = area.bottom_right() else {
            return Ok(());
        };
        let i = self.index_of(color);
        let (x0, y0, x1, y1) = (area.top_left.x as usize, area.top_left.y as usize, br.x as usize, br.y as usize);
        for y in y0..=y1 {
            for x in x0..=x1 {
                self.set(x, y, i);
            }
        }
        self.mark(x0, y0, x1, y1);
        Ok(())
    }

    fn clear(&mut self, color: Rgb565) -> Result<(), Self::Error> {
        let i = self.index_of(color);
        self.buf.fill(i | (i << 4));
        self.mark(0, 0, W - 1, H - 1);
        Ok(())
    }
}

impl DisplayDriver for PaletteLcd {
    async fn init(&mut self) {}

    async fn flush(&mut self) {
        let Some((x0, y0, x1, y1)) = self.dirty else {
            return;
        };
        let w = x1 - x0 + 1;
        let rows_per_pass = (W * STAGING_ROWS / w).max(1);
        let Self {
            display,
            buf,
            staging,
            palette,
            ..
        } = self;
        let mut y = y0;
        while y <= y1 {
            let n = rows_per_pass.min(y1 + 1 - y);
            let mut k = 0;
            for row in y..y + n {
                for x in x0..=x1 {
                    let px = row * W + x;
                    let byte = buf[px / 2];
                    let i = if px % 2 == 0 { byte & 0x0F } else { byte >> 4 };
                    let be = RawU16::from(palette[i as usize]).into_inner().to_be_bytes();
                    staging[k] = be[0];
                    staging[k + 1] = be[1];
                    k += 2;
                }
            }
            if display
                .show_raw_data(x0 as u16, y as u16, w as u16, n as u16, &staging[..k])
                .await
                .is_err()
            {
                return; // keep `dirty`, retry on the next flush
            }
            y += n;
        }
        self.dirty = None;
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
        // Caps Lock (mods[4]) is left out: the host can change it from
        // another keyboard, which should not wake this screen.
        let layer_or_mods_changed = prev.is_some_and(|p| p.layer != now.layer || p.mods[..4] != now.mods[..4]);
        note_screen_state(
            ctx.key_press_latch,
            layer_or_mods_changed,
            now.halves.iter().any(|h| h.connected),
        );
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
