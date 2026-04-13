#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use core::{
    cell::RefCell,
    fmt::Write,
};

use embassy_executor::Spawner;
use embassy_sync::{
    blocking_mutex::{Mutex, raw::CriticalSectionRawMutex},
};
use embassy_time::{Duration, Timer};
use embedded_graphics::{
    draw_target::DrawTarget,
    mono_font::{
        MonoTextStyle,
        ascii::{FONT_10X20, FONT_6X12},
    },
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyle, PrimitiveStyleBuilder, Rectangle},
    text::{Alignment, Text},
};
use embedded_hal_bus::spi::ExclusiveDevice;
use esp_backtrace as _;
use esp_hal::{
    analog::adc::{Adc, AdcConfig, AdcPin, Attenuation},
    clock::CpuClock,
    delay::Delay,
    gpio::{AnyPin, DriveMode, Input, InputConfig, Level, Output, OutputConfig, Pull},
    i2c::master::{Config as I2cConfig, I2c},
    ledc::{LSGlobalClkSource, Ledc, LowSpeed, channel, channel::ChannelIFace, timer, timer::TimerIFace},
    peripherals::{ADC1, GPIO0, GPIO2, GPIO4, GPIO15, GPIO16, GPIO17, GPIO25, GPIO26, GPIO32, GPIO33, GPIO34, I2C0, LEDC},
    spi::{Mode, master::{Config as SpiConfig, Spi}},
    time::Rate,
    timer::timg::TimerGroup,
};
use heapless::String;
use mipidsi::{
    Builder,
    interface::SpiInterface,
    models::ST7796,
    options::{ColorInversion, ColorOrder, Orientation},
};
use static_cell::StaticCell;

static DISPLAY_BUFFER: StaticCell<[u8; 512]> = StaticCell::new();
static APP_STATE: Mutex<CriticalSectionRawMutex, RefCell<AppState>> =
    Mutex::new(RefCell::new(AppState::new()));

const SCREEN_W: i32 = 320;
const SCREEN_H: i32 = 480;
const ADC_HYSTERESIS: u16 = 50;
const ROW_HEIGHT: u32 = 32;
const PANEL_FILL: Rgb565 = Rgb565::new(0, 4, 6);
const CONTROL_Y: i32 = 404;
const CONTROL_H: i32 = 76;
const SOUND_W: i32 = 104;
const CHIP_W: i32 = 24;
const CHIP_GAP: i32 = 2;
const CHIPS_X: i32 = 106;
const TOUCH_VIZ_X: i32 = 16;
const TOUCH_VIZ_Y: i32 = 318;
const TOUCH_VIZ_W: i32 = 288;
const TOUCH_VIZ_H: i32 = 54;
const TOUCH_X_MIN: i32 = 2;
const TOUCH_X_MAX: i32 = 319;
const TOUCH_Y_MIN: i32 = 4;
const TOUCH_Y_MAX: i32 = 471;

const GT911_ADDR: u8 = 0x5D;

esp_bootloader_esp_idf::esp_app_desc!();

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum LedColor {
    Off,
    Red,
    Green,
    Blue,
    Yellow,
    Cyan,
    Magenta,
    White,
}

impl LedColor {
    fn name(self) -> &'static str {
        match self {
            Self::Off => "OFF",
            Self::Red => "RED",
            Self::Green => "GREEN",
            Self::Blue => "BLUE",
            Self::Yellow => "YELLOW",
            Self::Cyan => "CYAN",
            Self::Magenta => "MAGENTA",
            Self::White => "WHITE",
        }
    }

    fn rgb(self) -> (bool, bool, bool) {
        match self {
            Self::Off => (false, false, false),
            Self::Red => (true, false, false),
            Self::Green => (false, true, false),
            Self::Blue => (false, false, true),
            Self::Yellow => (true, true, false),
            Self::Cyan => (false, true, true),
            Self::Magenta => (true, false, true),
            Self::White => (true, true, true),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum UiButton {
    Sound,
}

#[derive(Clone, Copy)]
struct AppState {
    last_touch: Option<Point>,
    touch_available: bool,
    tap_count: u32,
    light_adc: u16,
    boot_pressed: bool,
    led_color: LedColor,
    sound_enabled: bool,
    beep_requests: u16,
    button_flash: Option<UiButton>,
    button_flash_ticks: u8,
    dirty: bool,
    sd_status: &'static str,
}

impl AppState {
    const fn new() -> Self {
        Self {
            last_touch: None,
            touch_available: false,
            tap_count: 0,
            light_adc: 0,
            boot_pressed: false,
            led_color: LedColor::Red,
            sound_enabled: false,
            beep_requests: 0,
            button_flash: None,
            button_flash_ticks: 0,
            dirty: true,
            sd_status: "N/A",
        }
    }
}

struct RgbResources {
    red: GPIO4<'static>,
    green: GPIO16<'static>,
    blue: GPIO17<'static>,
}

struct SensorResources {
    adc1: ADC1<'static>,
    photo: GPIO34<'static>,
    boot: GPIO0<'static>,
}

struct AudioResources {
    ledc: LEDC<'static>,
    tone: GPIO26<'static>,
}

fn with_state<R>(f: impl FnOnce(&mut AppState) -> R) -> R {
    APP_STATE.lock(|state| f(&mut state.borrow_mut()))
}

fn snapshot_state() -> AppState {
    APP_STATE.lock(|state| *state.borrow())
}

fn button_rect(button: UiButton) -> Rectangle {
    let x = match button {
        UiButton::Sound => 0,
    };
    Rectangle::new(Point::new(x, CONTROL_Y), Size::new(SOUND_W as u32, CONTROL_H as u32))
}

fn touch_viz_rect() -> Rectangle {
    Rectangle::new(
        Point::new(TOUCH_VIZ_X, TOUCH_VIZ_Y),
        Size::new(TOUCH_VIZ_W as u32, TOUCH_VIZ_H as u32),
    )
}

fn led_palette() -> [LedColor; 8] {
    [
        LedColor::Off,
        LedColor::Red,
        LedColor::Green,
        LedColor::Blue,
        LedColor::Yellow,
        LedColor::Cyan,
        LedColor::Magenta,
        LedColor::White,
    ]
}

fn color_chip_rect(index: usize) -> Rectangle {
    let x = CHIPS_X + index as i32 * (CHIP_W + CHIP_GAP);
    Rectangle::new(Point::new(x, CONTROL_Y), Size::new(CHIP_W as u32, CONTROL_H as u32))
}

fn detect_sound_button(point: Point) -> bool {
    button_rect(UiButton::Sound).contains(point)
}

fn detect_color_chip(point: Point) -> Option<LedColor> {
    led_palette()
        .into_iter()
        .enumerate()
        .find(|(idx, _)| color_chip_rect(*idx).contains(point))
        .map(|(_, color)| color)
}

fn transform_touch(raw_x: u16, raw_y: u16) -> Point {
    let measured_x = raw_y as i32;
    let measured_y = (raw_x as i32 * SCREEN_H) / 320;
    let rotated_x = (measured_x - TOUCH_X_MIN) * (SCREEN_W - 1) / (TOUCH_X_MAX - TOUCH_X_MIN);
    let rotated_y = (measured_y - TOUCH_Y_MIN) * (SCREEN_H - 1) / (TOUCH_Y_MAX - TOUCH_Y_MIN);
    let x = (SCREEN_W - 1) - (rotated_y * (SCREEN_W - 1) / (SCREEN_H - 1));
    let y = (SCREEN_H - 1) - (rotated_x * (SCREEN_H - 1) / (SCREEN_W - 1));
    Point::new(x.clamp(0, SCREEN_W - 1), y.clamp(0, SCREEN_H - 1))
}

fn set_led(output: &mut Output<'static>, on: bool) {
    if on {
        output.set_low();
    } else {
        output.set_high();
    }
}

fn set_rgb(
    red: &mut Output<'static>,
    green: &mut Output<'static>,
    blue: &mut Output<'static>,
    color: LedColor,
) {
    let (r, g, b) = color.rgb();
    set_led(red, r);
    set_led(green, g);
    set_led(blue, b);
}

fn trigger_button_flash(button: UiButton) {
    with_state(|state| {
        state.button_flash = Some(button);
        state.button_flash_ticks = 2;
        state.dirty = true;
    });
}

fn clear_row<D>(display: &mut D, y: i32)
where
    D: DrawTarget<Color = Rgb565>,
{
    Rectangle::new(Point::new(8, y - 20), Size::new(304, ROW_HEIGHT))
        .into_styled(PrimitiveStyle::with_fill(PANEL_FILL))
        .draw(display)
        .ok();
}

fn draw_status_row<D>(display: &mut D, title: &str, value: &str, y: i32)
where
    D: DrawTarget<Color = Rgb565>,
{
    let label_style = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let value_style = MonoTextStyle::new(&FONT_10X20, Rgb565::CYAN);

    Text::new(title, Point::new(12, y), label_style).draw(display).ok();
    Text::new(value, Point::new(154, y), value_style)
        .draw(display)
        .ok();
}

fn draw_button<D>(display: &mut D, button: UiButton, label: &str, highlighted: bool)
where
    D: DrawTarget<Color = Rgb565>,
{
    let rect = button_rect(button);
    let fill = if highlighted { Rgb565::WHITE } else { Rgb565::new(0, 12, 18) };
    let text_color = if highlighted { Rgb565::BLACK } else { Rgb565::WHITE };
    let style = PrimitiveStyleBuilder::new()
        .fill_color(fill)
        .stroke_color(Rgb565::CYAN)
        .stroke_width(2)
        .build();

    rect.into_styled(style).draw(display).ok();
    Text::with_alignment(
        label,
        rect.center() + Point::new(0, 6),
        MonoTextStyle::new(&FONT_6X12, text_color),
        Alignment::Center,
    )
    .draw(display)
    .ok();
}

fn led_chip_fill(color: LedColor) -> Rgb565 {
    match color {
        LedColor::Off => Rgb565::new(12, 4, 4),
        LedColor::Red => Rgb565::RED,
        LedColor::Green => Rgb565::GREEN,
        LedColor::Blue => Rgb565::BLUE,
        LedColor::Yellow => Rgb565::YELLOW,
        LedColor::Cyan => Rgb565::CYAN,
        LedColor::Magenta => Rgb565::MAGENTA,
        LedColor::White => Rgb565::WHITE,
    }
}

fn draw_led_palette<D>(display: &mut D, selected: LedColor)
where
    D: DrawTarget<Color = Rgb565>,
{
    for (idx, color) in led_palette().into_iter().enumerate() {
        let rect = color_chip_rect(idx);
        let selected_chip = color == selected;
        let is_off = color == LedColor::Off;
        let style = PrimitiveStyleBuilder::new()
            .fill_color(led_chip_fill(color))
            .stroke_color(if selected_chip { Rgb565::CYAN } else if is_off { Rgb565::RED } else { Rgb565::WHITE })
            .stroke_width(if selected_chip { 3 } else { 1 })
            .build();
        rect.into_styled(style).draw(display).ok();
    }
}

fn draw_light_bar<D>(display: &mut D, adc_value: u16)
where
    D: DrawTarget<Color = Rgb565>,
{
    let bar_x = 12i32;
    let bar_y = 174i32;
    let bar_max_w = 296u32;
    let bar_h = 8u32;
    let ratio = adc_value as u32 * bar_max_w / 4095;
    Rectangle::new(Point::new(bar_x, bar_y), Size::new(bar_max_w, bar_h))
        .into_styled(PrimitiveStyle::with_fill(Rgb565::new(6, 18, 6)))
        .draw(display)
        .ok();
    if ratio > 0 {
        Rectangle::new(Point::new(bar_x, bar_y), Size::new(ratio, bar_h))
            .into_styled(PrimitiveStyle::with_fill(Rgb565::new(0, 80, 20)))
            .draw(display)
            .ok();
    }
}

fn draw_touch_viz<D>(display: &mut D, touch: Option<Point>)
where
    D: DrawTarget<Color = Rgb565>,
{
    let rect = touch_viz_rect();
    rect.into_styled(
        PrimitiveStyleBuilder::new()
            .fill_color(Rgb565::BLACK)
            .stroke_color(Rgb565::new(10, 30, 31))
            .stroke_width(1)
            .build(),
    )
    .draw(display)
    .ok();

    Text::new(
        "touch viz",
        Point::new(rect.top_left.x + 8, rect.top_left.y + 16),
        MonoTextStyle::new(&FONT_6X12, Rgb565::new(18, 50, 18)),
    )
    .draw(display)
    .ok();

    if let Some(point) = touch {
        let plot_x = rect.top_left.x + 4 + (point.x * (TOUCH_VIZ_W - 9)) / (SCREEN_W - 1);
        let plot_y = rect.top_left.y + 20 + (point.y * (TOUCH_VIZ_H - 25)) / (SCREEN_H - 1);
        Rectangle::new(Point::new(plot_x - 3, plot_y - 3), Size::new(7, 7))
            .into_styled(PrimitiveStyle::with_fill(Rgb565::MAGENTA))
            .draw(display)
            .ok();
    }
}

fn draw_dashboard_full<D>(display: &mut D, state: AppState)
where
    D: DrawTarget<Color = Rgb565>,
{
    display.clear(Rgb565::BLACK).ok();

    // Header bar
    Rectangle::new(Point::zero(), Size::new(SCREEN_W as u32, 40))
        .into_styled(PrimitiveStyle::with_fill(Rgb565::new(0, 22, 10)))
        .draw(display)
        .ok();

    Text::with_alignment(
        "ESP32-3248S035 Hardware Demo",
        Point::new(160, 26),
        MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE),
        Alignment::Center,
    )
    .draw(display)
    .ok();

    // Status panel
    let panel_style = PrimitiveStyleBuilder::new()
        .stroke_color(Rgb565::new(10, 30, 31))
        .stroke_width(1)
        .fill_color(PANEL_FILL)
        .build();

    Rectangle::new(Point::new(8, 52), Size::new(304, 332))
        .into_styled(panel_style)
        .draw(display)
        .ok();

    // Status rows
    draw_status_row(display, "RGB LED", state.led_color.name(), 84);

    let mut touch_line: String<48> = String::new();
    match state.last_touch {
        Some(point) if state.touch_available => {
            let _ = write!(touch_line, "x={} y={}", point.x, point.y);
        }
        None if state.touch_available => {
            let _ = touch_line.push_str("idle");
        }
        _ => {
            let _ = touch_line.push_str("N/A");
        }
    }
    draw_status_row(display, "Touch", touch_line.as_str(), 126);

    let mut light_line: String<48> = String::new();
    let _ = write!(light_line, "{} / 4095", state.light_adc);
    draw_status_row(display, "Light ADC", light_line.as_str(), 168);
    draw_light_bar(display, state.light_adc);

    draw_status_row(
        display,
        "Boot BTN",
        if state.boot_pressed { "PRESSED" } else { "RELEASED" },
        210,
    );
    draw_status_row(
        display,
        "P4 Amp",
        if state.sound_enabled { "ACTIVE" } else { "OFF" },
        252,
    );
    let mut tap_line: String<32> = String::new();
    let _ = write!(tap_line, "{} taps", state.tap_count);
    draw_status_row(display, "Touches", tap_line.as_str(), 294);

    draw_touch_viz(display, state.last_touch);

    let sound_label = if state.sound_enabled { "AMP OFF" } else { "AMP ON" };
    let flash = if state.button_flash_ticks > 0 { state.button_flash } else { None };
    draw_button(display, UiButton::Sound, sound_label, flash == Some(UiButton::Sound));
    draw_led_palette(display, state.led_color);

    Text::with_alignment(
        "Touch controls RGB LED | P4 amp needs external speaker",
        Point::new(160, 392),
        MonoTextStyle::new(&FONT_6X12, Rgb565::new(18, 50, 18)),
        Alignment::Center,
    )
    .draw(display)
    .ok();
}

#[embassy_executor::task]
async fn display_task(
    spi: Spi<'static, esp_hal::Blocking>,
    cs_pin: GPIO15<'static>,
    dc_pin: GPIO2<'static>,
    backlight_pin: AnyPin<'static>,
) -> ! {
    let cs = Output::new(cs_pin, Level::High, OutputConfig::default());
    let spi_device = ExclusiveDevice::new_no_delay(spi, cs).unwrap();
    let dc = Output::new(dc_pin, Level::Low, OutputConfig::default());
    let buffer = DISPLAY_BUFFER.init([0; 512]);
    let di = SpiInterface::new(spi_device, dc, buffer);
    let mut delay = Delay::new();

    let mut display = Builder::new(ST7796, di)
        .display_size(320, 480)
        .color_order(ColorOrder::Bgr)
        .invert_colors(ColorInversion::Inverted)
        .orientation(Orientation::default().flip_vertical())
        .init(&mut delay)
        .unwrap();

    let mut backlight = Output::new(backlight_pin, Level::Low, OutputConfig::default());
    backlight.set_high();
    let mut prev_state: Option<AppState> = None;

    loop {
        let state = with_state(|state| {
            if state.button_flash_ticks > 0 {
                state.button_flash_ticks -= 1;
                if state.button_flash_ticks == 0 {
                    state.button_flash = None;
                }
            }
            let snapshot = *state;
            snapshot
        });

        if state.dirty {
            match prev_state {
                None => draw_dashboard_full(&mut display, state),
                Some(prev) => {
                    // Partial redraw: only update changed rows
                    if prev.led_color != state.led_color {
                        clear_row(&mut display, 84);
                        draw_status_row(&mut display, "RGB LED", state.led_color.name(), 84);
                    }

                    if prev.last_touch != state.last_touch || prev.touch_available != state.touch_available {
                        let mut touch_line: String<48> = String::new();
                        match state.last_touch {
                            Some(point) if state.touch_available => {
                                let _ = write!(touch_line, "x={} y={}", point.x, point.y);
                            }
                            None if state.touch_available => {
                                let _ = touch_line.push_str("idle");
                            }
                            _ => {
                                let _ = touch_line.push_str("N/A");
                            }
                        }
                        clear_row(&mut display, 126);
                        draw_status_row(&mut display, "Touch", touch_line.as_str(), 126);
                    }

                    if prev.light_adc != state.light_adc {
                        let mut light_line: String<32> = String::new();
                        let _ = write!(light_line, "{} / 4095", state.light_adc);
                        clear_row(&mut display, 168);
                        draw_status_row(&mut display, "Light ADC", light_line.as_str(), 168);
                        draw_light_bar(&mut display, state.light_adc);
                    }

                    if prev.boot_pressed != state.boot_pressed {
                        clear_row(&mut display, 210);
                        draw_status_row(
                            &mut display,
                            "Boot BTN",
                            if state.boot_pressed { "PRESSED" } else { "RELEASED" },
                            210,
                        );
                    }

                    if prev.sound_enabled != state.sound_enabled {
                        clear_row(&mut display, 252);
                        draw_status_row(
                            &mut display,
                            "P4 Amp",
                            if state.sound_enabled { "ACTIVE" } else { "OFF" },
                            252,
                        );
                    }

                    if prev.tap_count != state.tap_count {
                        let mut tap_line: String<32> = String::new();
                        let _ = write!(tap_line, "{} taps", state.tap_count);
                        clear_row(&mut display, 294);
                        draw_status_row(&mut display, "Touches", tap_line.as_str(), 294);
                    }

                    if prev.last_touch != state.last_touch {
                        draw_touch_viz(&mut display, state.last_touch);
                    }

                    let sound_label = if state.sound_enabled { "AMP OFF" } else { "AMP ON" };
                    let flash = if state.button_flash_ticks > 0 { state.button_flash } else { None };
                    draw_button(&mut display, UiButton::Sound, sound_label, flash == Some(UiButton::Sound));
                    draw_led_palette(&mut display, state.led_color);
                }
            }
            with_state(|s| s.dirty = false);
            prev_state = Some(state);
        }
        Timer::after(Duration::from_millis(50)).await;
    }
}

#[embassy_executor::task]
async fn touch_task(
    i2c0: I2C0<'static>,
    scl: GPIO32<'static>,
    sda: GPIO33<'static>,
    rst: GPIO25<'static>,
) -> ! {
    // Hardware reset of GT911
    let mut reset = Output::new(rst, Level::High, OutputConfig::default());
    let delay = Delay::new();
    reset.set_low();
    delay.delay_millis(10);
    reset.set_high();
    delay.delay_millis(255);

    // Create I2C at 400kHz
    let i2c = I2c::new(
        i2c0,
        I2cConfig::default().with_frequency(Rate::from_khz(400)),
    )
    .unwrap()
    .with_sda(sda)
    .with_scl(scl);

    let mut i2c = i2c.into_async();

    esp_println::println!("=== GT911 Touch Init (polling mode) ===");

    // Probe I2C to verify GT911 is present
    let mut probe_buf = [0u8; 4];
    let mut found = false;
    let mut chip_addr = GT911_ADDR;

    for &addr in &[0x5D, 0x14] {
        let _ = i2c.write_async(addr, &[0x80, 0x40, 0]).await;
        match i2c.write_read_async(addr, &[0x81, 0x40], &mut probe_buf).await {
            Ok(()) => {
                esp_println::println!(
                    "GT911 at 0x{:02X}: product_id=[{:02X} {:02X} {:02X} {:02X}] ({:?})",
                    addr, probe_buf[0], probe_buf[1], probe_buf[2], probe_buf[3],
                    core::str::from_utf8(&probe_buf)
                );
                if &probe_buf[..3] == b"911" {
                    found = true;
                    chip_addr = addr;
                    let _ = i2c.write_async(addr, &[0x81, 0x4E, 0x00]).await;
                    esp_println::println!("GT911 initialized at 0x{:02X} (polling mode, no IRQ)", addr);
                    break;
                }
            }
            Err(_) => {
                esp_println::println!("GT911 not found at 0x{:02X}", addr);
            }
        }
    }

    if !found {
        esp_println::println!("No GT911 found on I2C - touch unavailable");
        with_state(|state| {
            state.touch_available = false;
            state.dirty = true;
        });
        // Enter idle loop — display still works, just no touch
        loop {
            Timer::after(Duration::from_secs(5)).await;
        }
    }

    with_state(|state| {
        state.touch_available = true;
        state.dirty = true;
    });

    esp_println::println!("Touch polling loop started");

    loop {
        let mut status_buf = [0u8; 1];
        let mut touch_buf = [0u8; 8];

        match i2c.write_read_async(chip_addr, &[0x81, 0x4E], &mut status_buf).await {
            Ok(()) => {
                let status = status_buf[0];
                let buffer_ready = (status & 0x80) != 0;
                let num_points = status & 0x0F;

                if buffer_ready && num_points > 0 {
                    match i2c.write_read_async(chip_addr, &[0x81, 0x4F], &mut touch_buf).await {
                        Ok(()) => {
                            let raw_x = u16::from_le_bytes([touch_buf[1], touch_buf[2]]);
                            let raw_y = u16::from_le_bytes([touch_buf[3], touch_buf[4]]);
                            let mapped = transform_touch(raw_x, raw_y);

                            let is_touch_down = with_state(|state| {
                                let just_touched = state.last_touch.is_none();
                                state.last_touch = Some(mapped);
                                if just_touched {
                                    state.tap_count = state.tap_count.wrapping_add(1);
                                }
                                state.dirty = true;
                                just_touched
                            });

                            if is_touch_down {
                                esp_println::println!(
                                    "touch: raw=({}, {}) mapped=({}, {})",
                                    raw_x, raw_y, mapped.x, mapped.y
                                );

                                if detect_sound_button(mapped) {
                                    let enabled = with_state(|state| {
                                        state.sound_enabled = !state.sound_enabled;
                                        state.beep_requests = state.beep_requests.wrapping_add(1);
                                        state.dirty = true;
                                        state.sound_enabled
                                    });
                                    trigger_button_flash(UiButton::Sound);
                                    esp_println::println!(
                                        "touch btn: sound {}",
                                        if enabled { "ON" } else { "OFF" }
                                    );
                                } else if let Some(color) = detect_color_chip(mapped) {
                                    with_state(|state| {
                                        state.led_color = color;
                                        state.beep_requests = state.beep_requests.wrapping_add(1);
                                        state.dirty = true;
                                    });
                                    esp_println::println!("touch color: {}", color.name());
                                }
                            }
                        }
                        Err(e) => {
                            esp_println::println!("touch point read err");
                            let _ = e;
                        }
                    }
                } else {
                    let had_touch = with_state(|state| {
                        let had = state.last_touch.is_some();
                        state.last_touch = None;
                        had
                    });
                    if had_touch {
                        esp_println::println!("touch: released");
                        with_state(|s| s.dirty = true);
                    }
                }

                // Clear status register
                let _ = i2c.write_async(chip_addr, &[0x81, 0x4E, 0x00]).await;
            }
            Err(_) => {
                // I2C error — retry next cycle
            }
        }

        Timer::after(Duration::from_millis(16)).await;
    }
}

#[embassy_executor::task]
async fn rgb_task(resources: RgbResources) -> ! {
    let mut red = Output::new(resources.red, Level::High, OutputConfig::default());
    let mut green = Output::new(resources.green, Level::High, OutputConfig::default());
    let mut blue = Output::new(resources.blue, Level::High, OutputConfig::default());
    let mut last_color = LedColor::Off;

    loop {
        let color = snapshot_state().led_color;
        if color != last_color {
            set_rgb(&mut red, &mut green, &mut blue, color);
            last_color = color;
        }
        Timer::after(Duration::from_millis(40)).await;
    }
}

#[embassy_executor::task]
async fn sensor_task(resources: SensorResources) -> ! {
    let mut adc_config = AdcConfig::new();
    let mut photo_pin: AdcPin<GPIO34<'static>, ADC1<'static>> =
        adc_config.enable_pin(resources.photo, Attenuation::_11dB);
    let mut adc = Adc::new(resources.adc1, adc_config);
    let boot = Input::new(resources.boot, InputConfig::default().with_pull(Pull::Up));

    loop {
        let adc_value = loop {
            match adc.read_oneshot(&mut photo_pin) {
                Ok(value) => break value,
                Err(_) => {}
            }
        };

        let boot_pressed = boot.is_low();

        with_state(|state| {
            let adc_changed = adc_value.abs_diff(state.light_adc) > ADC_HYSTERESIS;
            let btn_changed = state.boot_pressed != boot_pressed;
            if adc_changed {
                state.light_adc = adc_value;
            }
            state.boot_pressed = boot_pressed;
            if adc_changed || btn_changed {
                state.dirty = true;
            }
        });

        Timer::after(Duration::from_millis(400)).await;
    }
}

#[embassy_executor::task]
async fn audio_task(resources: AudioResources) -> ! {
    let mut ledc = Ledc::new(resources.ledc);
    ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);

    let mut timer0 = ledc.timer::<LowSpeed>(timer::Number::Timer0);
    timer0
        .configure(timer::config::Config {
            duty: timer::config::Duty::Duty8Bit,
            clock_source: timer::LSClockSource::APBClk,
            frequency: Rate::from_hz(440),
        })
        .unwrap();

    let mut channel0 = ledc.channel(channel::Number::Channel0, resources.tone);
    channel0
        .configure(channel::config::Config {
            timer: &timer0,
            duty_pct: 0,
            drive_mode: DriveMode::PushPull,
        })
        .unwrap();

    let mut last_enabled = false;
    let mut boot_beep_done = false;
    let mut handled_beep_requests: u16 = 0;

    loop {
        let state = snapshot_state();
        let enabled = state.sound_enabled;
        let pending_touch_beep = state.beep_requests != handled_beep_requests;

        if !boot_beep_done {
            channel0.set_duty(75).unwrap();
            esp_println::println!("audio: boot beep (200ms)");
            Timer::after(Duration::from_millis(200)).await;
            channel0.set_duty(0).unwrap();
            Timer::after(Duration::from_millis(100)).await;
            channel0.set_duty(75).unwrap();
            esp_println::println!("audio: boot beep 2 (200ms)");
            Timer::after(Duration::from_millis(200)).await;
            channel0.set_duty(0).unwrap();
            esp_println::println!("audio: boot beep done");
            boot_beep_done = true;
            continue;
        }

        if pending_touch_beep {
            handled_beep_requests = state.beep_requests;
            esp_println::println!("audio: touch chirp");
            channel0.set_duty(85).unwrap();
            Timer::after(Duration::from_millis(140)).await;
            if !enabled {
                channel0.set_duty(0).unwrap();
            }
            Timer::after(Duration::from_millis(50)).await;
            continue;
        }

        if enabled {
            channel0.set_duty(75).unwrap();
            if !last_enabled {
                esp_println::println!("audio: tone enabled");
            }
        } else {
            channel0.set_duty(0).unwrap();
            if last_enabled {
                esp_println::println!("audio: tone disabled");
            }
        }

        last_enabled = enabled;
        Timer::after(Duration::from_millis(200)).await;
    }
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();
    esp_println::println!("Hardware demo started!");

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    with_state(|state| {
        state.sd_status = "N/A";
    });
    esp_println::println!("SD card init status: SD: N/A");

    // SPI2 for display (exclusive, no sharing needed)
    let spi = Spi::new(
        peripherals.SPI2,
        SpiConfig::default()
            .with_frequency(Rate::from_mhz(10))
            .with_mode(Mode::_0),
    )
    .unwrap()
    .with_sck(peripherals.GPIO14)
    .with_mosi(peripherals.GPIO13)
    .with_miso(peripherals.GPIO12);

    let rgb_resources = RgbResources {
        red: peripherals.GPIO4,
        green: peripherals.GPIO16,
        blue: peripherals.GPIO17,
    };

    let sensor_resources = SensorResources {
        adc1: peripherals.ADC1,
        photo: peripherals.GPIO34,
        boot: peripherals.GPIO0,
    };

    let audio_resources = AudioResources {
        ledc: peripherals.LEDC,
        tone: peripherals.GPIO26,
    };

    spawner
        .spawn(display_task(
            spi,
            peripherals.GPIO15,
            peripherals.GPIO2,
            unsafe { AnyPin::steal(27) },
        ))
        .unwrap();
    spawner
        .spawn(touch_task(
            peripherals.I2C0,
            peripherals.GPIO32,
            peripherals.GPIO33,
            peripherals.GPIO25,
        ))
        .unwrap();
    spawner.spawn(rgb_task(rgb_resources)).unwrap();
    spawner.spawn(sensor_task(sensor_resources)).unwrap();
    spawner.spawn(audio_task(audio_resources)).unwrap();

    loop {
        let state = snapshot_state();
        esp_println::println!(
            "status: led={} adc={} sound={} boot={} touch={}",
            state.led_color.name(),
            state.light_adc,
            if state.sound_enabled { "on" } else { "off" },
            if state.boot_pressed { "pressed" } else { "released" },
            if state.touch_available { "ok" } else { "n/a" },
        );
        Timer::after(Duration::from_secs(2)).await;
    }
}
