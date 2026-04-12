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
    peripherals::{ADC1, GPIO0, GPIO2, GPIO4, GPIO12, GPIO13, GPIO14, GPIO15, GPIO16, GPIO17, GPIO21, GPIO25, GPIO26, GPIO32, GPIO33, GPIO34, I2C0, LEDC, SPI2},
    spi::{Mode, master::{Config as SpiConfig, Spi}},
    time::Rate,
    timer::timg::TimerGroup,
};
use gt9x::{Gt911, Gt9x};
use heapless::String;
use mipidsi::{
    Builder,
    interface::SpiInterface,
    models::ST7796,
    options::{ColorInversion, ColorOrder, Orientation},
};
use static_cell::StaticCell;

static DISPLAY_BUFFER: StaticCell<[u8; 512]> = StaticCell::new();
static TOUCH_BUFFER: StaticCell<[u8; 64]> = StaticCell::new();
static APP_STATE: Mutex<CriticalSectionRawMutex, RefCell<AppState>> =
    Mutex::new(RefCell::new(AppState::new()));

const SCREEN_W: i32 = 320;
const SCREEN_H: i32 = 480;
const BUTTON_Y: i32 = 408;
const BUTTON_H: i32 = 54;
const BUTTON_W: i32 = 94;
const BUTTON_GAP: i32 = 9;
const GT911_ADDR_PRIMARY: u8 = 0x5D;
const GT911_ADDR_ALT: u8 = 0x14;
const GT911_PROBE: [u8; 2] = [0x81, 0x4E];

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
    const ALL: [Self; 8] = [
        Self::Off,
        Self::Red,
        Self::Green,
        Self::Blue,
        Self::Yellow,
        Self::Cyan,
        Self::Magenta,
        Self::White,
    ];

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
    RgbNext,
    Clear,
}

#[derive(Clone, Copy)]
struct AppState {
    last_touch: Option<Point>,
    touch_available: bool,
    light_adc: u16,
    boot_pressed: bool,
    led_color: LedColor,
    led_index: usize,
    sound_enabled: bool,
    button_flash: Option<UiButton>,
    button_flash_ticks: u8,
    clear_requested: bool,
    dirty: bool,
    sd_status: &'static str,
}

impl AppState {
    const fn new() -> Self {
        Self {
            last_touch: None,
            touch_available: false,
            light_adc: 0,
            boot_pressed: false,
            led_color: LedColor::Red,
            led_index: 1,
            sound_enabled: false,
            button_flash: None,
            button_flash_ticks: 0,
            clear_requested: true,
            dirty: true,
            sd_status: "N/A (SPI3 skipped)",
        }
    }
}

struct DisplayResources {
    spi2: SPI2<'static>,
    sck: GPIO14<'static>,
    mosi: GPIO13<'static>,
    miso: GPIO12<'static>,
    cs: GPIO15<'static>,
    dc: GPIO2<'static>,
    backlight: AnyPin<'static>,
}

struct TouchResources {
    i2c0: I2C0<'static>,
    scl: GPIO32<'static>,
    sda: GPIO33<'static>,
    int: GPIO21<'static>,
    rst: GPIO25<'static>,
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
        UiButton::Sound => 8,
        UiButton::RgbNext => 8 + BUTTON_W + BUTTON_GAP,
        UiButton::Clear => 8 + (BUTTON_W + BUTTON_GAP) * 2,
    };
    Rectangle::new(Point::new(x, BUTTON_Y), Size::new(BUTTON_W as u32, BUTTON_H as u32))
}

fn detect_button(point: Point) -> Option<UiButton> {
    [UiButton::Sound, UiButton::RgbNext, UiButton::Clear]
        .into_iter()
        .find(|button| button_rect(*button).contains(point))
}

fn transform_touch(raw_x: u16, raw_y: u16) -> Point {
    let x = raw_y as i32;
    let y = (SCREEN_H - 1) - raw_x as i32;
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

fn next_led_color(index: usize) -> (usize, LedColor) {
    let next = (index + 1) % LedColor::ALL.len();
    (next, LedColor::ALL[next])
}

fn trigger_button_flash(button: UiButton) {
    with_state(|state| {
        state.button_flash = Some(button);
        state.button_flash_ticks = 2;
        state.dirty = true;
        if matches!(button, UiButton::Clear) {
            state.clear_requested = true;
        }
    });
}

async fn scan_i2c_address(i2c: &mut I2c<'_, esp_hal::Async>, addr: u8) -> bool {
    i2c.write_async(addr, &GT911_PROBE).await.is_ok()
}

async fn dump_i2c_registers(
    i2c: &mut I2c<'_, esp_hal::Async>,
    addr: u8,
    reg: &[u8],
    len: usize,
    label: &str,
) {
    let mut buf = [0u8; 8];
    match i2c.write_read_async(addr, reg, &mut buf[..len]).await {
        Ok(()) => {
            let hex: String<32> = buf[..len]
                .iter()
                .fold(String::new(), |mut s, b| {
                    let _ = write!(s, "{:02X} ", b);
                    s
                });
            let ascii: String<32> = buf[..len]
                .iter()
                .fold(String::new(), |mut s, b| {
                    let c = if *b >= 0x20 && *b < 0x7F { *b as char } else { '.' };
                    let _ = s.push(c);
                    s
                });
            esp_println::println!("I2C 0x{:02X} {} [{}]: {} | {}", addr, label, len, hex, ascii);
        }
        Err(_) => {
            esp_println::println!("I2C 0x{:02X} {} read FAILED", addr, label);
        }
    }
}

async fn touch_unavailable_loop() -> ! {
    loop {
        Timer::after(Duration::from_secs(1)).await;
    }
}

fn draw_row<D>(display: &mut D, title: &str, value: &str, y: i32)
where
    D: DrawTarget<Color = Rgb565>,
{
    let label_style = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let value_style = MonoTextStyle::new(&FONT_10X20, Rgb565::CYAN);

    Text::new(title, Point::new(12, y), label_style)
        .draw(display)
        .ok();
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
    let text = if highlighted { Rgb565::BLACK } else { Rgb565::WHITE };
    let style = PrimitiveStyleBuilder::new()
        .fill_color(fill)
        .stroke_color(Rgb565::CYAN)
        .stroke_width(2)
        .build();

    rect.into_styled(style).draw(display).ok();
    Text::with_alignment(
        label,
        rect.center() + Point::new(0, 6),
        MonoTextStyle::new(&FONT_6X12, text),
        Alignment::Center,
    )
    .draw(display)
    .ok();
}

fn draw_dashboard<D>(display: &mut D, state: AppState)
where
    D: DrawTarget<Color = Rgb565>,
{
    display.clear(Rgb565::BLACK).ok();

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

    let panel_style = PrimitiveStyleBuilder::new()
        .stroke_color(Rgb565::new(10, 30, 31))
        .stroke_width(1)
        .fill_color(Rgb565::new(0, 4, 6))
        .build();

    Rectangle::new(Point::new(8, 52), Size::new(304, 332))
        .into_styled(panel_style)
        .draw(display)
        .ok();

    let mut touch_line: String<48> = String::new();
    match state.last_touch {
        Some(point) if state.touch_available => {
            let _ = write!(touch_line, "x={} y={}", point.x, point.y);
        }
        None if state.touch_available => {
            let _ = touch_line.push_str("none");
        }
        _ => {
            let _ = touch_line.push_str("N/A");
        }
    }

    let mut light_line: String<48> = String::new();
    let _ = write!(light_line, "{} / 4095", state.light_adc);

    draw_row(display, "RGB LED", state.led_color.name(), 84);
    draw_row(display, "Touch", touch_line.as_str(), 126);
    draw_row(display, "Light ADC", light_line.as_str(), 168);
    draw_row(
        display,
        "Boot BTN",
        if state.boot_pressed { "PRESSED" } else { "RELEASED" },
        210,
    );
    draw_row(
        display,
        "Audio",
        if state.sound_enabled { "ENABLED" } else { "MUTED" },
        252,
    );
    draw_row(display, "Serial", "ACTIVE", 294);
    draw_row(display, "SD", state.sd_status, 336);

    let sound_label = if state.sound_enabled { "SOUND OFF" } else { "SOUND ON" };
    let flash = if state.button_flash_ticks > 0 { state.button_flash } else { None };
    draw_button(display, UiButton::Sound, sound_label, flash == Some(UiButton::Sound));
    draw_button(display, UiButton::RgbNext, "RGB NEXT", flash == Some(UiButton::RgbNext));
    draw_button(display, UiButton::Clear, "CLR SCREEN", flash == Some(UiButton::Clear));

    Text::with_alignment(
        "Touch buttons below • RGB auto-cycles • serial logs active",
        Point::new(160, 392),
        MonoTextStyle::new(&FONT_6X12, Rgb565::new(18, 50, 18)),
        Alignment::Center,
    )
    .draw(display)
    .ok();
}

#[embassy_executor::task]
async fn display_task(resources: DisplayResources) -> ! {
    let spi = Spi::new(
        resources.spi2,
        SpiConfig::default()
            .with_frequency(Rate::from_mhz(10))
            .with_mode(Mode::_0),
    )
    .unwrap()
    .with_sck(resources.sck)
    .with_mosi(resources.mosi)
    .with_miso(resources.miso);

    let cs = Output::new(resources.cs, Level::High, OutputConfig::default());
    let spi_device = ExclusiveDevice::new_no_delay(spi, cs).unwrap();
    let dc = Output::new(resources.dc, Level::Low, OutputConfig::default());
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

    let mut backlight = Output::new(resources.backlight, Level::Low, OutputConfig::default());
    backlight.set_high();

    loop {
        let state = with_state(|state| {
            if state.button_flash_ticks > 0 {
                state.button_flash_ticks -= 1;
                if state.button_flash_ticks == 0 {
                    state.button_flash = None;
                }
            }
            let snapshot = *state;
            state.clear_requested = false;
            snapshot
        });

        if state.dirty {
            draw_dashboard(&mut display, state);
            with_state(|s| s.dirty = false);
        }
        Timer::after(Duration::from_millis(100)).await;
    }
}

#[embassy_executor::task]
async fn touch_task(resources: TouchResources) -> ! {
    let mut reset = Output::new(resources.rst, Level::High, OutputConfig::default());
    let delay = Delay::new();
    reset.set_low();
    delay.delay_millis(10);
    reset.set_high();
    delay.delay_millis(255);

    let int = Input::new(resources.int, InputConfig::default().with_pull(Pull::Up));
    let i2c = I2c::new(
        resources.i2c0,
        I2cConfig::default().with_frequency(Rate::from_khz(100)),
    )
    .unwrap()
    .with_sda(resources.sda)
    .with_scl(resources.scl);

    let mut i2c = i2c.into_async();

    esp_println::println!("=== Touch IC Identification ===");

    for addr in [0x5D, 0x14, 0x38, 0x2A] {
        let ack = scan_i2c_address(&mut i2c, addr).await;
        esp_println::println!("I2C probe 0x{:02X}: {}", addr, if ack { "ACK" } else { "no ACK" });
    }

    if scan_i2c_address(&mut i2c, GT911_ADDR_PRIMARY).await {
        esp_println::println!("--- Dumping registers at 0x5D ---");
        let _ = i2c.write_async(GT911_ADDR_PRIMARY, &[0x80, 0x40, 0]).await;
        dump_i2c_registers(&mut i2c, GT911_ADDR_PRIMARY, &[0x81, 0x40], 4, "prod_id").await;
        dump_i2c_registers(&mut i2c, GT911_ADDR_PRIMARY, &[0x81, 0x42], 4, "fw_ver").await;
        dump_i2c_registers(&mut i2c, GT911_ADDR_PRIMARY, &[0x81, 0x4E], 1, "status").await;
    }

    if scan_i2c_address(&mut i2c, 0x38).await {
        esp_println::println!("--- Dumping registers at 0x38 (FT6x36?) ---");
        dump_i2c_registers(&mut i2c, 0x38, &[0xA3], 1, "FT_chip_id").await;
        dump_i2c_registers(&mut i2c, 0x38, &[0xA6], 3, "FT_fw_ver").await;
        dump_i2c_registers(&mut i2c, 0x38, &[0x00], 1, "FT_status").await;
    }

    let found_primary = scan_i2c_address(&mut i2c, GT911_ADDR_PRIMARY).await;
    let found_alt = scan_i2c_address(&mut i2c, GT911_ADDR_ALT).await;

    let addr_order = match (found_primary, found_alt) {
        (true, true) => [Some(GT911_ADDR_PRIMARY), Some(GT911_ADDR_ALT)],
        (true, false) => [Some(GT911_ADDR_PRIMARY), None],
        (false, true) => [Some(GT911_ADDR_ALT), Some(GT911_ADDR_PRIMARY)],
        (false, false) => {
            esp_println::println!("No I2C touch device found at 0x5D or 0x14");
            esp_println::println!("=== Touch identification complete ===");
            touch_unavailable_loop().await;
        }
    };

    let chip_addr = addr_order[0].unwrap();
    esp_println::println!("touch I2C device detected at 0x{:02X}", chip_addr);

    let mut chip_buf = [0u8; 4];
    let mut initialized = false;

    for &addr in addr_order.iter().flatten() {
        let _ = i2c.write_async(addr, &[0x80, 0x40, 0]).await;
        match i2c.write_read_async(addr, &[0x81, 0x40], &mut chip_buf).await {
            Ok(()) => {
                let product_id_matches = chip_buf[..3] == [b'9', b'1', b'1'];
                esp_println::println!(
                    "GT911 at 0x{:02X}: product_id=[{:02X} {:02X} {:02X} {:02X}] match={}",
                    addr, chip_buf[0], chip_buf[1], chip_buf[2], chip_buf[3], product_id_matches
                );

                if product_id_matches {
                    let _ = i2c.write_async(addr, &[0x81, 0x4E, 0x00]).await;
                    esp_println::println!("GT911 manually initialized at 0x{:02X}", addr);
                    initialized = true;
                    break;
                }
            }
            Err(_) => {
                esp_println::println!("GT911 register read failed at 0x{:02X}", addr);
            }
        }
    }

    if !initialized {
        esp_println::println!("GT911 init failed - chip may be FT6x36 or other variant");
        esp_println::println!("=== Touch identification complete ===");
        touch_unavailable_loop().await;
    }

    with_state(|state| {
        state.touch_available = true;
        state.dirty = true;
    });

    let buf = TOUCH_BUFFER.init([0; 64]);
    let mut touch = Gt9x::<Gt911, _, _, _>::new_int(i2c, buf, int);
    touch.set_i2c_addr(chip_addr);

    loop {
        touch.int.as_mut().unwrap().wait_for_rising_edge().await;

        if touch.write_read::<()>(b"\x81\x4E", 1).await.is_err() {
            esp_println::println!("touch status read error");
            continue;
        }

        let status = touch.buf[0];
        let ready = (status & 0x80) != 0;
        let count = status & 0x0f;

        if !ready || count == 0 {
            let _ = touch.write::<()>(b"\x81\x4E\x00").await;
            continue;
        }

        if touch.write_read::<()>(b"\x81\x4F", 8).await.is_err() {
            esp_println::println!("touch point read error");
            let _ = touch.write::<()>(b"\x81\x4E\x00").await;
            continue;
        }

        let raw_x = u16::from_le_bytes([touch.buf[1], touch.buf[2]]);
        let raw_y = u16::from_le_bytes([touch.buf[3], touch.buf[4]]);
        let mapped = transform_touch(raw_x, raw_y);
        let _ = touch.write::<()>(b"\x81\x4E\x00").await;

        esp_println::println!("touch: raw=({}, {}) mapped=({}, {})", raw_x, raw_y, mapped.x, mapped.y);
        with_state(|state| { state.last_touch = Some(mapped); state.dirty = true; });

        if let Some(button) = detect_button(mapped) {
            trigger_button_flash(button);
            match button {
                UiButton::Sound => {
                    let enabled = with_state(|state| {
                        state.sound_enabled = !state.sound_enabled;
                        state.dirty = true;
                        state.sound_enabled
                    });
                    esp_println::println!(
                        "touch button: sound {}",
                        if enabled { "enabled" } else { "disabled" }
                    );
                }
                UiButton::RgbNext => {
                    with_state(|state| {
                        let (next_idx, next_color) = next_led_color(state.led_index);
                        state.led_index = next_idx;
                        state.led_color = next_color;
                        state.dirty = true;
                    });
                    esp_println::println!("touch button: rgb next");
                }
                UiButton::Clear => {
                    esp_println::println!("touch button: clear screen");
                }
            }
        }
    }
}

#[embassy_executor::task]
async fn rgb_task(resources: RgbResources) -> ! {
    let mut red = Output::new(resources.red, Level::High, OutputConfig::default());
    let mut green = Output::new(resources.green, Level::High, OutputConfig::default());
    let mut blue = Output::new(resources.blue, Level::High, OutputConfig::default());

    loop {
        let color = with_state(|state| {
            let color = state.led_color;
            let (next_idx, next_color) = next_led_color(state.led_index);
            state.led_index = next_idx;
            state.led_color = next_color;
            color
        });

        set_rgb(&mut red, &mut green, &mut blue, color);
        Timer::after(Duration::from_millis(500)).await;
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
            let adc_changed = state.light_adc != adc_value;
            let btn_changed = state.boot_pressed != boot_pressed;
            state.light_adc = adc_value;
            state.boot_pressed = boot_pressed;
            if adc_changed || btn_changed {
                state.dirty = true;
            }
        });
        esp_println::println!("sensor: adc={} boot={}", adc_value, if boot_pressed { "pressed" } else { "released" });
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

    loop {
        let enabled = snapshot_state().sound_enabled;

        if !boot_beep_done {
            channel0.set_duty(50).unwrap();
            esp_println::println!("audio: boot beep (200ms)");
            Timer::after(Duration::from_millis(200)).await;
            channel0.set_duty(0).unwrap();
            Timer::after(Duration::from_millis(100)).await;
            channel0.set_duty(50).unwrap();
            esp_println::println!("audio: boot beep 2 (200ms)");
            Timer::after(Duration::from_millis(200)).await;
            channel0.set_duty(0).unwrap();
            esp_println::println!("audio: boot beep done");
            boot_beep_done = true;
            continue;
        }

        if enabled {
            channel0.set_duty(50).unwrap();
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
        state.sd_status = "N/A (separate SPI3 demo skipped)";
    });
    esp_println::println!("SD card init status: SD: N/A (separate SPI3 demo skipped)");

    let display_resources = DisplayResources {
        spi2: peripherals.SPI2,
        sck: peripherals.GPIO14,
        mosi: peripherals.GPIO13,
        miso: peripherals.GPIO12,
        cs: peripherals.GPIO15,
        dc: peripherals.GPIO2,
        backlight: unsafe { AnyPin::steal(27) },
    };

    let touch_resources = TouchResources {
        i2c0: peripherals.I2C0,
        scl: peripherals.GPIO32,
        sda: peripherals.GPIO33,
        int: peripherals.GPIO21,
        rst: peripherals.GPIO25,
    };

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

    spawner.spawn(display_task(display_resources)).unwrap();
    spawner.spawn(touch_task(touch_resources)).unwrap();
    spawner.spawn(rgb_task(rgb_resources)).unwrap();
    spawner.spawn(sensor_task(sensor_resources)).unwrap();
    spawner.spawn(audio_task(audio_resources)).unwrap();

    loop {
        let state = snapshot_state();
        esp_println::println!(
            "status: led={} adc={} sound={} boot={}",
            state.led_color.name(),
            state.light_adc,
            if state.sound_enabled { "on" } else { "off" },
            if state.boot_pressed { "pressed" } else { "released" },
        );
        Timer::after(Duration::from_secs(2)).await;
    }
}
