#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use embedded_graphics::{
    mono_font::{
        ascii::FONT_6X12,
        MonoTextStyle,
        ascii::FONT_10X20 as PROFONT_24X36,
    },
    pixelcolor::Rgb565,
    prelude::*,
    text::{Alignment, Text},
};
use embedded_hal_bus::spi::ExclusiveDevice;
use esp_backtrace as _;
use esp_hal::{
    clock::CpuClock,
    delay::Delay,
    gpio::{AnyPin, Level, Output, OutputConfig},
    spi::{
        Mode,
        master::{Config as SpiConfig, Spi},
    },
    time::Rate,
    timer::timg::TimerGroup,
};
use mipidsi::{Builder, interface::SpiInterface, models::ST7796, options::{ColorOrder, ColorInversion, Orientation}};
use static_cell::StaticCell;

static BUFFER: StaticCell<[u8; 512]> = StaticCell::new();

esp_bootloader_esp_idf::esp_app_desc!();

#[embassy_executor::task]
async fn blink_rgb_led(
    mut red: Output<'static>,
    mut green: Output<'static>,
    mut blue: Output<'static>,
) -> ! {
    loop {
        set_rgb(&mut red, &mut green, &mut blue, true, false, false);
        Timer::after(Duration::from_millis(500)).await;

        set_rgb(&mut red, &mut green, &mut blue, false, true, false);
        Timer::after(Duration::from_millis(500)).await;

        set_rgb(&mut red, &mut green, &mut blue, false, false, true);
        Timer::after(Duration::from_millis(500)).await;
    }
}

fn set_rgb(
    red: &mut Output<'static>,
    green: &mut Output<'static>,
    blue: &mut Output<'static>,
    red_on: bool,
    green_on: bool,
    blue_on: bool,
) {
    set_led(red, red_on);
    set_led(green, green_on);
    set_led(blue, blue_on);
}

fn set_led(led: &mut Output<'static>, on: bool) {
    if on {
        led.set_low();
    } else {
        led.set_high();
    }
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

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

    let cs = Output::new(peripherals.GPIO15, Level::High, OutputConfig::default());
    let spi_device = ExclusiveDevice::new_no_delay(spi, cs).unwrap();
    let dc = Output::new(peripherals.GPIO2, Level::Low, OutputConfig::default());

    let buffer = BUFFER.init([0u8; 512]);
    let di = SpiInterface::new(spi_device, dc, buffer);
    let mut delay = Delay::new();

    let mut display = Builder::new(ST7796, di)
        .display_size(320, 480)
        .color_order(ColorOrder::Bgr)
        .invert_colors(ColorInversion::Inverted)
        .orientation(Orientation::default().flip_vertical())
        .init(&mut delay)
        .unwrap();

    let mut backlight = Output::new(unsafe { AnyPin::steal(27) }, Level::Low, OutputConfig::default());
    backlight.set_high();

    display.clear(Rgb565::BLACK).unwrap();

    let hello_style = MonoTextStyle::new(&PROFONT_24X36, Rgb565::WHITE);
    let subtitle_style = MonoTextStyle::new(&FONT_6X12, Rgb565::CYAN);

    Text::with_alignment(
        "Hello World!",
        Point::new(160, 220),
        hello_style,
        Alignment::Center,
    )
    .draw(&mut display)
    .unwrap();

    Text::with_alignment(
        "Rust + Embassy",
        Point::new(160, 255),
        subtitle_style,
        Alignment::Center,
    )
    .draw(&mut display)
    .unwrap();

    let red = Output::new(peripherals.GPIO4, Level::High, OutputConfig::default());
    let green = Output::new(peripherals.GPIO16, Level::High, OutputConfig::default());
    let blue = Output::new(peripherals.GPIO17, Level::High, OutputConfig::default());

    spawner.spawn(blink_rgb_led(red, green, blue)).unwrap();

    loop {
        esp_println::println!("Hello from ESP32!");
        Timer::after(Duration::from_secs(2)).await;
    }
}
