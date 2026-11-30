//! Lifting Platform - firmware for the ESP32-C3 SuperMini
//!
//! - 28BYJ-48 via ULN2003A on GPIO4..7 (IN1..IN4)
//! - communication over the built-in USB Serial/JTAG (protobuf in COBS + CRC32 frames)
//! - Embassy (esp-rtos), no heap, no log output (the USB port belongs to the protocol)

#![no_std]
#![no_main]

mod comm;
mod framing;
mod motor;
mod proto;
mod shared;

use embassy_executor::Spawner;
use esp_hal::clock::CpuClock;
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::interrupt::software::SoftwareInterruptControl;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::usb_serial_jtag::UsbSerialJtag;

esp_bootloader_esp_idf::esp_app_desc!();

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    // The coils may still be energised here; a reset (watchdog/power) clears everything.
    loop {}
}

#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_int = SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_int.software_interrupt0);

    // Motor: IN1..IN4 on GPIO4..7 (avoid strapping pins 2, 8, 9 and USB pins 18/19)
    let coils = motor::Coils::new([
        Output::new(peripherals.GPIO4, Level::Low, OutputConfig::default()),
        Output::new(peripherals.GPIO5, Level::Low, OutputConfig::default()),
        Output::new(peripherals.GPIO6, Level::Low, OutputConfig::default()),
        Output::new(peripherals.GPIO7, Level::Low, OutputConfig::default()),
    ]);

    let (rx, tx) = UsbSerialJtag::new(peripherals.USB_DEVICE).into_async().split();

    // Three concurrent futures on the same executor, no spawning / static tasks.
    embassy_futures::join::join3(comm::rx_task(rx), comm::tx_task(tx), motor::run(coils)).await;
    unreachable!()
}
