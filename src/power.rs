pub(crate) use super::error::Result;
use crate::display;
use alloc::format;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use esp_hal::{
    analog::adc::{Adc, AdcCalCurve, AdcConfig, Attenuation},
    gpio::{Input, InputConfig, Pull},
    i2c::master::Config as I2cConfig,
    i2c::master::I2c,
    peripherals::GPIO2,
    Async,
};
use esp_println::println;

// TODO: Document these
const TCA9554_ADDR: u8 = 0x20;
const REG_CONFIG: u8 = 0x03;
const REG_OUTPUT: u8 = 0x01;
const POWER_LATCH_PIN: u8 = 1 << 5;
const POWER_LATCH_CONFIG: u8 = !POWER_LATCH_PIN;
const POWER_UNLATCHED: u8 = 0x00;
const EMPTY_MILLIVOLTS: u32 = 3_000;
const FULL_MILLIVOLTS: u32 = 4_120;

static POWER_OFF_DONE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

pub fn spawn_power_task(
    spawner: embassy_executor::Spawner,
    i2c: esp_hal::peripherals::I2C0<'static>,
    sda: esp_hal::peripherals::GPIO18<'static>,
    scl: esp_hal::peripherals::GPIO8<'static>,
    button: GPIO2<'static>,
    adc: esp_hal::peripherals::ADC1<'static>,
    battery_pin: esp_hal::peripherals::GPIO0<'static>,
) -> Result<()> {
    let i2c = I2c::new(i2c, I2cConfig::default())?
        .with_sda(sda)
        .with_scl(scl)
        .into_async();
    let button = Input::new(button, InputConfig::default().with_pull(Pull::Up));
    spawner.spawn(power_task(i2c, button, adc, battery_pin)?);
    Ok(())
}

#[embassy_executor::task]
async fn power_task(
    mut i2c: I2c<'static, Async>,
    button: Input<'static>,
    adc: esp_hal::peripherals::ADC1<'static>,
    battery_pin: esp_hal::peripherals::GPIO0<'static>,
) {
    if let Err(error) = power_task_impl(&mut i2c, button, adc, battery_pin).await {
        display::send_display_frame(display::FrameState::Error {
            message: format!("Power task failed: {:?}", error),
        })
        .await;
    }
}

async fn power_task_impl(
    i2c: &mut I2c<'static, Async>,
    mut button: Input<'static>,
    adc: esp_hal::peripherals::ADC1<'static>,
    battery_pin: esp_hal::peripherals::GPIO0<'static>,
) -> Result<()> {
    // Latch power so the battery continues to power the board after the power button is released.
    i2c.write_async(TCA9554_ADDR, &[REG_CONFIG, POWER_LATCH_CONFIG])
        .await?;
    i2c.write_async(TCA9554_ADDR, &[REG_OUTPUT, POWER_LATCH_PIN])
        .await?;

    // Low means the button is pressed, so the falling edge is when the button was just pressed.
    button.wait_for_falling_edge().await;

    println!("Power button pressed, reading battery");
    let mut config = AdcConfig::new();
    let mut battery_pin =
        config.enable_pin_with_cal::<_, AdcCalCurve<_>>(battery_pin, Attenuation::_11dB);
    let mut adc = Adc::new(adc, config).into_async();
    let mut millivolts = 0u32;
    for _ in 0..16 {
        millivolts += u32::from(adc.read_oneshot(&mut battery_pin).await);
    }
    // The board's voltage divider halves the battery voltage at GPIO0.
    let battery_millivolts = millivolts * 2 / 16;
    let battery_level = level_percent(battery_millivolts);
    println!("Battery: {} mV ({}%)", battery_millivolts, battery_level);
    display::send_display_frame(display::FrameState::PowerOff {
        done: &POWER_OFF_DONE,
        battery_level,
    })
    .await;
    println!("Waiting for power off done signal");
    POWER_OFF_DONE.wait().await;
    println!("Power off done signal received, unlatching power");
    i2c.write_async(TCA9554_ADDR, &[REG_OUTPUT, POWER_UNLATCHED])
        .await?;
    // TODO: Shut down in case power is connected?
    Ok(())
}

fn level_percent(battery_millivolts: u32) -> u8 {
    let voltage = battery_millivolts.clamp(EMPTY_MILLIVOLTS, FULL_MILLIVOLTS);
    ((voltage - EMPTY_MILLIVOLTS) * 100 / (FULL_MILLIVOLTS - EMPTY_MILLIVOLTS)) as u8
}
