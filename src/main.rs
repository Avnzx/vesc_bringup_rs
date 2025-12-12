//! firmware for the stepper driver board on the rover drivebase.
//!
//! This mainly publishes sensor data over Cyphal/CAN (on the FDCAN) on a variety of subjects
//! and drives the stepper motors as instructed by Cyphal/CAN messages from the OBC.

#![feature(never_type)]
#![no_std]
#![no_main]

use cortex_m_semihosting::hprintln;
use panic_semihosting as _;

use cortex_m_rt::entry;

use stm32f4xx_hal::{
    gpio::{GpioExt, PinState, Speed},
    hal::digital::{OutputPin, *},
    prelude::*,
    rcc::*,
    spi::{Instance, Mode, Phase, Polarity, Spi},
};

const FLAG_WR: u16 = 0x0000;
const FLAG_RD: u16 = 0x8000;

const REG_STAT1: u16 = 0 << 11;
const REG_STAT2: u16 = 1 << 11;
const REG_CTRL1: u16 = 2 << 11;
const REG_CTRL2: u16 = 3 << 11;

fn drv8301_transfer<T: Instance, E: stm32f4xx_hal::hal::digital::Error>(
    spi: &mut Spi<T>,
    ncs: &mut dyn OutputPin<Error = E>,
    data: u16
) -> u16 {
    let mut data: [u8; 2]= data.to_be_bytes();

    let _ = ncs.set_low();
    cortex_m::asm::nop();
    cortex_m::asm::nop();
    cortex_m::asm::nop();
    let _ = spi.transfer_in_place(&mut data);
    cortex_m::asm::nop();
    cortex_m::asm::nop();
    cortex_m::asm::nop();
    let _ = ncs.set_high();

    u16::from_be_bytes([data[0], data[1]])
}





///////////
// Main. //
///////////
#[entry]
fn main() -> ! {
    // Embedded boilerplate...
    let dp = stm32f4xx_hal::pac::Peripherals::take().unwrap();

    let mut rcc = dp.RCC.freeze(Config::hse(24.MHz()));

    let gpioa = dp.GPIOA.split(&mut rcc);
    let gpiob = dp.GPIOB.split(&mut rcc);
    let gpioc = dp.GPIOC.split(&mut rcc);


    let mut gate_en = gpiob.pb5.into_push_pull_output_in_state(PinState::Low);
    let nfault = gpiob.pb7.into_floating_input();
    let mut led_green = gpiob.pb0.into_push_pull_output();

    gate_en.set_high();
    hprintln!("FAULT? {}", if nfault.is_low() {"Y"} else {"N"});

    hprintln!("Set up basic pins.. Moving onto SPI");
    let spi_miso = gpioc.pc11.into_alternate().speed(Speed::VeryHigh);
    let spi_mosi = gpioc.pc12.into_alternate().speed(Speed::VeryHigh);
    let spi_clk = gpioc.pc10.into_alternate().speed(Speed::VeryHigh);
    let mut spi_ncs = gpioc.pc9.into_push_pull_output_in_state(PinState::High);

    let spi_mode = Mode {
        polarity: Polarity::IdleLow,
        phase: Phase::CaptureOnSecondTransition,
    };

    let mut spi3 = dp.SPI3.spi(
        (Some(spi_clk), Some(spi_miso), Some(spi_mosi)),
        spi_mode,
        4.MHz(),
        &mut rcc,
    );

    drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD | REG_STAT1);
    let mut rxdata = drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD | REG_STAT2);
    hprintln!("STATUS1 RECV: {}", rxdata);
    rxdata = drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD);
    hprintln!("STATUS2 RECV: {}", rxdata);
       
    // Disable OCP (leave reporting enabled though) 
    drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_WR | REG_CTRL1 | (2u16 << 4));
    drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD | REG_CTRL1);
    rxdata = drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD);
    hprintln!("CTRL1 RECV: {}", rxdata);
    
    drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD | REG_CTRL2);
    rxdata = drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD);
    hprintln!("CTRL2 RECV: {}", rxdata);

    


    // TODO: Find normal RCC config and frequency for TIM1
    let (mut pwm_mgr, (ch1, ch2, ch3, ..)) = dp.TIM1.pwm_hz(10.kHz(), &mut rcc);
    // TODO: pwm_mgr.set_cms(Center);
    // TODO: pwm_mgr.set_dead_time(dts_ticks);

    let pwm_c1 = ch1.with(gpioa.pa8).with_complementary(gpiob.pb13);
    let pwm_c2 = ch2.with(gpioa.pa9).with_complementary(gpiob.pb14);
    let pwm_c3 = ch3.with(gpioa.pa10).with_complementary(gpiob.pb15);



    loop {
        for _ in 0..250_000 {
            cortex_m::asm::nop();
        }

        led_green.toggle();
    

        hprintln!("FAULT? {}", if nfault.is_low() {"Y"} else {"N"});
        drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD | REG_STAT1);
        let mut rxdata = drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD | REG_STAT2);
        hprintln!("STATUS1 RECV: {}", rxdata);
        rxdata = drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD);
        hprintln!("STATUS2 RECV: {}", rxdata);
        

    }
}

