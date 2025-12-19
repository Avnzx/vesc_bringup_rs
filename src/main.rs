//! firmware for the stepper driver board on the rover drivebase.
//!
//! This mainly publishes sensor data over Cyphal/CAN (on the FDCAN) on a variety of subjects
//! and drives the stepper motors as instructed by Cyphal/CAN messages from the OBC.

#![feature(never_type)]
#![no_std]
#![no_main]

use core::{cell::RefCell, hint::black_box};

use cortex_m::{interrupt::Mutex, Peripherals};
use fixed::{
    traits::{Fixed, FixedSigned},
    types::I16F16,
};
use foc::{
    park_clarke::{inverse_clarke, inverse_park, RotatingReferenceFrame, ThreePhaseReferenceFrame},
    pwm::{Modulation, Sinusoidal},
};
use panic_semihosting as _;

use cortex_m_rt::entry;
use cortex_m_semihosting::hprintln;

use stm32f4xx_hal::{
    Listen, Ptr, gpio::{GpioExt, PinState, Speed},
 hal::digital::{OutputPin, *},
 interrupt,
 pac::{DWT, TIM1},
 prelude::*,
 rcc::*,
 spi::{Instance, Mode, Phase, Polarity, Spi},
 timer::{Event, PwmChannel}
};

const FLAG_WR: u16 = 0x0000;
const FLAG_RD: u16 = 0x8000;

const REG_STAT1: u16 = 0 << 11;
const REG_STAT2: u16 = 1 << 11;
const REG_CTRL1: u16 = 2 << 11;
const REG_CTRL2: u16 = 3 << 11;

static G_PWMS: Mutex<
    RefCell<
        Option<(
            PwmChannel<TIM1, 0, true>,
            PwmChannel<TIM1, 1, true>,
            PwmChannel<TIM1, 2, true>,
        )>,
    >,
> = Mutex::new(RefCell::new(None));
// FIXME: SAFETY: Find a way to use TIM1.BDTR.MOE (Main Output Enable)

///////////
// Main. //
///////////
#[entry]
fn main() -> ! {
    // Embedded boilerplate...
    let mut cp = cortex_m::Peripherals::take().unwrap();
    let dp = stm32f4xx_hal::pac::Peripherals::take().unwrap();

    let mut rcc = dp.RCC.freeze(
        Config::hse(24.MHz())
            .sysclk(168.MHz())
            .hclk(168.MHz())
            .pclk1(42.MHz())
            .pclk2(84.MHz()),
    );

    //dp.DBGMCU.apb2_fz().modify(|_, w| {
    //    w.dbg_tim1_stop().set_bit() // Stops counting AND disables outputs!
    //});
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();

    let gpioa = dp.GPIOA.split(&mut rcc);
    let gpiob = dp.GPIOB.split(&mut rcc);
    let gpioc = dp.GPIOC.split(&mut rcc);

    let mut gate_en = gpiob.pb5.into_push_pull_output_in_state(PinState::Low);
    let nfault = gpiob.pb7.into_floating_input();
    let mut led_green = gpiob.pb0.into_push_pull_output();

    gate_en.set_low();
    for _ in 0..250_000 {
        cortex_m::asm::nop();
    }
    gate_en.set_high();
    for _ in 0..250_000 {
        cortex_m::asm::nop();
    }
    gate_en.set_low();
    for _ in 0..250_000 {
        cortex_m::asm::nop();
    }
    gate_en.set_high();
    hprintln!("FAULT? {}", if nfault.is_low() { "Y" } else { "N" });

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
    hprintln!("STATUS1 RECV: {}", rxdata & 0x3FF);
    rxdata = drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD);
    hprintln!("STATUS2 RECV: {}", rxdata & 0xFF);

    // Disable OCP (leave reporting enabled though) & Use lowest gate drive current
    drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_WR | REG_CTRL1 | (2u16 << 4));
    drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD | REG_CTRL1);
    rxdata = drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD);
    hprintln!("CTRL1 RECV: {}", rxdata);

    drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD | REG_CTRL2);
    rxdata = drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD);
    hprintln!("CTRL2 RECV: {}", rxdata);

    // TODO: Change back
    let (mut pwm_mgr, (ch1, ch2, ch3, ..)) = dp.TIM1.pwm_hz(1.Hz(), &mut rcc);
    pwm_mgr.set_dead_time(60);
    pwm_mgr.set_cms(stm32f4xx_hal::timer::CenterAlignedMode::CenterAligned1);
    pwm_mgr.listen(Event::Update);

    let mut pwm_c1 = ch1
        .with(
            gpioa
                .pa8
                .into_push_pull_output_in_state(PinState::Low)
                .speed(Speed::VeryHigh),
        )
        .with_complementary(
            gpiob
                .pb13
                .into_push_pull_output_in_state(PinState::Low)
                .speed(Speed::VeryHigh),
        );
    pwm_c1.set_polarity(stm32f4xx_hal::timer::Polarity::ActiveHigh);
    pwm_c1.set_complementary_polarity(stm32f4xx_hal::timer::Polarity::ActiveHigh);
    pwm_c1.set_idle_state(stm32f4xx_hal::timer::IdleState::Reset);
    pwm_c1.set_complementary_idle_state(stm32f4xx_hal::timer::IdleState::Reset);
    //pwm_c1.enable();
    //pwm_c1.enable_complementary();

    let mut pwm_c2 = ch2
        .with(
            gpioa
                .pa9
                .into_push_pull_output_in_state(PinState::Low)
                .speed(Speed::VeryHigh),
        )
        .with_complementary(
            gpiob
                .pb14
                .into_push_pull_output_in_state(PinState::Low)
                .speed(Speed::VeryHigh),
        );
    pwm_c2.set_polarity(stm32f4xx_hal::timer::Polarity::ActiveHigh);
    pwm_c2.set_complementary_polarity(stm32f4xx_hal::timer::Polarity::ActiveHigh);
    pwm_c2.set_idle_state(stm32f4xx_hal::timer::IdleState::Reset);
    pwm_c2.set_complementary_idle_state(stm32f4xx_hal::timer::IdleState::Reset);
    //pwm_c2.enable();
    //pwm_c2.enable_complementary();

    let mut pwm_c3 = ch3
        .with(
            gpioa
                .pa10
                .into_push_pull_output_in_state(PinState::Low)
                .speed(Speed::VeryHigh),
        )
        .with_complementary(
            gpiob
                .pb15
                .into_push_pull_output_in_state(PinState::Low)
                .speed(Speed::VeryHigh),
        );
    pwm_c3.set_polarity(stm32f4xx_hal::timer::Polarity::ActiveHigh);
    pwm_c3.set_complementary_polarity(stm32f4xx_hal::timer::Polarity::ActiveHigh);
    pwm_c3.set_idle_state(stm32f4xx_hal::timer::IdleState::Reset);
    pwm_c3.set_complementary_idle_state(stm32f4xx_hal::timer::IdleState::Reset);
    //pwm_c3.enable();
    //pwm_c3.enable_complementary();

    cortex_m::interrupt::free(|cs| {
        G_PWMS.borrow(cs).replace(Some((pwm_c1, pwm_c2, pwm_c3)));
    });

    let hall1 = gpioc.pc6.into_pull_up_input();
    let hall2 = gpioc.pc7.into_pull_up_input();
    let hall3 = gpioc.pc8.into_pull_up_input();

    unsafe {
        cortex_m::peripheral::NVIC::unmask(interrupt::TIM1_UP_TIM10);
    }

    loop {
        cortex_m::asm::delay(250000);

        led_green.toggle();

        //hprintln!("FAULT? {}", if nfault.is_low() { "Y" } else { "N" });
        /*
        drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD | REG_STAT1);
        let mut rxdata = drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD | REG_STAT2);
        hprintln!("STATUS1 RECV: {}", rxdata);
        rxdata = drv8301_transfer(&mut spi3, &mut spi_ncs, FLAG_RD);
        hprintln!("STATUS2 RECV: {}", rxdata);
        */
    }
}

static G_ANGLE: Mutex<RefCell<I16F16>> = Mutex::new(RefCell::new(I16F16::lit("0")));

#[interrupt]
fn TIM1_UP_TIM10() {
    let dp = stm32f4xx_hal::pac::Peripherals::take().unwrap();
    hprintln!("{}", DWT::cycle_count());

    /*
    // Voltage expressed as a duty cycle... I don't care vro
    const V_D: I16F16 = I16F16::lit("0");
    const V_Q: I16F16 = I16F16::lit("0.02"); // Duty cycle from -1 to 1

    let mut angle: I16F16 = I16F16::ZERO;
    cortex_m::interrupt::free(|cs| {
        let ang_rc = G_ANGLE.borrow(cs);
        angle = ang_rc.take() + I16F16::lit("0.0001");
        if angle >= I16F16::lit("6.283") {
            angle = angle - I16F16::lit("6.283");
        }
        ang_rc.replace(angle);
    });

    let (sin_angle, cos_angle) = cordic::sin_cos(angle);

    let v_ab: foc::park_clarke::TwoPhaseReferenceFrame = inverse_park(
        cos_angle,
        sin_angle,
        RotatingReferenceFrame { d: V_D, q: V_Q },
    );

    // vvvv sinusoidal does inverse clarke vvvv
    let v_abc = Sinusoidal::modulate(v_ab);
    // FIXME: 16.8k changes with TIM->ARR, fix!
    let v_abc_norm = v_abc
        .map(|x| (((x + I16F16::lit("1")).unsigned_abs() * 16800) / 2).saturating_to_num::<u16>());

    cortex_m::interrupt::free(|cs| {
        let mut pwm = G_PWMS.borrow(cs).borrow_mut();
        let (a, b, c) = pwm.as_mut().unwrap();
        a.set_duty(v_abc_norm[0]);
        b.set_duty(v_abc_norm[1]);
        c.set_duty(v_abc_norm[2]);
    });
    

    */
    unsafe {
        Peripherals::steal().DWT.set_cycle_count(0);
    }
}

// Freewheeling
fn motor_disable() {
    //TIM1::steal().
    // TODO: FIXME!
}

fn drv8301_transfer<T: Instance, E: stm32f4xx_hal::hal::digital::Error>(
    spi: &mut Spi<T>,
    ncs: &mut dyn OutputPin<Error = E>,
    data: u16,
) -> u16 {
    let mut data: [u8; 2] = data.to_be_bytes();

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
