//! firmware for the stepper driver board on the rover drivebase.
//!
//! This mainly publishes sensor data over Cyphal/CAN (on the FDCAN) on a variety of subjects
//! and drives the stepper motors as instructed by Cyphal/CAN messages from the OBC.
#![feature(unsafe_cell_access)]
#![feature(never_type)]
#![no_std]
#![no_main]

use core::{
    cell::{RefCell, UnsafeCell},
    mem::MaybeUninit,
};

use cortex_m::{interrupt::Mutex, itm::write_str, peripheral::itm::Stim};
use fixed::{
    traits::{Fixed, FixedSigned},
    types::I16F16,
};
use foc::{
    park_clarke::{inverse_park, RotatingReferenceFrame},
    pwm::{Modulation, Sinusoidal},
};
use panic_semihosting as _;

use cortex_m_rt::entry;
use cortex_m_semihosting::hprintln;

use stm32f4xx_hal::{
    gpio::{AnyPin, GpioExt, Input, PinState, Speed},
    hal::digital::{OutputPin, *},
    hal_02::digital::v2::InputPin,
    interrupt,
    pac::TIM1,
    prelude::*,
    rcc::*,
    spi::{Instance, Mode, Phase, Polarity, Spi},
    timer::{Event, PwmChannel},
    Listen,
};

const FLAG_WR: u16 = 0x0000;
const FLAG_RD: u16 = 0x8000;

const REG_STAT1: u16 = 0 << 11;
const REG_STAT2: u16 = 1 << 11;
const REG_CTRL1: u16 = 2 << 11;
const REG_CTRL2: u16 = 3 << 11;

static G_HALLS: Mutex<UnsafeCell<MaybeUninit<(AnyPin<Input>, AnyPin<Input>, AnyPin<Input>)>>> =
    Mutex::new(UnsafeCell::new(MaybeUninit::uninit()));
static G_PWMS: Mutex<
    UnsafeCell<
        MaybeUninit<(
            u32,
            PwmChannel<TIM1, 0, true>,
            PwmChannel<TIM1, 1, true>,
            PwmChannel<TIM1, 2, true>,
        )>,
    >,
> = Mutex::new(UnsafeCell::new(MaybeUninit::uninit()));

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

    dp.DBGMCU.apb2_fz().modify(|_, w| {
        w.dbg_tim1_stop().set_bit() // Stops counting AND disables outputs!
    });
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();

    unsafe {
        cp.DCB.enable_trace();
        cp.TPIU.cspsr.write(0x1); // 1 wire
        cp.TPIU.ffcr.write(0x100); // TPIU format control (0x102 default, 0x100 disable formatter!)
        cp.TPIU.sppr.write(0x2); // NRZ async (a la UART)
        cp.TPIU.acpr.write(83);
        //hprintln!("ACPR: {}", cp.TPIU.acpr.read());

        dp.DBGMCU
            .cr()
            .modify(|_, w| w.trace_ioen().set_bit().trace_mode().bits(0b00));
        cp.ITM.lar.write(0xC5ACCE55);
        cp.ITM.tcr.write(0x00010005);
        cp.ITM.ter[0].write(0x1); // Enable STIM0?
        cp.ITM.tpr.write(0x1);
    }

    loop {
        write_str(&mut cp.ITM.stim[0], "test printing yippee\n");
    }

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

    let (mut pwm_mgr, (ch1, ch2, ch3, ..)) = dp.TIM1.pwm_hz(24.kHz(), &mut rcc);
    pwm_mgr.set_dead_time(50);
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
    pwm_c1.enable();
    pwm_c1.enable_complementary();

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
    pwm_c2.enable();
    pwm_c2.enable_complementary();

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
    pwm_c3.enable();
    pwm_c3.enable_complementary();

    // Has external 2k2 pullups
    let hall1 = gpioc.pc6.into_pull_up_input();
    let hall2 = gpioc.pc7.into_pull_up_input();
    let hall3 = gpioc.pc8.into_pull_up_input();

    cortex_m::interrupt::free(|cs| unsafe {
        G_PWMS.borrow(cs).as_mut_unchecked().write((
            pwm_mgr.get_max_duty().into(),
            pwm_c1,
            pwm_c2,
            pwm_c3,
        ));
        G_HALLS
            .borrow(cs)
            .as_mut_unchecked()
            .write((hall1.into(), hall2.into(), hall3.into()));
    });

    unsafe {
        cortex_m::peripheral::NVIC::unmask(interrupt::TIM1_UP_TIM10);
    }

    loop {
        cortex_m::asm::delay(4_000_000);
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

fn powi(num: I16F16, pow: u8) -> I16F16 {
    let mut acc = num;
    for _ in 1..pow {
        acc *= num;
    }
    acc
}

// angle between [-π, π]
// sin(x) ≒ x - x^3/3! + x^5/(5! + 7)
fn sin(angle: I16F16) -> I16F16 {
    let mut cang = angle;
    if angle > I16F16::FRAC_PI_2 {
        cang = I16F16::PI - angle;
    } else if angle < -I16F16::FRAC_PI_2 {
        cang = -I16F16::PI - angle;
    }

    // angle was constrained to [-π/2, π/2]
    cang - powi(cang, 3) / 6 + powi(cang, 5) / (127)
}

// cos(x) = sin(x + 90)
// angle between [-π, π]
fn cos(angle: I16F16) -> I16F16 {
    let mut cang = angle + I16F16::FRAC_PI_2;
    if cang > I16F16::PI {
        cang -= I16F16::TAU;
    }
    sin(cang)
}

const K_HALL_TABLE: [i32; 8] = [
    0, // 000 = xxx impossible
    3, // 001 = 3 (180 deg)
    5, // 010 = 5 (300 deg)
    4, // 011 = 4 (240 deg)
    1, // 100 = 1 (060 deg)
    2, // 101 = 2 (120 deg)
    0, // 110 = 0 (000 deg)
    0, // 111 = xxx impossible
];

static G_ANGLE: Mutex<RefCell<I16F16>> = Mutex::new(RefCell::new(I16F16::lit("0")));

#[interrupt]
fn TIM1_UP_TIM10() {
    //DWT::set_cycle_count(unsafe {&mut Peripherals::steal().DWT}, 0);
    //hprintln!("CYC: {}", DWT::cycle_count());
    unsafe {
        let dp = stm32f4xx_hal::pac::Peripherals::steal();
        dp.TIM1.sr().modify(|_, w| w.uif().clear());
    }

    // Voltage expressed as a duty cycle... I don't care vro
    const V_D: I16F16 = I16F16::lit("0");
    const V_Q: I16F16 = I16F16::lit("0.4"); // Duty cycle from -1 to 1

    let mut angle: I16F16 = I16F16::ZERO;
    cortex_m::interrupt::free(|cs| unsafe {
        let halls = G_HALLS.borrow(cs).as_ref_unchecked().assume_init_ref();
        let idx = (usize::from(halls.0.is_high()) << 2)
            + (usize::from(halls.1.is_high()) << 1)
            + usize::from(halls.2.is_high());

        angle = I16F16::FRAC_PI_3 * K_HALL_TABLE[idx];

        while angle > I16F16::PI {
            angle -= I16F16::TAU;
        }
        while angle < -I16F16::PI {
            angle += I16F16::TAU;
        }
    });

    let (sin_angle, cos_angle) = (sin(angle), cos(angle));

    let v_ab: foc::park_clarke::TwoPhaseReferenceFrame = inverse_park(
        cos_angle,
        sin_angle,
        RotatingReferenceFrame { d: V_D, q: V_Q },
    );

    // vvvv sinusoidal does inverse clarke vvvv
    let v_abc = Sinusoidal::modulate(v_ab);
    // FIXME: 16.8k changes with TIM->ARR, fix!

    cortex_m::interrupt::free(|cs| unsafe {
        let pwm = G_PWMS.borrow(cs).as_mut_unchecked();
        let (max_duty, a, b, c) = pwm.assume_init_mut();
        let v_abc_norm = v_abc.map(|x| {
            (((x + I16F16::lit("1")).unsigned_abs() * (*max_duty)) / 2).saturating_to_num::<u16>()
        });
        a.set_duty(v_abc_norm[0]);
        b.set_duty(v_abc_norm[1]);
        c.set_duty(v_abc_norm[2]);
    });
}

// Freewheeling, TIM1.BDTR.Main Output Disable!
fn motor_disable() {
    unsafe {
        TIM1::steal()
            .bdtr()
            .modify(|_, w| w.aoe().manual().moe().disabled_idle());
    }
}

// Freewheeling, TIM1.BDTR.Main Output Enable!
fn motor_enable() {
    unsafe {
        TIM1::steal()
            .bdtr()
            .modify(|_, w| w.aoe().automatic().moe().enabled());
    }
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
