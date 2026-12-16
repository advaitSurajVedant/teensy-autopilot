//! V0 board wiring. The schematic is in docs/WIRING.md.
//! Change pins here. The pin types are checked at compile time: putting a pin
//! on the wrong UART/I2C port does not build. A servo pin also needs its bit in
//! `SERVO_GPIO_MASKS`. Moving I2C or a UART to another port also touches
//! `platform/i2c.rs` or `platform/uart.rs`, and the interrupts in `bin/*.rs`.
//!
//! | Device | Teensy pins |
//! |---|---|
//! | GPS (Serial2 = LPUART4) | 7 RX, 8 TX |
//! | ELRS (Serial1 = LPUART6) | 0 RX, 1 TX |
//! | I2C sensors (LPI2C1) | 18 SDA, 19 SCL |
//! | Rangefinder XSHUT | 32 |
//! | Actuators ch1..12 | 2 3 4 5 6 15 22 23 28 29 36 37 |
//! | microSD (built-in slot, 4-bit SDIO on uSDHC1; bit-banged SPI with `sd-spi`) | 42-47 |

use teensy4_bsp as bsp;

use bsp::board;
use bsp::hal::gpio::Output;

use crate::platform::{clock, i2c::SensorBus, sd::SdPins, uart::Uart};

/// Bits of each GPIO port (GPIO1..4) used by the servo outputs, for the panic handler.
/// GPIO1: pins 15 (b19), 22 (b24), 23 (b25); GPIO2: 6 (b10), 36 (b18), 37 (b19);
/// GPIO3: 28 (b18); GPIO4: 2 (b4), 3 (b5), 4 (b6), 5 (b8), 29 (b31).
pub const SERVO_GPIO_MASKS: [u32; 4] = [0x0308_0000, 0x000C_0400, 0x0004_0000, 0x8000_0170];

/// Everything the firmware needs, constructed and pinned.
pub struct Board {
    pub i2c: SensorBus,
    pub gps_uart: Uart,
    pub radio_uart: Uart,
    pub xshut: Output,
    pub servo_pins: [Output; 12],
    pub pit: bsp::hal::pit::Pit,
    /// `None` when `init_with` handed the SD pins to its early callback.
    pub sd_pins: Option<SdPins>,
    pub usb: bsp::usbd::Instances<1>,
    pub led: Output,
}

/// Bus settings decided at boot (they can come from PARAMS.TXT).
pub struct Buses {
    pub i2c_khz: u32,
    pub gps_baud: u32,
    pub radio_baud: u32,
}

/// Bring up the board with fixed bus settings (bench firmware).
pub fn init(instances: impl Into<board::Instances>, i2c_khz: u32, gps_baud: u32, radio_baud: u32) -> Board {
    let (mut board, pins) = init_with(instances, |sd| {
        (
            sd,
            Buses {
                i2c_khz,
                gps_baud,
                radio_baud,
            },
        )
    });
    board.sd_pins = Some(pins);
    board
}

/// Bring up the board, but hand the SD pins to `early` first (servos already
/// low, clock running). `early` reads the card and returns the bus settings,
/// so params like i2c.hz and radio.baud from PARAMS.TXT apply at boot.
pub fn init_with<T>(instances: impl Into<board::Instances>, early: impl FnOnce(SdPins) -> (T, Buses)) -> (Board, T) {
    let board::Resources {
        pins,
        lpi2c1,
        mut ccm,
        lpuart6,
        lpuart4,
        mut gpio1,
        mut gpio2,
        mut gpio3,
        mut gpio4,
        pit,
        gpt2,
        usb,
        #[cfg(not(feature = "sd-spi"))]
        usdhc1,
        ..
    // RTIC has already acquired the peripherals. Taking them again panics before USB.
    } = board::t41(instances);

    // Servo outputs first and low, so nothing twitches during startup.
    // (A pin on the wrong port is caught by .expect() at the first boot.)
    const PORT: &str = "servo pin on the wrong GPIO port";
    // PWM selftest observes the pad, not merely the output latch.
    let mut pwm_probe = pins.p2;
    bsp::hal::iomuxc::set_sion(&mut pwm_probe);
    let servo_pins = [
        gpio4.output(pwm_probe).expect(PORT),
        gpio4.output(pins.p3).expect(PORT),
        gpio4.output(pins.p4).expect(PORT),
        gpio4.output(pins.p5).expect(PORT),
        gpio2.output(pins.p6).expect(PORT),
        gpio1.output(pins.p15).expect(PORT),
        gpio1.output(pins.p22).expect(PORT),
        gpio1.output(pins.p23).expect(PORT),
        gpio3.output(pins.p28).expect(PORT),
        gpio4.output(pins.p29).expect(PORT),
        gpio2.output(pins.p36).expect(PORT),
        gpio2.output(pins.p37).expect(PORT),
    ];
    for p in &servo_pins {
        p.clear();
    }

    clock::start(gpt2);

    // SD slot (pins 42-47) on the uSDHC1 controller, 4-bit bus like SdFat:
    // CMD = 45, CLK = 44, DAT0 = 43, DAT1 = 42, DAT2 = 47, DAT3 = 46.
    #[cfg(not(feature = "sd-spi"))]
    let sd_pins = SdPins::new(usdhc1, pins.p45, pins.p44, pins.p43, pins.p42, pins.p47, pins.p46);

    // Old way (`--features sd-spi`): SPI by toggling the pins.
    // CS = DAT3, MOSI = CMD, MISO = DAT0, SCK = CLK.
    // The card needs pull-ups on its data lines (unused DAT1/DAT2 must stay high).
    use bsp::hal::iomuxc::{configure, Config, PullKeeper};
    #[cfg(feature = "sd-spi")]
    let sd_pins = {
        let pullup = Config::zero().set_pull_keeper(Some(PullKeeper::Pullup100k));
        let (mut miso, mut dat1, mut dat2) = (pins.p43, pins.p42, pins.p47);
        configure(&mut miso, pullup);
        configure(&mut dat1, pullup);
        configure(&mut dat2, pullup);
        SdPins {
            cs: gpio3.output(pins.p46).expect("sd port"),
            mosi: gpio3.output(pins.p45).expect("sd port"),
            sck: gpio3.output(pins.p44).expect("sd port"),
            miso: gpio3.input(miso).expect("sd port"),
            _dat1: gpio3.input(dat1).expect("sd port"),
            _dat2: gpio3.input(dat2).expect("sd port"),
        }
    };

    let (
        early_out,
        Buses {
            i2c_khz,
            gps_baud,
            radio_baud,
        },
    ) = early(sd_pins);

    // Match the successful C++ Wire clock root. Only LPI2C uses this root;
    // GPT/control, UART, SPI and PWM clocks retain their BSP configuration.
    use bsp::hal::ccm::{clock_gate, lpi2c_clk};
    for gate in clock_gate::LPI2C_CLOCK_GATES { gate.set(&mut ccm, clock_gate::OFF); }
    lpi2c_clk::set_selection(&mut ccm, lpi2c_clk::Selection::Oscillator);
    lpi2c_clk::set_divider(&mut ccm, 1);
    for gate in clock_gate::LPI2C_CLOCK_GATES { gate.set(&mut ccm, clock_gate::ON); }
    use bsp::hal::iomuxc::{DriveStrength, Hysteresis, SlewRate, Speed};
    let wire_pad = Config::zero()
        .set_pull_keeper(Some(PullKeeper::Pullup22k))
        .set_hysteresis(Hysteresis::Enabled)
        .set_drive_strength(DriveStrength::R0_4)
        .set_speed(Speed::Medium)
        .set_slew_rate(SlewRate::Fast);
    let (mut scl, mut sda) = (pins.p19, pins.p18);
    configure(&mut scl, wire_pad);
    configure(&mut sda, wire_pad);
    // with_pins adds open drain, SION and the correct input daisy selection.
    // Do not use board::lpi2c here: it assumes the BSP's former 8 MHz root.
    let i2c = SensorBus::new(bsp::hal::lpi2c::Lpi2c::with_pins(
        lpi2c1, bsp::hal::lpi2c::Pins { scl, sda },
        &crate::platform::i2c::timings(i2c_khz),
    ), i2c_khz);

    let gps_uart = Uart::new(board::lpuart(lpuart4, pins.p8, pins.p7, gps_baud));
    let radio_uart = Uart::new(board::lpuart(lpuart6, pins.p1, pins.p0, radio_baud));

    // Keep the input path enabled so selftest can observe the actual reset pad,
    // rather than only the GPIO output latch.
    let mut reset_pin = pins.p32;
    bsp::hal::iomuxc::set_sion(&mut reset_pin);
    let xshut = gpio2.output(reset_pin).expect("xshut port");
    xshut.clear();

    let led = gpio2.output(pins.p13).expect("led port");

    (
        Board {
            i2c,
            gps_uart,
            radio_uart,
            xshut,
            servo_pins,
            pit,
            sd_pins: None,
            usb,
            led,
        },
        early_out,
    )
}
