//! The old way to the built-in microSD slot: SPI mode by toggling the slot's
//! pins (CS = DAT3, MOSI = CMD, MISO = DAT0, SCK = CLK). Measured 167 kB/s write,
//! 450 kB/s read on the 512 MB card. Only built with `--features sd-spi`; the
//! default is 4-bit SDIO (`sdio.rs`, ~10x faster).
//!
//! The card is the only thing on these pins, so chip select is held low from the
//! wake-up clocks onwards. The SD spec requires CS to stay low for a whole
//! command + response + data exchange, but `embedded-sdmmc` makes a separate
//! `SpiDevice` transaction for every response byte; raising CS between them
//! (and clocking a byte while it was high) threw the card's replies away.
//!
//! Note: once a card has seen CMD0 in SPI mode it stays in SPI mode until it
//! loses power, so SDIO (this firmware's default, and the C++ SdFat library)
//! can't talk to it until the Teensy is unplugged.

use core::fmt::Write as _;

use autopilot::core::{Duration, Instant};
use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{ErrorType, Operation, SpiDevice};
use embedded_sdmmc::SdCard;
use teensy4_bsp::hal::gpio::{Input, Output};

use super::clock;
use super::sd::{CardStart, Diagnostic};

pub struct SdPins {
    pub cs: Output,
    pub mosi: Output,
    pub sck: Output,
    pub miso: Input,
    pub _dat1: Input,
    pub _dat2: Input,
}

/// SPI mode 0 on GPIO pins.
pub struct BitBangSpi {
    pins: SdPins,
    half_period_cycles: u32,
    init_deadline: Option<Instant>,
    /// Bytes read during the current wake-up that were not 0xFF. Zero after a
    /// failed init means the card never answered at all (missing / not seated).
    replies: u32,
    timed_out: bool,
}

#[derive(Debug)]
pub struct InitTimeout;
impl embedded_hal::spi::Error for InitTimeout {
    fn kind(&self) -> embedded_hal::spi::ErrorKind { embedded_hal::spi::ErrorKind::Other }
}

/// 600 MHz core, about one `asm::delay` cycle per CPU cycle on the M7.
const SLOW_HALF_PERIOD: u32 = 750; // ~400 kHz for card initialization (spec: 100-400 kHz)
const FAST_HALF_PERIOD: u32 = 40; // ~5 MHz with GPIO overhead; leaves margin for the card's output delay
const INIT_TIMEOUT: Duration = Duration::from_secs(2);

impl BitBangSpi {
    pub fn new(pins: SdPins) -> Self {
        pins.cs.set();
        pins.sck.clear();
        pins.mosi.set();
        Self {
            pins,
            half_period_cycles: SLOW_HALF_PERIOD,
            init_deadline: None,
            replies: 0,
            timed_out: false,
        }
    }

    /// 80 clocks with CS high puts a freshly powered card into its native mode
    /// ready for CMD0; then CS goes low and stays low (only device on the bus).
    pub fn wake_card(&mut self) {
        self.init_deadline = Some(clock::now() + INIT_TIMEOUT);
        self.half_period_cycles = SLOW_HALF_PERIOD;
        self.replies = 0;
        self.timed_out = false;
        self.pins.cs.set();
        self.pins.mosi.set();
        clock::delay_us(1000); // card power-up time if it was just inserted
        for _ in 0..10 {
            self.byte(0xFF);
        }
        self.pins.cs.clear();
    }

    pub fn set_fast(&mut self) {
        self.init_deadline = None;
        self.half_period_cycles = FAST_HALF_PERIOD;
    }

    /// Releases the card (CS high) so it can be removed or the pins reused.
    pub fn release(&mut self) {
        self.pins.cs.set();
        self.byte(0xFF);
    }

    /// (non-0xFF bytes seen during the last wake-up, whether it ran out of time)
    pub fn init_report(&self) -> (u32, bool) {
        (self.replies, self.timed_out)
    }

    /// Mode 0: the card samples MOSI on the rising edge and changes MISO on
    /// the falling edge, so MISO is read at the END of the high phase, a full
    /// half period after the card could last have changed it.
    #[inline(always)]
    fn byte(&mut self, out: u8) -> u8 {
        let h = self.half_period_cycles;
        let mut input = 0u8;
        for bit in (0..8).rev() {
            if out & (1 << bit) != 0 {
                self.pins.mosi.set();
            } else {
                self.pins.mosi.clear();
            }
            cortex_m::asm::delay(h);
            self.pins.sck.set();
            cortex_m::asm::delay(h);
            input = (input << 1) | self.pins.miso.is_set() as u8;
            self.pins.sck.clear();
        }
        input
    }

    fn read_byte(&mut self, out: u8) -> u8 {
        let b = self.byte(out);
        if b != 0xFF && self.init_deadline.is_some() {
            self.replies = self.replies.saturating_add(1);
        }
        b
    }
}

impl ErrorType for BitBangSpi {
    type Error = InitTimeout;
}

impl SpiDevice for BitBangSpi {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), InitTimeout> {
        // The library's nested retry counts assume fast SPI. On this GPIO bus,
        // an absent card delayed USB startup and starved the console for tens
        // of seconds. Bound acquisition by real time, including all retries.
        if self.init_deadline.is_some_and(|deadline| clock::now() >= deadline) {
            self.timed_out = true;
            return Err(InitTimeout);
        }
        // CS stays low between transactions (see the module docs).
        for op in operations {
            match op {
                Operation::Read(buf) => buf.iter_mut().for_each(|b| *b = self.read_byte(0xFF)),
                Operation::Write(buf) => buf.iter().for_each(|&b| {
                    self.byte(b);
                }),
                Operation::Transfer(read, write) => {
                    for i in 0..read.len().max(write.len()) {
                        let r = self.read_byte(*write.get(i).unwrap_or(&0xFF));
                        if let Some(slot) = read.get_mut(i) {
                            *slot = r;
                        }
                    }
                }
                Operation::TransferInPlace(buf) => {
                    buf.iter_mut().for_each(|b| *b = self.read_byte(*b))
                }
                Operation::DelayNs(ns) => clock::delay_us(ns.div_ceil(1000)),
            }
        }
        Ok(())
    }
}

/// Delays for `embedded-sdmmc`'s retry loops (it waits 10 µs between polls).
pub struct Delay;
impl DelayNs for Delay {
    fn delay_ns(&mut self, ns: u32) {
        if ns >= 1000 {
            clock::delay_us(ns.div_ceil(1000));
        } else {
            cortex_m::asm::delay(ns * 3 / 5 + 1); // 600 MHz: 0.6 cycles per ns
        }
    }
    fn delay_us(&mut self, us: u32) {
        clock::delay_us(us);
    }
}

pub type Card = SdCard<BitBangSpi, Delay>;

impl CardStart for Card {
    fn from_pins(pins: SdPins) -> Self {
        SdCard::new(BitBangSpi::new(pins), Delay)
    }

    fn start(&mut self, diag: &mut Diagnostic) -> bool {
        self.mark_card_uninit();
        self.spi(|s| s.wake_card());
        let size = self.num_bytes(); // initializes the card at low speed
        let kind = if size.is_ok() { self.get_card_type() } else { None };
        self.spi(|s| s.set_fast());
        let (replies, timed_out) = self.spi(|s| s.init_report());
        match size {
            Ok(size) => {
                let _ = write!(diag, "card_mb={} type={:?} bus=spi ", size / 1_000_000, kind);
                true
            }
            Err(e) => {
                let hint = if replies == 0 {
                    "no reply at all: card missing or not pushed fully into the slot"
                } else if timed_out {
                    "card answered but did not finish starting up"
                } else {
                    "card answered with an error"
                };
                let _ = write!(diag, "card_init:{:?} replies={} ({})", e, replies, hint);
                false
            }
        }
    }

    fn bus(&self) -> &'static str {
        "spi"
    }
}
