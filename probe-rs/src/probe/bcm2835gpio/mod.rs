//! BCM2835 GPIO bitbang JTAG debug probe.
//!
//! This probe driver uses the Raspberry Pi's GPIO pins to implement JTAG
//! bitbanging, similar to OpenOCD's `bcm2835gpio` adapter driver. It enables
//! probe-rs to debug targets directly from a Raspberry Pi without requiring
//! a dedicated debug probe.
//!
//! # Pin Configuration
//!
//! Default pin assignments match OpenOCD's `raspberrypi-gpio-connector.cfg`:
//!
//! | Signal | GPIO | Physical Pin |
//! |--------|------|-------------|
//! | TCK    | 11   | 23          |
//! | TMS    | 8    | 24          |
//! | TDI    | 10   | 19          |
//! | TDO    | 9    | 21          |
//! | TRST   | 7    | 26          |
//! | SRST   | 18   | 12          |
//!
//! Override via environment variable:
//! ```text
//! PROBE_RS_BCM2835_PINS="tck=11,tms=8,tdi=10,tdo=9,trst=7,srst=18"
//! ```

mod gpio;
mod pin_config;

use bitvec::prelude::*;
use std::sync::Arc;

use crate::{
    architecture::{
        arm::{
            ArmCommunicationInterface, ArmDebugInterface, ArmError,
            communication_interface::DapProbe,
            sequences::ArmDebugSequence,
        },
        riscv::{
            communication_interface::{RiscvError, RiscvInterfaceBuilder},
            dtm::jtag_dtm::JtagDtmBuilder,
        },
        xtensa::communication_interface::{
            XtensaCommunicationInterface, XtensaDebugInterfaceState, XtensaError,
        },
    },
    probe::{
        AutoImplementJtagAccess, DebugProbe, DebugProbeError, DebugProbeInfo, DebugProbeSelector,
        IoSequenceItem, JtagAccess, JtagDriverState, ProbeCreationError, ProbeFactory, RawJtagIo,
        RawSwdIo, SwdSettings, WireProtocol,
    },
};

use gpio::{GpioRegisters, PrecomputedPin, SocVariant};
use pin_config::JtagPinConfig;

/// Synthetic USB vendor ID for the GPIO bitbang probe (not a real USB device).
const PROBE_VID: u16 = 0x0000;
/// Synthetic USB product ID for the GPIO bitbang probe.
const PROBE_PID: u16 = 0xBCBB; // "BCm2835 BitBang"

/// Default JTAG clock speed in kHz.
const DEFAULT_SPEED_KHZ: u32 = 1000;

/// Factory for creating BCM2835 GPIO bitbang probes.
#[derive(Debug)]
pub struct Bcm2835GpioFactory;

impl std::fmt::Display for Bcm2835GpioFactory {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("BCM2835 GPIO")
    }
}

impl ProbeFactory for Bcm2835GpioFactory {
    fn open(
        &self,
        selector: &DebugProbeSelector,
    ) -> Result<Box<dyn DebugProbe>, DebugProbeError> {
        // Verify the selector matches our synthetic VID/PID
        if selector.vendor_id != PROBE_VID || selector.product_id != PROBE_PID {
            return Err(DebugProbeError::ProbeCouldNotBeCreated(
                ProbeCreationError::NotFound,
            ));
        }

        let pins = JtagPinConfig::from_env().map_err(Bcm2835Error::from)?;

        tracing::info!("Opening BCM2835 GPIO JTAG probe with pins: {pins}");

        let gpio = GpioRegisters::open().map_err(Bcm2835Error::from)?;

        let soc = gpio.soc_variant();
        let jtag_pins = JtagPins {
            tck: PrecomputedPin::new(pins.tck),
            tms: PrecomputedPin::new(pins.tms),
            tdi: PrecomputedPin::new(pins.tdi),
            tdo: PrecomputedPin::new(pins.tdo),
        };

        Ok(Box::new(Bcm2835GpioProbe {
            gpio,
            pins,
            jtag_pins,
            speed_khz: DEFAULT_SPEED_KHZ,
            jtag_delay: Bcm2835GpioProbe::compute_delay(DEFAULT_SPEED_KHZ, soc),
            jtag_state: JtagDriverState::default(),
            swd_settings: SwdSettings::default(),
            captured_bits: BitVec::with_capacity(256),
            original_gpfsel: [0u32; 6],
            attached: false,
        }))
    }

    fn list_probes(&self) -> Vec<DebugProbeInfo> {
        if !GpioRegisters::is_available() {
            return vec![];
        }

        if let Some(warning) = GpioRegisters::check_permissions() {
            tracing::warn!("{warning}");
            return vec![];
        }

        vec![DebugProbeInfo::new(
            "BCM2835 GPIO Bitbang JTAG",
            PROBE_VID,
            PROBE_PID,
            None,
            &Bcm2835GpioFactory,
            None,
            false,
        )]
    }
}

/// Precomputed GPIO pin offsets for the JTAG signals, eliminating
/// per-call computation in the bitbang hot path.
#[derive(Debug, Clone)]
struct JtagPins {
    tck: PrecomputedPin,
    tms: PrecomputedPin,
    tdi: PrecomputedPin,
    tdo: PrecomputedPin,
}

/// BCM2835 GPIO bitbang JTAG debug probe.
#[derive(Debug)]
pub struct Bcm2835GpioProbe {
    gpio: GpioRegisters,
    pins: JtagPinConfig,
    jtag_pins: JtagPins,
    speed_khz: u32,
    /// Busy-wait loop iterations per half-clock period (derived from speed_khz).
    jtag_delay: u32,
    jtag_state: JtagDriverState,
    swd_settings: SwdSettings,
    captured_bits: BitVec,
    /// Saved GPFSEL register values for restore on detach.
    original_gpfsel: [u32; 6],
    attached: bool,
}

impl Bcm2835GpioProbe {
    /// Configure GPIO pin directions for JTAG operation.
    fn configure_pins(&mut self) -> Result<(), DebugProbeError> {
        let map_err = Bcm2835Error::from;

        self.gpio.set_pin_output(self.pins.tck).map_err(map_err)?;
        self.gpio.set_pin_output(self.pins.tms).map_err(map_err)?;
        self.gpio.set_pin_output(self.pins.tdi).map_err(map_err)?;
        self.gpio.set_pin_input(self.pins.tdo).map_err(map_err)?;

        if let Some(trst) = self.pins.trst {
            self.gpio.set_pin_output(trst).map_err(map_err)?;
            self.gpio.set_pin(trst, true);
        }
        if let Some(srst) = self.pins.srst {
            self.gpio.set_pin_output(srst).map_err(map_err)?;
            self.gpio.set_pin(srst, true);
        }

        self.gpio.set_pin(self.pins.tck, false);
        self.gpio.set_pin(self.pins.tms, true);
        self.gpio.set_pin(self.pins.tdi, false);

        Ok(())
    }

    /// Restore GPIO pins to their original configuration.
    fn restore_pins(&self) {
        self.gpio.write_gpfsel_all(&self.original_gpfsel);
    }

    /// Pulse TRST low if the pin is configured.
    fn pulse_trst(&self) {
        if let Some(trst) = self.pins.trst {
            tracing::debug!("Pulsing TRST pin (GPIO {trst})");
            self.gpio.set_pin(trst, false);
            std::thread::sleep(std::time::Duration::from_millis(1));
            self.gpio.set_pin(trst, true);
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }

    /// Calibrated busy-wait delay matching OpenOCD's `asm volatile("")` approach.
    #[inline(always)]
    fn clock_delay(&self) {
        for _ in 0..self.jtag_delay {
            // Empty volatile asm block prevents the compiler from optimizing
            // out the loop, matching OpenOCD's `asm volatile("")` exactly.
            #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
            unsafe {
                core::arch::asm!("", options(nomem, nostack, preserves_flags));
            }
            #[cfg(not(any(target_arch = "arm", target_arch = "aarch64")))]
            std::hint::black_box(());
        }
    }

    /// Compute the delay loop count from the requested speed in kHz.
    ///
    /// Uses SoC-specific coefficients matching OpenOCD's bcm2835gpio driver:
    ///   `delay = speed_coeff / khz - speed_offset`
    fn compute_delay(speed_khz: u32, soc: SocVariant) -> u32 {
        if speed_khz == 0 {
            return 0;
        }
        let (speed_coeff, speed_offset) = Self::soc_speed_params(soc);
        (speed_coeff / speed_khz).saturating_sub(speed_offset)
    }

    /// Return (speed_coeff, speed_offset) for the given SoC variant.
    ///
    /// `speed_coeff = max_cpu_freq_khz / clocks_per_loop`
    /// `speed_offset` is empirically derived per SoC (from OpenOCD's Tcl configs).
    ///
    /// Tries to read the actual max CPU frequency from sysfs; falls back to
    /// known defaults if unavailable.
    fn soc_speed_params(soc: SocVariant) -> (u32, u32) {
        let clocks_per_loop: u32 = match soc {
            SocVariant::Bcm2835 => 6,
            SocVariant::Bcm2836 | SocVariant::Bcm2711 => 4,
        };

        let speed_offset: u32 = match soc {
            SocVariant::Bcm2835 => 23,
            SocVariant::Bcm2836 => 25,
            SocVariant::Bcm2711 => 52,
        };

        let max_freq = Self::read_max_cpu_freq_khz()
            .unwrap_or_else(|| Self::default_max_freq_khz(soc));
        let speed_coeff = max_freq / clocks_per_loop;

        (speed_coeff, speed_offset)
    }

    /// Read max CPU frequency from sysfs (in kHz).
    fn read_max_cpu_freq_khz() -> Option<u32> {
        // Prefer scaling_max_freq (what the governor will actually scale to) over
        // cpuinfo_max_freq (hardware maximum), matching OpenOCD's behavior.
        std::fs::read_to_string("/sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq")
            .or_else(|_| std::fs::read_to_string("/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq"))
            .ok()
            .and_then(|s| s.trim().parse::<u32>().ok())
    }

    /// Default max CPU frequencies (in kHz) per SoC.
    fn default_max_freq_khz(soc: SocVariant) -> u32 {
        match soc {
            SocVariant::Bcm2835 => 700_000,   // Pi 1: 700 MHz
            SocVariant::Bcm2836 => 1_200_000,  // Pi 2/3: 1.2 GHz
            SocVariant::Bcm2711 => 1_500_000,  // Pi 4: 1.5 GHz
        }
    }
}

impl DebugProbe for Bcm2835GpioProbe {
    fn get_name(&self) -> &str {
        "BCM2835 GPIO JTAG"
    }

    fn speed_khz(&self) -> u32 {
        self.speed_khz
    }

    fn set_speed(&mut self, speed_khz: u32) -> Result<u32, DebugProbeError> {
        self.speed_khz = speed_khz;
        self.jtag_delay = Self::compute_delay(speed_khz, self.gpio.soc_variant());
        tracing::debug!("JTAG speed set to {speed_khz} kHz (delay loop: {} iterations)", self.jtag_delay);
        Ok(speed_khz)
    }

    fn attach(&mut self) -> Result<(), DebugProbeError> {
        tracing::debug!("Attaching BCM2835 GPIO JTAG probe...");

        // Save original pin configuration for restore on detach
        self.original_gpfsel = self.gpio.read_gpfsel_all();

        // Configure pins for JTAG
        self.configure_pins()?;

        self.attached = true;

        // Select the first target in the JTAG chain
        self.select_target(0)
    }

    fn detach(&mut self) -> Result<(), crate::Error> {
        if self.attached {
            tracing::debug!("Detaching BCM2835 GPIO JTAG probe, restoring pin config...");
            self.restore_pins();
            self.attached = false;
        }
        Ok(())
    }

    fn target_reset(&mut self) -> Result<(), DebugProbeError> {
        self.target_reset_assert()?;
        std::thread::sleep(std::time::Duration::from_millis(10));
        self.target_reset_deassert()?;
        std::thread::sleep(std::time::Duration::from_millis(10));
        Ok(())
    }

    fn target_reset_assert(&mut self) -> Result<(), DebugProbeError> {
        let srst = self.pins.srst.ok_or(DebugProbeError::NotImplemented {
            function_name: "target_reset_assert",
        })?;
        self.gpio.set_pin(srst, false);
        Ok(())
    }

    fn target_reset_deassert(&mut self) -> Result<(), DebugProbeError> {
        let srst = self.pins.srst.ok_or(DebugProbeError::NotImplemented {
            function_name: "target_reset_deassert",
        })?;
        self.gpio.set_pin(srst, true);
        Ok(())
    }

    fn select_protocol(&mut self, protocol: WireProtocol) -> Result<(), DebugProbeError> {
        if protocol != WireProtocol::Jtag {
            Err(DebugProbeError::UnsupportedProtocol(protocol))
        } else {
            Ok(())
        }
    }

    fn active_protocol(&self) -> Option<WireProtocol> {
        Some(WireProtocol::Jtag)
    }

    fn into_probe(self: Box<Self>) -> Box<dyn DebugProbe> {
        self
    }

    fn try_as_jtag_probe(&mut self) -> Option<&mut dyn JtagAccess> {
        Some(self)
    }

    fn has_arm_interface(&self) -> bool {
        true
    }

    fn try_get_arm_debug_interface<'probe>(
        self: Box<Self>,
        sequence: Arc<dyn ArmDebugSequence>,
    ) -> Result<Box<dyn ArmDebugInterface + 'probe>, (Box<dyn DebugProbe>, ArmError)> {
        Ok(ArmCommunicationInterface::create(self, sequence, true))
    }

    fn has_riscv_interface(&self) -> bool {
        true
    }

    fn try_get_riscv_interface_builder<'probe>(
        &'probe mut self,
    ) -> Result<Box<dyn RiscvInterfaceBuilder<'probe> + 'probe>, RiscvError> {
        Ok(Box::new(JtagDtmBuilder::new(self)))
    }

    fn has_xtensa_interface(&self) -> bool {
        true
    }

    fn try_get_xtensa_interface<'probe>(
        &'probe mut self,
        state: &'probe mut XtensaDebugInterfaceState,
    ) -> Result<XtensaCommunicationInterface<'probe>, XtensaError> {
        Ok(XtensaCommunicationInterface::new(self, state))
    }
}

impl RawJtagIo for Bcm2835GpioProbe {
    fn shift_bit(
        &mut self,
        tms: bool,
        tdi: bool,
        capture: bool,
    ) -> Result<(), DebugProbeError> {
        self.shift_bits([tms], [tdi], [capture])
    }

    fn shift_bits(
        &mut self,
        tms: impl IntoIterator<Item = bool>,
        tdi: impl IntoIterator<Item = bool>,
        cap: impl IntoIterator<Item = bool>,
    ) -> Result<(), DebugProbeError> {
        // Clock sequence per bit (matches OpenOCD's bitbang.c):
        //   1. Set TDI, TMS (raw, no barrier), then TCK LOW (with barrier)
        //   2. Read TDO while TCK is LOW
        //   3. TCK HIGH (with barrier) — rising edge, target samples TMS/TDI
        //   4. TCK LOW (raw) — return to idle
        // TDI/TMS use raw writes; the barrier on TCK ensures ordering.
        let tck_pin = self.jtag_pins.tck;
        let tms_pin = self.jtag_pins.tms;
        let tdi_pin = self.jtag_pins.tdi;
        let tdo_pin = self.jtag_pins.tdo;

        for ((tms_val, tdi_val), cap_val) in
            tms.into_iter().zip(tdi.into_iter()).zip(cap.into_iter())
        {
            self.jtag_state.state.update(tms_val);

            self.gpio.set_precomputed_pin_raw(tdi_pin, tdi_val);
            self.gpio.set_precomputed_pin_raw(tms_pin, tms_val);
            self.gpio.set_precomputed_pin(tck_pin, false);
            self.clock_delay();

            if cap_val {
                self.captured_bits
                    .push(self.gpio.read_precomputed_pin(tdo_pin));
            }

            self.gpio.set_precomputed_pin(tck_pin, true);
            self.clock_delay();

            self.gpio.set_precomputed_pin_raw(tck_pin, false);
        }

        Ok(())
    }

    fn reset_jtag_state_machine(&mut self) -> Result<(), DebugProbeError> {
        self.pulse_trst();

        // Standard TMS reset sequence (same as default RawJtagIo impl)
        tracing::debug!("Resetting JTAG chain by setting TMS high for 5 bits");
        let tms = [true, true, true, true, true, false];
        self.shift_bits(tms, std::iter::repeat(true), std::iter::repeat(false))?;

        Ok(())
    }

    fn read_captured_bits(&mut self) -> Result<BitVec, DebugProbeError> {
        let bits = std::mem::take(&mut self.captured_bits);
        self.captured_bits.reserve(bits.len());
        Ok(bits)
    }

    fn state_mut(&mut self) -> &mut JtagDriverState {
        &mut self.jtag_state
    }

    fn state(&self) -> &JtagDriverState {
        &self.jtag_state
    }
}

impl RawSwdIo for Bcm2835GpioProbe {
    fn swd_io<S>(&mut self, _swdio: S) -> Result<Vec<bool>, DebugProbeError>
    where
        S: IntoIterator<Item = IoSequenceItem>,
    {
        Err(DebugProbeError::NotImplemented {
            function_name: "swd_io",
        })
    }

    fn swj_pins(
        &mut self,
        _pin_out: u32,
        _pin_select: u32,
        _pin_wait: u32,
    ) -> Result<u32, DebugProbeError> {
        Err(DebugProbeError::CommandNotSupportedByProbe {
            command_name: "swj_pins",
        })
    }

    fn swd_settings(&self) -> &SwdSettings {
        &self.swd_settings
    }
}

impl AutoImplementJtagAccess for Bcm2835GpioProbe {}
impl DapProbe for Bcm2835GpioProbe {}

/// Probe-specific error type.
#[derive(Debug, thiserror::Error)]
pub enum Bcm2835Error {
    /// GPIO register access error.
    #[error("GPIO error: {0}")]
    Gpio(#[from] gpio::GpioError),

    /// Pin configuration parsing or validation error.
    #[error("Pin configuration error: {0}")]
    PinConfig(#[from] pin_config::PinConfigError),
}

impl crate::probe::ProbeError for Bcm2835Error {}
