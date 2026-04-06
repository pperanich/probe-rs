//! Raspberry Pi GPIO bitbang debug probe (JTAG and SWD).
//!
//! This probe driver uses the Raspberry Pi's GPIO pins to implement JTAG and SWD
//! bitbanging, similar to OpenOCD's `bcm2835gpio` adapter driver. It supports
//! BCM2835/BCM2836/BCM2837/BCM2711 SoCs (Pi 1 through Pi 4) and enables probe-rs
//! to debug targets directly from a Raspberry Pi without requiring a dedicated
//! debug probe.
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
//! SWD uses TCK as SWCLK and TMS as SWDIO by default (SWJ-DP standard).
//!
//! Override via environment variable:
//! ```text
//! PROBE_RS_RPI_PINS="tck=11,tms=8,tdi=10,tdo=9,trst=7,srst=18"
//! ```
//!
//! For SWD with separate pins or open-drain mode:
//! ```text
//! PROBE_RS_RPI_PINS="tck=11,tms=8,tdi=10,tdo=9,swclk=2,swdio=3,drive=open-drain"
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

use gpio::{GpioRegisters, PadRegisters, PrecomputedDirPin, PrecomputedPin, SocVariant};
use pin_config::{DriveMode, PinConfig};

/// Synthetic USB vendor ID for the GPIO bitbang probe (not a real USB device).
const PROBE_VID: u16 = 0x0000;
/// Synthetic USB product ID for the GPIO bitbang probe.
const PROBE_PID: u16 = 0xBCBB; // "BCm2835 BitBang"

/// Default clock speed in kHz.
const DEFAULT_SPEED_KHZ: u32 = 1000;

/// Factory for creating Raspberry Pi GPIO bitbang probes.
#[derive(Debug)]
pub struct RpiGpioFactory;

impl std::fmt::Display for RpiGpioFactory {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Raspberry Pi GPIO")
    }
}

impl ProbeFactory for RpiGpioFactory {
    fn open(
        &self,
        selector: &DebugProbeSelector,
    ) -> Result<Box<dyn DebugProbe>, DebugProbeError> {
        if selector.vendor_id != PROBE_VID || selector.product_id != PROBE_PID {
            return Err(DebugProbeError::ProbeCouldNotBeCreated(
                ProbeCreationError::NotFound,
            ));
        }

        let pins = PinConfig::from_env().map_err(RpiGpioError::from)?;

        tracing::info!("Opening Raspberry Pi GPIO probe with pins: {pins}");

        let gpio = GpioRegisters::open().map_err(RpiGpioError::from)?;

        let soc = gpio.soc_variant();
        let jtag_pins = JtagPins {
            tck: PrecomputedPin::new(pins.tck),
            tms: PrecomputedPin::new(pins.tms),
            tdi: PrecomputedPin::new(pins.tdi),
            tdo: PrecomputedPin::new(pins.tdo),
        };

        let swdio_pin = pins.effective_swdio();
        let swd_pins = SwdPins {
            swclk: PrecomputedPin::new(pins.effective_swclk()),
            swdio: PrecomputedPin::new(swdio_pin),
            swdio_dir: PrecomputedDirPin::new(swdio_pin),
            swdio_dir_buf: pins.swdio_dir.map(PrecomputedPin::new),
        };

        let pad_registers = PadRegisters::try_open(soc);

        Ok(Box::new(RpiGpioProbe {
            gpio,
            pins,
            jtag_pins,
            swd_pins,
            protocol: None,
            speed_khz: DEFAULT_SPEED_KHZ,
            jtag_delay: RpiGpioProbe::compute_delay(DEFAULT_SPEED_KHZ, soc),
            jtag_state: JtagDriverState::default(),
            swd_settings: SwdSettings::default(),
            captured_bits: BitVec::with_capacity(256),
            original_gpfsel: [0u32; 6],
            saved_pad_value: None,
            pad_registers,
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
            "Raspberry Pi GPIO Bitbang",
            PROBE_VID,
            PROBE_PID,
            None,
            &RpiGpioFactory,
            None,
            false,
        )]
    }
}

/// Precomputed GPIO pin offsets for the JTAG signals.
#[derive(Debug, Clone)]
struct JtagPins {
    tck: PrecomputedPin,
    tms: PrecomputedPin,
    tdi: PrecomputedPin,
    tdo: PrecomputedPin,
}

/// Precomputed GPIO pin offsets for the SWD signals.
#[derive(Debug, Clone)]
struct SwdPins {
    swclk: PrecomputedPin,
    swdio: PrecomputedPin,
    /// Precomputed GPFSEL masks for fast SWDIO direction switching.
    swdio_dir: PrecomputedDirPin,
    /// Optional direction buffer control pin.
    swdio_dir_buf: Option<PrecomputedPin>,
}

/// Raspberry Pi GPIO bitbang debug probe.
#[derive(Debug)]
pub struct RpiGpioProbe {
    gpio: GpioRegisters,
    pins: PinConfig,
    jtag_pins: JtagPins,
    swd_pins: SwdPins,
    protocol: Option<WireProtocol>,
    speed_khz: u32,
    /// Busy-wait loop iterations per half-clock period (derived from speed_khz).
    jtag_delay: u32,
    jtag_state: JtagDriverState,
    swd_settings: SwdSettings,
    captured_bits: BitVec,
    /// Saved GPFSEL register values for restore on detach.
    original_gpfsel: [u32; 6],
    /// Saved pad configuration value for restore on detach (None if not saved).
    saved_pad_value: Option<u32>,
    /// Optional pad register access (requires /dev/mem).
    pad_registers: Option<PadRegisters>,
    attached: bool,
}

impl RpiGpioProbe {
    /// Configure GPIO pin directions for JTAG operation.
    fn configure_jtag_pins(&mut self) -> Result<(), DebugProbeError> {
        let map_err = RpiGpioError::from;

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

        self.save_and_configure_pads();

        Ok(())
    }

    /// Configure GPIO pin directions for SWD operation.
    fn configure_swd_pins(&mut self) -> Result<(), DebugProbeError> {
        let map_err = RpiGpioError::from;

        let swclk = self.pins.effective_swclk();
        let swdio = self.pins.effective_swdio();

        self.gpio.set_pin_output(swclk).map_err(map_err)?;
        self.gpio.set_pin_output(swdio).map_err(map_err)?;

        if let Some(srst) = self.pins.srst {
            self.gpio.set_pin_output(srst).map_err(map_err)?;
            self.gpio.set_pin(srst, true);
        }

        if let Some(dir_pin) = self.pins.swdio_dir {
            self.gpio.set_pin_output(dir_pin).map_err(map_err)?;
            self.gpio.set_pin(dir_pin, true);
        }

        self.gpio.set_pin(swclk, false);
        self.gpio.set_pin(swdio, true);

        self.save_and_configure_pads();

        Ok(())
    }

    /// Save original pad config and apply defaults (if pad registers available).
    fn save_and_configure_pads(&mut self) {
        if let Some(ref pads) = self.pad_registers {
            self.saved_pad_value = Some(pads.read_pads());
            pads.configure_default();
        }
    }

    /// Restore GPIO pins and pad config to their original state.
    fn restore_pins(&self) {
        self.gpio.write_gpfsel_all(&self.original_gpfsel);
        if let (Some(pads), Some(saved)) = (&self.pad_registers, self.saved_pad_value) {
            pads.restore(saved);
        }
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
            #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
            unsafe {
                core::arch::asm!("", options(nomem, nostack, preserves_flags));
            }
            #[cfg(not(any(target_arch = "arm", target_arch = "aarch64")))]
            std::hint::black_box(());
        }
    }

    /// Compute the delay loop count from the requested speed in kHz.
    fn compute_delay(speed_khz: u32, soc: SocVariant) -> u32 {
        if speed_khz == 0 {
            return 0;
        }
        let (speed_coeff, speed_offset) = Self::soc_speed_params(soc);
        (speed_coeff / speed_khz).saturating_sub(speed_offset)
    }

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

    fn read_max_cpu_freq_khz() -> Option<u32> {
        std::fs::read_to_string("/sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq")
            .or_else(|_| std::fs::read_to_string("/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq"))
            .ok()
            .and_then(|s| s.trim().parse::<u32>().ok())
    }

    fn default_max_freq_khz(soc: SocVariant) -> u32 {
        match soc {
            SocVariant::Bcm2835 => 700_000,
            SocVariant::Bcm2836 => 1_200_000,
            SocVariant::Bcm2711 => 1_500_000,
        }
    }

    /// Set SWDIO to output mode, updating direction buffer if present.
    #[inline]
    fn swdio_drive_output(&self) {
        if let Some(buf) = self.swd_pins.swdio_dir_buf {
            self.gpio.set_precomputed_pin(buf, true);
        }
        self.gpio.set_dir_output(self.swd_pins.swdio_dir);
    }

    /// Set SWDIO to input mode, updating direction buffer if present.
    #[inline]
    fn swdio_drive_input(&self) {
        self.gpio.set_dir_input(self.swd_pins.swdio_dir);
        if let Some(buf) = self.swd_pins.swdio_dir_buf {
            self.gpio.set_precomputed_pin(buf, false);
        }
    }
}

impl DebugProbe for RpiGpioProbe {
    fn get_name(&self) -> &str {
        match self.protocol {
            Some(WireProtocol::Swd) => "Raspberry Pi GPIO SWD",
            _ => "Raspberry Pi GPIO JTAG",
        }
    }

    fn speed_khz(&self) -> u32 {
        self.speed_khz
    }

    fn set_speed(&mut self, speed_khz: u32) -> Result<u32, DebugProbeError> {
        self.speed_khz = speed_khz;
        self.jtag_delay = Self::compute_delay(speed_khz, self.gpio.soc_variant());
        tracing::debug!("Speed set to {speed_khz} kHz (delay loop: {} iterations)", self.jtag_delay);
        Ok(speed_khz)
    }

    fn attach(&mut self) -> Result<(), DebugProbeError> {
        tracing::debug!("Attaching Raspberry Pi GPIO probe (protocol: {:?})...", self.protocol);

        self.original_gpfsel = self.gpio.read_gpfsel_all();

        match self.protocol {
            Some(WireProtocol::Swd) => self.configure_swd_pins()?,
            _ => {
                self.configure_jtag_pins()?;
                self.attached = true;
                return self.select_target(0);
            }
        }

        self.attached = true;
        Ok(())
    }

    fn detach(&mut self) -> Result<(), crate::Error> {
        if self.attached {
            tracing::debug!("Detaching Raspberry Pi GPIO probe, restoring pin config...");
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
        self.protocol = Some(protocol);
        Ok(())
    }

    fn active_protocol(&self) -> Option<WireProtocol> {
        self.protocol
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

impl RawJtagIo for RpiGpioProbe {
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

impl RawSwdIo for RpiGpioProbe {
    fn swd_io<S>(&mut self, swdio: S) -> Result<Vec<bool>, DebugProbeError>
    where
        S: IntoIterator<Item = IoSequenceItem>,
    {
        let swclk = self.swd_pins.swclk;
        let swdio_pin = self.swd_pins.swdio;
        let drive_mode = self.pins.drive;

        let swdio = swdio.into_iter();
        let mut result = Vec::with_capacity(swdio.size_hint().0);
        // Track SWDIO direction to skip redundant GPFSEL writes.
        // Start in output mode (set during configure_swd_pins).
        let mut is_output = true;

        for item in swdio {
            match item {
                IoSequenceItem::Output(val) => {
                    // For open-drain/open-source, determine if this value is
                    // actively driven or released to high-Z.
                    // Open-drain: actively drives LOW, releases for HIGH.
                    // Open-source: actively drives HIGH, releases for LOW.
                    let (need_output, drive_val) = match drive_mode {
                        DriveMode::PushPull => (true, val),
                        DriveMode::OpenDrain => (!val, false),
                        DriveMode::OpenSource => (val, true),
                    };

                    if need_output {
                        if !is_output {
                            self.swdio_drive_output();
                            is_output = true;
                        }
                        self.gpio.set_precomputed_pin_raw(swdio_pin, drive_val);
                    } else if is_output {
                        // Release to high-Z
                        self.swdio_drive_input();
                        is_output = false;
                    }

                    self.gpio.set_precomputed_pin(swclk, false);
                    self.clock_delay();
                    self.gpio.set_precomputed_pin(swclk, true);
                    self.clock_delay();
                    self.gpio.set_precomputed_pin_raw(swclk, false);
                }
                IoSequenceItem::Input => {
                    if is_output {
                        self.swdio_drive_input();
                        is_output = false;
                    }
                    self.gpio.set_precomputed_pin(swclk, false);
                    self.clock_delay();
                    result.push(self.gpio.read_precomputed_pin(swdio_pin));
                    self.gpio.set_precomputed_pin(swclk, true);
                    self.clock_delay();
                    self.gpio.set_precomputed_pin_raw(swclk, false);
                }
            }
        }
        Ok(result)
    }

    fn swj_pins(
        &mut self,
        pin_out: u32,
        pin_select: u32,
        pin_wait: u32,
    ) -> Result<u32, DebugProbeError> {
        // Pin bitfield per ARM CMSIS-DAP specification:
        //   Bit 5: NTRST, Bit 7: NRESET

        if pin_select & (1 << 7) != 0 {
            if let Some(srst) = self.pins.srst {
                self.gpio.set_pin(srst, pin_out & (1 << 7) != 0);
            }
        }

        if pin_select & (1 << 5) != 0 {
            if let Some(trst) = self.pins.trst {
                self.gpio.set_pin(trst, pin_out & (1 << 5) != 0);
            }
        }

        if pin_wait > 0 {
            std::thread::sleep(std::time::Duration::from_micros(pin_wait as u64));
        }

        let mut result = 0u32;
        if self.pins.srst.map_or(true, |p| self.gpio.read_pin(p)) {
            result |= 1 << 7;
        }
        if self.pins.trst.map_or(true, |p| self.gpio.read_pin(p)) {
            result |= 1 << 5;
        }
        Ok(result)
    }

    fn swd_settings(&self) -> &SwdSettings {
        &self.swd_settings
    }
}

impl AutoImplementJtagAccess for RpiGpioProbe {}
impl DapProbe for RpiGpioProbe {}

/// Probe-specific error type.
#[derive(Debug, thiserror::Error)]
pub enum RpiGpioError {
    /// GPIO register access error.
    #[error("GPIO error: {0}")]
    Gpio(#[from] gpio::GpioError),

    /// Pin configuration parsing or validation error.
    #[error("Pin configuration error: {0}")]
    PinConfig(#[from] pin_config::PinConfigError),
}

impl crate::probe::ProbeError for RpiGpioError {}
