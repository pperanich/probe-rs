//! Memory-mapped GPIO register access for BCM2835/BCM2836/BCM2837/BCM2711 SoCs.
//!
//! This module provides low-level GPIO control via direct register access through
//! `/dev/gpiomem` (preferred) or `/dev/mem` (fallback, requires root).
//!
//! The BCM2835 GPIO peripheral has the following register layout at offset from base:
//! - GPFSEL0-5 (0x00-0x14): Function select (3 bits per pin, 10 pins per register)
//! - GPSET0-1  (0x1C-0x20): Set pin high
//! - GPCLR0-1  (0x28-0x2C): Set pin low
//! - GPLEV0-1  (0x34-0x38): Read pin level
//!
//! GPIO register writes use memory barriers (`DMB`) to ensure correct ordering
//! when accessed through the peripheral bus, matching OpenOCD's use of
//! `__sync_synchronize()`. Hot-path code uses `_raw` variants without barriers
//! and places a single barrier strategically (e.g., on the TCK write) to minimize
//! overhead while preserving signal ordering.

use std::fs::{File, OpenOptions};
use std::io::{self, Read};
use std::os::unix::io::AsRawFd;
use std::path::Path;

/// GPIO register block offsets (in u32 words, not bytes).
const GPFSEL0: usize = 0x00 / 4; // Function select registers (0-5)
const GPSET0: usize = 0x1C / 4; // Pin output set registers (0-1)
const GPCLR0: usize = 0x28 / 4; // Pin output clear registers (0-1)
const GPLEV0: usize = 0x34 / 4; // Pin level registers (0-1)

/// Size of the GPIO register block to map (one 4K page).
const GPIO_BLOCK_SIZE: usize = 4096;

/// Path to the GPIO-specific device file (does not require root).
const GPIOMEM_PATH: &str = "/dev/gpiomem";

/// Path to the full physical memory device file (requires root).
const MEM_PATH: &str = "/dev/mem";

/// BCM2835 GPIO peripheral base addresses by SoC variant.
const BCM2835_GPIO_BASE: u64 = 0x2020_0000; // Pi 1, Pi Zero
const BCM2836_GPIO_BASE: u64 = 0x3F20_0000; // Pi 2, Pi 3
const BCM2711_GPIO_BASE: u64 = 0xFE20_0000; // Pi 4

/// BCM2835 pad control register base addresses by SoC variant.
const BCM2835_PADS_BASE: u64 = 0x2010_0000; // Pi 1, Pi Zero
const BCM2836_PADS_BASE: u64 = 0x3F10_0000; // Pi 2, Pi 3
const BCM2711_PADS_BASE: u64 = 0xFE10_0000; // Pi 4

/// Offset to the pad control register for GPIO 0-27 (in u32 words).
const PADS_GPIO_0_27: usize = 0x2C / 4;

/// Password required in bits [31:24] of pad register writes.
const PADS_PASSWORD: u32 = 0x5A00_0000;

/// Pad configuration: 4mA drive, slew-limited, hysteresis enabled.
/// Matches OpenOCD's default pad configuration.
const PADS_DEFAULT_CONFIG: u32 = PADS_PASSWORD | 0x09; // 4mA(1) | hysteresis(1<<3) | slew_limited(0)

/// GPFSEL function select values.
const FSEL_INPUT: u32 = 0b000;
const FSEL_OUTPUT: u32 = 0b001;

/// Supported BCM SoC variants with their timing characteristics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SocVariant {
    /// BCM2835 — Raspberry Pi 1, Pi Zero (ARM1176, 700 MHz).
    Bcm2835,
    /// BCM2836/BCM2837 — Raspberry Pi 2, Pi 3 (Cortex-A7/A53).
    Bcm2836,
    /// BCM2711 — Raspberry Pi 4 (Cortex-A72).
    Bcm2711,
}

/// Precomputed register offsets and mask for a GPIO pin.
///
/// Eliminates per-call division, modulo, and branching in the bitbang hot path.
/// Construct once during init via [`PrecomputedPin::new`], then pass to the
/// `set_precomputed_pin*` / `read_precomputed_pin` methods on [`GpioRegisters`].
#[derive(Debug, Clone, Copy)]
pub struct PrecomputedPin {
    set_offset: usize,
    clr_offset: usize,
    lev_offset: usize,
    mask: u32,
}

impl PrecomputedPin {
    /// Precompute register offsets and mask for the given GPIO pin.
    ///
    /// # Panics
    /// Panics if `pin > 53`.
    pub fn new(pin: u8) -> Self {
        assert!(pin <= 53, "GPIO pin {pin} out of range");
        let reg_index = (pin / 32) as usize;
        Self {
            set_offset: GPSET0 + reg_index,
            clr_offset: GPCLR0 + reg_index,
            lev_offset: GPLEV0 + reg_index,
            mask: 1u32 << (pin % 32),
        }
    }
}

/// Precomputed GPFSEL masks for fast pin direction switching.
///
/// Used in the SWD hot path to switch SWDIO between input and output mode
/// with a single read-modify-write on the GPFSEL register, matching OpenOCD's
/// `swdio_mode_input_mask` / `swdio_mode_output_mask` approach.
#[derive(Debug, Clone, Copy)]
pub struct PrecomputedDirPin {
    /// GPFSEL register word offset for this pin.
    fsel_offset: usize,
    /// Mask to clear the 3-bit FSEL field to input (000): `!(7 << bit_offset)`.
    input_mask: u32,
    /// Mask to set the FSEL field to output (001): `1 << bit_offset`.
    output_mask: u32,
}

impl PrecomputedDirPin {
    /// Precompute GPFSEL masks for the given GPIO pin.
    ///
    /// # Panics
    /// Panics if `pin > 53`.
    pub fn new(pin: u8) -> Self {
        assert!(pin <= 53, "GPIO pin {pin} out of range");
        let reg_index = (pin / 10) as usize;
        let bit_offset = ((pin % 10) * 3) as usize;
        Self {
            fsel_offset: GPFSEL0 + reg_index,
            input_mask: !(0b111u32 << bit_offset),
            output_mask: FSEL_OUTPUT << bit_offset,
        }
    }
}

/// Errors from GPIO operations.
#[derive(Debug, thiserror::Error)]
pub enum GpioError {
    #[error("Failed to open GPIO device: {0}")]
    DeviceOpen(io::Error),

    #[error("Failed to memory-map GPIO registers: {0}")]
    Mmap(io::Error),

    #[error("GPIO pin {0} is out of range (must be 0-53)")]
    PinOutOfRange(u8),

    #[error("Could not detect BCM SoC variant from /proc/device-tree/compatible")]
    SocDetectionFailed,

    #[error("Unsupported SoC: {0}")]
    UnsupportedSoc(String),
}

/// Memory-mapped GPIO register access.
///
/// Provides direct register manipulation for BCM2835-family GPIO peripherals.
/// The mapped memory is cleaned up on drop.
pub struct GpioRegisters {
    base: *mut u32,
    size: usize,
    soc: SocVariant,
    _file: File, // Keep the file descriptor alive for the lifetime of the mmap
}

// Safety: The raw pointer `self.base` is valid for the lifetime of GpioRegisters because:
// 1. `_file` keeps the file descriptor alive for the lifetime of the mmap
// 2. `Drop` calls munmap to clean up the mapping
// 3. probe-rs guarantees single-threaded access to probes (DebugProbe is Send but not Sync)
unsafe impl Send for GpioRegisters {}

impl GpioRegisters {
    /// Open and memory-map the GPIO register block.
    ///
    /// Detects the SoC variant first (rejecting unsupported platforms like Pi 5),
    /// then tries `/dev/gpiomem` (no root required, only needs `gpio` group membership).
    /// Falls back to `/dev/mem` with SoC-specific base address detection if `/dev/gpiomem`
    /// is unavailable.
    pub fn open() -> Result<Self, GpioError> {
        let (gpio_base, soc) = detect_soc()?;

        if let Ok(registers) = Self::open_gpiomem(soc) {
            return Ok(registers);
        }

        Self::open_devmem(gpio_base, soc)
    }

    /// Check if GPIO hardware is available (without mapping it).
    pub fn is_available() -> bool {
        if !Path::new(GPIOMEM_PATH).exists() && !Path::new(MEM_PATH).exists() {
            return false;
        }
        // Reject unsupported SoCs (e.g., BCM2712/Pi 5)
        detect_soc_variant().is_ok()
    }

    /// Return the detected SoC variant.
    pub fn soc_variant(&self) -> SocVariant {
        self.soc
    }

    /// Check if GPIO hardware exists but cannot be opened (permissions issue).
    pub fn check_permissions() -> Option<String> {
        if Path::new(GPIOMEM_PATH).exists() {
            if OpenOptions::new()
                .read(true)
                .write(true)
                .open(GPIOMEM_PATH)
                .is_err()
            {
                return Some(format!(
                    "GPIO device {GPIOMEM_PATH} exists but cannot be opened. \
                     Add your user to the 'gpio' group: sudo usermod -aG gpio $USER"
                ));
            }
        }
        None
    }

    fn open_gpiomem(soc: SocVariant) -> Result<Self, GpioError> {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(GPIOMEM_PATH)
            .map_err(GpioError::DeviceOpen)?;

        // /dev/gpiomem maps the GPIO registers at offset 0
        Self::mmap_registers(file, 0, soc)
    }

    fn open_devmem(gpio_base: u64, soc: SocVariant) -> Result<Self, GpioError> {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(MEM_PATH)
            .map_err(GpioError::DeviceOpen)?;

        Self::mmap_registers(file, gpio_base as libc::off_t, soc)
    }

    fn mmap_registers(file: File, offset: libc::off_t, soc: SocVariant) -> Result<Self, GpioError> {
        // Safety: We're mapping a known hardware register block with a valid file descriptor.
        // The file is kept alive for the lifetime of the mapping.
        let ptr = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                GPIO_BLOCK_SIZE,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                file.as_raw_fd(),
                offset,
            )
        };

        if ptr == libc::MAP_FAILED {
            return Err(GpioError::Mmap(io::Error::last_os_error()));
        }

        Ok(Self {
            base: ptr as *mut u32,
            size: GPIO_BLOCK_SIZE,
            soc,
            _file: file,
        })
    }

    /// Read a GPIO register at the given word offset from the base.
    #[inline]
    fn read_reg(&self, offset: usize) -> u32 {
        // Safety: offset is always within the mapped GPIO_BLOCK_SIZE region
        // and we only call this with known valid register offsets.
        unsafe { std::ptr::read_volatile(self.base.add(offset)) }
    }

    /// Write a GPIO register WITHOUT a memory barrier.
    ///
    /// The caller is responsible for issuing [`Self::memory_barrier`] when write
    /// ordering matters (e.g., ensuring TMS/TDI are stable before toggling TCK).
    #[inline]
    fn write_reg_raw(&self, offset: usize, value: u32) {
        // Safety: offset is always within the mapped GPIO_BLOCK_SIZE region
        // and we only call this with known valid register offsets.
        unsafe {
            std::ptr::write_volatile(self.base.add(offset), value);
        }
    }

    /// Write a GPIO register with a memory barrier after the write.
    ///
    /// The barrier ensures the peripheral bus sees writes in order. This matches
    /// OpenOCD's `__sync_synchronize()` — without it, the ARM write buffer may
    /// reorder writes and cause TCK to toggle before TMS/TDI are stable.
    ///
    /// Use this for pin configuration and non-hot-path operations. For the bitbang
    /// hot path, prefer [`Self::write_reg_raw`] with explicit barriers.
    #[inline]
    fn write_reg(&self, offset: usize, value: u32) {
        self.write_reg_raw(offset, value);
        Self::memory_barrier();
    }

    /// Issue a Data Memory Barrier.
    ///
    /// On ARM, this compiles to a DMB instruction ensuring prior writes are
    /// visible to the peripheral bus before subsequent memory accesses.
    #[inline]
    pub fn memory_barrier() {
        std::sync::atomic::fence(std::sync::atomic::Ordering::SeqCst);
    }

    /// Configure a pin as an output.
    pub fn set_pin_output(&self, pin: u8) -> Result<(), GpioError> {
        self.set_pin_function(pin, FSEL_OUTPUT)
    }

    /// Configure a pin as an input.
    pub fn set_pin_input(&self, pin: u8) -> Result<(), GpioError> {
        self.set_pin_function(pin, FSEL_INPUT)
    }

    /// Set the function select value for a pin.
    fn set_pin_function(&self, pin: u8, function: u32) -> Result<(), GpioError> {
        if pin > 53 {
            return Err(GpioError::PinOutOfRange(pin));
        }
        let reg_index = (pin / 10) as usize;
        let bit_offset = ((pin % 10) * 3) as usize;

        let mut value = self.read_reg(GPFSEL0 + reg_index);
        value &= !(0b111 << bit_offset); // Clear the 3-bit field
        value |= (function & 0b111) << bit_offset; // Set new function
        self.write_reg(GPFSEL0 + reg_index, value);
        Ok(())
    }

    /// Switch a pin to output mode using precomputed GPFSEL masks.
    ///
    /// This is the fast path for SWD SWDIO direction switching — a single
    /// read-modify-write with no division or modulo at runtime.
    #[inline]
    pub fn set_dir_output(&self, dir: PrecomputedDirPin) {
        let val = self.read_reg(dir.fsel_offset);
        self.write_reg(dir.fsel_offset, (val & dir.input_mask) | dir.output_mask);
    }

    /// Switch a pin to input mode using precomputed GPFSEL masks.
    #[inline]
    pub fn set_dir_input(&self, dir: PrecomputedDirPin) {
        let val = self.read_reg(dir.fsel_offset);
        self.write_reg(dir.fsel_offset, val & dir.input_mask);
    }

    /// Read all GPFSEL registers (for save/restore on attach/detach).
    pub fn read_gpfsel_all(&self) -> [u32; 6] {
        [
            self.read_reg(GPFSEL0),
            self.read_reg(GPFSEL0 + 1),
            self.read_reg(GPFSEL0 + 2),
            self.read_reg(GPFSEL0 + 3),
            self.read_reg(GPFSEL0 + 4),
            self.read_reg(GPFSEL0 + 5),
        ]
    }

    /// Restore all GPFSEL registers from a saved snapshot.
    pub fn write_gpfsel_all(&self, gpfsel: &[u32; 6]) {
        for (i, &val) in gpfsel.iter().enumerate() {
            self.write_reg(GPFSEL0 + i, val);
        }
    }

    /// Set a pin high or low (with memory barrier).
    #[inline]
    pub fn set_pin(&self, pin: u8, high: bool) {
        let reg_index = (pin / 32) as usize;
        let bit = 1u32 << (pin % 32);

        if high {
            self.write_reg(GPSET0 + reg_index, bit);
        } else {
            self.write_reg(GPCLR0 + reg_index, bit);
        }
    }

    /// Read the level of a pin (non-precomputed, for non-hot-path use).
    #[inline]
    pub fn read_pin(&self, pin: u8) -> bool {
        let reg_index = (pin / 32) as usize;
        let bit = 1u32 << (pin % 32);
        (self.read_reg(GPLEV0 + reg_index) & bit) != 0
    }

    /// Set a precomputed pin high or low (with memory barrier).
    #[inline]
    pub fn set_precomputed_pin(&self, pin: PrecomputedPin, high: bool) {
        if high {
            self.write_reg(pin.set_offset, pin.mask);
        } else {
            self.write_reg(pin.clr_offset, pin.mask);
        }
    }

    /// Set a precomputed pin high or low WITHOUT a memory barrier.
    #[inline]
    pub fn set_precomputed_pin_raw(&self, pin: PrecomputedPin, high: bool) {
        if high {
            self.write_reg_raw(pin.set_offset, pin.mask);
        } else {
            self.write_reg_raw(pin.clr_offset, pin.mask);
        }
    }

    /// Read the level of a precomputed pin.
    #[inline]
    pub fn read_precomputed_pin(&self, pin: PrecomputedPin) -> bool {
        (self.read_reg(pin.lev_offset) & pin.mask) != 0
    }
}

impl Drop for GpioRegisters {
    fn drop(&mut self) {
        // Safety: self.base was returned by a successful mmap call with self.size.
        unsafe {
            libc::munmap(self.base as *mut libc::c_void, self.size);
        }
    }
}

impl std::fmt::Debug for GpioRegisters {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GpioRegisters")
            .field("base", &self.base)
            .field("size", &self.size)
            .field("soc", &self.soc)
            .finish()
    }
}

// ---------------------------------------------------------------------------
// Pad configuration registers
// ---------------------------------------------------------------------------

/// Memory-mapped pad control register access.
///
/// Controls drive strength, slew rate, and hysteresis for GPIO 0-27.
/// Requires `/dev/mem` access (not available via `/dev/gpiomem`).
pub struct PadRegisters {
    base: *mut u32,
    size: usize,
    _file: File,
}

// Safety: Same reasoning as GpioRegisters — valid pointer for struct lifetime,
// single-threaded access guaranteed by DebugProbe being Send but not Sync.
unsafe impl Send for PadRegisters {}

impl PadRegisters {
    /// Try to open the pad control registers. Returns `None` if unavailable
    /// (e.g., no `/dev/mem` access).
    pub fn try_open(soc: SocVariant) -> Option<Self> {
        let pads_base = match soc {
            SocVariant::Bcm2835 => BCM2835_PADS_BASE,
            SocVariant::Bcm2836 => BCM2836_PADS_BASE,
            SocVariant::Bcm2711 => BCM2711_PADS_BASE,
        };

        let file = match OpenOptions::new().read(true).write(true).open(MEM_PATH) {
            Ok(f) => f,
            Err(e) => {
                tracing::warn!(
                    "Cannot open {MEM_PATH} for pad configuration: {e}. \
                     Pad drive strength/slew/hysteresis will not be configured. \
                     Run as root or with appropriate permissions to enable pad configuration."
                );
                return None;
            }
        };

        let ptr = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                GPIO_BLOCK_SIZE,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                file.as_raw_fd(),
                pads_base as libc::off_t,
            )
        };

        if ptr == libc::MAP_FAILED {
            tracing::warn!(
                "Failed to mmap pad registers at {:#x}: {}. Pad configuration skipped.",
                pads_base,
                io::Error::last_os_error()
            );
            return None;
        }

        Some(Self {
            base: ptr as *mut u32,
            size: GPIO_BLOCK_SIZE,
            _file: file,
        })
    }

    /// Read the current pad configuration for GPIO 0-27 (for save/restore).
    pub fn read_pads(&self) -> u32 {
        unsafe { std::ptr::read_volatile(self.base.add(PADS_GPIO_0_27)) }
    }

    /// Apply the default pad configuration: 4mA drive, slew-limited, hysteresis enabled.
    ///
    /// Matches OpenOCD's pad configuration (value `0x5A000009`).
    pub fn configure_default(&self) {
        unsafe {
            std::ptr::write_volatile(self.base.add(PADS_GPIO_0_27), PADS_DEFAULT_CONFIG);
        }
        GpioRegisters::memory_barrier();
        tracing::debug!("Pad configuration applied: 4mA drive, slew-limited, hysteresis enabled");
    }

    /// Restore a previously saved pad configuration value.
    pub fn restore(&self, saved: u32) {
        // Must include the password in bits [31:24]
        let value = PADS_PASSWORD | (saved & 0x00FF_FFFF);
        unsafe {
            std::ptr::write_volatile(self.base.add(PADS_GPIO_0_27), value);
        }
        GpioRegisters::memory_barrier();
    }
}

impl Drop for PadRegisters {
    fn drop(&mut self) {
        unsafe {
            libc::munmap(self.base as *mut libc::c_void, self.size);
        }
    }
}

impl std::fmt::Debug for PadRegisters {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PadRegisters")
            .field("base", &self.base)
            .finish()
    }
}

// ---------------------------------------------------------------------------
// SoC detection
// ---------------------------------------------------------------------------

/// Detect the SoC variant from the device tree.
///
/// Returns an error for unsupported SoCs (e.g., BCM2712/Pi 5 where GPIOs are on
/// the RP1 PCIe chip) or if the device tree cannot be read.
pub fn detect_soc_variant() -> Result<SocVariant, GpioError> {
    detect_soc().map(|(_, variant)| variant)
}

/// Detect the GPIO peripheral base address and SoC variant.
fn detect_soc() -> Result<(u64, SocVariant), GpioError> {
    let mut buf = Vec::new();
    File::open("/proc/device-tree/compatible")
        .and_then(|mut f| f.read_to_end(&mut buf))
        .map_err(|_| GpioError::SocDetectionFailed)?;

    let compat = String::from_utf8_lossy(&buf);

    // Check for unsupported SoCs first
    if compat.contains("bcm2712") {
        return Err(GpioError::UnsupportedSoc(
            "BCM2712 (Raspberry Pi 5) uses an RP1 PCIe GPIO controller. \
             Direct memory-mapped GPIO bitbang is not supported on this platform."
                .to_string(),
        ));
    }

    if compat.contains("bcm2711") {
        Ok((BCM2711_GPIO_BASE, SocVariant::Bcm2711))
    } else if compat.contains("bcm2837") || compat.contains("bcm2836")
           || compat.contains("bcm2710") || compat.contains("bcm2709") {
        Ok((BCM2836_GPIO_BASE, SocVariant::Bcm2836))
    } else if compat.contains("bcm2835") || compat.contains("bcm2708") {
        Ok((BCM2835_GPIO_BASE, SocVariant::Bcm2835))
    } else {
        Err(GpioError::SocDetectionFailed)
    }
}
