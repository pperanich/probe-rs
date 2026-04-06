//! Pin configuration for BCM2835 GPIO bitbang probe.
//!
//! Pin assignments are configurable via the `PROBE_RS_BCM2835_PINS` environment variable.
//! The format is a comma-separated list of `key=value` pairs:
//!
//! ```text
//! PROBE_RS_BCM2835_PINS="tck=11,tms=8,tdi=10,tdo=9,trst=7,srst=18"
//! ```
//!
//! For SWD, pins default to the JTAG assignments per the SWJ-DP standard
//! (TCK→SWCLK, TMS→SWDIO). Override with explicit `swclk` and `swdio` keys:
//!
//! ```text
//! PROBE_RS_BCM2835_PINS="tck=11,tms=8,tdi=10,tdo=9,swclk=11,swdio=8,drive=open-drain"
//! ```
//!
//! Default pin assignments match OpenOCD's `raspberrypi-gpio-connector.cfg`.

use std::fmt;

/// Maximum valid BCM GPIO pin number on the 40-pin header.
const MAX_GPIO_PIN: u8 = 27;

/// GPIO output drive mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DriveMode {
    /// Standard push-pull output. Fastest, but cannot share a bus.
    #[default]
    PushPull,
    /// Open-drain: drives low actively, releases to high-Z for high (pull-up required).
    OpenDrain,
    /// Open-source: drives high actively, releases to high-Z for low (pull-down required).
    OpenSource,
}

impl fmt::Display for DriveMode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DriveMode::PushPull => f.write_str("push-pull"),
            DriveMode::OpenDrain => f.write_str("open-drain"),
            DriveMode::OpenSource => f.write_str("open-source"),
        }
    }
}

/// Pin assignments for the BCM2835 GPIO bitbang probe.
///
/// Supports both JTAG and SWD protocols. SWD pins default to the JTAG
/// assignments per the SWJ-DP standard (TCK→SWCLK, TMS→SWDIO).
#[derive(Debug, Clone)]
pub struct PinConfig {
    // -- JTAG pins --
    /// Test Clock — drives the JTAG clock signal.
    pub tck: u8,
    /// Test Mode Select — controls the TAP state machine.
    pub tms: u8,
    /// Test Data In — data shifted into the target.
    pub tdi: u8,
    /// Test Data Out — data shifted out from the target.
    pub tdo: u8,
    /// Optional Test Reset — directly resets the TAP controller.
    pub trst: Option<u8>,
    /// Optional System Reset — resets the target system.
    pub srst: Option<u8>,

    // -- SWD pins (optional, default to JTAG pins per SWJ-DP) --
    /// SWD clock pin. Defaults to `tck` if not specified.
    pub swclk: Option<u8>,
    /// SWD bidirectional data pin. Defaults to `tms` if not specified.
    pub swdio: Option<u8>,
    /// Optional SWDIO direction buffer control pin.
    pub swdio_dir: Option<u8>,

    // -- Drive mode --
    /// GPIO output drive mode for data pins.
    pub drive: DriveMode,
}

impl Default for PinConfig {
    /// Default pin assignments matching OpenOCD's `raspberrypi-gpio-connector.cfg`.
    ///
    /// TMS uses GPIO 8 instead of GPIO 25 because GPIO 25 has a hardware pull-down
    /// resistor, which conflicts with the ARM Debug Interface requirement for TMS
    /// to be pulled high.
    fn default() -> Self {
        Self {
            tck: 11,
            tms: 8,
            tdi: 10,
            tdo: 9,
            trst: Some(7),
            srst: Some(18),
            swclk: None,
            swdio: None,
            swdio_dir: None,
            drive: DriveMode::default(),
        }
    }
}

impl PinConfig {
    /// Effective SWCLK pin (explicit or falling back to TCK per SWJ-DP).
    pub fn effective_swclk(&self) -> u8 {
        self.swclk.unwrap_or(self.tck)
    }

    /// Effective SWDIO pin (explicit or falling back to TMS per SWJ-DP).
    pub fn effective_swdio(&self) -> u8 {
        self.swdio.unwrap_or(self.tms)
    }
}

impl fmt::Display for PinConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "TCK=GPIO{}, TMS=GPIO{}, TDI=GPIO{}, TDO=GPIO{}",
            self.tck, self.tms, self.tdi, self.tdo
        )?;
        if let Some(trst) = self.trst {
            write!(f, ", TRST=GPIO{trst}")?;
        }
        if let Some(srst) = self.srst {
            write!(f, ", SRST=GPIO{srst}")?;
        }
        if let Some(swclk) = self.swclk {
            write!(f, ", SWCLK=GPIO{swclk}")?;
        }
        if let Some(swdio) = self.swdio {
            write!(f, ", SWDIO=GPIO{swdio}")?;
        }
        if let Some(swdio_dir) = self.swdio_dir {
            write!(f, ", SWDIO_DIR=GPIO{swdio_dir}")?;
        }
        if self.drive != DriveMode::PushPull {
            write!(f, ", drive={}", self.drive)?;
        }
        Ok(())
    }
}

/// Errors from pin configuration parsing/validation.
#[derive(Debug, thiserror::Error)]
pub enum PinConfigError {
    #[error("GPIO pin {pin} ({name}) is out of range (must be 0-{MAX_GPIO_PIN})")]
    PinOutOfRange { name: &'static str, pin: u8 },

    #[error("Duplicate GPIO pin {pin} used for both {first} and {second}")]
    DuplicatePin {
        pin: u8,
        first: &'static str,
        second: &'static str,
    },

    #[error("Missing required pin assignment: {0}")]
    MissingPin(&'static str),

    #[error("Invalid pin configuration format: {0}")]
    ParseError(String),

    #[error("Unknown pin name: {0} (expected tck, tms, tdi, tdo, trst, srst, swclk, swdio, swdio_dir, drive)")]
    UnknownPin(String),

    #[error("Invalid pin number: {0}")]
    InvalidNumber(String),

    #[error("Invalid drive mode: {0} (expected push-pull, open-drain, open-source)")]
    InvalidDriveMode(String),
}

impl PinConfig {
    /// Load pin configuration from the `PROBE_RS_BCM2835_PINS` environment variable,
    /// falling back to defaults if unset.
    pub fn from_env() -> Result<Self, PinConfigError> {
        match std::env::var("PROBE_RS_BCM2835_PINS") {
            Ok(val) => {
                let config = Self::parse(&val)?;
                config.validate()?;
                Ok(config)
            }
            Err(_) => Ok(Self::default()),
        }
    }

    /// Parse a pin configuration string.
    ///
    /// Format: `"tck=11,tms=8,tdi=10,tdo=9,trst=7,srst=18,swclk=11,swdio=8,drive=open-drain"`
    /// Only `tck`, `tms`, `tdi`, `tdo` are required. All other keys are optional.
    fn parse(s: &str) -> Result<Self, PinConfigError> {
        let mut tck = None;
        let mut tms = None;
        let mut tdi = None;
        let mut tdo = None;
        let mut trst = None;
        let mut srst = None;
        let mut swclk = None;
        let mut swdio = None;
        let mut swdio_dir = None;
        let mut drive = DriveMode::default();

        for pair in s.split(',') {
            let pair = pair.trim();
            if pair.is_empty() {
                continue;
            }

            let (key, value) = pair
                .split_once('=')
                .ok_or_else(|| PinConfigError::ParseError(format!("expected key=value, got '{pair}'")))?;

            let key = key.trim().to_lowercase();
            let value = value.trim();

            if key == "drive" {
                drive = match value.to_lowercase().as_str() {
                    "push-pull" | "pushpull" => DriveMode::PushPull,
                    "open-drain" | "opendrain" => DriveMode::OpenDrain,
                    "open-source" | "opensource" => DriveMode::OpenSource,
                    other => return Err(PinConfigError::InvalidDriveMode(other.to_string())),
                };
                continue;
            }

            let pin: u8 = value
                .parse()
                .map_err(|_| PinConfigError::InvalidNumber(value.to_string()))?;

            match key.as_str() {
                "tck" => tck = Some(pin),
                "tms" => tms = Some(pin),
                "tdi" => tdi = Some(pin),
                "tdo" => tdo = Some(pin),
                "trst" => trst = Some(pin),
                "srst" => srst = Some(pin),
                "swclk" => swclk = Some(pin),
                "swdio" => swdio = Some(pin),
                "swdio_dir" => swdio_dir = Some(pin),
                other => return Err(PinConfigError::UnknownPin(other.to_string())),
            }
        }

        Ok(Self {
            tck: tck.ok_or(PinConfigError::MissingPin("tck"))?,
            tms: tms.ok_or(PinConfigError::MissingPin("tms"))?,
            tdi: tdi.ok_or(PinConfigError::MissingPin("tdi"))?,
            tdo: tdo.ok_or(PinConfigError::MissingPin("tdo"))?,
            trst,
            srst,
            swclk,
            swdio,
            swdio_dir,
            drive,
        })
    }

    /// Validate that all pins are in range and no pin is used more than once.
    fn validate(&self) -> Result<(), PinConfigError> {
        let pins: Vec<(&'static str, u8)> = self.all_pins().collect();

        // Check range
        for &(name, pin) in &pins {
            if pin > MAX_GPIO_PIN {
                return Err(PinConfigError::PinOutOfRange { name, pin });
            }
        }

        // Check for duplicates (SWD pins that alias JTAG pins are allowed)
        let mut seen_names = std::collections::HashMap::new();
        for &(name, pin) in &pins {
            if let Some(&prev_name) = seen_names.get(&pin) {
                // Allow swclk to share with tck, and swdio to share with tms
                let is_swj_alias = matches!(
                    (prev_name, name),
                    ("tck", "swclk") | ("swclk", "tck") | ("tms", "swdio") | ("swdio", "tms")
                );
                if !is_swj_alias {
                    return Err(PinConfigError::DuplicatePin {
                        pin,
                        first: prev_name,
                        second: name,
                    });
                }
            }
            seen_names.insert(pin, name);
        }

        Ok(())
    }

    /// Iterate over all configured pins as (name, pin_number) pairs.
    fn all_pins(&self) -> impl Iterator<Item = (&'static str, u8)> {
        let mut pins = vec![
            ("tck", self.tck),
            ("tms", self.tms),
            ("tdi", self.tdi),
            ("tdo", self.tdo),
        ];
        if let Some(trst) = self.trst {
            pins.push(("trst", trst));
        }
        if let Some(srst) = self.srst {
            pins.push(("srst", srst));
        }
        if let Some(swclk) = self.swclk {
            pins.push(("swclk", swclk));
        }
        if let Some(swdio) = self.swdio {
            pins.push(("swdio", swdio));
        }
        if let Some(swdio_dir) = self.swdio_dir {
            pins.push(("swdio_dir", swdio_dir));
        }
        pins.into_iter()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_config_is_valid() {
        let config = PinConfig::default();
        config.validate().unwrap();
    }

    #[test]
    fn parse_full_jtag_config() {
        let config = PinConfig::parse("tck=11,tms=25,tdi=10,tdo=9,trst=7,srst=18").unwrap();
        assert_eq!(config.tck, 11);
        assert_eq!(config.tms, 25);
        assert_eq!(config.tdi, 10);
        assert_eq!(config.tdo, 9);
        assert_eq!(config.trst, Some(7));
        assert_eq!(config.srst, Some(18));
        assert_eq!(config.swclk, None);
        assert_eq!(config.swdio, None);
        assert_eq!(config.drive, DriveMode::PushPull);
        config.validate().unwrap();
    }

    #[test]
    fn parse_with_swd_pins() {
        let config = PinConfig::parse("tck=11,tms=8,tdi=10,tdo=9,swclk=2,swdio=3").unwrap();
        assert_eq!(config.swclk, Some(2));
        assert_eq!(config.swdio, Some(3));
        assert_eq!(config.effective_swclk(), 2);
        assert_eq!(config.effective_swdio(), 3);
        config.validate().unwrap();
    }

    #[test]
    fn swd_defaults_to_jtag_pins() {
        let config = PinConfig::parse("tck=11,tms=8,tdi=10,tdo=9").unwrap();
        assert_eq!(config.effective_swclk(), 11); // falls back to tck
        assert_eq!(config.effective_swdio(), 8); // falls back to tms
    }

    #[test]
    fn parse_with_swdio_dir() {
        let config =
            PinConfig::parse("tck=11,tms=8,tdi=10,tdo=9,swdio_dir=24").unwrap();
        assert_eq!(config.swdio_dir, Some(24));
        config.validate().unwrap();
    }

    #[test]
    fn parse_drive_mode_open_drain() {
        let config =
            PinConfig::parse("tck=11,tms=8,tdi=10,tdo=9,drive=open-drain").unwrap();
        assert_eq!(config.drive, DriveMode::OpenDrain);
    }

    #[test]
    fn parse_drive_mode_open_source() {
        let config =
            PinConfig::parse("tck=11,tms=8,tdi=10,tdo=9,drive=open-source").unwrap();
        assert_eq!(config.drive, DriveMode::OpenSource);
    }

    #[test]
    fn parse_drive_mode_push_pull() {
        let config =
            PinConfig::parse("tck=11,tms=8,tdi=10,tdo=9,drive=push-pull").unwrap();
        assert_eq!(config.drive, DriveMode::PushPull);
    }

    #[test]
    fn reject_invalid_drive_mode() {
        let err =
            PinConfig::parse("tck=11,tms=8,tdi=10,tdo=9,drive=tristate").unwrap_err();
        assert!(matches!(err, PinConfigError::InvalidDriveMode(_)));
    }

    #[test]
    fn allow_swclk_same_as_tck() {
        let config =
            PinConfig::parse("tck=11,tms=8,tdi=10,tdo=9,swclk=11").unwrap();
        config.validate().unwrap(); // should not error — SWJ-DP alias
    }

    #[test]
    fn allow_swdio_same_as_tms() {
        let config =
            PinConfig::parse("tck=11,tms=8,tdi=10,tdo=9,swdio=8").unwrap();
        config.validate().unwrap(); // should not error — SWJ-DP alias
    }

    #[test]
    fn reject_swdio_dir_same_as_data_pin() {
        let config =
            PinConfig::parse("tck=11,tms=8,tdi=10,tdo=9,swdio_dir=10").unwrap();
        let err = config.validate().unwrap_err();
        assert!(matches!(err, PinConfigError::DuplicatePin { pin: 10, .. }));
    }

    #[test]
    fn parse_minimal_config() {
        let config = PinConfig::parse("tck=2,tms=3,tdi=4,tdo=5").unwrap();
        assert_eq!(config.tck, 2);
        assert_eq!(config.trst, None);
        assert_eq!(config.srst, None);
        config.validate().unwrap();
    }

    #[test]
    fn parse_with_whitespace() {
        let config = PinConfig::parse(" tck = 11 , tms = 25 , tdi = 10 , tdo = 9 ").unwrap();
        assert_eq!(config.tck, 11);
        config.validate().unwrap();
    }

    #[test]
    fn reject_missing_required_pin() {
        let err = PinConfig::parse("tck=11,tms=25,tdi=10").unwrap_err();
        assert!(matches!(err, PinConfigError::MissingPin("tdo")));
    }

    #[test]
    fn reject_pin_out_of_range() {
        let config = PinConfig::parse("tck=11,tms=25,tdi=10,tdo=30").unwrap();
        let err = config.validate().unwrap_err();
        assert!(matches!(err, PinConfigError::PinOutOfRange { pin: 30, .. }));
    }

    #[test]
    fn reject_duplicate_pins() {
        let config = PinConfig::parse("tck=11,tms=11,tdi=10,tdo=9").unwrap();
        let err = config.validate().unwrap_err();
        assert!(matches!(err, PinConfigError::DuplicatePin { pin: 11, .. }));
    }

    #[test]
    fn reject_unknown_pin_name() {
        let err = PinConfig::parse("tck=11,tms=25,tdi=10,tdo=9,foo=12").unwrap_err();
        assert!(matches!(err, PinConfigError::UnknownPin(_)));
    }

    #[test]
    fn reject_invalid_number() {
        let err = PinConfig::parse("tck=abc,tms=25,tdi=10,tdo=9").unwrap_err();
        assert!(matches!(err, PinConfigError::InvalidNumber(_)));
    }

    #[test]
    fn reject_bad_format() {
        let err = PinConfig::parse("tck:11").unwrap_err();
        assert!(matches!(err, PinConfigError::ParseError(_)));
    }

    #[test]
    fn display_format() {
        let config = PinConfig::default();
        let s = config.to_string();
        assert!(s.contains("TCK=GPIO11"));
        assert!(s.contains("TDO=GPIO9"));
        assert!(s.contains("TRST=GPIO7"));
        // Default drive mode (push-pull) is not displayed
        assert!(!s.contains("drive"));
    }

    #[test]
    fn display_format_with_swd() {
        let mut config = PinConfig::default();
        config.swclk = Some(2);
        config.swdio = Some(3);
        config.drive = DriveMode::OpenDrain;
        let s = config.to_string();
        assert!(s.contains("SWCLK=GPIO2"));
        assert!(s.contains("SWDIO=GPIO3"));
        assert!(s.contains("drive=open-drain"));
    }
}
