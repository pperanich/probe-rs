//! JTAG pin configuration for BCM2835 GPIO bitbang probe.
//!
//! Pin assignments are configurable via the `PROBE_RS_BCM2835_PINS` environment variable.
//! The format is a comma-separated list of `key=value` pairs:
//!
//! ```text
//! PROBE_RS_BCM2835_PINS="tck=11,tms=8,tdi=10,tdo=9,trst=7,srst=18"
//! ```
//!
//! Default pin assignments match OpenOCD's `raspberrypi-gpio-connector.cfg`.

use std::fmt;

/// Maximum valid BCM GPIO pin number on the 40-pin header.
const MAX_GPIO_PIN: u8 = 27;

/// JTAG pin assignments for the BCM2835 GPIO bitbang probe.
#[derive(Debug, Clone)]
pub struct JtagPinConfig {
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
}

impl Default for JtagPinConfig {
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
        }
    }
}

impl fmt::Display for JtagPinConfig {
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

    #[error("Unknown pin name: {0} (expected tck, tms, tdi, tdo, trst, srst)")]
    UnknownPin(String),

    #[error("Invalid pin number: {0}")]
    InvalidNumber(String),
}

impl JtagPinConfig {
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
    /// Format: `"tck=11,tms=8,tdi=10,tdo=9,trst=7,srst=18"`
    /// The `trst` and `srst` pins are optional.
    fn parse(s: &str) -> Result<Self, PinConfigError> {
        let mut tck = None;
        let mut tms = None;
        let mut tdi = None;
        let mut tdo = None;
        let mut trst = None;
        let mut srst = None;

        for pair in s.split(',') {
            let pair = pair.trim();
            if pair.is_empty() {
                continue;
            }

            let (key, value) = pair
                .split_once('=')
                .ok_or_else(|| PinConfigError::ParseError(format!("expected key=value, got '{pair}'")))?;

            let key = key.trim().to_lowercase();
            let pin: u8 = value
                .trim()
                .parse()
                .map_err(|_| PinConfigError::InvalidNumber(value.trim().to_string()))?;

            match key.as_str() {
                "tck" => tck = Some(pin),
                "tms" => tms = Some(pin),
                "tdi" => tdi = Some(pin),
                "tdo" => tdo = Some(pin),
                "trst" => trst = Some(pin),
                "srst" => srst = Some(pin),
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

        // Check for duplicates
        let mut seen_names = std::collections::HashMap::new();
        for &(name, pin) in &pins {
            if let Some(&prev_name) = seen_names.get(&pin) {
                return Err(PinConfigError::DuplicatePin {
                    pin,
                    first: prev_name,
                    second: name,
                });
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
        pins.into_iter()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_config_is_valid() {
        let config = JtagPinConfig::default();
        config.validate().unwrap();
    }

    #[test]
    fn parse_full_config() {
        let config = JtagPinConfig::parse("tck=11,tms=25,tdi=10,tdo=9,trst=7,srst=18").unwrap();
        assert_eq!(config.tck, 11);
        assert_eq!(config.tms, 25);
        assert_eq!(config.tdi, 10);
        assert_eq!(config.tdo, 9);
        assert_eq!(config.trst, Some(7));
        assert_eq!(config.srst, Some(18));
        config.validate().unwrap();
    }

    #[test]
    fn parse_minimal_config() {
        let config = JtagPinConfig::parse("tck=2,tms=3,tdi=4,tdo=5").unwrap();
        assert_eq!(config.tck, 2);
        assert_eq!(config.trst, None);
        assert_eq!(config.srst, None);
        config.validate().unwrap();
    }

    #[test]
    fn parse_with_whitespace() {
        let config = JtagPinConfig::parse(" tck = 11 , tms = 25 , tdi = 10 , tdo = 9 ").unwrap();
        assert_eq!(config.tck, 11);
        config.validate().unwrap();
    }

    #[test]
    fn reject_missing_required_pin() {
        let err = JtagPinConfig::parse("tck=11,tms=25,tdi=10").unwrap_err();
        assert!(matches!(err, PinConfigError::MissingPin("tdo")));
    }

    #[test]
    fn reject_pin_out_of_range() {
        let config = JtagPinConfig::parse("tck=11,tms=25,tdi=10,tdo=30").unwrap();
        let err = config.validate().unwrap_err();
        assert!(matches!(err, PinConfigError::PinOutOfRange { pin: 30, .. }));
    }

    #[test]
    fn reject_duplicate_pins() {
        let config = JtagPinConfig::parse("tck=11,tms=11,tdi=10,tdo=9").unwrap();
        let err = config.validate().unwrap_err();
        assert!(matches!(err, PinConfigError::DuplicatePin { pin: 11, .. }));
    }

    #[test]
    fn reject_unknown_pin_name() {
        let err = JtagPinConfig::parse("tck=11,tms=25,tdi=10,tdo=9,foo=12").unwrap_err();
        assert!(matches!(err, PinConfigError::UnknownPin(_)));
    }

    #[test]
    fn reject_invalid_number() {
        let err = JtagPinConfig::parse("tck=abc,tms=25,tdi=10,tdo=9").unwrap_err();
        assert!(matches!(err, PinConfigError::InvalidNumber(_)));
    }

    #[test]
    fn reject_bad_format() {
        let err = JtagPinConfig::parse("tck:11").unwrap_err();
        assert!(matches!(err, PinConfigError::ParseError(_)));
    }

    #[test]
    fn display_format() {
        let config = JtagPinConfig::default();
        let s = config.to_string();
        assert!(s.contains("TCK=GPIO11"));
        assert!(s.contains("TDO=GPIO9"));
        assert!(s.contains("TRST=GPIO7"));
    }
}
