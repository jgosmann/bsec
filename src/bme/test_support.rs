//! Provides a fake [`BmeSensor`] implementation to be used in unit tests.
//!
//! This module is only available if the **test-support** feature is enabled.

use super::*;
use libalgobsec_sys::BSEC_MAX_PHYSICAL_SENSOR;

/// "Unit" error type with only a single variant.
#[derive(Copy, Clone, Debug)]
pub struct UnitError;

impl core::error::Error for UnitError {}

impl core::fmt::Display for UnitError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> Result<(), core::fmt::Error> {
        f.write_fmt(format_args!("{:?}", self))
    }
}

/// Fake [`BmeSensor`] implementation.
///
/// Stores a single constant measurement that will always be returned.
pub struct FakeBmeSensor {
    measurement: nb::Result<([Input; BSEC_MAX_PHYSICAL_SENSOR as usize], usize), UnitError>,
}

impl FakeBmeSensor {
    /// Create a new [`FakeBmeSensor`] always returning `measurement`.
    ///
    /// At most [`libalgobsec_sys::BSEC_MAX_PHYSICAL_SENSOR`] inputs are stored.
    pub fn new(measurement: nb::Result<&[Input], UnitError>) -> Self {
        let measurement = measurement.map(|inputs| {
            let mut buf = [Input::default(); BSEC_MAX_PHYSICAL_SENSOR as usize];
            let len = inputs.len().min(buf.len());
            buf[..len].copy_from_slice(&inputs[..len]);
            (buf, len)
        });
        Self { measurement }
    }
}

impl Default for FakeBmeSensor {
    fn default() -> Self {
        Self::new(Ok(&[]))
    }
}

impl BmeSensor for FakeBmeSensor {
    type Error = UnitError;

    fn start_measurement(
        &mut self,
        _: &BmeSettingsHandle<'_>,
    ) -> Result<core::time::Duration, UnitError> {
        Ok(core::time::Duration::new(0, 0))
    }

    fn get_measurement(&mut self, outputs: &mut [Input]) -> nb::Result<usize, UnitError> {
        let (inputs, len) = self.measurement?;
        outputs[..len].copy_from_slice(&inputs[..len]);
        Ok(len)
    }
}
