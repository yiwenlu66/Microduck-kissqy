//! Self-trained HD1910 deployment; hardware calibration remains local.
use crate::params::{BusProtocol, Params};
/// Wire-emulator tests must opt in; production keeps the HAT-port restriction.
/// This changes only the port-name check, never protocol, calibration or model checks.
pub fn configure(p: &mut Params, fake: bool) -> Result<(), String> {
    let allow_port_override =
        std::env::var("MICRODUCK_ALLOW_PORT_OVERRIDE").is_ok_and(|value| value == "1");
    configure_with_port_override(p, fake, allow_port_override)
}

fn configure_with_port_override(
    p: &mut Params,
    fake: bool,
    allow_port_override: bool,
) -> Result<(), String> {
    if fake || p.bus.protocol != BusProtocol::Feetech {
        return Ok(());
    }
    if p.bus.port != "/dev/ttyS2" {
        if !allow_port_override {
            return Err("HD1910 deployment requires HAT /dev/ttyS2".into());
        }
        tracing::warn!(
            port = %p.bus.port,
            "EMULATED BUS: MICRODUCK_ALLOW_PORT_OVERRIDE=1 bypasses the production HAT port-name check"
        );
    }
    let paths = p.policy.resolved();
    let c = match duck_control::deployment::Contract::load(&paths.walk) {
        Ok(c) => c,
        Err(reason) if !p.policy.enabled => {
            tracing::warn!(%reason, "diagnostic mode without policy");
            return Ok(());
        }
        Err(reason) => return Err(reason),
    };
    if c.slot != "walk" {
        return Err("walk slot requires a velocity model".into());
    }
    if p.control.hz != 50 {
        return Err("exported HD1910 policies require 50 Hz".into());
    }
    duck_control::deployment::install(&c)?;
    // Exact action transformation is read per policy by the Controller.
    p.policy.gain = c.firmware_p as u16;
    tracing::info!(task=%c.task, firmware_p=c.firmware_p, "self-trained HD1910 models loaded from disk contracts");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn diagnostic_params(port: &str) -> Params {
        let mut p = Params::default();
        p.bus.protocol = BusProtocol::Feetech;
        p.bus.port = port.into();
        p.policy.enabled = false;
        // Missing contract is permitted in diagnostic mode, after the port check.
        p.policy.walk = Some("/nonexistent/feetech-emu/policy.onnx".into());
        p
    }

    #[test]
    fn non_hat_port_is_rejected_by_default() {
        let error =
            configure_with_port_override(&mut diagnostic_params("/tmp/duck-ttyS2"), false, false)
                .unwrap_err();
        assert_eq!(error, "HD1910 deployment requires HAT /dev/ttyS2");
    }

    #[test]
    fn explicit_emulator_override_allows_pty() {
        configure_with_port_override(&mut diagnostic_params("/tmp/duck-ttyS2"), false, true)
            .unwrap();
    }

    #[test]
    fn production_hat_port_needs_no_override() {
        configure_with_port_override(&mut diagnostic_params("/dev/ttyS2"), false, false).unwrap();
    }
}
