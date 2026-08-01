//! Debug sequences for Maxim Integrated MAX32xxx microcontrollers (Cortex-M4, ARMv7-M).
//!
//! Matches OpenOCD's approach: set an FPB breakpoint at the chip's ROM pass-through
//! address before issuing SYSRESETREQ, then manually halt the core if the breakpoint
//! doesn't survive the reset.
//!
//! nSRST (hardware pin reset) is available via `--connect-under-reset`.

use std::{
    sync::Arc,
    thread,
    time::{Duration, Instant},
};

use probe_rs_target::CoreType;

use crate::{
    architecture::arm::{
        ArmDebugInterface, ArmError, DapAccess, DapProbe, FullyQualifiedApAddress, Pins,
        core::armv7m::{Aircr, Demcr, Dhcsr, FpCtrl, FpRev1CompX, FpRev2CompX},
        dp::DpAddress,
        memory::ArmMemoryInterface,
        sequences::{ArmDebugSequence, DefaultArmSequence, cortex_m_wait_for_reset},
    },
    core::MemoryMappedRegister,
    Permissions,
};

/// Debug sequence for Maxim MAX32xxx chips.
#[derive(Debug, Clone)]
pub struct Max32 {
    rom_breakpoint: u32,
}

impl Max32 {
    /// Creates a new [`Max32`] debug sequence.
    ///
    /// `rom_breakpoint` is the address in ROM where the bootloader passes
    /// through on reset (OpenOCD sets a hardware breakpoint here).
    /// Common values: `0x0000FFF4` (MAX32690), `0x00002174` (MAX32670/75).
    pub fn create(rom_breakpoint: u32) -> Arc<dyn ArmDebugSequence> {
        Arc::new(Self { rom_breakpoint })
    }
}

impl ArmDebugSequence for Max32 {
    fn reset_catch_set(
        &self,
        core: &mut dyn ArmMemoryInterface,
        _core_type: CoreType,
        _debug_base: Option<u64>,
    ) -> Result<(), ArmError> {
        // Halt the core before reset (matching OpenOCD's `reset-assert-pre`).
        let mut dhcsr = Dhcsr(core.read_word_32(Dhcsr::get_mmio_address())?);
        dhcsr.set_c_halt(true);
        dhcsr.set_c_debugen(true);
        dhcsr.enable_write();
        core.write_word_32(Dhcsr::get_mmio_address(), dhcsr.into())?;

        // Set an FPB breakpoint at the ROM address (matching OpenOCD's
        // `bp <address> 2 hw`).
        let ctrl = FpCtrl::from(core.read_word_32(FpCtrl::get_mmio_address())?);
        let comp: u32 = match ctrl.rev() {
            0 => FpRev1CompX::breakpoint_configuration(self.rom_breakpoint)?.into(),
            1 => FpRev2CompX::breakpoint_configuration(self.rom_breakpoint).into(),
            other => {
                return Err(ArmError::Other(format!(
                    "FPB revision {other} is not supported"
                )));
            }
        };
        core.write_word_32(FpRev1CompX::get_mmio_address(), comp)?;

        let mut ctrl = FpCtrl::from(0);
        ctrl.set_key(true);
        ctrl.set_enable(true);
        core.write_word_32(FpCtrl::get_mmio_address(), ctrl.into())?;

        // Clear stale sticky status bits.
        let _ = core.read_word_32(Dhcsr::get_mmio_address())?;

        Ok(())
    }

    fn reset_catch_clear(
        &self,
        core: &mut dyn ArmMemoryInterface,
        _core_type: CoreType,
        _debug_base: Option<u64>,
    ) -> Result<(), ArmError> {
        // Disable the FPB breakpoint.
        core.write_word_32(FpRev1CompX::get_mmio_address(), 0)?;
        let mut ctrl = FpCtrl::from(0);
        ctrl.set_key(true);
        ctrl.set_enable(false);
        core.write_word_32(FpCtrl::get_mmio_address(), ctrl.into())
    }

    /// Power up the DP and immediately set the FPB breakpoint + halt the
    /// core — all via raw AP access, **before** the normal AP discovery
    /// runs.  This eliminates the ~100ms discovery delay that gives the
    /// application time to enter deep sleep.
    fn debug_port_start(
        &self,
        interface: &mut dyn DapAccess,
        dp: DpAddress,
    ) -> Result<(), ArmError> {
        // Standard DP power-up sequence (read DPIDR, request power, etc.).
        DefaultArmSequence(()).debug_port_start(interface, dp)?;

        // Access AP v1 index 0 directly — skip the full AP discovery
        // (IDR / CSW / BASE reads) which would give the core time to
        // enter deep sleep.
        let ap = FullyQualifiedApAddress::v1_with_dp(dp, 0);

        // --- Phase 1: halt the core via DHCSR --------------------------

        // Configure CSW for 32-bit word access (single, no auto-increment).
        interface.write_raw_ap_register(&ap, 0x00, 0xEB00_0052)?;

        // Write C_DEBUGEN + C_HALT directly — skip the read.
        let mut dhcsr = Dhcsr(0);
        dhcsr.set_c_debugen(true);
        dhcsr.set_c_halt(true);
        dhcsr.enable_write();
        interface.write_raw_ap_register(&ap, 0x04, 0xE000_EDF0)?; // TAR
        interface.write_raw_ap_register(&ap, 0x0C, dhcsr.into())?; // DRW

        // --- Phase 2: set FPB breakpoint at ROM pass-through -----------

        // Read FP_CTRL to determine FPB revision.
        interface.write_raw_ap_register(&ap, 0x04, 0xE000_2000)?; // TAR
        let fp_ctrl = interface.read_raw_ap_register(&ap, 0x0C)?; // DRW

        let rev = (fp_ctrl >> 28) & 0xF;
        let comp_val: u32 = match rev {
            0 => FpRev1CompX::breakpoint_configuration(self.rom_breakpoint)?.into(),
            1 => FpRev2CompX::breakpoint_configuration(self.rom_breakpoint).into(),
            other => {
                return Err(ArmError::Other(format!(
                    "FPB revision {other} is not supported"
                )));
            }
        };

        // Write breakpoint to FP_COMP0.
        interface.write_raw_ap_register(&ap, 0x04, 0xE000_2008)?; // TAR
        interface.write_raw_ap_register(&ap, 0x0C, comp_val)?; // DRW

        // Enable the Flash Patch / Breakpoint unit.
        let mut fpb_ctrl = FpCtrl::from(0);
        fpb_ctrl.set_key(true);
        fpb_ctrl.set_enable(true);
        interface.write_raw_ap_register(&ap, 0x04, 0xE000_2000)?; // TAR
        interface.write_raw_ap_register(&ap, 0x0C, fpb_ctrl.into())?; // DRW

        tracing::debug!("MAX32: FPB breakpoint set at {:#010x} during debug_port_start", self.rom_breakpoint);
        Ok(())
    }

    /// Halt the core at the earliest possible moment — right after DP/AP
    /// setup but before any other core access.  This runs ahead of both
    /// [`reset_catch_set`] (connect-under-reset) and
    /// [`debug_core_start`] (normal attach), minimising the window in
    /// which the application can enter deep sleep.
    fn debug_device_unlock(
        &self,
        interface: &mut dyn ArmDebugInterface,
        default_ap: &FullyQualifiedApAddress,
        _permissions: &Permissions,
    ) -> Result<(), ArmError> {
        let mut core = interface.memory_interface(default_ap)?;

        // Write C_DEBUGEN + C_HALT directly — skip the read (would
        // WAIT if the core already entered deep sleep).
        let mut dhcsr = Dhcsr(0);
        dhcsr.set_c_debugen(true);
        dhcsr.set_c_halt(true);
        dhcsr.enable_write();
        core.write_word_32(Dhcsr::get_mmio_address(), dhcsr.into())?;
        core.flush()
    }

    /// Reset the Cortex-M4 core using VECTRESET instead of SYSRESETREQ.
    ///
    /// VECTRESET only resets the processor core, preserving the debug
    /// components (FPB breakpoints, DWT, etc.) and the debug connection.
    /// This is important for MAX32690 because the DP and core share a
    /// reset domain — a SYSRESETREQ would kill the debug connection.
    ///
    /// DEMCR.VC_CORERESET is set first so the core halts immediately after
    /// the reset, before any application code can execute.
    fn reset_system(
        &self,
        interface: &mut dyn ArmMemoryInterface,
        _core_type: CoreType,
        _debug_base: Option<u64>,
    ) -> Result<(), ArmError> {
        // Enable halt-on-reset via vector catch.
        let mut demcr = Demcr(interface.read_word_32(Demcr::get_mmio_address())?);
        demcr.set_vc_corereset(true);
        interface.write_word_32(Demcr::get_mmio_address(), demcr.into())?;

        // Issue VECTRESET — only the core is reset; debug components survive.
        let mut aircr = Aircr(0);
        aircr.vectkey();
        aircr.set_vectreset(true);
        aircr.set_vectclractive(true);
        interface.write_word_32(Aircr::get_mmio_address(), aircr.into())?;

        cortex_m_wait_for_reset(interface)
    }

    /// Enable debug on the Cortex-M4.  The default implementation reads
    /// DHCSR first, which returns WAIT if the core is in deep sleep (the
    /// AHB bus is gated).  Instead, write C_DEBUGEN directly to wake the
    /// core, then poll until the debug interface becomes usable.
    fn debug_core_start(
        &self,
        interface: &mut dyn ArmDebugInterface,
        core_ap: &FullyQualifiedApAddress,
        _core_type: CoreType,
        _debug_base: Option<u64>,
        _cti_base: Option<u64>,
    ) -> Result<(), ArmError> {
        let mut core = interface.memory_interface(core_ap)?;

        // Skip the DHCSR read (would WAIT in deep sleep) and write
        // C_DEBUGEN directly — this wakes a sleeping Cortex-M4.
        let mut dhcsr = Dhcsr(0);
        dhcsr.set_c_debugen(true);
        dhcsr.enable_write();
        core.write_word_32(Dhcsr::get_mmio_address(), dhcsr.into())?;
        core.flush()?;

        // Poll until the core acknowledges debug mode or halts.
        let start = Instant::now();
        loop {
            match core.read_word_32(Dhcsr::get_mmio_address()) {
                Ok(val) => {
                    let d = Dhcsr(val);
                    if d.c_debugen() {
                        return Ok(());
                    }
                }
                Err(_) => {}
            }
            if start.elapsed() >= Duration::from_millis(500) {
                return Err(ArmError::Timeout);
            }
            thread::sleep(Duration::from_millis(1));
        }
    }

    /// Pulse nSRST (assert then release) so the SWD-DP is alive when the
    /// subsequent attach tries to connect.  Required for `--connect-under-reset`.
    fn reset_hardware_assert(&self, interface: &mut dyn DapProbe) -> Result<(), ArmError> {
        let mut n_reset = Pins(0);
        n_reset.set_nreset(true);
        let mask = n_reset.0 as u32;

        interface.swj_pins(0, mask, 0)?;
        thread::sleep(Duration::from_millis(20));
        interface.swj_pins(mask, mask, 0)?;
        thread::sleep(Duration::from_millis(10));
        Ok(())
    }
}
