//! Board setup for the two XIAO nRF52840 halves, run at reset before anything
//! else (`__pre_init`, called by cortex-m-rt from the reset handler).
//!
//! 1. Battery sense: the on-board divider is VBAT -> 1M -> P0.31 (AIN7) ->
//!    510k -> P0.14. P0.14 has to sink the divider so P0.31 sees
//!    VBAT * 510 / 1510. If P0.14 floats or is driven high, the reading is
//!    wrong, and a full cell pushes P0.31 to about 3.6 V, the pin's absolute
//!    maximum. The divider then draws about 2.5 uA continuously.
//!
//! 2. External flash: the XIAO carries a 2 MB P25Q16H QSPI flash that RMK
//!    never uses (settings live in the nRF52840's internal flash). Left alone
//!    it idles in standby, which costs on the order of 20 uA. It is sent the
//!    Deep Power-Down command (0xB9) once, bit-banged over its pins, and its
//!    chip select is then held high so it stays powered down.
//!
//! This runs before RAM is initialised: it must not touch any `static`. It
//! only writes GPIO registers and uses the stack, which is already set up.
//! Nothing in the firmware reconfigures these pins afterwards.

use core::ptr::write_volatile;

/// nRF52840 GPIO P0.
const P0: usize = 0x5000_0000;
const OUTSET: usize = P0 + 0x508;
const OUTCLR: usize = P0 + 0x50C;
/// PIN_CNF[n] = P0 + 0x700 + 4n. 0x3: output, input buffer disconnected,
/// no pull, standard drive.
const fn pin_cnf(pin: u32) -> usize {
    P0 + 0x700 + 4 * pin as usize
}
const PIN_CNF_OUTPUT: u32 = 0x3;

/// Battery divider low side.
const VBAT_ENABLE: u32 = 14;

/// P25Q16H pins (from the Zephyr xiao_ble board pinctrl).
const FLASH_SCK: u32 = 21;
const FLASH_IO0: u32 = 20; // data in (MOSI) in single-wire SPI; IO1 (P0.24, data out) is left alone
const FLASH_IO2: u32 = 22; // WP#
const FLASH_IO3: u32 = 23; // HOLD#: must be high while the command is sent
const FLASH_CS: u32 = 25;
const FLASH_DEEP_POWER_DOWN: u8 = 0xB9;

#[inline(always)]
fn set(pin: u32) {
    unsafe { write_volatile(OUTSET as *mut u32, 1 << pin) };
}

#[inline(always)]
fn clear(pin: u32) {
    unsafe { write_volatile(OUTCLR as *mut u32, 1 << pin) };
}

#[inline(always)]
fn output(pin: u32) {
    unsafe { write_volatile(pin_cnf(pin) as *mut u32, PIN_CNF_OUTPUT) };
}

/// Busy-wait roughly `cycles` CPU cycles (64 MHz at reset: ~16 ns each).
#[inline(always)]
fn spin(cycles: u32) {
    for _ in 0..cycles / 2 {
        unsafe { core::arch::asm!("nop", options(nomem, nostack, preserves_flags)) };
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn __pre_init() {
    // 1. P0.14 low: set the output level first, then switch the pin to output.
    clear(VBAT_ENABLE);
    output(VBAT_ENABLE);

    // 2. Flash: idle levels first (CS high = deselected, HOLD#/WP# high,
    //    clock low for SPI mode 0), then make the pins outputs.
    set(FLASH_CS);
    set(FLASH_IO2);
    set(FLASH_IO3);
    clear(FLASH_SCK);
    clear(FLASH_IO0);
    for pin in [FLASH_CS, FLASH_IO2, FLASH_IO3, FLASH_SCK, FLASH_IO0] {
        output(pin);
    }

    // After power-up the flash needs time before it accepts commands. About
    // 20 ms covers it with a wide margin; on a warm reset it is just a short
    // delay.
    spin(640_000);

    // Send 0xB9, MSB first, SPI mode 0: data is sampled on the rising edge.
    clear(FLASH_CS);
    spin(16);
    for bit in (0..8).rev() {
        if FLASH_DEEP_POWER_DOWN & (1 << bit) != 0 {
            set(FLASH_IO0);
        } else {
            clear(FLASH_IO0);
        }
        spin(16);
        set(FLASH_SCK);
        spin(16);
        clear(FLASH_SCK);
    }
    spin(16);
    // Raising CS completes the command; the chip is powered down within 3 us.
    set(FLASH_CS);
    clear(FLASH_IO0);
}
