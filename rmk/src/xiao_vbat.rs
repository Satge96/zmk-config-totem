//! XIAO nRF52840 battery sense: drive P0.14 low before anything else runs.
//!
//! The on-board divider is VBAT -> 1M -> P0.31 (AIN7) -> 510k -> P0.14.
//! P0.14 has to sink the divider so P0.31 sees VBAT * 510 / 1510. If P0.14
//! floats or is driven high, the reading is wrong, and a full cell pushes
//! P0.31 to about 3.6 V, the pin's absolute maximum.
//!
//! This runs as `__pre_init`, which cortex-m-rt calls from the reset handler
//! before RAM is initialised, so it is written in assembly and only touches
//! GPIO registers. Nothing in the firmware reconfigures P0.14 afterwards, so
//! it stays low for as long as the board is powered. The divider then draws
//! about 2.5 uA continuously.

// nRF52840 GPIO P0: base 0x5000_0000, OUTCLR at +0x50C, PIN_CNF[14] at +0x738.
// PIN_CNF = 0x3: DIR = output, INPUT = disconnect, no pull, standard drive.
core::arch::global_asm!(
    ".section .text.__pre_init,\"ax\",%progbits",
    ".global __pre_init",
    ".type __pre_init,%function",
    ".thumb_func",
    "__pre_init:",
    "    ldr r0, =0x50000000",
    "    movs r1, #1",
    "    lsls r1, r1, #14",
    "    str r1, [r0, #0x50C]",
    "    movs r1, #3",
    "    str r1, [r0, #0x738]",
    "    bx lr",
    ".ltorg",
);
