#![no_main]
#![no_std]

// right half: split peripheral 1.
use rmk::macros::rmk_peripheral;

// At reset: pulls P0.14 low for the battery divider on P0.31 and puts the
// unused on-board flash into deep power-down.
#[path = "xiao_power.rs"]
mod xiao_power;

#[rmk_peripheral(id = 1)]
mod keyboard_peripheral {}
