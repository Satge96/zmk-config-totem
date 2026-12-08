#![no_main]
#![no_std]

// right half: split peripheral 1.
use rmk::macros::rmk_peripheral;

// Pulls P0.14 low at reset so the battery divider on P0.31 can be read.
#[path = "xiao_vbat.rs"]
mod xiao_vbat;

#[rmk_peripheral(id = 1)]
mod keyboard_peripheral {}
