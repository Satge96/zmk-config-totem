#![no_main]
#![no_std]

// left half: split peripheral 0.
use rmk::macros::rmk_peripheral;

// Pulls P0.14 low at reset so the battery divider on P0.31 can be read.
#[path = "xiao_vbat.rs"]
mod xiao_vbat;

#[rmk_peripheral(id = 0)]
mod keyboard_peripheral {}
