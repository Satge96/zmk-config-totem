#![no_main]
#![no_std]

// Dongle: split central, USB to the host, drives the Prospector screen.
mod prospector;

use rmk::macros::rmk_central;

#[rmk_central]
mod keyboard_central {
    // SPI interrupt for the Prospector screen (SPIM2; see src/prospector.rs
    // for why not SPIM3).
    add_interrupt!(SPI2 => ::embassy_nrf::spim::InterruptHandler<::embassy_nrf::peripherals::SPI2>;);

    // Prospector screen: ST7789 240x280 on SPIM2, backlight PWM on D6.
    // See src/prospector.rs for pins, layout and brightness.
    #[register_processor(event)]
    fn prospector_screen() -> crate::prospector::Screen {
        crate::prospector::init(p.SPI2, Irqs, p.P1_13, p.P1_15, p.P1_14, p.P1_12, p.P0_29, p.P1_11, p.PWM2).await
    }
}
