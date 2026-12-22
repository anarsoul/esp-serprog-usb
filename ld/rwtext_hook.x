/* Code to run from RAM instead of flash. esp-hal includes this file in its
   .rwtext section, see ESP_HAL_CONFIG_USE_RWTEXT_LD_HOOK in .cargo/config.toml.

   Everything a command passes through, over USB or TCP: the 16 KB instruction
   cache can't hold it, and the misses cost more than anything else in the
   firmware. The parts of the WiFi driver that esp-hal leaves in flash get the
   cache for themselves.

   The patterns match the crate or module in mangled (v0) symbol names, where
   it follows its length. */

/* The firmware. An async task is an instance of a type from embassy_executor. */
*(.text.*11esp_serprog*)
*(.text.*16serprog_protocol*)
*(.text.*16embassy_executor*)
*(.text.*12embassy_time*)
*(.text.*13embassy_sync*)
*(.text.*15embassy_futures*)
*(.text.*8esp_rtos*)

/* What ESP_HAL_CONFIG_PLACE_SPI_MASTER_DRIVER_IN_RAM leaves out, and USB. */
*(.text.*3spi6master*)
*(.text.*15usb_serial_jtag*)

/* The network. */
*(.text.*7smoltcp*)
*(.text.*11embassy_net*)
*(.text.*9esp_radio*)
