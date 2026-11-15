# bluejay-90hz-gamma

90Hz for the Pixel 6a, with backlight and gamma correction at 90Hz.

**Unofficial. Running the panel above its rated refresh rate may damage it. Use at your own risk.**

- `panel-90hz.patch`: panel driver patch adding 60/90Hz switching and 90Hz backlight mapping
- `port_gamma/`: kernel module that replaces the regamma table at 90Hz

## Build

Build both as GKI external modules. The patch applies to `kernel/devices/google/bluejay`
(branch `android-gs-bluejay-6.1-android16`). Use the device's own `/proc/config.gz` and take
symbol CRCs from the stock modules.

## Install

Both modules go into the vendor ramdisk of `vendor_boot`:

- Replace the stock `lib/modules/panel-samsung-s6e3fc3_6a.ko` with the patched one.
- Add `port_gamma.ko` to `lib/modules/` and append it to `modules.load` and `modules.dep`.

## Credits

SmallAICreator (crDroid Pixel 6a 90Hz mod), Lunarixus.

## License

GPL-2.0
