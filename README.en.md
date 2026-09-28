# intel-hda

BORUIX's Intel HD Audio sound card driver, running in user space.

[简体中文](README.md)

## What it does

Running as a user-space driver, it takes over the QEMU-emulated ICH6 audio controller (PCI `8086:2668`)
and walks the full path from claiming the hardware to sound: claim, map the register window
(uncacheable), reset, enumerate the codec, verify the command path, find the output converter,
configure format and channels, fill 440 Hz test PCM, and start DMA.

A driver crash affects only its own process, never the kernel; the claimed device is automatically
released by the kernel for re-loading (see [`userdrv`](https://github.com/BRX-Boruix/userdrv)).

## Known limitations

- The test tone is fixed at 440 Hz; playing external audio goes through [`audiod`](https://github.com/BRX-Boruix/audiod)'s mixed output
- Only the QEMU-emulated ICH6 controller is covered; real hardware is unverified

## Building

```bash
cargo build --release
```

## Repository layout

```
intel-hda/
├── Cargo.toml          # package manifest
├── build.rs            # injects the linker script
├── linker.ld           # user-space segment layout
└── src/
    ├── main.rs         # controller bring-up and the sound path
    ├── lib.rs          # register definitions, verb encoding, route solving — pure logic
    ├── codec_route.rs  # the device side of routing: read topology, apply connection select
    └── codec_amp.rs    # the device side of pins, power and gain
```

Pure logic is separated from device access so the former is testable on a development machine, with
no hardware needed.

## Related projects

- [`userdrv`](https://github.com/BRX-Boruix/userdrv) — the user-space driver model
- [`audiod`](https://github.com/BRX-Boruix/audiod) — writes mixed audio to the device this driver reads
- [`libsys`](https://github.com/BRX-Boruix/libsys) — device claiming and mapping

## License

MIT License, copyright Yang Borui. See [LICENSE](LICENSE).
