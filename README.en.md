# intel-hda

BORUIX's **Intel HD Audio driver** — a real hardware driver running in **user space**.

[简体中文](README.md)

## What it does

It takes over the ICH6 audio controller emulated by QEMU (PCI `8086:2668`) as a user-space driver, completing the whole chain from claiming the hardware to actually producing sound:

| Step | Contents |
| --- | --- |
| 1 | Claim the controller, map its register window (uncached), and confirm the hardware is alive by reading the global capability register |
| 2 | Reset the controller and read the status register to find the attached codec |
| 3 | **Verify the command path** — send commands to the codec and read back the real responses |
| 4 | **Produce sound** — walk the codec subtree to the output converter, program the format and channel, fill 440 Hz PCM, and start DMA |

The driver itself runs in user space: when it fails, only that process dies and the kernel is unaffected (see the user-space driver model in [`userdrv`](https://github.com/BRX-Boruix/userdrv)).

## Programming order is part of the semantics

**This is the trap most easily fallen into in this driver.** The project saw repeated cases of "every register reads back correct, yet the device behaves wrongly", and the root cause was always **the order of operations**:

| Ordering requirement | Consequence of violating it |
| --- | --- |
| The base address must be settled **before** the pointer is reset | The reset wipes the base address just written |
| The interrupt count must be **non-zero** before commands can be fetched | Commands are never fetched |
| The descriptor table base must be programmed **before** the stream starts | DMA starts with no descriptors to find |

So the steps in the code are numbered strictly in hardware-specification order, and **every step has a read-back guard** — it reads back immediately afterwards to confirm, rather than assuming the write succeeded.

## Verifying the command path two independent ways

There are two channels for sending commands to the codec: **immediate commands** (synchronous, no DMA) and the **ring buffer** (asynchronous, necessarily via DMA).

The driver **uses both at once** and compares the responses. Only when the two independent paths agree is the command path considered genuinely working.

The reason: a fault in either path alone (a wrong register offset, a bad DMA setup) could make the read-back *look* correct. Agreement between two paths rules out a single-point error.

## Every write is followed by a read-back

The codec commonly **silently ignores** out-of-range or unsupported parameters — no error, no effect. So every set operation in the driver is immediately followed by a read-back:

> A set without a read-back is only "I think I set it".

## Code organisation

```
intel-hda/
├── src/main.rs         # controller startup flow and the sound path
├── src/lib.rs          # register definitions, command encoding, route solving — pure logic
├── src/codec_route.rs  # device side of routing: read the topology, issue the connection selection
└── src/codec_amp.rs    # device side of pin/power/gain execution
```

"Pure logic" and "device-side reads and writes" are kept apart so the former can be tested on the host — no real hardware needed.

## Honest boundaries

Register or resource failures are **reported honestly**; codec responses and the advance of the DMA position registers are the **criteria**, and "it made a sound" is never fabricated.

## Building

```bash
cargo build --release
```

The artifact is deployed as `/programs/intel-hda.elf`.

## Related projects

- [`userdrv`](https://github.com/BRX-Boruix/userdrv) — the user-space driver template and calling convention
- [`audiod`](https://github.com/BRX-Boruix/audiod) — writes the mixed result to the output device this driver reads
- [`libsys`](https://github.com/BRX-Boruix/libsys) — provides device claim and mapping interfaces

## License

MIT License, copyright Yang Borui. See [LICENSE](LICENSE).
