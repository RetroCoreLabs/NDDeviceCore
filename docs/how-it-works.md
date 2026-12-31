# How it works

NDDeviceCore holds the logic of ND-100 input/output cards and nothing else. Your program carries the bus accesses to a
card and gives it memory, storage and a clock.

```mermaid
flowchart TD
    CPU["ND-100 program<br/>IOX and IDENT"]:::system
    DEV["Device<br/>nd_smd, nd_floppy_dma, nd_terminal ..."]:::core
    DMA["DMA engine<br/>nd_dma_engine"]:::core
    STQ["Storage queue<br/>nd_storage_queue"]:::core
    CHQ["Character queue<br/>nd_char_queue"]:::core
    HAL["Your nd_bus_hal<br/>memory, clock, interrupts"]:::yours
    DISC["Your nd_storage_dev<br/>disc images"]:::media
    LINE["Your nd_char_dev<br/>console, printer"]:::media

    CPU -->|"read, write, ident"| DEV
    DEV --> DMA --> HAL
    DEV --> STQ --> DISC
    DEV --> CHQ --> LINE

    classDef system fill:#AD1457,stroke:#F48FB1,color:#fff
    classDef core fill:#006978,stroke:#80DEEA,color:#fff
    classDef yours fill:#1565C0,stroke:#90CAF9,color:#fff
    classDef media fill:#7B1FA2,stroke:#CE93D8,color:#fff
```

The three queues are shared: all disc controllers of a bus use the same DMA engine and the same storage queue, as they
share one bus in a real ND-100.

## The five calls of a device

Each device begins with an `nd_device`, and its table `vt` has five functions ([`nd_device.h`](../include/nd_device.h)):

| Call | When you call it |
|---|---|
| `write(dev, address, value)` | the ND-100 executes IOX with an odd address |
| `read(dev, address)` | the ND-100 executes IOX with an even address |
| `ident(dev, level)` | the ND-100 asks who has interrupted on a level. The answer is the ident code, or 0 for "not me": ask the next device |
| `reset(dev)` | master clear |
| `tick(dev)` | again and again. The device does its work here. The result has one bit for each interrupt level that is on |

`nd_device_claims(dev, address)` tells whether an address belongs to a device, so one loop over all devices finds the
right one.

## Nothing waits

No call blocks. A device that needs a word of memory or a block of the disc asks for it, returns, and goes on in a later
`tick()` when the answer is there. A disc transfer runs like this:

1. The ND-100 writes the memory address, the disc address and the word count to the registers, then "go". `write()`
   only notes this.
2. `tick()` sees the note and sends a request to the storage queue.
3. `nd_storage_queue_tick()` hands the request to your storage, and tells the device when it is done.
4. The device sends the words to the DMA engine. `nd_dma_engine_tick()` moves them, one word for each access
   to memory.
5. The device sets "finished" in its status register and raises its interrupt.

The ND-100 waits at most 8 microseconds for an answer on its bus. `read()`, `write()` and `ident()` are short for this
reason, and all long work is in `tick()`.

## Two processors or threads

The library starts no threads. It is made so that you can answer the bus on one processor and do the slow work on
another:

| Side | Calls |
|---|---|
| Bus side | `read()`, `write()`, `ident()`, `reset()`, and the words of a DMA transfer |
| Disc side | `tick()`, `nd_storage_queue_tick()`, and the completion calls |

Then supply `lock` and `unlock` in `nd_bus_hal`, and take the same lock around each call of the bus side. The devices
hold it only for a few instructions at a time. Where one thread does everything, leave both NULL.

## Time

`ticks` in `nd_bus_hal` gives the devices a clock for things such as the seek time of a disc. One tick is one ND-100
instruction, 527.5 in a millisecond. Without a clock a delay counts calls of `tick()`.

A program that does not want to call `tick()` all the time can ask some devices whether there is work:
`nd_smd_has_work()`, `nd_floppy_dma_has_work()`, `nd_winchester_has_work()`, `nd_scsi_has_work()` and
`nd_hdlc_has_work()`.

## Following what happens

Give `nd_bus_hal` a `trace` function and the devices report what they do as numbers: an event and up to three values
([`nd_trace.h`](../include/nd_trace.h)). `nd_trace_event_name()` gives the name of an event. The library itself prints
nothing.

## What the code may use

Files in `src/` and `include/` include `stdint.h`, `stdbool.h`, `stddef.h` and each other. No C library, no operating
system, no memory allocation. `tools/check-layering.sh` checks it. This is why the same files run in a
simulator on a PC and in a card in a real ND-100.
