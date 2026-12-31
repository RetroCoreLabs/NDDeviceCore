# Get started

This page takes you from nothing to a small program that reads a tape through an emulated ND-100 device. You need a
C compiler (GCC or Clang) and CMake 3.13 or newer. On Windows, [w64devkit](https://github.com/skeeto/w64devkit) has
the compiler, and CMake is a separate download.

## 1. Get the source

There is no file to download and install: the library is source code that you build into your own program.

```sh
git clone https://github.com/RetroCoreLabs/NDDeviceCore.git
cd NDDeviceCore
```

## 2. Build it and run the example

```sh
cmake -S . -B build
cmake --build build
./build/read_a_tape
```

It prints:

```text
HELLO FROM THE TAPE
```

On Windows with w64devkit the first line is `cmake -S . -B build -G "MinGW Makefiles"`, and the program is
`build\read_a_tape.exe`.

## 3. What the example does

[`examples/read_a_tape.c`](../examples/read_a_tape.c) plays the part of the ND-100. An ND-100 program talks to a device with
the IOX instruction, which writes or reads one 16-bit register at an address. The example does the same accesses to
the paper tape reader at addresses 400 to 403 (octal).

**You supply the tape.** The library opens no files. It asks you for the next byte, and -1 means that the tape is at
its end:

```c
static int tape_get_byte(void *ctx)
{
    (void)ctx;
    return *g_next != '\0' ? *g_next++ : -1;
}
```

**You own the memory.** A device is a struct that you declare. The library never allocates:

```c
static const nd_bus_hal hal = {0};      /* no DMA, and no interrupt callback */
static const nd_storage tape = {.get_byte = tape_get_byte};
static nd_tape400 reader;

nd_tape400_init(&reader, 0, &hal, NULL, &tape);
```

**You carry the accesses to the device**, and you let it work by calling `tick()`:

```c
dev->vt->write(dev, 0403, 04);          /* control: read the next character */
dev->vt->tick(dev);                     /* the device does its work here */
if ((dev->vt->read(dev, 0402) & 010) == 0)
{
    break;                              /* not ready: the tape is at its end */
}
putchar(dev->vt->read(dev, 0400));      /* the character */
```

Every device in the library is used this way.

## 4. Put it in your own project

Add the repository as a submodule and link the library:

```cmake
set(NDDEVICECORE_BUILD_TESTS OFF)
add_subdirectory(lib/NDDeviceCore)
target_link_libraries(my_program PRIVATE nddevicecore)
```

You do not have to use CMake: compile the files in `src/` and add `include/` to the include path. The code is C99 and
uses no library, not even the C library.

## 5. Connect a disc

A disc controller needs three things from you, and a tape or a terminal only some of them:

| You supply | What it is for | Where it is described |
|---|---|---|
| `nd_bus_hal` | reading and writing the ND-100's memory (DMA), the clock, the interrupt lines | [`nd_bus_hal.h`](../include/nd_bus_hal.h) |
| `nd_storage_dev` | reading and writing blocks of the disc image | [`nd_storage.h`](../include/nd_storage.h) |
| calls of `tick()` | the device, the DMA engine and the storage queue do their work there | [How it works](how-it-works.md) |

[`test/test_multicontroller.c`](../test/test_multicontroller.c) is a complete example with several controllers on one
bus, and with memory and discs that are plain arrays.

## Next

- [The devices](devices.md): addresses, ident codes and image formats.
- [How it works](how-it-works.md): what may be called when, and from which thread.
- [What the devices do not do](limitations.md).
