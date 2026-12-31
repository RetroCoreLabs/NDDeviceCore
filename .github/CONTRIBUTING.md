# Contributing to NDDeviceCore

Thanks for looking. This page says how to build and test, what the code is expected to look like, and what will get a
change sent back.

## Build and test

You need CMake 3.13 or newer and GCC or Clang.

```sh
# from the repository root
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
sh tools/check-layering.sh
python tools/check-docs.py .
```

All of it also runs on GitHub for every pull request.

## What the code is expected to look like

- **It depends on nothing.** `src/` and `include/` include `stdint.h`, `stdbool.h`, `stddef.h` and each other. No C
  library, no operating system, no simulator. `tools/check-layering.sh` checks it.
- **No call waits, and nothing is allocated.** The bus side (`read`, `write`, `ident`) is short: the ND-100 waits at most 8
  microseconds. Long work belongs in `tick()`. See [How it works](../docs/how-it-works.md).
- **No warnings.** The library is built with `-Wall -Wextra -Wpedantic -Werror`. Fix the code, not the flag.
- **Emulate what the card does, not only its result.** Build the registers, steps and states of the hardware. Say
  where a fact comes from: the manual and its section, a drawing, a measurement.
- **What is missing is written down** in [What the devices do not do](../docs/limitations.md), in the same change.
- **Style:** names in `snake_case` with the prefix `nd_`, constants in `UPPER_CASE`, four spaces, braces on their own
  line. Fixed-width integer types for registers and data. Write as the file you are in is written.
- **Keep the comments and add more.** The reason why something is done is the most useful line in a file.

## Tests

- One program for each device, in `test/test_<device>.c`, entered in `CMakeLists.txt`. It ends by printing
  `TB_RESULT: PASS` or `TB_RESULT: FAIL`.
- A test for a fault must fail without the fix.
- Numbers for registers come from the manual or from a recording of a real program, not from the code under test.

## Documentation

The site, <https://retrocorelabs.github.io/NDDeviceCore/>, is made from the README, the pages in `docs/` and the comments in the
headers. To change a page of the reference, change the comment in the header. Nothing generated is committed. To
build the site, with Python 3.11 or newer:

```sh
pip install -r docs-site/requirements.txt
mkdocs build --strict -f docs-site/mkdocs.yml -d <a folder outside the repository>
```

A new page in `docs/` also gets a line under `nav` in `docs-site/mkdocs.yml`; the build stops if it is forgotten.
Never write a path of your own computer into a file here.

## Sending a change

1. Branch off `main`. One change for each commit, and a message that says what changed and why.
2. The build and all tests pass.
3. Say in the pull request what you tried and how.
4. If something is unfinished, say so.

By contributing you agree that your work is under the MIT licence in [LICENSE](../LICENSE).
