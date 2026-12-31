# NDDeviceCore - portable ND bus device emulation cores
#
# Builds a dependency-free static library plus host unit tests.
#
# Consumers do NOT have to use this CMake file. The nd-120 Verilator harness
# just adds the .c files to its own CPP_SOURCES and -I's include/ - that is
# the whole point of keeping this library dependency-free.

cmake_minimum_required(VERSION 3.13)
project(NDDeviceCore C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(nddevicecore STATIC
    src/nd_trace.c
    src/nd_device.c
    src/nd_tape400.c
    src/nd_demo_dma.c
    src/nd_dma.c
    src/nd_storage.c
    src/nd_char.c
    src/nd_floppy_dma.c
    src/nd_smd.c
    src/nd_ncr5386.c
    src/nd_scsi_target.c
    src/nd_scsi_disc.c
    src/nd_scsi_tape.c
    src/nd_tape.c
    src/nd_scsi.c
    src/nd_winchester.c
    src/nd_terminal.c
    src/nd_lineprinter.c
    src/nd_memcard.c
    src/nd_hdlc.c
    src/nd_hdlc_signals.c
    src/nd_hdlc_dma.c
)

target_include_directories(nddevicecore PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# Warnings are errors here. This library is compiled into a bare-metal core-1
# bus loop with 100 ns deadlines; a warning is a defect.
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(nddevicecore PRIVATE
        -Wall -Wextra -Wpedantic -Werror
    )
endif()

# --- Tests ------------------------------------------------------------------

option(NDDEVICECORE_BUILD_TESTS "Build host unit tests" ON)

if(NDDEVICECORE_BUILD_TESTS)
    enable_testing()

    add_executable(test_tape400 test/test_tape400.c)
    target_link_libraries(test_tape400 PRIVATE nddevicecore)
    add_test(NAME tape400 COMMAND test_tape400)

    add_executable(test_demo_dma test/test_demo_dma.c)
    target_link_libraries(test_demo_dma PRIVATE nddevicecore)
    add_test(NAME demo_dma COMMAND test_demo_dma)

    add_executable(test_dma test/test_dma.c)
    target_link_libraries(test_dma PRIVATE nddevicecore)
    add_test(NAME dma COMMAND test_dma)

    add_executable(test_storage test/test_storage.c)
    target_link_libraries(test_storage PRIVATE nddevicecore)
    add_test(NAME storage COMMAND test_storage)

    add_executable(test_multicontroller test/test_multicontroller.c)
    target_link_libraries(test_multicontroller PRIVATE nddevicecore)
    add_test(NAME multicontroller COMMAND test_multicontroller)

    add_executable(test_char test/test_char.c)
    target_link_libraries(test_char PRIVATE nddevicecore)
    add_test(NAME char COMMAND test_char)

    add_executable(test_floppy_dma test/test_floppy_dma.c)
    target_link_libraries(test_floppy_dma PRIVATE nddevicecore)
    add_test(NAME floppy COMMAND test_floppy_dma rest)
    add_test(NAME floppy_clear COMMAND test_floppy_dma clear)

    add_executable(test_smd test/test_smd.c)
    target_link_libraries(test_smd PRIVATE nddevicecore)
    add_test(NAME smd COMMAND test_smd rest)
    add_test(NAME smd_places COMMAND test_smd places)
    add_test(NAME smd_clear COMMAND test_smd clear)

    add_executable(test_scsi test/test_scsi.c)
    target_link_libraries(test_scsi PRIVATE nddevicecore)
    add_test(NAME scsi COMMAND test_scsi)

    # Compiles nd_scsi.c itself, with its own steps per lock.
    add_executable(test_scsi_bytes test/test_scsi_bytes.c)
    target_link_libraries(test_scsi_bytes PRIVATE nddevicecore)
    add_test(NAME scsi_bytes COMMAND test_scsi_bytes)

    add_executable(test_scsi_tape test/test_scsi_tape.c)
    target_link_libraries(test_scsi_tape PRIVATE nddevicecore)
    add_test(NAME scsi_tape COMMAND test_scsi_tape)

    add_executable(test_winchester test/test_winchester.c)
    target_link_libraries(test_winchester PRIVATE nddevicecore)
    add_test(NAME winchester COMMAND test_winchester)

    # Cross-check driver: walks the shared conformance sequence and prints a
    # canonical trace. Its counterpart is nd100x tests/wd_trace.c; diffing the
    # two traces is what proves the port is bit-identical. Not an add_test -
    # it has no verdict of its own, the DIFF is the verdict.
    add_executable(wd_trace test/wd_trace.c)
    target_link_libraries(wd_trace PRIVATE nddevicecore)

    add_executable(test_terminal test/test_terminal.c)
    target_link_libraries(test_terminal PRIVATE nddevicecore)
    add_test(NAME terminal COMMAND test_terminal)

    add_executable(test_lineprinter test/test_lineprinter.c)
    target_link_libraries(test_lineprinter PRIVATE nddevicecore)
    add_test(NAME lineprinter COMMAND test_lineprinter)

    add_executable(test_memcard test/test_memcard.c)
    target_link_libraries(test_memcard PRIVATE nddevicecore)
    add_test(NAME memcard COMMAND test_memcard)

    # Scripted CPU: every core on one bus, driven with the IOX / IDENT
    # sequences the microcode loaders and real programs send.
    add_executable(test_bus_script test/test_bus_script.c)
    target_link_libraries(test_bus_script PRIVATE nddevicecore)
    add_test(NAME bus_script COMMAND test_bus_script)

    # HDLC DMA card (port of nd100x src/devices/hdlc): registers, IDENT, the
    # receive and transmit buffer lists, through the asynchronous DMA engine.
    add_executable(test_hdlc test/test_hdlc.c)
    target_link_libraries(test_hdlc PRIVATE nddevicecore)
    add_test(NAME hdlc COMMAND test_hdlc)

    # The program of docs/get-started.md: it must build and print its tape.
    add_executable(read_a_tape examples/read_a_tape.c)
    target_link_libraries(read_a_tape PRIVATE nddevicecore)
    add_test(NAME example_read_a_tape COMMAND read_a_tape)
    set_tests_properties(example_read_a_tape PROPERTIES
        PASS_REGULAR_EXPRESSION "HELLO FROM THE TAPE"
    )

    # A test that can pass silently can fail silently (nd-120 convention).
    set_tests_properties(tape400 demo_dma dma storage char floppy floppy_clear smd smd_places smd_clear scsi scsi_bytes scsi_tape winchester terminal lineprinter memcard bus_script hdlc PROPERTIES
        PASS_REGULAR_EXPRESSION "TB_RESULT: PASS"
        FAIL_REGULAR_EXPRESSION "TB_RESULT: FAIL"
    )
endif()
