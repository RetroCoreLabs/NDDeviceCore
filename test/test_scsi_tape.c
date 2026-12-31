/**************************************************************************
** SCSI STREAMER AND TAPE IMAGE - host test                              **
**                                                                       **
** Every command goes the way SINTRAN's driver sends it, through card    **
** and chip. What must come out is the Tandberg manual's; the same cases **
** as nd100x tests, and the ones that come from the medium being slow.   **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include "scsi_bench.h"

#define DATA 0x1000u
#define NONE 0xFFFFFFFFu

static result g_last;

/** A six-byte command. data_bytes: what the program is ready to move. */
static uint8_t cmd(uint8_t op, uint8_t b1, uint32_t b234, uint8_t b5, uint32_t data_bytes)
{
    const uint8_t cdb[6] = {op, b1, (uint8_t)(b234 >> 16), (uint8_t)(b234 >> 8), (uint8_t)b234, b5};

    g_last = command(TAPE_ID, cdb, 6, DATA, data_bytes);
    CHECK(g_last.ok, "command %02x ends well", op);
    if ((data_bytes - g_last.left) & 1u)
    {
        /* An odd number of bytes from the drive: the last one is still in the
         * card. SINTRAN's way to get it into memory. */
        wr(WCONT, 0150);
        (void)rd(RLMAR);
        round_of_work();
        round_of_work();
        round_of_work();
        wr(WCONT, 0);
    }
    return g_last.status;
}

/** Status, and the sense that tells why: byte 2, bytes 14-15, the residue. */
static void expect(uint8_t status, uint8_t key, uint16_t error, uint32_t left, const char *what)
{
    uint32_t got;

    CHECK(status == ND_SCSI_CHECK_CONDITION, "%s: status %02x", what, status);
    CHECK(cmd(0x03, 0, 25, 0, 25) == 0 && g_last.left == 0, "%s: request sense", what);
    CHECK(mem_byte(DATA, 7) == 17, "%s: sense length", what);
    CHECK(mem_byte(DATA, 2) == key, "%s: key %02x", what, mem_byte(DATA, 2));
    got = (uint32_t)(mem_byte(DATA, 14) << 8 | mem_byte(DATA, 15));
    CHECK(got == error, "%s: error %04x", what, (unsigned)got);
    CHECK((mem_byte(DATA, 0) & 0x80u) == (left == NONE ? 0u : 0x80u), "%s: valid bit", what);
    got = (uint32_t)mem_byte(DATA, 3) << 24 | (uint32_t)mem_byte(DATA, 4) << 16 |
          (uint32_t)mem_byte(DATA, 5) << 8 | mem_byte(DATA, 6);
    CHECK(left == NONE || got == left, "%s: %u blocks left", what, (unsigned)got);
}

static uint8_t pattern(uint32_t block, uint32_t i)
{
    return (uint8_t)(block * 29u + i * 7u + (i >> 8));
}

static void fill(uint32_t first, uint32_t blocks)
{
    uint32_t i;

    for (i = 0; i < blocks * 512u; i += 2)
    {
        g_mem[DATA + i / 2] = (uint16_t)(pattern(first + i / 512u, i % 512u) << 8 |
                                         pattern(first + i / 512u, i % 512u + 1u));
    }
}

static uint32_t wrong(uint32_t first, uint32_t blocks)
{
    uint32_t i, bad = 0;

    for (i = 0; i < blocks * 512u; i++)
    {
        bad += mem_byte(DATA, i) != pattern(first + i / 512u, i % 512u);
    }
    return bad;
}

static uint8_t write_blocks(uint32_t first, uint32_t blocks)
{
    fill(first, blocks);
    return cmd(0x0A, 1, blocks, 0, blocks * 512u);
}

static uint8_t read_blocks(uint32_t blocks)
{
    memset(&g_mem[DATA], 0, blocks * 512u);
    return cmd(0x08, 1, blocks, 0, blocks * 512u);
}

static uint8_t marks(uint32_t n)  { return cmd(0x10, 0, n, 0, 0); }
static uint8_t rewind_tape(void)  { return cmd(0x01, 0, 0, 0, 0); }
static uint8_t test_ready(void)   { return cmd(0x00, 0, 0, 0, 0); }
static uint8_t space(uint8_t kind, int32_t n) { return cmd(0x11, kind, (uint32_t)n & 0xFFFFFFu, 0, 0); }

static uint32_t address(void)
{
    CHECK(cmd(0x02, 0, 0, 0, 3) == 0 && g_last.left == 0, "request block address");
    return (uint32_t)(mem_byte(DATA, 0) << 16 | mem_byte(DATA, 1) << 8 | mem_byte(DATA, 2));
}

static uint32_t image_word(uint32_t at)
{
    return (uint32_t)g_cartridge[at] | (uint32_t)g_cartridge[at + 1] << 8 |
           (uint32_t)g_cartridge[at + 2] << 16 | (uint32_t)g_cartridge[at + 3] << 24;
}

/** Power on with a blank tape, UNIT ATTENTION taken. */
static void fresh(uint32_t bytes)
{
    memset(g_cartridge, 0xFF, sizeof g_cartridge);
    g_cartridge_bytes = bytes;
    power_on();
    CHECK(test_ready() == 2, "unit attention");
    CHECK(test_ready() == 0, "ready");
}

static void test_start(void)
{
    fresh(sizeof g_cartridge);
    CHECK(rewind_tape() == 0, "rewind");
    wr(WCONT, ND_SCSI_CTRL_BUS_RESET);
    wr(WCONT, 0);
    round_of_work();
    /* INQUIRY answers and leaves UNIT ATTENTION for the next. */
    CHECK(cmd(0x12, 0, 51, 0, 51) == 0 && g_last.left == 0, "inquiry");
    CHECK(mem_byte(DATA, 0) == 1 && mem_byte(DATA, 1) == 0x80 && mem_byte(DATA, 4) == 46, "a tape");
    {
        static const char text[] = "TANDBERG TDC 3600           00CREATED      ";
        uint32_t i;
        for (i = 0; i < 43; i++)
        {
            CHECK(mem_byte(DATA, 8 + i) == (uint8_t)text[i], "inquiry byte %u", (unsigned)(8 + i));
        }
    }
    expect(test_ready(), 0x06, 0x301C, NONE, "after a reset");
    CHECK(test_ready() == 0, "once");
    /* The four-byte sense: the default threshold is 0, so only length 0 gets it. */
    CHECK(read_blocks(1) == 2, "blank tape");
    CHECK(cmd(0x03, 0, 0, 0, 4) == 0 && g_last.left == 0, "short sense");
    CHECK(mem_byte(DATA, 0) == (0x80 | 0x34) && mem_byte(DATA, 3) == 1, "short sense bytes");
    CHECK(cmd(0x05, 0, 0, 0, 6) == 0, "block limits");
    CHECK(mem_byte(DATA, 2) == 2 && mem_byte(DATA, 3) == 0 && mem_byte(DATA, 4) == 2, "512");
    expect(cmd(0x18, 0, 0, 0, 0), 0x05, 0x200D, NONE, "COPY");
    expect(cmd(0x00, 0, 0, 1, 0), 0x05, 0x2002, NONE, "linked");
    expect(cmd(0x08, 0, 1, 0, 512), 0x05, 0x2002, NONE, "read without the fixed bit");
}

static void test_write_read(void)
{
    uint32_t i;

    fresh(sizeof g_cartridge);
    CHECK(write_blocks(0, 5) == 0 && g_last.left == 0, "write");
    CHECK(image_word(0) == 512 && image_word(516) == 512 && image_word(520) == 512, "SIMH lengths");
    CHECK(image_word(5 * 520) == 0xFFFFFFFFu, "the end is on the medium when GOOD comes");
    CHECK(marks(1) == 0, "filemark");
    CHECK(image_word(5 * 520) == 0 && image_word(5 * 520 + 4) == 0xFFFFFFFFu, "tape mark, end");
    CHECK(address() == 7, "address");
    expect(read_blocks(1), 0x05, 0x3416, NONE, "read after write");
    expect(cmd(0x13, 1, 1, 0, 0), 0x05, 0x2010, NONE, "verify after write");
    CHECK(rewind_tape() == 0 && address() == 1, "rewind");
    CHECK(read_blocks(3) == 0 && wrong(0, 3) == 0, "three blocks");
    expect(read_blocks(4), 0x80, 0x1C0B, 2, "stops at the filemark");
    CHECK(g_last.ok, "sense");
    expect(read_blocks(1), 0x08, 0x3417, 1, "end of data");
    CHECK(read_blocks(1) == 2 && test_ready() == 0 && cmd(0x03, 0, 25, 0, 25) == 0 &&
          mem_byte(DATA, 2) == 0 && mem_byte(DATA, 14) == 0, "the next command clears the sense");
    /* A later write goes on here; one in the middle does not. */
    CHECK(write_blocks(9, 1) == 0 && rewind_tape() == 0 && read_blocks(2) == 0, "append");
    expect(write_blocks(1, 1), 0x05, 0x3301, NONE, "write in the middle");
    expect(marks(1), 0x05, 0x3301, NONE, "filemark in the middle");
    CHECK(rewind_tape() == 0 && write_blocks(20, 1) == 0 && rewind_tape() == 0, "from the start");
    CHECK(read_blocks(1) == 0 && wrong(20, 1) == 0, "the new block");
    expect(read_blocks(1), 0x08, 0x3417, 1, "what was behind it is gone");
    /* Many blocks, over piece boundaries of every kind. */
    CHECK(rewind_tape() == 0 && write_blocks(0, 60) == 0, "sixty blocks");
    CHECK(rewind_tape() == 0, "rewind");
    for (i = 0; i < 56; i += 8)
    {
        CHECK(read_blocks(8) == 0 && wrong(i, 8) == 0, "blocks from %u", (unsigned)i);
    }
}

static void test_positions(void)
{
    fresh(sizeof g_cartridge);
    /* 0 1 2 M 3 4 M M 5 : records 1..9 */
    CHECK(write_blocks(0, 3) == 0 && marks(1) == 0 && write_blocks(3, 2) == 0 && marks(2) == 0 &&
          write_blocks(5, 1) == 0 && rewind_tape() == 0, "a tape with files");
    CHECK(space(0, 2) == 0 && address() == 3, "two blocks on");
    expect(space(0, 5), 0x80, 0x1C0B, 4, "blocks into a filemark");
    CHECK(address() == 5 && read_blocks(1) == 0 && wrong(3, 1) == 0, "the second file");
    CHECK(space(0, -1) == 0 && read_blocks(1) == 0 && wrong(3, 1) == 0, "one back");
    expect(space(0, -3), 0x80, 0x1C0B, 2, "back into a filemark");
    CHECK(address() == 4, "before the mark");
    CHECK(space(2, 2) == 0 && address() == 9, "two marks in a row");
    CHECK(read_blocks(1) == 0 && wrong(5, 1) == 0, "the last file");
    CHECK(space(1, -2) == 0 && address() == 7, "two marks back");
    expect(space(0, -10), 0x80, 0x1C0B, 8, "the first mark stops it");
    expect(space(0, -10), 0x40, 0x0000, 7, "start of the tape");
    CHECK(address() == 1, "at the start");
    expect(space(1, 9), 0x08, 0x3417, 6, "more marks than there are");
    CHECK(rewind_tape() == 0, "rewind");
    expect(space(2, 3), 0x48, 0x3417, NONE, "three in a row");
    CHECK(rewind_tape() == 0 && space(3, 0) == 0 && address() == 10, "end of the data");
    expect(space(2, -1), 0x05, 0x2002, NONE, "a row backwards");
    CHECK(cmd(0x0C, 0, 6, 0, 0) == 0 && address() == 6, "seek 6");
    CHECK(read_blocks(1) == 0 && wrong(4, 1) == 0, "block 4");
    CHECK(cmd(0x0C, 0, 2, 0, 0) == 0 && read_blocks(1) == 0 && wrong(1, 1) == 0, "seek back");
    expect(cmd(0x0C, 0, 0, 0, 0), 0x05, 0x200D, NONE, "seek 0");
    expect(cmd(0x0C, 0, 50, 0, 0), 0x08, 0x1415, NONE, "seek past the end");
}

static void test_ends(void)
{
    uint32_t n = 0;

    /* 220 KB: the end is announced 200 KB before it, so after 20 KB. */
    fresh(220u * 1024u);
    while (n < 60 && write_blocks(n, 1) == 0)
    {
        n++;
    }
    CHECK(n == 39, "announced after %u blocks", (unsigned)n);
    CHECK(cmd(0x03, 0, 25, 0, 25) == 0 && mem_byte(DATA, 2) == 0x40, "end, no error");
    n++;
    while (n < 1000 && write_blocks(n, 1) == 0)
    {
        n++;
    }
    CHECK(n == 220u * 1024u / 520u, "%u blocks on the tape", (unsigned)n);
    expect(write_blocks(n, 1), 0x4D, 0x0A1E, 1, "full");
    CHECK(rewind_tape() == 0, "rewind");
    expect(space(0, 5000), 0x08, 0x3417, 5000u - n, "all of them");

    /* 65 KB is 128 blocks to the byte: the last one would leave no room for the
     * end mark, so it does not go on. */
    fresh(65u * 1024u);
    CHECK(write_blocks(0, 1) == 2, "announced at once");
    for (n = 1; n < 1000 && write_blocks(n, 1) == 0; n++)
    {
    }
    CHECK(n == 127, "%u blocks on 65 KB", (unsigned)n);

    /* An image that just ends, as many .tap files do. */
    g_cartridge_bytes = 1024;
    memset(g_cartridge, 0, 1024);
    CHECK(test_ready() == 2 && test_ready() == 0, "another size is another cartridge");
    expect(space(1, 1000), 0x43, 0x3418, 1000u - 256u, "physical end");
    /* Not a tape at all. */
    memset(g_cartridge, 0x12, 1024);
    nd_scsi_tape_swapped(&g_tape);
    CHECK(test_ready() == 2 && test_ready() == 0, "swapped");
    expect(read_blocks(1), 0x03, 0x1922, 1, "not a tape image");
}

static void test_cartridge(void)
{
    fresh(sizeof g_cartridge);
    CHECK(write_blocks(0, 2) == 0, "write");
    g_read_only = true;
    CHECK(test_ready() == 2 && test_ready() == 0, "comes back write protected");
    expect(write_blocks(0, 1), 0x07, 0x171F, NONE, "protected");
    expect(marks(1), 0x07, 0x171F, NONE, "protected filemark");
    expect(cmd(0x19, 1, 0, 0, 0), 0x07, 0x171F, NONE, "protected erase");
    CHECK(cmd(0x1A, 0, 24, 0, 24) == 0 && mem_byte(DATA, 2) == 0x90, "mode sense says so");
    g_read_only = false;
    CHECK(test_ready() == 2 && test_ready() == 0, "and back");
    expect(cmd(0x19, 0, 0, 0, 0), 0x05, 0x2002, NONE, "erase, not LONG");
    memset(&g_cartridge[4096], 0x55, sizeof g_cartridge - 4096);    /* an older recording */
    CHECK(cmd(0x19, 1, 0, 0, 0) == 0 && image_word(0) == 0xFFFFFFFFu, "erase");
    {
        size_t i, left = 0;
        for (i = 0; i < sizeof g_cartridge; i++)
        {
            left += g_cartridge[i] != 0xFF;
        }
        CHECK(left == 0, "erase: %u old bytes left on the tape", (unsigned)left);
    }
    expect(read_blocks(1), 0x08, 0x3417, 1, "erased");
    CHECK(cmd(0x1B, 0, 0, 0, 0) == 0, "unload");
    expect(test_ready(), 0x02, 0x0913, NONE, "unloaded");
    CHECK(cmd(0x1B, 0, 1, 0, 0) == 0 && test_ready() == 0, "load");
    g_attached = false;
    expect(test_ready(), 0x02, 0x0912, NONE, "no cartridge");
    expect(cmd(0x1B, 0, 1, 0, 0), 0x02, 0x0912, NONE, "nothing to load");
    g_attached = true;
    expect(test_ready(), 0x06, 0x301C, NONE, "a new cartridge");
}

static void test_parameters(void)
{
    uint32_t i;

    fresh(sizeof g_cartridge);
    CHECK(cmd(0x1A, 0, 24, 0, 24) == 0 && g_last.left == 0, "mode sense");
    CHECK(mem_byte(DATA, 0) == 23 && mem_byte(DATA, 2) == 0x10 && mem_byte(DATA, 3) == 8 &&
          mem_byte(DATA, 10) == 2 && mem_byte(DATA, 15) == 120, "defaults");
    /* A list with threshold 4 and density 0F, not saved. */
    memset(&g_mem[DATA], 0, 24);
    g_mem[DATA + 1] = 8;
    g_mem[DATA + 2] = 0x0F00;
    g_mem[DATA + 5] = 512;
    g_mem[DATA + 10] = 0x0400;
    CHECK(cmd(0x15, 0, 24, 0, 24) == 0 && g_last.left == 0, "mode select");
    CHECK(cmd(0x1A, 0, 24, 0, 24) == 0 && mem_byte(DATA, 2) == 0 && mem_byte(DATA, 4) == 0x0F &&
          mem_byte(DATA, 20) == 4, "taken over");
    CHECK(cmd(0x18, 0, 0, 0, 0) == 2 && cmd(0x03, 0, 4, 0, 4) == 0 && mem_byte(DATA, 0) == 0x20,
          "four bytes now give the short sense");
    memset(&g_mem[DATA], 0, 24);
    g_mem[DATA + 1] = 8;
    g_mem[DATA + 2] = 0x0500;
    g_mem[DATA + 5] = 512;
    expect(cmd(0x15, 0, 24, 0, 24), 0x05, 0x2003, NONE, "QIC-24");
    wr(WCONT, ND_SCSI_CTRL_BUS_RESET);
    wr(WCONT, 0);
    round_of_work();
    CHECK(test_ready() == 2 && cmd(0x1A, 0, 24, 0, 24) == 0 && mem_byte(DATA, 4) == 0 &&
          mem_byte(DATA, 15) == 120, "a reset brings the saved ones back");

    /* Diagnostics leave the tape where it is. */
    CHECK(write_blocks(0, 1) == 0 && cmd(0x1D, 7, 0, 0, 0) == 0 && cmd(0x1D, 4, 0, 0, 0) == 0 &&
          address() == 2, "self tests");
    expect(cmd(0x1D, 0, 0, 0, 0), 0x05, 0x2002, NONE, "diagnostic of nothing");

    /* The buffer: 65531 bytes and a header. */
    {
        uint8_t put[10] = {0x3B, 0, 0, 0, 0, 0, 0, 0xFF, 0xFE, 0};
        result r;

        for (i = 0; i < 0x7FFFu; i++)
        {
            g_mem[DATA + i] = (uint16_t)(i * 40503u);
        }
        r = command(TAPE_ID, put, 10, DATA, 0xFFFE);
        CHECK(r.ok && r.status == 0 && r.left == 0, "write buffer");
        memset(&g_mem[DATA], 0, 0xFFFE);
        put[0] = 0x3C;
        r = command(TAPE_ID, put, 10, DATA, 0xFFFE);
        CHECK(r.ok && r.status == 0 && r.left == 0, "read buffer");
        CHECK(g_mem[DATA] == 0 && g_mem[DATA + 1] == 65531u, "header");
        for (i = 2; i < 0x7FFFu && g_mem[DATA + i] == (uint16_t)(i * 40503u); i++)
        {
        }
        CHECK(i == 0x7FFFu, "buffer word %u", (unsigned)i);
        CHECK(address() == 2, "the tape did not move");
        put[1] = 1;
        r = command(TAPE_ID, put, 10, DATA, 4);
        expect(r.status, 0x05, 0x2002, NONE, "another mode");
    }
}

static void test_verify(void)
{
    fresh(sizeof g_cartridge);
    CHECK(write_blocks(0, 5) == 0 && rewind_tape() == 0, "write");
    CHECK(cmd(0x13, 1, 5, 0, 0) == 0 && address() == 6, "verify");
    expect(cmd(0x13, 1, 1, 0, 0), 0x08, 0x3417, 1, "verify at the end");
    CHECK(rewind_tape() == 0, "rewind");
    fill(0, 5);
    CHECK(cmd(0x13, 3, 5, 0, 5 * 512) == 0 && g_last.left == 0, "compare");
    CHECK(rewind_tape() == 0, "rewind");
    fill(0, 5);
    g_mem[DATA + 2 * 256 + 7] ^= 1;
    expect(cmd(0x13, 3, 5, 0, 5 * 512), 0x0E, 0x1D08, 3, "one bit off");
}

/** What only a slow or broken medium shows. */
static void test_medium(void)
{
    uint32_t i;

    fresh(sizeof g_cartridge);
    CHECK(write_blocks(0, 4) == 0, "write");
    g_io_error = true;
    CHECK(write_blocks(4, 2) == 2, "the medium fails");
    g_io_error = false;
    /* The first of them went into a piece of the image that was still in the
     * drive; putting that away for the second is what failed. */
    expect(2, 0x03, 0x1120, 1, "write error");
    expect(write_blocks(4, 1), 0x03, 0x1120, NONE, "until the tape is taken out or erased");
    CHECK(cmd(0x19, 1, 0, 0, 0) == 0 && write_blocks(0, 1) == 0, "erase helps");
    CHECK(rewind_tape() == 0, "rewind");

    /* The error comes when the command's last piece is put away: not GOOD. */
    g_io_rounds = 50;
    CHECK(write_blocks(0, 4) == 0 && marks(3) == 0 && write_blocks(4, 4) == 0 && marks(1) == 0,
          "a tape");
    /* A bus reset at every stage of a write. The blocks before it stay readable,
     * and the drive answers at once. */
    for (i = 1; i < 4000; i = i * 3 / 2 + 1)
    {
        static const uint8_t cdb[6] = {0x0A, 1, 0, 0, 3, 0};
        uint32_t k;

        CHECK(rewind_tape() == 0 && write_blocks(0, 2) == 0, "two blocks");
        fill(7, 3);
        for (k = 0; k < 6; k += 2)
        {
            g_mem[CDB_AT + k / 2] = (uint16_t)(cdb[k] << 8 | cdb[k + 1]);
        }
        CHECK(select_drive(TAPE_ID, false) == ND_NCR_INT_FUNCTION_COMPLETE && go(0) ==
              ND_NCR_INT_BUS_SERVICE, "selected");
        start_transfer(ND_SCSI_CTRL_DMA, CDB_AT, 6);
        CHECK(go(ND_SCSI_CTRL_DMA) == ND_NCR_INT_BUS_SERVICE, "asks for data");
        start_transfer(ND_SCSI_CTRL_DMA, DATA, 3 * 512);
        wr(WCONT, ND_SCSI_CTRL_DMA | ND_SCSI_CTRL_ACTIVATE);
        for (k = 0; k < i; k++)
        {
            round_of_work();
        }
        wr(WCONT, ND_SCSI_CTRL_CLEAR | ND_SCSI_CTRL_BUS_RESET);
        wr(WCONT, 0);
        round_of_work();
        expect(test_ready(), 0x06, 0x301C, NONE, "after the reset");
        CHECK(read_blocks(2) == 0 && wrong(0, 2) == 0, "reset after %u rounds", (unsigned)i);
        k = space(3, 0);
        CHECK(k == 0, "and the tape is whole");
    }
}

/** A reset in the middle of a long search: the drive does not search on. */
static void test_stop(void)
{
    static const uint8_t cdb[6] = {0x11, 3, 0, 0, 0, 0};
    uint64_t began;
    uint32_t k;

    fresh(sizeof g_cartridge);
    CHECK(write_blocks(0, 60) == 0 && rewind_tape() == 0, "sixty blocks");
    g_io_rounds = 500;
    for (k = 0; k < 6; k += 2)
    {
        g_mem[CDB_AT + k / 2] = (uint16_t)(cdb[k] << 8 | cdb[k + 1]);
    }
    CHECK(select_drive(TAPE_ID, false) == ND_NCR_INT_FUNCTION_COMPLETE &&
          go(0) == ND_NCR_INT_BUS_SERVICE, "selected");
    start_transfer(ND_SCSI_CTRL_DMA, CDB_AT, 6);
    wr(WCONT, ND_SCSI_CTRL_DMA | ND_SCSI_CTRL_ACTIVATE);
    for (k = 0; k < 1700; k++)
    {
        round_of_work();
    }
    CHECK(g_tape.tape.motion == ND_TAPE_SPACE_END, "it searches");
    wr(WCONT, ND_SCSI_CTRL_CLEAR | ND_SCSI_CTRL_BUS_RESET);
    wr(WCONT, 0);
    round_of_work();
    began = g_now;
    CHECK(test_ready() == 2, "after the reset");
    CHECK(g_now - began < 1000, "answers after %u rounds", (unsigned)(g_now - began));
}

int main(void)
{
    test_start();
    test_write_read();
    test_positions();
    test_ends();
    test_cartridge();
    test_parameters();
    test_verify();
    test_medium();
    test_stop();
    printf("%d checks, %d failed\n", g_checks, g_failed);
    printf("TB_RESULT: %s\n", g_failed ? "FAIL" : "PASS");
    return g_failed != 0;
}
