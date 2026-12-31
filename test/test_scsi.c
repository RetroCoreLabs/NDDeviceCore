/**************************************************************************
** SCSI CARD, CHIP AND DISC - host test                                  **
**                                                                       **
** The program below works as SINTRAN's driver does: select, IDENTIFY    **
** and status a byte at a time through the chip's data register, command **
** and data over DMA, everything by interrupt on level 11.               **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include "scsi_bench.h"

/** REQUEST SENSE: key in the high byte, and nothing else that tells more. */
static uint8_t sense_key(void)
{
    static const uint8_t cdb[6] = {3, 0, 0, 0, 4, 0};
    const result r = command(DISC_ID, cdb, 6, 0x800, 4);

    CHECK(r.ok && r.status == 0 && r.left == 0, "request sense");
    /* Bit 7 is on when the block number in bytes 3 to 6 is valid. */
    CHECK((mem_byte(0x800, 0) & 0x7F) == 0x70, "extended sense");
    return mem_byte(0x800, 2);
}

/* ---- tests ---------------------------------------------------------------- */

static void test_registers(void)
{
    uint32_t i;

    power_on();
    CHECK(rd(RSTAU) == ND_SCSI_STAT_READY, "after power on: %06o", rd(RSTAU));
    set_mar(0xABCDEF);
    CHECK(get_mar() == 0xABCDEF, "24-bit address");
    CHECK(get_mar() == 0xABCDEF, "reading does not move it");
    wr(WRDAT, 0123456);
    CHECK(rd(REDAT) == 0123456, "data register");
    set_count(0x123456);
    CHECK(get_count() == 0x123456, "transfer counter");
    CHECK(rd(NCR(ND_NCR_OWN_ID, 0)) == 7, "own ID");
    CHECK(rd(NCR(ND_NCR_DIAG_STATUS, 0)) == 0200, "self test");

    /* Clear device: address, chip, ready. */
    wr(WCONT, ND_SCSI_CTRL_CLEAR);
    CHECK(get_mar() == 0, "clear: address");
    CHECK(rd(RSTAU) == ND_SCSI_STAT_READY, "clear: ready");
    CHECK(get_count() == 0, "clear resets the chip");
    CHECK(rd(NCR(ND_NCR_AUX_STATUS, 0)) == ND_NCR_AUX_COUNT_ZERO, "aux after a reset");

    /* Interrupt enable on an idle card interrupts at once. */
    wr(WCONT, 1);
    CHECK(pending(), "enable while ready");
    CHECK(wait_interrupt(1), "taken");
    CHECK(!(rd(RSTAU) & 1), "IDENT takes the enable away");

    /* Activate: busy, no interrupt. */
    wr(WCONT, 5);
    CHECK(rd(RSTAU) == (ND_SCSI_STAT_INT_ENABLED | ND_SCSI_STAT_BUSY), "busy: %06o", rd(RSTAU));
    for (i = 0; i < 1000; i++)
    {
        round_of_work();
    }
    CHECK(!pending(), "nothing to interrupt for");
    wr(WCONT, ND_SCSI_CTRL_BUS_RESET);
    CHECK((rd(RSTAU) & (ND_SCSI_STAT_BUS_RESET | ND_SCSI_STAT_READY)) ==
              (ND_SCSI_STAT_BUS_RESET | ND_SCSI_STAT_READY), "bus reset is seen");
    wr(WCONT, 0);
    CHECK(rd(RSTAU) == ND_SCSI_STAT_READY, "and over");

    /* The four settings. */
    for (i = 0; i < 4; i++)
    {
        nd_scsi other;
        CHECK(nd_scsi_init(&other, i, &HAL, NULL, &g_dma), "thumbwheel %u", (unsigned)i);
        CHECK(other.base.start_address == 0144300u + 0100u * i, "address");
        CHECK(other.base.end_address == 0144377u + 0100u * i, "last address");
        CHECK(other.base.ident_code == 0140440u + i, "ident");
    }
    CHECK(!nd_scsi_init(&g_card, 4, &HAL, NULL, &g_dma), "no fifth setting");
}

static void test_chip(void)
{
    uint32_t i;

    power_on();
    /* SCSI-TV adaptor test 1 writes the control register and reads it back,
     * bits 3 and 4 (which only the 5386 has) with the others. */
    for (i = 0; i < 0x20; i++)
    {
        wr(NCR(ND_NCR_CONTROL, 1), (uint16_t)i);
        CHECK(rd(NCR(ND_NCR_CONTROL, 0)) == i, "control register %02x", (unsigned)i);
    }
    wr(NCR(ND_NCR_CONTROL, 1), 0);
    /* Data turnaround: the driver's own check at start (command 013, data 376). */
    wr(NCR(ND_NCR_COMMAND, 1), 013);
    CHECK(!(rd(RSTAU) & ND_SCSI_STAT_NCR_INT), "waits for its byte");
    wr(NCR(ND_NCR_DATA, 1), 0376);
    CHECK(rd(RSTAU) & ND_SCSI_STAT_NCR_INT, "turnaround interrupts");
    /* The chip's interrupt is there already when the card is activated. */
    wr(WCONT, 5);
    CHECK(pending(), "activate with an interrupt waiting");
    CHECK(wait_interrupt(1), "taken");
    CHECK(rd(NCR(ND_NCR_INTERRUPT, 0)) == ND_NCR_INT_FUNCTION_COMPLETE, "function complete");
    CHECK(!(rd(RSTAU) & ND_SCSI_STAT_NCR_INT), "reading clears it");
    CHECK(rd(NCR(ND_NCR_DIAG_STATUS, 0)) == (0200 | (3 << 3)), "good parity");
    CHECK(rd(NCR(ND_NCR_AUX_STATUS, 0)) & ND_NCR_AUX_DATA_FULL, "the byte is back");
    CHECK(rd(NCR(ND_NCR_DATA, 0)) == 0376, "unchanged");
    wr(NCR(ND_NCR_COMMAND, 1), 0113);
    wr(NCR(ND_NCR_DATA, 1), 1);
    CHECK(rd(NCR(ND_NCR_DIAG_STATUS, 0)) == (0200 | (4 << 3)), "bad parity");
    (void)rd(NCR(ND_NCR_INTERRUPT, 0));

    /* Transfer Info without a connection, and a target's command. */
    wr(NCR(ND_NCR_COMMAND, 1), 024);
    CHECK(rd(NCR(ND_NCR_INTERRUPT, 0)) == ND_NCR_INT_INVALID_COMMAND, "transfer: invalid");
    wr(NCR(ND_NCR_COMMAND, 1), 021);
    CHECK(rd(NCR(ND_NCR_INTERRUPT, 0)) == ND_NCR_INT_INVALID_COMMAND, "send: invalid");
}

static void test_select(void)
{
    uint64_t began;
    uint64_t took;

    power_on();
    began = g_now;
    CHECK(select_drive(5, true) == ND_NCR_INT_DISCONNECTED, "nobody at 5");
    took = g_now - began;
    /* 200 x 1024 clocks of 10 MHz = 20.48 ms, and 0.1 ms to leave the bus. */
    CHECK(took >= 10803 && took <= 10803 + 53 + 10, "timeout after %u ticks", (unsigned)took);
    CHECK(!(rd(RSTAU) & ND_SCSI_STAT_BSY), "bus free after a timeout");

    CHECK(select_drive(DISC_ID, true) == ND_NCR_INT_FUNCTION_COMPLETE, "the disc answers");
    CHECK(rd(RSTAU) & ND_SCSI_STAT_BSY, "and has the bus");
    CHECK(go(0) == ND_NCR_INT_BUS_SERVICE && g_phase == ND_SCSI_MSG_OUT, "wants the message");

    /* A bus reset in the middle: RST may come and go between two ticks. */
    wr(WCONT, ND_SCSI_CTRL_BUS_RESET);
    CHECK(!(rd(RSTAU) & (ND_SCSI_STAT_BSY | ND_SCSI_STAT_REQ)), "RST clears the lines at once");
    wr(WCONT, 0);
    round_of_work();
    CHECK(g_disc.target.state == ND_SCSI_T_FREE, "the disc has let go");
    CHECK(rd(NCR(ND_NCR_INTERRUPT, 0)) == ND_NCR_INT_DISCONNECTED, "the chip has seen it");

    /* Without ATN there is no message, straight to the command. */
    CHECK(select_drive(DISC_ID, false) == ND_NCR_INT_FUNCTION_COMPLETE, "without ATN");
    CHECK(go(0) == ND_NCR_INT_BUS_SERVICE && g_phase == ND_SCSI_COMMAND, "wants the command");
    wr(WCONT, ND_SCSI_CTRL_BUS_RESET);
    wr(WCONT, ND_SCSI_CTRL_CLEAR);
    round_of_work();

    /* Counter 0 waits for ever; Pause gets out of it. */
    wr(NCR(ND_NCR_DEST_ID, 1), 5);
    set_count(0);
    wr(NCR(ND_NCR_COMMAND, 1), 010);
    began = g_now;
    while (g_now - began < 100000)
    {
        round_of_work();
    }
    CHECK(!nd_ncr5386_int(&g_card.chip), "no timeout with 0");
    wr(NCR(ND_NCR_COMMAND, 1), 2);
    began = g_now;
    while (g_now - began < 100)
    {
        round_of_work();
    }
    CHECK(rd(NCR(ND_NCR_AUX_STATUS, 0)) & ND_NCR_AUX_PAUSED, "paused");
    CHECK(rd(NCR(ND_NCR_INTERRUPT, 0)) == 0, "Pause does not interrupt");
    CHECK(!(rd(RSTAU) & ND_SCSI_STAT_BSY), "bus free");
}

static void test_answers(void)
{
    static const uint8_t inquiry[6] = {0x12, 0, 0, 0, 0x24, 0};
    static const uint8_t capacity[10] = {0x25};
    static const uint8_t ready[6] = {0};
    static const uint8_t mode[6] = {0x1A, 0, 0x3F, 0, 0xFF, 0};
    static const uint8_t bad_page[6] = {0x1A, 0, 0x08, 0, 0xFF, 0};
    static const uint8_t bad[6] = {0x1E};
    static const uint8_t other_unit[6] = {0x08, 0x20, 0, 0, 1, 0};
    result r;
    uint32_t i;
    char text[37];

    power_on();
    CHECK(sense_key() == 6, "unit attention after power on");

    r = command(DISC_ID, inquiry, 6, 0x400, 0x24);
    CHECK(r.ok && r.status == 0 && r.message == 0 && r.left == 0, "inquiry");
    CHECK(r.mar == 0x400 + 0x12, "address after 36 bytes: %x", (unsigned)r.mar);
    for (i = 0; i < 36; i++)
    {
        text[i] = (char)mem_byte(0x400, i);
    }
    text[36] = 0;
    CHECK(text[0] == 0 && text[2] == 5 && text[3] == 1 && text[4] == 52, "inquiry head");
    CHECK(strcmp(&text[8], "NDMICROP1375            B0C ") == 0, "inquiry: '%s'", &text[8]);

    /* Shorter than the program expected: the count says by how much. */
    r = command(DISC_ID, inquiry, 6, 0x400, 100);
    CHECK(r.ok && r.left == 100 - 0x24, "left %u", (unsigned)r.left);

    r = command(DISC_ID, capacity, 10, 0x400, 8);
    CHECK(r.ok && r.status == 0, "capacity");
    CHECK(g_mem[0x400] == 1 && g_mem[0x401] == 0xF91F && g_mem[0x402] == 0 &&
              g_mem[0x403] == 1024, "129311 and 1024");

    r = command(DISC_ID, ready, 6, 0, 0);
    CHECK(r.ok && r.status == 0, "test unit ready");
    g_attached = false;
    r = command(DISC_ID, ready, 6, 0, 0);
    CHECK(r.ok && r.status == 2 && sense_key() == 2, "no image: not ready");
    g_attached = true;

    r = command(DISC_ID, mode, 6, 0x400, 0xFF);
    CHECK(r.ok && r.status == 0 && r.left == 0xFF - 76, "all mode pages: %u left",
          (unsigned)r.left);
    CHECK(mem_byte(0x400, 0) == 76 && mem_byte(0x400, 12) == 1 && mem_byte(0x400, 20) == 2 &&
              mem_byte(0x400, 32) == 3 && mem_byte(0x400, 56) == 4, "rising order");
    CHECK(mem_byte(0x400, 43) == 18 && mem_byte(0x400, 61) == 8, "where DISK-MM looks");

    r = command(DISC_ID, bad_page, 6, 0x400, 0xFF);
    CHECK(r.ok && r.status == 2 && sense_key() == 5, "no page 8");
    r = command(DISC_ID, bad, 6, 0, 0);
    CHECK(r.ok && r.status == 2 && sense_key() == 5, "unknown command");
    r = command(DISC_ID, other_unit, 6, 0x400, 1024);
    /* The IDENTIFY names unit 0, and it counts, not the bits in the command. */
    CHECK(r.ok && r.status == 0, "unit from IDENTIFY");
}

static void test_blocks(void)
{
    uint8_t cdb[10] = {0x2A, 0, 0, 1, 0xF9, 0x1D, 0, 0, 3, 0};
    uint8_t read6[6] = {0x08, 0, 0, 7, 2, 0};
    result r;
    uint32_t i;
    bool same = true;

    power_on();
    for (i = 0; i < 1536; i++)
    {
        g_mem[0x2000 + i] = (uint16_t)(i * 40503u);
    }
    /* The last three blocks of the disc. */
    r = command(DISC_ID, cdb, 10, 0x2000, 3072);
    CHECK(r.ok && r.status == 0 && r.left == 0, "write 3 blocks: %d %02x %u", r.ok, r.status,
          (unsigned)r.left);
    CHECK(r.mar == 0x2000 + 1536, "address after writing: %x", (unsigned)r.mar);
    CHECK(g_io_position == 129311u * 1024u, "the last block went last");
    cdb[0] = 0x28;
    r = command(DISC_ID, cdb, 10, 0x8000, 3072);
    CHECK(r.ok && r.status == 0 && r.left == 0 && r.mar == 0x8000 + 1536, "read 3 blocks");
    for (i = 0; i < 1536; i++)
    {
        same = same && g_mem[0x8000 + i] == g_mem[0x2000 + i];
    }
    CHECK(same, "the same words come back");
    CHECK(g_mem[0x8000 + 1536] == 0 && g_mem[0x7FFF] == 0, "and nothing beside them");

    /* One block too far: refused before any data. */
    cdb[8] = 4;
    r = command(DISC_ID, cdb, 10, 0x8000, 4096);
    CHECK(r.ok && r.status == 2 && r.left == 4096 && sense_key() == 5, "behind the end");
    cdb[8] = 3;

    r = command(DISC_ID, read6, 6, 0x8000, 2048);
    CHECK(r.ok && r.status == 0 && r.left == 0, "6-byte read");

    g_read_only = true;
    cdb[0] = 0x2A;
    r = command(DISC_ID, cdb, 10, 0x2000, 3072);
    CHECK(r.ok && r.status == 2 && r.left == 3072 && sense_key() == 7, "write protected");
    g_read_only = false;
    g_io_error = true;
    r = command(DISC_ID, cdb, 10, 0x2000, 3072);
    CHECK(r.ok && r.status == 2 && sense_key() == 3, "a write that fails is told");
    cdb[0] = 0x28;
    r = command(DISC_ID, cdb, 10, 0x2000, 3072);
    CHECK(r.ok && r.status == 2 && sense_key() == 3, "a read that fails is told");
    g_io_error = false;
}

/** VERIFY, alone and with data to compare (SCSI-TV device test 14). */
static void test_verify(void)
{
    static const uint8_t request[6] = {0x03, 0, 0, 0, 0xFF, 0};
    uint8_t cdb[10] = {0x2A, 0, 0, 0, 1, 0x20, 0, 0, 2, 0};
    result r;
    uint32_t i;

    power_on();
    for (i = 0; i < 1024; i++)
    {
        g_mem[0x2000 + i] = (uint16_t)(i * 40503u);
    }
    r = command(DISC_ID, cdb, 10, 0x2000, 2048);
    CHECK(r.ok && r.status == 0, "two blocks written");

    cdb[0] = 0x2F;
    cdb[1] = 0x02;
    r = command(DISC_ID, cdb, 10, 0x2000, 2048);
    CHECK(r.ok && r.status == 0 && r.left == 0, "the same data: %d %02x %u", r.ok, r.status,
          (unsigned)r.left);
    g_mem[0x2000 + 1023] ^= 1u;         /* the very last byte */
    r = command(DISC_ID, cdb, 10, 0x2000, 2048);
    CHECK(r.ok && r.status == 2, "one bit differs");
    r = command(DISC_ID, request, 6, 0x800, 255);
    CHECK(r.ok && r.status == 0 && r.left == 255 - 18, "all 18 sense bytes: %u",
          (unsigned)r.left);
    CHECK(mem_byte(0x800, 0) == 0xF0 && mem_byte(0x800, 2) == 0x0E, "miscompare");
    CHECK(mem_byte(0x800, 5) == 0x01 && mem_byte(0x800, 6) == 0x21, "in the second block");
    CHECK(mem_byte(0x800, 7) == 10 && mem_byte(0x800, 12) == 0x1D, "code 1D");
    g_mem[0x2000 + 1023] ^= 1u;
    r = command(DISC_ID, cdb, 10, 0x2000, 2048);
    CHECK(r.ok && r.status == 0, "the disc was not changed");

    /* Without data: the drive reads the blocks itself. */
    cdb[1] = 0;
    g_io_position = 0;
    r = command(DISC_ID, cdb, 10, 0x2000, 0);
    CHECK(r.ok && r.status == 0 && g_io_position == 0x121u * 1024u, "both blocks were read");
    g_io_error = true;
    r = command(DISC_ID, cdb, 10, 0x2000, 0);
    CHECK(r.ok && r.status == 2, "a bad block is found");
    g_io_error = false;
    r = command(DISC_ID, request, 6, 0x800, 18);
    CHECK(r.ok && r.left == 0 && mem_byte(0x800, 0) == 0xF0 && mem_byte(0x800, 2) == 3 &&
              mem_byte(0x800, 6) == 0x20, "and named: %02x %02x %02x", mem_byte(0x800, 0),
          mem_byte(0x800, 2), mem_byte(0x800, 6));
    cdb[3] = 1;
    cdb[4] = 0xF9;                      /* 1F920 = one behind the last block */
    r = command(DISC_ID, cdb, 10, 0x2000, 0);
    CHECK(r.ok && r.status == 2 && sense_key() == 5, "behind the end");
}

/** REASSIGN BLOCKS, as DISK-MM's REASSIGN sends it. */
static void test_reassign(void)
{
    static const uint8_t cdb[6] = {0x07, 0, 0, 0, 0, 0};
    result r;

    power_on();
    g_mem[0x2000] = 0;
    g_mem[0x2001] = 8;                  /* two block numbers */
    g_mem[0x2002] = 0;
    g_mem[0x2003] = 500;
    g_mem[0x2004] = 1;
    g_mem[0x2005] = 0xF91F;             /* the last block */
    g_image[500 % KEPT_BLOCKS * 1024u] = 0x5A;
    r = command(DISC_ID, cdb, 6, 0x2000, 12);
    CHECK(r.ok && r.status == 0 && r.left == 0, "two blocks: %d %02x %u", r.ok, r.status,
          (unsigned)r.left);
    CHECK(g_image[500 % KEPT_BLOCKS * 1024u] == 0x5A, "the data stays");
    g_mem[0x2005] = 0xF920;
    r = command(DISC_ID, cdb, 6, 0x2000, 12);
    CHECK(r.ok && r.status == 2 && g_disc.sense[2] == 5 && g_disc.sense[6] == 0x20,
          "no such block");
    g_mem[0x2001] = 0;
    r = command(DISC_ID, cdb, 6, 0x2000, 4);
    CHECK(r.ok && r.status == 0 && r.left == 0, "none at all");
    g_mem[0x2001] = 6;
    r = command(DISC_ID, cdb, 6, 0x2000, 10);
    CHECK(r.ok && r.status == 2 && r.left == 6 && sense_key() == 5, "half a number");
    g_mem[0x2001] = 0xFFFC;
    r = command(DISC_ID, cdb, 6, 0x2000, 4);
    CHECK(r.ok && r.status == 2 && sense_key() == 5, "more than the drive takes");
    g_read_only = true;
    r = command(DISC_ID, cdb, 6, 0x2000, 4);
    CHECK(r.ok && r.status == 2 && sense_key() == 7, "write protected");
    g_read_only = false;
}

/** SCSI-TV device test 4: READ BUFFER tells the size, then patterns. */
static void test_buffer(void)
{
    uint8_t out[10] = {0x3B, 0, 0, 0, 0, 0, 0, 0x40, 0x04, 0};
    uint8_t in[10] = {0x3C, 0, 0, 0, 0, 0, 0, 0x40, 0x04, 0};
    result r;
    uint32_t i;
    bool same = true;

    power_on();
    in[7] = 0;
    r = command(DISC_ID, in, 10, 0x400, 4);
    CHECK(r.ok && r.status == 0 && g_mem[0x400] == 0 && g_mem[0x401] == 16384, "size");
    in[7] = 0x40;
    for (i = 0; i < 8194; i++)
    {
        g_mem[0x2000 + i] = (uint16_t)(0xFFFFu - i * 257u);
    }
    r = command(DISC_ID, out, 10, 0x2000, 16388);
    CHECK(r.ok && r.status == 0 && r.left == 0, "write buffer");
    r = command(DISC_ID, in, 10, 0x8000, 16388);
    CHECK(r.ok && r.status == 0 && r.left == 0, "read buffer");
    for (i = 2; i < 8194; i++)
    {
        same = same && g_mem[0x8000 + i] == g_mem[0x2000 + i];
    }
    CHECK(same, "patterns come back");
    out[8] = 5;
    r = command(DISC_ID, out, 10, 0x2000, 16389);
    CHECK(r.ok && r.status == 2 && sense_key() == 5, "too long");
    in[1] = 1;
    r = command(DISC_ID, in, 10, 0x2000, 16389);
    CHECK(r.ok && r.status == 2 && sense_key() == 5, "other modes refused");
}

/** An odd number of bytes into memory: the last one waits in the data register
 *  until the driver forces it out in test mode. */
static void test_odd_byte(void)
{
    static const uint8_t inquiry[6] = {0x12, 0, 0, 0, 9, 0};
    result r;

    power_on();
    g_mem[0x404] = 0x1234;
    wr(WRDAT, 0xAA55);
    r = command(DISC_ID, inquiry, 6, 0x400, 100);
    CHECK(r.ok && r.left == 91, "nine bytes");
    CHECK(r.mar == 0x404, "four words are in memory");
    CHECK(g_mem[0x403] == 0 && g_mem[0x404] == 0x1234, "the ninth byte is not");
    wr(WCONT, 0150);
    CHECK(rd(RLMAR) == 0x404, "gives the address before the cycle");
    round_of_work();
    round_of_work();
    wr(WCONT, 0);
    CHECK((g_mem[0x404] >> 8) == 'N', "forced out: %04x", g_mem[0x404]);
    CHECK(get_mar() == 0x405, "one word further");
}

/** TPE's and SCSI-TV's own tests of the memory cycle. */
static void test_test_mode(void)
{
    power_on();
    set_mar(0x1000);
    wr(WRDAT, 0x5AA5);
    wr(WCONT, 0150);
    round_of_work();
    CHECK(g_mem[0x1000] == 0, "the control word itself moves nothing");
    CHECK(rd(RLMAR) == 0x1000, "address");
    round_of_work();
    round_of_work();
    CHECK(g_mem[0x1000] == 0x5AA5, "word written");
    set_mar(0x1000);
    wr(WRDAT, 0);
    wr(WCONT, 050);
    (void)rd(RLMAR);
    round_of_work();
    round_of_work();
    CHECK(rd(REDAT) == 0x5AA5, "word read back");

    /* Without DMA only the address counts, over all 24 bits. */
    wr(WCONT, 010);
    set_mar(0x00FFFF);
    CHECK(rd(RLMAR) == 0xFFFF, "low part");
    CHECK(rd(RHMAR) == 1, "carry");
    set_mar(0xFFFFFF);
    (void)rd(RLMAR);
    wr(WCONT, 0);
    CHECK(get_mar() == 0, "round");
}

static void never(void *r, nd_dma_request *q)
{
    (void)r;
    (void)q;
}

/** The test mode word goes before what other controllers have queued. */
static void test_single_word_first(void)
{
    static uint16_t words[1024];
    nd_dma_request other = {0};

    power_on();
    other.dir = ND_DMA_TO_MEMORY;
    other.mem_addr = 0x9000;
    other.buffer = words;
    other.word_count = 1024;
    other.on_complete = never;
    CHECK(nd_dma_submit(&g_dma, &other), "another controller's transfer");
    nd_dma_engine_tick(&g_dma);
    nd_dma_engine_tick(&g_dma);
    nd_dma_engine_tick(&g_dma);
    g_mem[0x1000] = 0x7777;
    set_mar(0x1000);
    wr(WCONT, 050);
    (void)rd(RLMAR);
    nd_dma_engine_tick(&g_dma);
    nd_dma_engine_tick(&g_dma);
    CHECK(rd(REDAT) == 0x7777, "in front of a running transfer");
    while (!nd_dma_engine_idle(&g_dma))
    {
        nd_dma_engine_tick(&g_dma);
    }
    CHECK(other.done && !other.error && other.words_moved == 1024, "which goes on unhurt");
}

static void test_errors(void)
{
    static const uint8_t inquiry[6] = {0x12, 0, 0, 0, 0x24, 0};
    static const uint8_t read6[6] = {0x08, 0, 0, 7, 2, 0};
    result r;
    uint32_t i;

    /* Memory that does not answer: the card says so and interrupts. */
    power_on();
    g_bad_address = 0x403;
    r = command(DISC_ID, inquiry, 6, 0x400, 0x24);
    CHECK(!r.ok, "a transfer into bad memory does not end well");
    CHECK(rd(RSTAU) & ND_SCSI_STAT_ERROR, "bus error bit 4");
    CHECK(rd(RSTAU) & ND_SCSI_STAT_DMA_ERROR, "and bit 11");
    CHECK(get_mar() == 0x403, "the address is at the bad word");
    g_bad_address = 0xFFFFFFFFu;

    /* Any control word takes the error away, not only one that starts something
     * (drawing 350007 sheet 23: SLOCW~ to the clear of flip-flop 2B). */
    wr(WCONT, 0);
    CHECK(!(rd(RSTAU) & (ND_SCSI_STAT_ERROR | ND_SCSI_STAT_DMA_ERROR)), "gone with the next control word");

    /* Then what the driver does: clear, reset the bus, start again. */
    wr(WCONT, ND_SCSI_CTRL_CLEAR);
    wr(WCONT, ND_SCSI_CTRL_BUS_RESET);
    wr(WCONT, 0);
    CHECK(rd(RSTAU) == ND_SCSI_STAT_READY, "clean");
    CHECK(sense_key() == 6, "the disc tells of the reset");

    /* A bus reset while the disc waits for its image: the old block must not
     * come into the next command. */
    g_io_rounds = 50;
    for (i = 0; i < sizeof g_image; i++)
    {
        g_image[i] = (uint8_t)(i / 1024u);
    }
    CHECK(select_drive(DISC_ID, true) == ND_NCR_INT_FUNCTION_COMPLETE, "select");
    CHECK(go(0) == ND_NCR_INT_BUS_SERVICE, "message");
    wr(NCR(ND_NCR_COMMAND, 1), 0124);
    wr(NCR(ND_NCR_DATA, 1), 0200);
    CHECK(go(0) == ND_NCR_INT_BUS_SERVICE, "command");
    g_mem[CDB_AT] = 0x0800;
    g_mem[CDB_AT + 1] = 9;
    g_mem[CDB_AT + 2] = 0x0100;
    set_mar(CDB_AT);
    set_count(6);
    wr(NCR(ND_NCR_COMMAND, 1), 0224);
    wr(WCONT, 045);
    for (i = 0; i < 40; i++)
    {
        round_of_work();
    }
    CHECK(g_io_runs, "the image is being read");
    wr(WCONT, ND_SCSI_CTRL_BUS_RESET);
    wr(WCONT, ND_SCSI_CTRL_CLEAR);
    r = command(DISC_ID, read6, 6, 0x8000, 2048);
    CHECK(r.ok && r.status == 0 && r.left == 0, "the next command: %d %02x", r.ok, r.status);
    CHECK(g_mem[0x8000] == 0x0707 && g_mem[0x8000 + 512] == 0x0808, "has its own blocks");
}

/** ABORT and BUS DEVICE RESET leave the bus without status. */
static void test_messages(void)
{
    static const uint8_t message[2] = {6, 0x0C};
    uint32_t i;

    for (i = 0; i < 2; i++)
    {
        power_on();
        (void)sense_key();
        CHECK(select_drive(DISC_ID, true) == ND_NCR_INT_FUNCTION_COMPLETE, "select");
        CHECK(go(0) == ND_NCR_INT_BUS_SERVICE && g_phase == ND_SCSI_MSG_OUT, "message out");
        wr(NCR(ND_NCR_COMMAND, 1), 0124);
        wr(NCR(ND_NCR_DATA, 1), message[i]);
        CHECK(go(0) == ND_NCR_INT_DISCONNECTED, "gone from the bus");
        CHECK(g_disc.sense[2] == 6, "sense");
    }

    /* Several messages in one phase: a no operation, an extended message of
     * three bytes with an ABORT code inside, IDENTIFY for unit 1 - which does not exist. */
    {
        static const uint8_t several[7] = {8, 1, 3, 6, 6, 6, 0x81};
        power_on();
        CHECK(select_drive(DISC_ID, true) == ND_NCR_INT_FUNCTION_COMPLETE, "select");
        CHECK(go(0) == ND_NCR_INT_BUS_SERVICE && g_phase == ND_SCSI_MSG_OUT, "message out");
        for (i = 0; i < 7; i++)
        {
            g_mem[0x500 + i / 2] |= (uint16_t)((i & 1u) ? several[i] : several[i] << 8);
        }
        set_mar(0x500);
        set_count(7);
        wr(NCR(ND_NCR_COMMAND, 1), 0224);
        CHECK(go(ND_SCSI_CTRL_DMA) == ND_NCR_INT_BUS_SERVICE && g_phase == ND_SCSI_COMMAND,
              "seven bytes, then the command");
        CHECK(get_count() == 0, "all taken");
        CHECK(nd_scsi_target_lun(&g_disc.target) == 1, "unit from the last message");
    }

    /* IDENTIFY and then ABORT. */
    {
        power_on();
        CHECK(select_drive(DISC_ID, true) == ND_NCR_INT_FUNCTION_COMPLETE, "select");
        CHECK(go(0) == ND_NCR_INT_BUS_SERVICE, "message out");
        g_mem[0x500] = 0x8006;
        set_mar(0x500);
        set_count(2);
        wr(NCR(ND_NCR_COMMAND, 1), 0224);
        CHECK(go(ND_SCSI_CTRL_DMA) == ND_NCR_INT_DISCONNECTED, "aborted");
    }

    /* An ABORT raised while the disc waits for its image. */
    {
        power_on();
        g_io_rounds = 5000;
        CHECK(select_drive(DISC_ID, false) == ND_NCR_INT_FUNCTION_COMPLETE, "select");
        CHECK(go(0) == ND_NCR_INT_BUS_SERVICE && g_phase == ND_SCSI_COMMAND, "command");
        g_mem[CDB_AT] = 0x0800;
        g_mem[CDB_AT + 1] = 0;
        g_mem[CDB_AT + 2] = 0x0100;
        set_mar(CDB_AT);
        set_count(6);
        wr(NCR(ND_NCR_COMMAND, 1), 0224);
        wr(WCONT, 045);
        for (i = 0; i < 100; i++)
        {
            round_of_work();
        }
        CHECK(g_io_runs, "the image is being read");
        wr(NCR(ND_NCR_COMMAND, 1), 3);
        CHECK(go(0) == ND_NCR_INT_BUS_SERVICE && g_phase == ND_SCSI_MSG_OUT, "takes it now");
        wr(NCR(ND_NCR_COMMAND, 1), 0124);
        wr(NCR(ND_NCR_DATA, 1), 6);
        CHECK(go(0) == ND_NCR_INT_DISCONNECTED, "aborted");
        CHECK(sense_key() == 6, "the next command waits for the old block, and works");
    }
}

int main(void)
{
    test_registers();
    test_chip();
    test_select();
    test_answers();
    test_blocks();
    test_verify();
    test_reassign();
    test_buffer();
    /* The same with the words moving before the card is activated: some of them,
     * most of them, all of them. */
    for (g_before_activate = 1; g_before_activate < 20000; g_before_activate *= 3)
    {
        test_answers();
        test_blocks();
        test_verify();
        test_buffer();
    }
    g_before_activate = 0;
    test_odd_byte();
    test_test_mode();
    test_single_word_first();
    test_errors();
    test_messages();
    printf("%d checks, %d failed\n", g_checks, g_failed);
    printf("TB_RESULT: %s\n", g_failed ? "FAIL" : "PASS");
    return g_failed != 0;
}
