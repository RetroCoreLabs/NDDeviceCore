/**************************************************************************
** READ A PAPER TAPE - the smallest program that uses NDDeviceCore       **
**                                                                       **
** It plays the ND-100: it writes and reads the registers of the paper   **
** tape reader the way an ND-100 program does with IOX, and prints what   **
** is on the tape. The tape is a text in memory.                         **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include <stdio.h>

#include "nd_tape400.h"

/* The tape: one byte for each call, -1 at the end. */
static const char *g_next = "HELLO FROM THE TAPE\n";

static int tape_get_byte(void *ctx)
{
    (void)ctx;
    return *g_next != '\0' ? *g_next++ : -1;
}

int main(void)
{
    static const nd_bus_hal hal = {0};      /* no DMA, and no interrupt callback */
    static const nd_storage tape = {.get_byte = tape_get_byte};
    static nd_tape400 reader;               /* the library never allocates */
    nd_device *dev;

    if (!nd_tape400_init(&reader, 0, &hal, NULL, &tape))
    {
        return 1;
    }
    dev = &reader.base;                     /* IOX 400-403 (octal) */

    for (;;)
    {
        dev->vt->write(dev, 0403, 04);      /* control: read the next character */
        dev->vt->tick(dev);                 /* the device does its work here */
        if ((dev->vt->read(dev, 0402) & 010) == 0)
        {
            break;                          /* not ready: the tape is at its end */
        }
        putchar(dev->vt->read(dev, 0400));  /* the character */
    }
    return 0;
}
