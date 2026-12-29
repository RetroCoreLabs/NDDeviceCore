/**************************************************************************
** ND DEVICE TRACE - event id -> name. See nd_trace.h for the design.     **
**                                                                        **
** Deliberately a plain switch and not a table indexed by id: the ids are  **
** sparse (ranged per layer), so a table would be mostly holes, and a      **
** switch lets the compiler pick its own lowering. No stdio, no state.     **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_trace.h"

const char *nd_trace_event_name(uint16_t evt)
{
    switch ((nd_trace_event)evt)
    {
    /* generic device layer */
    case ND_TRACE_IOX_READ:          return "IOX-READ";
    case ND_TRACE_IOX_WRITE:         return "IOX-WRITE";
    case ND_TRACE_IRQ:               return "IRQ";
    case ND_TRACE_IDENT:             return "IDENT";
    case ND_TRACE_RESET:             return "RESET";

    /* shared engines */
    case ND_TRACE_DMA_SUBMIT:        return "DMA-SUBMIT";
    case ND_TRACE_DMA_DONE:          return "DMA-DONE";
    case ND_TRACE_STORAGE_SUBMIT:    return "STORAGE-SUBMIT";
    case ND_TRACE_STORAGE_DONE:      return "STORAGE-DONE";

    /* floppy-DMA 3112 */
    case ND_TRACE_FLP_CONTROL:       return "FLP-CONTROL";
    case ND_TRACE_FLP_STATUS:        return "FLP-STATUS";
    case ND_TRACE_FLP_GO:            return "FLP-GO";
    case ND_TRACE_FLP_COMMAND:       return "FLP-COMMAND";
    case ND_TRACE_FLP_PHASE:         return "FLP-PHASE";
    case ND_TRACE_FLP_MARK_FULL:     return "FLP-MARK-FULL";
    case ND_TRACE_FLP_DONE:          return "FLP-DONE";
    case ND_TRACE_FLP_BOOT_ENTER:    return "FLP-BOOT-ENTER";
    case ND_TRACE_FLP_BOOT_ACTIVATE: return "FLP-BOOT-ACTIVATE";
    case ND_TRACE_FLP_BOOT_REFILL:   return "FLP-BOOT-REFILL";
    case ND_TRACE_FLP_BOOT_WORD:     return "FLP-BOOT-WORD";
    case ND_TRACE_FLP_BOOT_FAIL:     return "FLP-BOOT-FAIL";
    case ND_TRACE_FLP_BOOT_EXIT:     return "FLP-BOOT-EXIT";

    /* character devices */
    case ND_TRACE_CHAR_PUT:          return "CHAR-PUT";
    case ND_TRACE_CHAR_GET:          return "CHAR-GET";
    case ND_TRACE_SMD_FORMAT_FULL:   return "SMD-FORMAT-FULL";
    case ND_TRACE_WD_FORMAT_FULL:    return "WD-FORMAT-FULL";
    }
    return "?";
}

const char *nd_trace_reason_name(uint32_t reason)
{
    switch ((nd_trace_reason)reason)
    {
    case ND_TRACE_REASON_NO_MEDIA:  return "no-media";
    case ND_TRACE_REASON_END_MEDIA: return "end-of-media";
    case ND_TRACE_REASON_IO_ERROR:  return "io-error";
    }
    return "?";
}
