/**
 * @file board.h
 * @brief Shim header — shadows the real <board.h> on Linux.
 *        On ARM this normally provides BSP-specific definitions.
 */
#ifndef __BOARD_H_SHIM__
#define __BOARD_H_SHIM__

#ifdef __linux__
/* No board-specific definitions needed on Linux */
#else
#include_next <board.h>
#endif

#endif
