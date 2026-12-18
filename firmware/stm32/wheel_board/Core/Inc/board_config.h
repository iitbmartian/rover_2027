/**
  * @file    board_config.h
  * @brief   Picks the header of one wheel: build with BOARD=fr, fl, br or bl (the Makefile sets
  *          -DBOARD_FR, -DBOARD_FL, -DBOARD_BR or -DBOARD_BL). The four headers are in boards/.
  */
#ifndef WHEEL_BOARD_SELECT_H
#define WHEEL_BOARD_SELECT_H

#if defined(BOARD_FR)
#include "../../boards/board_config_fr.h"
#elif defined(BOARD_FL)
#include "../../boards/board_config_fl.h"
#elif defined(BOARD_BR)
#include "../../boards/board_config_br.h"
#elif defined(BOARD_BL)
#include "../../boards/board_config_bl.h"
#else
#error "Build with BOARD=fr, fl, br or bl: the board header is chosen at build time"
#endif

#endif /* WHEEL_BOARD_SELECT_H */
