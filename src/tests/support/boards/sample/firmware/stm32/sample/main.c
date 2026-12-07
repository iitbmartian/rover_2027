// Stands where a board's drivers would: it only shows that the logic builds for the chip.
#include "logic.h"

static Board board;
static volatile uint32_t milliseconds;

int main(void)
{
  board_logic_start(&board);
  for (;; ) {
    board_logic_tick(&board, milliseconds);
  }
}
