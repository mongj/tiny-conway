<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

Conway's Game of Life on a 18x18 toroidal board, drawn on a 640x480 VGA display (26x26 pixel cells).
Based on Ciro Cattuto's VGA Game of Life, reworked to fit a single GF180 tile:

- The board is stored column-major in a single 324-bit shift ring that rotates on every clock, so cells need
  no write-enable muxes and there is no second "next state" array.
- Once per generation, during vertical blanking, a 324-clock pass computes the next state. A 38-bit delay line
  of cells that just left the head of the ring holds the 3x3 neighbourhood of the cell being updated. The new
  value goes back into the tail of the ring. Rows wrap inside each column, and columns wrap through the ring.
  The two row-wrap neighbours that lie outside the delay line are read from a fixed tap on the ring and from
  two save registers, so the delay line is 2x18+2 bits rather than 4x18-1.
- The display reads an 18-bit line buffer instead of muxing the ring. On the last (blank) scanline of each
  cell row, the buffer captures the next row as its cells pass the head of the ring. On the other lines it
  rotates once per cell and the beam reads its first bit. This replaces a 324:1 mux, which was about a
  quarter of the design's area. Small counters track the beam, so neither the board size nor the cell size
  has to be a power of two.

On reset the board is seeded from a 16-bit LFSR. Its reset value was chosen so the first board keeps evolving
for several hundred generations before it settles.

Random perturbations come from a second 16-bit LFSR that leaps 10 steps per clock, so each cell's flip
decision uses its own 10 fresh random bits and is compared against `ui[7:3]`.

## How to test

Connect a TinyVGA PMOD to the output pins and a VGA monitor, set the clock to 25.175 MHz and reset.

- `ui[0]` high pauses the simulation.
- `ui[1]` high re-seeds the board with random cells on each generation.
- `ui[2]` high runs one generation per frame (60 Hz) instead of the default 10 Hz.
- `ui[7:3]` sets the perturbation rate (0-31). On each generation every cell flips with probability
  rate/1024, so 0 is plain Life and 31 flips about 10 random cells per generation. This keeps a board
  from settling without wiping it the way `ui[1]` does.

## External hardware

TinyVGA PMOD
