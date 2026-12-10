/*
 * Copyright (c) 2024 Ciro Cattuto
 * based on the VGA examples by Uri Shaked
 * and on tt07-conway-term (https://github.com/ccattuto/tt07-conway-term)
 * SPDX-License-Identifier: Apache-2.0
 *
 * Area-optimised rewrite to fit a single GF180 tile:
 *   - 20x10 toroidal board held in ONE shift ring that rotates every clock
 *     (no per-cell write-enable muxes, no second "next state" array)
 *   - the next generation is computed in a single N-clock pass; a short
 *     delay line of recently emitted (old) cells provides the 3x3 window
 *   - one N:1 mux reads the ring for display
 */

`default_nettype none

module tt_um_mongj_tiny_conway(
  input  wire [7:0] ui_in,    // Dedicated inputs
  output wire [7:0] uo_out,   // Dedicated outputs
  input  wire [7:0] uio_in,   // IOs: Input path
  output wire [7:0] uio_out,  // IOs: Output path
  output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
  input  wire       ena,      // always 1 when the design is powered, so you can ignore it
  input  wire       clk,      // clock
  input  wire       rst_n     // reset_n - low to reset
);

// ----------------- PARAMETERS -------------------------

// Board is COLS x ROWS, stored column-major: cell index = col * ROWS + row,
// so the storage stride is S = ROWS. Neither needs to be a power of two.
parameter COLS = 20, ROWS = 10;               // 20 x 10 board
parameter CELL = 32;                          // cell size in pixels (8..32)
parameter X0   = 0;                           // board origin on screen
parameter Y0   = 80;
parameter SEED = 16'h054C;                    // LFSR value at reset: picks a long-lived first board

localparam N       = COLS * ROWS;
localparam S       = ROWS;
localparam logN    = $clog2(N);
localparam logC    = $clog2(COLS);
localparam logS    = $clog2(S);
localparam F       = 2*S - 1;                 // max forward neighbour offset
localparam WLEN    = 2*F + 1;                 // window covers offsets -F..+F

localparam FRAMES_PER_GEN = 6;                // 60 Hz / 6 = 10 generations per second
localparam GEN_LINE       = 490;              // vblank line on which a generation pass runs
localparam H_MAX          = 799;              // last pixel of a line (hvsync_generator)
localparam V_MAX          = 524;              // last line of a frame

localparam [31:0] SUB_LAST_W = CELL - 1;      // last pixel of a cell
localparam [31:0] ICON_HI_W  = CELL - 4;      // icon spans pixels 3 .. CELL-4
localparam [31:0] CORN_HI_W  = CELL - 7;      // corner cut-outs are 4 pixels wide
localparam [4:0]  SUB_LAST   = SUB_LAST_W[4:0];
localparam [4:0]  ICON_HI    = ICON_HI_W[4:0];
localparam [4:0]  CORN_HI    = CORN_HI_W[4:0];

// ----------------- IO -------------------------

wire running   = ~ui_in[0];   // ui[0]: pause
wire randomize =  ui_in[1];   // ui[1]: re-seed the board on the next generation
wire fast      =  ui_in[2];   // ui[2]: one generation per frame

wire hsync, vsync, video_active;
wire [9:0] pix_x, pix_y;
wire [1:0] R, G, Bl;

// TinyVGA PMOD
assign uo_out  = {hsync, Bl[0], G[0], R[0], vsync, Bl[1], G[1], R[1]};
assign uio_out = 0;
assign uio_oe  = 0;
wire _unused_ok = &{ena, ui_in[7:3], uio_in};

wire reset = ~rst_n;

hvsync_generator hvsync_gen(
  .clk(clk),
  .reset(reset),
  .hsync(hsync),
  .vsync(vsync),
  .display_on(video_active),
  .hpos(pix_x),
  .vpos(pix_y)
);

// ----------------- BOARD STORAGE -------------------------
//
// ring[k] holds "slot" (k + t) mod N at time t; the ring rotates every clock.
// Cell c lives in slot (c + off) mod N. We track e = (t - off) mod N, so
// cell c is currently in ring[(c - e) mod N].

reg [N-1:0]    ring;
reg [WLEN-1:0] win;           // win[j] = value emitted from ring[0] j+1 clocks ago
reg [logN-1:0] e;
reg [logS-1:0] crow;          // e mod S: row of the cell at the centre of the window

wire head = ring[0];
wire ring_in;

always @(posedge clk) begin
  ring <= {ring_in, ring[N-1:1]};
  win  <= {win[WLEN-2:0], head};
end

// ----------------- GENERATION CONTROL -------------------------

reg [2:0] frame_cnt;
reg       seed;               // pending randomisation (set by reset)
reg       pass_go;            // a pass runs on the next GEN_LINE
reg       pass_rnd;           // that pass writes random cells

// The pass decision is latched one line ahead so it is stable for the whole pass.
wire arm_line  = (pix_y == GEN_LINE - 1) & (pix_x == 0);
wire gen_due   = fast | (frame_cnt == 0);
wire do_pass   = (pix_y == GEN_LINE) & pass_go;
wire in_pass   = do_pass & (pix_x < N);
wire pass_last = do_pass & (pix_x == N - 1);

// e + 1 and e + 1 - 2S, both mod N
wire [logN:0]   e_sum  = {1'b0, e} + (pass_last ? N - 2*S + 1 : 1);
wire [logN-1:0] e_next = (e_sum >= N) ? e_sum[logN-1:0] - N : e_sum[logN-1:0];

always @(posedge clk) begin
  if (reset) begin
    frame_cnt <= 0;
    seed      <= 1;
    pass_go   <= 0;
    pass_rnd  <= 0;
    e         <= 0;
    crow      <= 0;
  end else begin
    if (arm_line) begin
      pass_go  <= seed | (running & gen_due);
      pass_rnd <= seed | randomize;
      if (running)
        frame_cnt <= (frame_cnt == FRAMES_PER_GEN - 1) ? 3'd0 : frame_cnt + 3'd1;
    end
    if (pass_last)
      seed <= 0;
    // ring slot t gets the new value of the cell emitted F+1 clocks earlier,
    // so each pass moves the board forward by F+1 = 2S slots. N is a multiple
    // of S, so e mod S just counts up by one either way.
    e    <= e_next;
    crow <= (crow == S - 1) ? 0 : crow + 1'b1;
  end
end

// ----------------- RNG -------------------------

reg [15:0] lfsr;
wire rng = lfsr[0];

always @(posedge clk) begin
  if (reset)
    lfsr <= SEED;
  else
    lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
end

// ----------------- NEXT STATE (Conway rules) -------------------------
//
// During a pass the centre cell is win[F] = cell (e - 2S), so its row is
// e mod S. Cell (centre + o) is win[F - o]. Rows wrap inside each column;
// columns wrap through the ring.

wire top = (crow == 0);
wire bot = (crow == S - 1);

wire n_l  = win[F + S];
wire n_r  = win[F - S];
wire n_u  = top ? win[F - (S - 1)]     : win[F + 1];
wire n_d  = bot ? win[F + (S - 1)]     : win[F - 1];
wire n_lu = top ? win[F + S - (S - 1)] : win[F + S + 1];
wire n_ld = bot ? win[F + S + (S - 1)] : win[F + S - 1];
wire n_ru = top ? win[F - S - (S - 1)] : win[F - S + 1];
wire n_rd = bot ? win[F - S + (S - 1)] : win[F - S - 1];

wire [3:0] neighbours = {3'b0, n_l } + {3'b0, n_r } + {3'b0, n_u } + {3'b0, n_d }
                      + {3'b0, n_lu} + {3'b0, n_ld} + {3'b0, n_ru} + {3'b0, n_rd};
wire alive     = win[F];
wire next_cell = (neighbours == 3) | (alive & (neighbours == 2));

assign ring_in = in_pass ? (pass_rnd ? rng : next_cell) : head;

// ----------------- DISPLAY -------------------------
//
// CELL x CELL pixel cells, board area starts at (X0, Y0). Cell position and the
// pixel offset inside the cell come from small counters, so neither CELL nor the
// board size need be a power of two.

reg [4:0]      hsub, vsub;    // pixel offset inside the cell
reg [logC-1:0] hcol;
reg [logS-1:0] vrow;
reg [logN-1:0] cbase;         // hcol * S
reg            hin, vin;      // beam is inside the board horizontally / vertically

wire line_end = (pix_x == H_MAX);
wire v_start  = (pix_y == ((Y0 == 0) ? V_MAX : Y0 - 1));

always @(posedge clk) begin
  if (reset) begin
    hin  <= 0; hsub <= 0; hcol <= 0; cbase <= 0;
    vin  <= 0; vsub <= 0; vrow <= 0;
  end else begin
    if (pix_x == X0 - 1 || (X0 == 0 && line_end)) begin
      hin <= 1; hsub <= 0; hcol <= 0; cbase <= 0;
    end else if (hin) begin
      if (hsub == SUB_LAST) begin
        hsub <= 0;
        hcol <= hcol + 1'b1;
        cbase <= cbase + S[logN-1:0];
        if (hcol == COLS - 1) hin <= 0;
      end else
        hsub <= hsub + 1'b1;
    end

    if (line_end) begin
      if (v_start) begin
        vin <= 1; vsub <= 0; vrow <= 0;
      end else if (vin) begin
        if (vsub == SUB_LAST) begin
          vsub <= 0;
          vrow <= vrow + 1'b1;
          if (vrow == S - 1) vin <= 0;
        end else
          vsub <= vsub + 1'b1;
      end
    end
  end
end

wire [logN-1:0] cur_idx = cbase + {{(logN-logS){1'b0}}, vrow};   // cell under the beam

wire [logN:0]   pdiff = {1'b0, cur_idx} - {1'b0, e};
wire [logN-1:0] pidx  = pdiff[logN] ? pdiff[logN-1:0] + N : pdiff[logN-1:0];
wire cell_alive = ring[pidx];

// round "live cell" icon: a (CELL-6)-pixel square with 4-pixel corners cut off
wire ix_in  = (hsub >= 3) && (hsub <= ICON_HI);
wire iy_in  = (vsub >= 3) && (vsub <= ICON_HI);
wire cx     = (hsub <= 6) || (hsub >= CORN_HI);
wire cy     = (vsub <= 6) || (vsub >= CORN_HI);
wire icon_pixel = ix_in & iy_in & ~(cx & cy);

wire lit = video_active & hin & vin;
wire on  = cell_alive & icon_pixel;

assign R  = lit ? {on, 1'b1} : 2'b00;
assign G  = lit ? {on, 1'b1} : 2'b00;
assign Bl = 2'b01;

endmodule
