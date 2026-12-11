import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

# VGA timing (matches hvsync_generator.v)
H_DISPLAY, H_FRONT, H_SYNC, H_BACK = 640, 16, 96, 48
V_DISPLAY, V_FRONT, V_SYNC, V_BACK = 480, 10, 2, 33
H_TOTAL = H_DISPLAY + H_FRONT + H_SYNC + H_BACK
V_TOTAL = V_DISPLAY + V_FRONT + V_SYNC + V_BACK
FRAME = H_TOTAL * V_TOTAL

# Board geometry (matches project.v)
COLS, ROWS = 18, 18
CELL = 26
X0, Y0 = 86, 6


def life(board):
    """One Game of Life step on a COLS x ROWS torus (board[row][col])."""
    nxt = [[0] * COLS for _ in range(ROWS)]
    for r in range(ROWS):
        for c in range(COLS):
            n = sum(
                board[(r + dr) % ROWS][(c + dc) % COLS]
                for dr in (-1, 0, 1)
                for dc in (-1, 0, 1)
                if dr or dc
            )
            nxt[r][c] = 1 if n == 3 or (board[r][c] and n == 2) else 0
    return nxt


def fmt(board):
    return "\n".join("".join("#" if v else "." for v in row) for row in board)


class Vga:
    """Tracks the beam position (cycles since reset release) and samples pixels."""

    def __init__(self, dut):
        self.dut = dut
        self.t = 0

    async def goto(self, t):
        assert t >= self.t
        if t > self.t:
            await ClockCycles(self.dut.clk, t - self.t)
            self.t = t
        await FallingEdge(self.dut.clk)  # sample mid-cycle

    async def sample(self, frame, x, y):
        await self.goto(frame * FRAME + y * H_TOTAL + x)
        return self.dut.uo_out.value

    async def read_board(self, frame):
        board = []
        for r in range(ROWS):
            y = Y0 + r * CELL + CELL // 2
            row = []
            for c in range(COLS):
                x = X0 + c * CELL + CELL // 2
                v = await self.sample(frame, x, y)
                # live cell: R1=G1=1 ; dead cell: R1=G1=0 ; R0=G0=B0=1 inside the board
                assert v[4] == 1 and v[5] == 1 and v[6] == 1, f"bad board colour {v}"
                assert v[0] == v[1] and v[2] == 0, f"bad cell colour {v}"
                row.append(int(v[0]))
            board.append(row)
        return board


async def start(dut, ui=0):
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = ui
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 1)  # reset is registered inside the design
    return Vga(dut)


@cocotb.test()
async def test_sync(dut):
    vga = await start(dut)
    # hsync/vsync are registered one clock after hpos/vpos
    for x in range(H_TOTAL):
        v = await vga.sample(0, (x + 1) % H_TOTAL, 0 if x + 1 < H_TOTAL else 1)
        expected = 0 if H_DISPLAY + H_FRONT <= x < H_DISPLAY + H_FRONT + H_SYNC else 1
        assert v[7] == expected, f"hsync wrong at x={x}"
    for y in (V_DISPLAY + V_FRONT - 1, V_DISPLAY + V_FRONT, V_DISPLAY + V_FRONT + V_SYNC - 1,
              V_DISPLAY + V_FRONT + V_SYNC):
        v = await vga.sample(0, 1, y)
        expected = 0 if V_DISPLAY + V_FRONT <= y < V_DISPLAY + V_FRONT + V_SYNC else 1
        assert v[3] == expected, f"vsync wrong at y={y}"
    # outside the board area the screen is blank (only blue LSB)
    v = await vga.sample(1, 10, 10)
    assert int(v) & 0x77 == 0x40, f"border colour {v}"


@cocotb.test()
async def test_life(dut):
    vga = await start(dut, ui=0b100)  # fast mode: one generation per frame
    boards = [await vga.read_board(f) for f in range(1, 7)]
    dut._log.info("initial board:\n" + fmt(boards[0]))
    assert 10 < sum(map(sum, boards[0])) < COLS * ROWS - 10, "seed board looks degenerate"
    for i in range(1, len(boards)):
        dut._log.info(f"generation {i}:\n" + fmt(boards[i]))
        assert boards[i] == life(boards[i - 1]), f"generation {i} does not follow Life rules"


@cocotb.test()
async def test_pause_and_randomize(dut):
    vga = await start(dut, ui=0b101 | (31 << 3))  # paused, fast, max perturbation rate
    b1 = await vga.read_board(1)
    b2 = await vga.read_board(2)
    assert b1 == b2, "board changed while paused"
    dut.ui_in.value = 0b110  # running, fast, randomize
    b3 = await vga.read_board(3)
    b4 = await vga.read_board(4)
    assert b3 != b2 and b4 != b3, "randomize did not re-seed the board"
    dut.ui_in.value = 0b100
    b5 = await vga.read_board(5)
    b6 = await vga.read_board(6)
    assert b6 == life(b5)


@cocotb.test()
async def test_slow_mode(dut):
    vga = await start(dut, ui=0)  # normal speed: one generation every 6 frames
    b1 = await vga.read_board(1)
    b6 = await vga.read_board(6)
    b7 = await vga.read_board(7)
    assert b1 == b6, "board changed before 6 frames elapsed"
    assert b7 == life(b6), "slow-mode generation does not follow Life rules"


@cocotb.test()
async def test_perturb(dut):
    rate = 31  # ui[7:3]: each cell flips with probability 31/1024 per generation
    vga = await start(dut, ui=0b100 | (rate << 3))
    boards = [await vga.read_board(f) for f in range(1, 9)]
    flips = []
    for i in range(1, len(boards)):
        expect = life(boards[i - 1])
        flips.append(sum(boards[i][r][c] != expect[r][c] for r in range(ROWS) for c in range(COLS)))
    dut._log.info(f"flips per generation: {flips} (expected about {COLS * ROWS * rate / 1024:.1f})")
    assert sum(flips) > 0, "no perturbations at the maximum rate"
    assert max(flips) <= 30, "too many cells changed: perturbation is not sparse"
