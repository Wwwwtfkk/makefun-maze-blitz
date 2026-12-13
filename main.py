import os
import sys

# Translate a maze row to a binary string: open cells -> '1', walls -> '0'.
_TABLE = bytes.maketrans(b".#SE", b"1011")


def solve(data):
    lines = data.split(b"\n")
    t = int(lines[0])
    idx = 1
    out = []
    for _ in range(t):
        r, c = lines[idx].split()
        idx += 1
        r = int(r)
        c = int(c)
        rows = lines[idx:idx + r]
        idx += r
        out.append(str(bfs(rows, r, c)))
    return "\n".join(out) + "\n"


def bfs(rows, r, c):
    # Build the open-cell bitmask, row-major, most significant bit first:
    # cell (row, col) is bit (r*c - 1 - (row*c + col)).
    open_mask = 0
    for row in rows:
        open_mask = (open_mask << c) | int(row.translate(_TABLE), 2)
    flat = b"".join(rows)
    n = r * c
    start = 1 << (n - 1 - flat.index(83))   # 'S'
    goal = 1 << (n - 1 - flat.index(69))    # 'E'
    if start == goal:
        return 0
    # Edge masks: cells in the first / last column.
    left_edge = 0
    right_edge = 0
    for row in range(r):
        left_edge |= 1 << (n - 1 - row * c)
        right_edge |= 1 << (n - 1 - (row * c + c - 1))
    not_left = ~left_edge
    not_right = ~right_edge

    # Bidirectional BFS; each frontier is a bitmask expanded in one step.
    seen_a = start
    seen_b = goal
    front_a = start
    front_b = goal
    dist_a = 0
    dist_b = 0
    while front_a and front_b:
        # Expand the smaller frontier.
        if front_a.bit_count() <= front_b.bit_count():
            dist_a += 1
            f = front_a
            front_a = (((f & not_right) >> 1) | ((f & not_left) << 1)
                       | (f >> c) | (f << c)) & open_mask & ~seen_a
            if front_a & seen_b:
                return dist_a + dist_b
            seen_a |= front_a
        else:
            dist_b += 1
            f = front_b
            front_b = (((f & not_right) >> 1) | ((f & not_left) << 1)
                       | (f >> c) | (f << c)) & open_mask & ~seen_b
            if front_b & seen_a:
                return dist_a + dist_b
            seen_b |= front_b
    return -1


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    if os.path.isdir(in_dir):
        names = os.listdir(in_dir)
        if names:
            name = names[0]
            with open(os.path.join(in_dir, name), "rb") as fh:
                data = fh.read()
            result = solve(data)
            os.makedirs(out_dir, exist_ok=True)
            out_name = name.rsplit(".", 1)[0] + ".out" if "." in name else name + ".out"
            with open(os.path.join(out_dir, out_name), "w") as fh:
                fh.write(result)
            return
    data = sys.stdin.buffer.read()
    if data.strip():
        sys.stdout.write(solve(data))


if __name__ == "__main__":
    main()
