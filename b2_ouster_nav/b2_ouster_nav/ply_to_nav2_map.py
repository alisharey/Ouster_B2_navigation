#!/usr/bin/env python3
import argparse
import math
import os
import struct
import sys
from pathlib import Path

UNKNOWN = 205
OCCUPIED = 0
FREE = 254

PLY_TYPES = {
    "char": ("b", 1),
    "uchar": ("B", 1),
    "int8": ("b", 1),
    "uint8": ("B", 1),
    "short": ("h", 2),
    "ushort": ("H", 2),
    "int16": ("h", 2),
    "uint16": ("H", 2),
    "int": ("i", 4),
    "uint": ("I", 4),
    "int32": ("i", 4),
    "uint32": ("I", 4),
    "float": ("f", 4),
    "float32": ("f", 4),
    "double": ("d", 8),
    "float64": ("d", 8),
}


def parse_args():
    parser = argparse.ArgumentParser(
        description="Convert an Ouster SDK SLAM PLY point cloud into a Nav2 map_server PGM/YAML map."
    )
    parser.add_argument("ply", type=Path, help="Input Ouster SDK SLAM .ply map")
    parser.add_argument(
        "-o",
        "--output-dir",
        type=Path,
        default=Path("maps/nav2"),
        help="Directory for generated .pgm and .yaml files",
    )
    parser.add_argument("--map-name", default=None, help="Output map base name")
    parser.add_argument("--resolution", type=float, default=0.05, help="Map resolution in meters/cell")
    parser.add_argument("--padding", type=float, default=1.0, help="Padding around PLY bounds in meters")
    parser.add_argument("--min-z", type=float, default=-0.2, help="Minimum z used for occupied cells")
    parser.add_argument("--max-z", type=float, default=2.0, help="Maximum z used for occupied cells")
    parser.add_argument(
        "--min-points-per-cell",
        type=int,
        default=1,
        help="Minimum occupied-band points required to mark a cell occupied",
    )
    parser.add_argument(
        "--inflate-cells",
        type=int,
        default=1,
        help="Integer occupied-cell inflation radius in map cells",
    )
    parser.add_argument("--free-min-z", type=float, default=None, help="Optional floor/free band minimum z")
    parser.add_argument("--free-max-z", type=float, default=None, help="Optional floor/free band maximum z")
    parser.add_argument(
        "--min-free-points-per-cell",
        type=int,
        default=3,
        help="Minimum free-band points required to mark a non-occupied cell free",
    )
    return parser.parse_args()


def read_ply_layout(path):
    with path.open("rb") as stream:
        first = stream.readline().decode("ascii", errors="strict").strip()
        if first != "ply":
            raise ValueError(f"{path} is not a PLY file")

        fmt = None
        vertex_count = None
        properties = []
        in_vertex = False

        while True:
            raw = stream.readline()
            if not raw:
                raise ValueError("PLY header ended before end_header")
            line = raw.decode("ascii", errors="strict").strip()
            if line == "end_header":
                break
            if line.startswith("format "):
                fmt = line.split()[1]
            elif line.startswith("element "):
                parts = line.split()
                in_vertex = parts[1] == "vertex"
                if in_vertex:
                    vertex_count = int(parts[2])
            elif in_vertex and line.startswith("property "):
                parts = line.split()
                if parts[1] == "list":
                    raise ValueError("List properties in vertex records are not supported")
                properties.append((parts[1], parts[2]))

        data_offset = stream.tell()

    if fmt != "binary_little_endian":
        raise ValueError(f"Only binary_little_endian PLY is supported, got {fmt!r}")
    if vertex_count is None:
        raise ValueError("PLY file has no vertex element")

    names = [name for _, name in properties]
    for required in ("x", "y", "z"):
        if required not in names:
            raise ValueError(f"PLY vertex records do not contain {required!r}")

    struct_fields = []
    for ply_type, name in properties:
        if ply_type not in PLY_TYPES:
            raise ValueError(f"Unsupported PLY property type {ply_type!r}")
        struct_fields.append(PLY_TYPES[ply_type][0])

    record_struct = struct.Struct("<" + "".join(struct_fields))
    return vertex_count, properties, record_struct, data_offset


def iter_xyz(path, vertex_count, properties, record_struct, data_offset):
    names = [name for _, name in properties]
    x_index = names.index("x")
    y_index = names.index("y")
    z_index = names.index("z")

    with path.open("rb") as stream:
        stream.seek(data_offset)
        for _ in range(vertex_count):
            raw = stream.read(record_struct.size)
            if len(raw) != record_struct.size:
                raise ValueError("PLY ended before all vertex records were read")
            values = record_struct.unpack(raw)
            x = float(values[x_index])
            y = float(values[y_index])
            z = float(values[z_index])
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                yield x, y, z


def cell_index(x, y, origin_x, origin_y, resolution, width, height):
    ix = int(math.floor((x - origin_x) / resolution))
    iy = int(math.floor((y - origin_y) / resolution))
    if 0 <= ix < width and 0 <= iy < height:
        return ix, iy
    return None


def inflate_occupied(grid, width, height, radius):
    if radius <= 0:
        return
    occupied = [
        (index % width, index // width)
        for index, value in enumerate(grid)
        if value == OCCUPIED
    ]
    radius_sq = radius * radius
    for ix, iy in occupied:
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx * dx + dy * dy > radius_sq:
                    continue
                nx = ix + dx
                ny = iy + dy
                if 0 <= nx < width and 0 <= ny < height:
                    grid[ny * width + nx] = OCCUPIED


def write_pgm(path, grid, width, height):
    with path.open("wb") as stream:
        stream.write(f"P5\n{width} {height}\n255\n".encode("ascii"))
        for row in range(height - 1, -1, -1):
            start = row * width
            stream.write(grid[start : start + width])


def write_yaml(path, image_name, resolution, origin_x, origin_y):
    content = "\n".join(
        [
            f"image: {image_name}",
            "mode: trinary",
            f"resolution: {resolution:.8f}",
            f"origin: [{origin_x:.8f}, {origin_y:.8f}, 0.0]",
            "negate: 0",
            "occupied_thresh: 0.65",
            "free_thresh: 0.196",
            "",
        ]
    )
    path.write_text(content, encoding="ascii")


def main():
    args = parse_args()
    if args.resolution <= 0.0:
        raise SystemExit("--resolution must be positive")
    if args.min_z > args.max_z:
        raise SystemExit("--min-z must be <= --max-z")
    if args.min_points_per_cell < 1:
        raise SystemExit("--min-points-per-cell must be at least 1")
    if (args.free_min_z is None) != (args.free_max_z is None):
        raise SystemExit("--free-min-z and --free-max-z must be used together")
    if args.free_min_z is not None and args.free_min_z > args.free_max_z:
        raise SystemExit("--free-min-z must be <= --free-max-z")
    vertex_count, properties, record_struct, data_offset = read_ply_layout(args.ply)

    min_x = min_y = math.inf
    max_x = max_y = -math.inf
    valid_count = 0
    for x, y, _ in iter_xyz(
        args.ply, vertex_count, properties, record_struct, data_offset
    ):
        min_x = min(min_x, x)
        min_y = min(min_y, y)
        max_x = max(max_x, x)
        max_y = max(max_y, y)
        valid_count += 1

    if valid_count == 0:
        raise SystemExit("No finite PLY points found")

    origin_x = min_x - args.padding
    origin_y = min_y - args.padding
    width = int(math.ceil((max_x - min_x + 2.0 * args.padding) / args.resolution))
    height = int(math.ceil((max_y - min_y + 2.0 * args.padding) / args.resolution))
    if width <= 0 or height <= 0:
        raise SystemExit("Computed map has invalid dimensions")

    occupied_counts = {}
    free_counts = {} if args.free_min_z is not None else None
    for x, y, z in iter_xyz(args.ply, vertex_count, properties, record_struct, data_offset):
        cell = cell_index(x, y, origin_x, origin_y, args.resolution, width, height)
        if cell is None:
            continue
        ix, iy = cell
        key = iy * width + ix
        if args.min_z <= z <= args.max_z:
            occupied_counts[key] = occupied_counts.get(key, 0) + 1
        elif free_counts is not None and args.free_min_z <= z <= args.free_max_z:
            free_counts[key] = free_counts.get(key, 0) + 1

    grid = bytearray([UNKNOWN]) * (width * height)
    free_cells = 0
    if free_counts is not None:
        for key, count in free_counts.items():
            if count >= args.min_free_points_per_cell:
                grid[key] = FREE
                free_cells += 1

    occupied_cells = 0
    for key, count in occupied_counts.items():
        if count >= args.min_points_per_cell:
            grid[key] = OCCUPIED
            occupied_cells += 1

    inflate_occupied(grid, width, height, args.inflate_cells)
    inflated_occupied_cells = sum(1 for value in grid if value == OCCUPIED)
    final_free_cells = sum(1 for value in grid if value == FREE)

    output_dir = args.output_dir
    output_dir.mkdir(parents=True, exist_ok=True)
    map_name = args.map_name or args.ply.stem
    pgm_path = output_dir / f"{map_name}.pgm"
    yaml_path = output_dir / f"{map_name}.yaml"

    write_pgm(pgm_path, grid, width, height)
    write_yaml(yaml_path, os.path.basename(pgm_path), args.resolution, origin_x, origin_y)

    print(f"Input PLY: {args.ply}")
    print(f"Valid points: {valid_count}")
    print(f"Map size: {width} x {height} cells at {args.resolution:.3f} m/cell")
    print(f"Origin: [{origin_x:.3f}, {origin_y:.3f}, 0.0]")
    print(f"Occupied cells before inflation: {occupied_cells}")
    print(f"Occupied cells after inflation: {inflated_occupied_cells}")
    if free_counts is not None:
        print(f"Floor-derived free cells before occupied overrides: {free_cells}")
        print(f"Free cells in output map: {final_free_cells}")
    if final_free_cells == 0:
        print(
            "WARNING: output map has no free cells; Nav2 cannot plan through it. "
            "Set --free-min-z/--free-max-z.",
            file=sys.stderr,
        )
    print(f"Wrote: {pgm_path}")
    print(f"Wrote: {yaml_path}")


if __name__ == "__main__":
    main()
