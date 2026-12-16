import struct
import numpy as np

def generate_utah_hfield(
    out_path: str = "utah_terrain.bin",
    nrow: int = 128,
    ncol: int = 128,
    world_half_x: float = 15.0,
    world_half_y: float = 15.0,
    max_height_m: float = 1.15,
):
    rng = np.random.default_rng(42)
    xs = np.linspace(-world_half_x, world_half_x, ncol)
    ys = np.linspace(-world_half_y, world_half_y, nrow)
    X, Y = np.meshgrid(xs, ys)

    # Multi-frequency desert ridges & washes
    z = (
        0.45 * np.sin(0.28 * X + 0.15 * Y) * np.cos(0.22 * Y)
        + 0.25 * np.sin(0.65 * X - 0.50 * Y)
        + 0.12 * np.cos(1.30 * X + 1.10 * Y)
        + rng.normal(0.0, 0.02, size=(nrow, ncol))
    )

    # Shift positive so ground level starts at 0.0, then flatten inner 4.2m radius to 0.0
    z = z - z.min()
    dist_center = np.hypot(X, Y)
    blend = np.clip((dist_center - 4.2) / 2.5, 0.0, 1.0)
    z = z * (blend ** 2)

    z_max = max(1e-6, float(z.max()))
    z_norm = (z / z_max).astype(np.float32)

    with open(out_path, "wb") as f:
        f.write(struct.pack("<ii", nrow, ncol))
        f.write(z_norm.tobytes())

    print(f"Generated {out_path} ({nrow}x{ncol}, center_z=0.00m, max_z={max_height_m:.2f}m)")

if __name__ == "__main__":
    import os, sys
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join("build", "utah_terrain.bin")
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    generate_utah_hfield(out_path=out)
