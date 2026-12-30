# roland-wire-manager

A 3D-printable, tool-free wire management clamp for classic **38 mm (1.5") fluted Roland electronic drum rack tubes**.

No screws, no metal pins, no springs, no zip ties, and **no print supports** — all three parts print flat in PLA and lock tightly around the tube with a quick one-finger rotary cam lever that releases cleanly without scratching anodized rack tubing.

![38 mm Roland Drum Rack Wire Clamp Overview](docs/clip_overview.png)

## Key Features

- **3-part rotary spiral cam-claw split collar (`24 mm` tall):**
  - **Top bearing:** Full-height captive 225° C-socket (`0.22 mm` radial clearance) with an arch-over Ø9.50 mm lever barrel.
  - **Bottom hinge:** Open Ø6.0 mm hinge pin paired with a 215° wrap-under J-hook (`0.22 mm` radial clearance).
  - **3-position over-center tension:** Sculpted C² spiral detent scallops give crisp **Relaxed**, **Nominal**, and **Tight** clamping stops, with a smooth rounded thumb-pull tip for easy bare-handed release.
- **Grip tuned for fluted drum racks:** 25 inner flute ribs on the main body and 15 on the front saddle (`7.5°` pitch), plus three `45°`-beveled axial anti-slip notches.
- **Integrated spring-gate cable bay:** `20 × 28 mm` inner pocket (`R3` corners) on a `4.0 mm` solid bridge wall with a PLA spring-flap gate tapering from `1.65 mm` down to `1.52 mm` at the flex zone and thickening to a uniform `1.76 mm` flare and rounded `R0.88 mm` tip (`~2.56 mm` resting throat gap).
- **100% print-flat strength:** Every part prints upright from `Z = 0` so continuous XY perimeter loops carry all clamping, hinge, and spring-flap loads.

![Cross-Section Details](docs/clip_cross_section.png)

![Cam Lever Silhouette and Spiral Detent Detail](docs/cam_lever_detail.png)

## Repository Files

> **Quick download:** Grab ready-to-print `.3mf` files directly from the [latest GitHub Release](https://github.com/dpellerin/roland-wire-manager/releases/latest).

| File | Description |
|---|---|
| [`models/3mf/roland_wire_clamp_38mm_print_plate.3mf`](models/3mf/roland_wire_clamp_38mm_print_plate.3mf) | **Recommended print file:** all 3 parts laid flat on `Z = 0` with `10 mm` spacing |
| [`models/3mf/roland_wire_clamp_38mm_main_body.3mf`](models/3mf/roland_wire_clamp_38mm_main_body.3mf) | Part 1 only — main cradle, 225° C-socket, hinge pin, and cable bay |
| [`models/3mf/roland_wire_clamp_38mm_front_saddle.3mf`](models/3mf/roland_wire_clamp_38mm_front_saddle.3mf) | Part 2 only — front fluted saddle, wrap-under J-hook, flex neck, and catch lug |
| [`models/3mf/roland_wire_clamp_38mm_cam_lever.3mf`](models/3mf/roland_wire_clamp_38mm_cam_lever.3mf) | Part 3 only — smoothed spiral cam-claw lever and barrel |
| [`models/step/roland_wire_clamp_38mm_assembly.step`](models/step/roland_wire_clamp_38mm_assembly.step) | Full assembled 3-part CAD model (STEP) |
| [`models/step/`](models/step/) | Individual STEP solids for each part |
| [`cad/generate_clip.py`](cad/generate_clip.py) | Parametric `build123d` generator with built-in clearance and mesh verification |
| [`cad/requirements.txt`](cad/requirements.txt) | Python dependencies for regenerating models and preview diagrams |

## Print Settings

| Setting | Recommended Value | Notes |
|---|---|---|
| **Filament** | `PLA` (or `PLA+`) | Clearances and flex geometry are tuned for PLA |
| **Nozzle** | `0.4 mm` | Matches the `1.52–1.76 mm` spring-flap gate |
| **Layer Height** | `0.20 mm` (or `0.16 mm`) | `0.16 mm` gives slightly smoother bearing and detent feel |
| **Wall Generator** | `Arachne` | Keeps the tapered spring-flap gate solid with zero gaps |
| **Wall Loops / Perimeters** | `4` | Makes the flap, `2.4 mm` flex neck, and hinge/socket walls solid perimeters |
| **Top / Bottom Layers** | `4–5` (`~0.8–1.0 mm`) | Clean caps on the 24 mm faces |
| **Infill** | `20–25%` Gyroid or Cubic | Good stiffness-to-weight balance |
| **Supports** | **OFF / None** | Zero overhangs — everything extrudes cleanly from `Z = 0` |
| **Brim** | **OFF / None** | Built-in bottom chamfers resist elephant's foot without trimming near `0.22 mm` clearances (use *outer-only* brim if bed adhesion requires it) |
| **Seam Position** | `Aligned` | Avoid random seams inside the C-socket bore or on the cam barrel |
| **Orientation** | **Flat as exported (`Z = 0`)** | Do **not** rotate upright — XY perimeters are required for strength |

## Assembly & Usage

1. Slide **Part 3** (`cam_lever`) axially into **Part 1**'s top 225° C-socket.
2. Seat **Part 2**'s bottom J-hook (`front_saddle`) onto **Part 1**'s `Ø6.0 mm` hinge pin.
3. Wrap the clamp onto the 38 mm fluted tube, press cables into the side bay past the spring flap, and sweep the lever down to **Stop 1 (Relaxed)**, **Stop 2 (Nominal)**, or **Stop 3 (Tight)**. Lift the rounded thumb tip with one finger to release.

## Customizing & Regenerating CAD

To modify dimensions (for example, tube diameter or printer clearance) and rebuild all `.3mf`, `.step`, and diagram files:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r cad/requirements.txt
python3 cad/generate_clip.py
```

Key parameters at the top of [`cad/generate_clip.py`](cad/generate_clip.py):

- `TUBE_D` (`38.0` mm) — target drum rack tube outer diameter.
- `CLIP_H` (`24.0` mm) — axial clamp height along the tube.
- `CLEAR` (`0.22` mm) — radial clearance for the top C-socket barrel and bottom J-hook hinge.

Pass `--skip-previews` to export only `.3mf` and `.step` files without regenerating the images in `docs/`.

## License

This project is released under the [MIT License](LICENSE).

## Disclaimer

Roland and V-Drums are registered trademarks of Roland Corporation. This is an independent community project and is not affiliated with or endorsed by Roland Corporation.
