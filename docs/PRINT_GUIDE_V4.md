# Print Guide — Quad Wire Stripper V4 (Bambu Lab P2S, 0.4 mm Nozzle, PLA Only)

All 20 printed parts (24 total pieces across 3 plates) fit the Bambu Lab P2S 256×256 mm bed with ≥ 5 mm spacing, **zero supports**, and **PLA Basic** only.

## Plates (pre-packed 3MFs in `CAD/`)

| Plate | File | Parts | Footprint (mm) |
|---|---|---|---:|
| Plate 1 | `CAD/QuadWireStripper_Plate01_P2S_PLA_0.4_V4.3mf` | base, frame_down, frame_up, motor_plate (×2), selector_bracket, slug_tray, coupon | 237.2 × 240.0 × 19.4 |
| Plate 2 | `CAD/QuadWireStripper_Plate02_P2S_PLA_0.4_V4.3mf` | jaw_left, jaw_right, blade_cam, blade_guard, shuttle, pinch_arm (×2), lift_cam (×2), clamp_bar (×2), lid_nose, lid_rear, tie_spacer | 169.6 × 162.2 × 44.0 |
| Plate 3 | `CAD/QuadWireStripper_Plate03_P2S_PLA_0.4_V4.3mf` | link_dock, link_coupon | 206.5 × 104.0 × 30.0 |

## Slicer Settings (Bambu Studio, 0.4 mm Nozzle, PLA Basic)

- **Layer height:** 0.20 mm
- **Supports:** None (all parts oriented flat on bed; horizontal holes have clearances/teardrops; 0.2 mm sacrificial layers on downward nut pockets)
- **Walls (perimeters):** **5 walls** on structural/moving parts (`jaw_left`, `jaw_right`, `blade_cam`, `pinch_arm`, `frame_up`, `frame_down`, `motor_plate`), **4 walls** on housing/lids/guard
- **Infill:** **35% Gyroid** across all parts (V4 thickened jaw spine achieves **2.42x stiffness margin on 16 AWG even at 4–5 walls / 25% infill** — 100% solid infill is no longer required!)
- **XY Hole Compensation:** Print `P_coupon_V4.step` first! All heat-set insert holes are modeled at exact nominal OD (**M3 = 4.20 mm**, **M2 = 3.20 mm**) and pin/bolt holes at nominal hardware sizes. Tune XY hole compensation in Bambu Studio on the coupon before printing Plates 1–3.
- **Seam placement:** Aligned or Painted onto non-functional outer faces (keep seams off the blade cam perimeter and 6 mm pivot bores).
- **Bed adhesion:** Mouse ears (Painted Brim Ears) on `base` and `link_dock` corners; no part cooling for first 3 layers.
