# LAZ / LAS Grid Generator — v1.2

A Python GUI application for generating survey-grade grid points from LAZ/LAS point cloud files.  
Supports angle-based grids, DXF centreline chainage grids, and DXF point elevation updates.

---

## Features

| Feature | Details |
|---|---|
| **Three grid modes** | Angle-based, DXF Centreline (chainage), Update DXF Point Elevations |
| **Single file or folder** | Process one LAZ/LAS file or a full folder of tiled files |
| **DXF centreline** | Generates cross-sections perpendicular to a polyline with smooth corner handling |
| **Polyline picker** | Lists all polylines in the DXF (layer, length, vertices) for easy selection |
| **UCS transform** | Offset X/Y + rotation to align local-UCS DXF coordinates with world LAZ coordinates |
| **Classification filter** | Select specific point classes (Ground, Vegetation, etc.) per file |
| **CSV + DXF export** | Output grid points as CSV and/or DXF POINT entities |
| **Elevation update** | Read POINT entities from a DXF, assign elevations from LAZ, output XYZ CSV and/or updated DXF |
| **Standalone EXE** | PyInstaller build via `build_clean.bat` |

---

## Low-memory design (v1.1)

Earlier versions loaded every LAZ point into RAM and built one KD-tree over the
whole cloud, which needed a 64–128 GB workstation for large surveys. v1.1 streams
the cloud instead:

- The grid is generated first; the point cloud is then read in 1M-point chunks.
- Only points near a grid point are kept, and only a small per-chunk KD-tree is built.
- Tiles whose header extent is far from the grid are skipped without being read.
- Angle mode does one extra cheap pass to find the rotated extent of the points.

Peak RAM is about `grid points × 40 bytes` plus a few hundred MB, **independent of
point-cloud size** (25M points: 2.1 GB → 0.3 GB, and faster). Results match v1.0
(apart from exact equal-distance ties). Largest angle grid is still capped at 50M
points (~2 GB RAM); raise the grid size if you need less.

---

## v1.2 additions

- **Flag column** — every output CSV ends with `Flag`: `1` = elevation from the selected
  class(es), `2` = from a fallback class, `0` = no data within the search radius (Z is written as 0).
- **Fallback classes** — `process(..., fallback_classes=[...])`. Where no selected-class point is in
  range, the nearest fallback-class point is used and flagged `2`. Codes vary by client
  (e.g. road = 11, unclassified = 1), so pass what the delivery actually contains.
- **Footprint clip (angle mode)** — grid points outside the survey's data footprint are dropped.
  The footprint is built from *all* classes at 10 m cells with interior holes filled, so roads,
  buildings or water inside the survey stay in the grid as `Flag=0` points instead of being clipped.
- **DXF layers** — `GRID_POINTS` (Flag 1), `FALLBACK_Z` (Flag 2, orange), `ZERO_HEIGHT` (Flag 0, red).
- **`scan_classes.py`** — run on a new client delivery to see which class codes it contains:
  `python scan_classes.py "D:\\Deliveries\\ClientX" --per-file`

---

## Requirements

```
Python 3.8+
laspy[lazrs]
numpy
scipy
ezdxf
pillow
```

Install all:
```bash
pip install -r requirements_clean.txt
```

---

## Usage

### Run from source

```bash
python laz_grid_generator_gui_v1.2.py
```

### Build standalone EXE

```bash
build_clean.bat
```

Output: `dist\LAZ_Grid_Generator_Clean_v1.2.exe`

---

## Grid Modes

### 1. Angle-based Grid
Generates a regular grid rotated to a specified angle.  
Useful when the survey area has a known orientation.

- **Grid Size (m)** — spacing between grid points  
- **Rotation Angle (deg)** — positive = CCW, negative = CW

### 2. DXF Centreline (Chainage)
Generates cross-section points perpendicular to a road/track centreline polyline.

- Load a DXF file containing the centreline polyline  
- Pick the correct polyline from the list  
- Set chainage spacing, cross-section half-width and point spacing  
- Use **DXF Local UCS → World Transform** if the DXF was drawn in a local coordinate system

### 3. Update DXF Point Elevations
Updates Z values of POINT entities in an existing DXF using elevations from LAZ/LAS data.

- Load the DXF file containing the POINT entities  
- Select output: XYZ CSV, updated DXF, or both

---

## Output Options

- **CSV** — `X, Y, Z` (plus `Chainage, Offset` for DXF centreline mode)  
- **DXF** — grid points as POINT entities on layer `GRID_POINTS` (tick *Also export DXF* before generating)

---

## Coordinate System Notes

If the DXF centreline was drawn in a local UCS and the LAZ data is in a national/world grid, use the **DXF Local UCS → World Transform** fields:

- **Offset X / Offset Y** — translation from local origin to world coordinates  
- **UCS Rotation (deg)** — rotation of the local UCS relative to world north

The tool will warn with suggested offset values if a coordinate mismatch is detected automatically.
