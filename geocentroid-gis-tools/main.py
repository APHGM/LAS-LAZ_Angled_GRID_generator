#!/usr/bin/env python3
"""
GIS Tools — RustGIS process plugin.

Commands:
  set-projection  Assign an EPSG CRS to selected layers (no coordinate rewriting).
  merge-layers    Combine all loaded vector layers; add 'source_layer' attribute.
  export-dxf      Export selected (or all) vector layers to a DXF file.
  load-basemap    Add a web tile basemap (Google, Bing, OSM, ESRI) to the map.
  panel-state     Return the panel's initial/refreshed state.
"""
import json
import os
import sys
from datetime import datetime


# ---------------------------------------------------------------------------
# EPSG tree shown in the panel
# ---------------------------------------------------------------------------
def _build_epsg_nodes():
    def leaf(epsg, label):
        return {"id": str(epsg), "label": f"{label} (EPSG:{epsg})"}

    return [
        {
            "id": "_geographic",
            "label": "Geographic",
            "children": [
                leaf(4326, "WGS 84"),
                leaf(4258, "ETRS89"),
                leaf(4283, "GDA94"),
                leaf(7844, "GDA2020"),
                leaf(4269, "NAD83"),
                leaf(4267, "NAD27"),
            ],
        },
        {
            "id": "_web",
            "label": "Web",
            "children": [
                leaf(3857, "WGS 84 / Web Mercator"),
            ],
        },
        {
            "id": "_au_gda94",
            "label": "Australia — GDA94 / MGA",
            "children": [
                leaf(28349, "Zone 49S"),
                leaf(28350, "Zone 50S"),
                leaf(28351, "Zone 51S"),
                leaf(28352, "Zone 52S"),
                leaf(28353, "Zone 53S"),
                leaf(28354, "Zone 54S"),
                leaf(28355, "Zone 55S"),
                leaf(28356, "Zone 56S"),
            ],
        },
        {
            "id": "_au_gda2020",
            "label": "Australia — GDA2020 / MGA",
            "children": [
                leaf(7849, "Zone 49S"),
                leaf(7850, "Zone 50S"),
                leaf(7851, "Zone 51S"),
                leaf(7852, "Zone 52S"),
                leaf(7853, "Zone 53S"),
                leaf(7854, "Zone 54S"),
                leaf(7855, "Zone 55S"),
                leaf(7856, "Zone 56S"),
            ],
        },
        {
            "id": "_utm_n",
            "label": "UTM — WGS84 North",
            "children": [leaf(32600 + z, f"Zone {z}N") for z in range(1, 61)],
        },
        {
            "id": "_utm_s",
            "label": "UTM — WGS84 South",
            "children": [leaf(32700 + z, f"Zone {z}S") for z in range(1, 61)],
        },
        {
            "id": "_europe",
            "label": "Europe",
            "children": [
                leaf(27700, "British National Grid"),
                leaf(2154,  "RGF93 / Lambert-93"),
                leaf(28992, "Dutch RD New"),
                leaf(25832, "ETRS89 / UTM Zone 32N"),
                leaf(25833, "ETRS89 / UTM Zone 33N"),
                leaf(3035,  "ETRS89 / LAEA Europe"),
                leaf(3034,  "ETRS89 / LCC Europe"),
            ],
        },
        {
            "id": "_namerica",
            "label": "North America",
            "children": [
                leaf(4617, "NAD83(CSRS)"),
                leaf(26917, "NAD83 / UTM Zone 17N"),
                leaf(26918, "NAD83 / UTM Zone 18N"),
                leaf(26919, "NAD83 / UTM Zone 19N"),
                leaf(32614, "WGS84 / UTM Zone 14N"),
                leaf(32615, "WGS84 / UTM Zone 15N"),
                leaf(32616, "WGS84 / UTM Zone 16N"),
                leaf(32617, "WGS84 / UTM Zone 17N"),
            ],
        },
    ]


EPSG_NODES = _build_epsg_nodes()


# ---------------------------------------------------------------------------
# Basemap catalogue
# ---------------------------------------------------------------------------
BASEMAPS = {
    "google_satellite_cn": {
        "name": "Google Satellite (CN)",
        "url": "http://www.google.cn/maps/vt?lyrs=s@189&gl=cn&x={x}&y={y}&z={z}",
        "maxZoom": 20,
    },
    "google_satellite": {
        "name": "Google Satellite",
        "url": "https://mt1.google.com/vt/lyrs=s&x={x}&y={y}&z={z}",
        "maxZoom": 20,
    },
    "google_terrain": {
        "name": "Google Terrain",
        "url": "https://mt1.google.com/vt/lyrs=t&x={x}&y={y}&z={z}",
        "maxZoom": 20,
    },
    "google_roads": {
        "name": "Google Roads",
        "url": "https://mt1.google.com/vt/lyrs=m&x={x}&y={y}&z={z}",
        "maxZoom": 20,
    },
    "google_hybrid": {
        "name": "Google Hybrid",
        "url": "https://mt1.google.com/vt/lyrs=y&x={x}&y={y}&z={z}",
        "maxZoom": 20,
    },
    "bing_aerial": {
        "name": "Bing Aerial",
        "url": "http://ecn.t3.tiles.virtualearth.net/tiles/a{q}.jpeg?g=0",
        "maxZoom": 19,
    },
    "bing_maps": {
        "name": "Bing Maps",
        "url": "http://ecn.dynamic.t0.tiles.virtualearth.net/comp/CompositionHandler/{q}?mkt=en-us",
        "maxZoom": 19,
    },
    "osm": {
        "name": "OpenStreetMap",
        "url": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
        "maxZoom": 19,
        "attribution": "© OpenStreetMap contributors",
    },
    "open_topo": {
        "name": "OpenTopoMap",
        "url": "https://tile.opentopomap.org/{z}/{x}/{y}.png",
        "maxZoom": 17,
        "attribution": "© OpenStreetMap contributors, © OpenTopoMap",
    },
    "esri_world_imagery": {
        "name": "ESRI World Imagery",
        "url": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
        "maxZoom": 19,
        "attribution": "Tiles © Esri",
    },
}

BASEMAP_NODES = [
    {
        "id": "_bm_google",
        "label": "Google",
        "children": [
            {"id": "google_satellite_cn", "label": "Satellite (CN)"},
            {"id": "google_satellite",    "label": "Satellite"},
            {"id": "google_terrain",      "label": "Terrain"},
            {"id": "google_roads",        "label": "Roads"},
            {"id": "google_hybrid",       "label": "Hybrid"},
        ],
    },
    {
        "id": "_bm_bing",
        "label": "Bing",
        "children": [
            {"id": "bing_aerial", "label": "Aerial"},
            {"id": "bing_maps",   "label": "Maps"},
        ],
    },
    {
        "id": "_bm_osm",
        "label": "OpenStreetMap",
        "children": [
            {"id": "osm",        "label": "Standard"},
            {"id": "open_topo",  "label": "Topo"},
        ],
    },
    {
        "id": "_bm_esri",
        "label": "ESRI",
        "children": [
            {"id": "esri_world_imagery", "label": "World Imagery"},
        ],
    },
]


# ---------------------------------------------------------------------------
# Transport helpers
# ---------------------------------------------------------------------------
def _call(op, params):
    """Send one request to RustGIS, return the ok value or raise."""
    print(json.dumps({"call": {"op": op, "params": params}}), flush=True)
    reply = json.loads(sys.stdin.readline())
    if "error" in reply:
        raise RuntimeError(reply["error"])
    return reply["ok"]


def _notify(text, error=False):
    p = {"text": text}
    if error:
        p["error"] = True
    _call("host.notify", p)


def _log(text):
    print(json.dumps({"log": text}), flush=True)


# ---------------------------------------------------------------------------
# Panel state builder
# ---------------------------------------------------------------------------
def _panel_state(layers=None):
    """Build the panel items answer from the current map state."""
    if layers is None:
        try:
            layers = _call("host.layers", {}) or []
        except Exception:
            layers = []

    vector_layers = [l for l in layers if not l.get("raster")]
    active = next((l for l in vector_layers if l.get("active")), None)

    if active:
        layer_text = f"{active['name']}"
        geo = active.get("geometry") or ""
        if geo:
            layer_text += f"  [{geo}]"
        features = active.get("features", 0)
        if features:
            layer_text += f"  {features} features"
    else:
        layer_text = "No active vector layer" if vector_layers else "No vector layers loaded"

    merge_text = (
        f"{len(vector_layers)} vector layer(s) will be merged"
        if vector_layers
        else "No vector layers to merge"
    )

    return {
        "panel": {
            "items": {
                "layer-info":    {"text": layer_text},
                "epsg-tree":     {"nodes": EPSG_NODES},
                "proj-status":   {"text": ""},
                "basemap-tree":  {"nodes": BASEMAP_NODES},
                "action-status": {"text": merge_text},
            }
        }
    }


# ---------------------------------------------------------------------------
# Command handlers
# ---------------------------------------------------------------------------
def handle_panel_state(req):
    return _panel_state()


def handle_set_projection(req):
    params = req.get("params") or {}
    panel = req.get("panel") or {}

    # Priority: explicit param > panel tree selection
    epsg = params.get("epsg") or params.get("crs")
    if not epsg:
        tree_val = panel.get("values", {}).get("epsg-tree")
        if tree_val and tree_val.lstrip("_").isdigit():
            epsg = tree_val

    if not epsg:
        _notify("Select an EPSG code from the panel tree, or run with {\"epsg\": 4326}.", error=True)
        return {
            "panel": {
                "items": {
                    "proj-status": {"text": "No EPSG selected."}
                }
            }
        }

    # Normalise to "EPSG:XXXX"
    epsg_str = str(epsg).strip()
    if not epsg_str.upper().startswith("EPSG:"):
        epsg_str = f"EPSG:{epsg_str}"

    # Explicit layer param (script/CLI) takes priority
    explicit_layer = params.get("layer")
    if explicit_layer:
        targets = [explicit_layer]
    else:
        # Apply to every selected layer; fall back to active layer
        all_layers = _call("host.layers", {}) or []
        selected = [l["name"] for l in all_layers if l.get("selected")]
        if not selected:
            # Nothing selected — use active layer
            active = next((l["name"] for l in all_layers if l.get("active")), None)
            if not active:
                _notify("No layer selected or active.", error=True)
                return {"panel": {"items": {"proj-status": {"text": "No layer selected."}}}}
            selected = [active]
        targets = selected

    for name in targets:
        _call("layer.defineProjection", {"layer": name, "crs": epsg_str})

    count = len(targets)
    names = ", ".join(targets) if count <= 3 else f"{count} layers"
    msg = f"Projection set to {epsg_str} on {names}"
    _notify(msg)
    _log(msg)

    return {
        "panel": {
            "items": {
                "proj-status": {"text": msg}
            }
        }
    }


# ---------------------------------------------------------------------------
# DXF helpers
# ---------------------------------------------------------------------------
def _sanitize_dxf_name(name):
    for ch in '<>/\\:;?*|,=':
        name = name.replace(ch, '_')
    return name[:255] or "layer"


def _poly_centroid(ring):
    """Signed-area centroid of a ring (list of [x, y, …] positions)."""
    n = len(ring)
    if n < 3:
        return ring[0][0], ring[0][1]
    area = cx = cy = 0.0
    for i in range(n):
        j = (i + 1) % n
        cross = ring[i][0] * ring[j][1] - ring[j][0] * ring[i][1]
        area += cross
        cx += (ring[i][0] + ring[j][0]) * cross
        cy += (ring[i][1] + ring[j][1]) * cross
    area /= 2.0
    if abs(area) < 1e-12:
        xs = [p[0] for p in ring]
        ys = [p[1] for p in ring]
        return sum(xs) / len(xs), sum(ys) / len(ys)
    return cx / (6.0 * area), cy / (6.0 * area)


def _text_height(ring):
    """5 % of the smaller bbox dimension, minimum 0.001."""
    if len(ring) < 2:
        return 1.0
    xs = [p[0] for p in ring]
    ys = [p[1] for p in ring]
    size = min(max(xs) - min(xs), max(ys) - min(ys))
    return max(size * 0.05, 0.001)


def _transform_ring(ring, transformer):
    """Reproject a ring of [lon, lat, …] positions → (x, y) in target CRS."""
    result = []
    for pt in ring:
        x, y = transformer.transform(pt[0], pt[1])
        result.append((x, y))
    return result


def handle_export_dxf(req):
    import ezdxf
    import tkinter as tk
    from tkinter import filedialog
    from pyproj import Transformer

    params = req.get("params") or {}
    panel  = req.get("panel")  or {}
    label_field = params.get("label_field")

    # ── 1. Resolve target CRS ────────────────────────────────────────────────
    epsg = params.get("epsg")
    if not epsg:
        tree_val = (panel.get("values") or {}).get("epsg-tree")
        if tree_val and str(tree_val).lstrip("_").isdigit():
            epsg = int(tree_val)
    if not epsg:
        # Fall back to the map's current display projection
        try:
            view = _call("host.view", {}) or {}
            proj = view.get("projection", "")
            if proj and ":" in proj:
                epsg = int(proj.split(":")[-1])
        except Exception:
            pass
    if not epsg:
        raise RuntimeError(
            "Select an EPSG code in the panel tree before exporting, "
            "or run with {\"epsg\": 27700}."
        )

    epsg_str = f"EPSG:{epsg}"
    _log(f"Target CRS: {epsg_str}")
    transformer = Transformer.from_crs("EPSG:4326", epsg_str, always_xy=True)

    # ── 2. Ask user where to save ────────────────────────────────────────────
    path = params.get("path")
    if not path:
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        try:
            root = tk.Tk()
            root.withdraw()
            root.wm_attributes("-topmost", True)
            path = filedialog.asksaveasfilename(
                title="Save DXF As",
                defaultextension=".dxf",
                filetypes=[("DXF files", "*.dxf"), ("All files", "*.*")],
                initialfile=f"export_{ts}.dxf",
            )
            root.destroy()
        except Exception as e:
            _log(f"tkinter dialog failed ({e}), falling back to Desktop")
            desktop = os.path.join(os.path.expanduser("~"), "Desktop")
            os.makedirs(desktop, exist_ok=True)
            path = os.path.join(desktop, f"export_{ts}.dxf")

    if not path:
        raise RuntimeError("Export cancelled.")

    # ── 3. Collect layers ────────────────────────────────────────────────────
    all_layers = _call("host.layers", {}) or []
    vector_layers = [l for l in all_layers if not l.get("raster")]
    selected = [l for l in vector_layers if l.get("selected")]
    targets  = selected if selected else vector_layers

    if not targets:
        raise RuntimeError("No vector layers to export.")

    # ── 4. Build DXF ─────────────────────────────────────────────────────────
    doc = ezdxf.new("R2010")
    doc.header["$INSUNITS"] = 6        # metres
    doc.header["$MEASUREMENT"] = 1     # metric
    msp = doc.modelspace()

    feature_count = 0
    color_cycle = [1, 2, 3, 4, 5, 6, 7]

    for idx, layer in enumerate(targets):
        layer_name = layer["name"]
        dxf_geom  = _sanitize_dxf_name(layer_name)
        dxf_label = _sanitize_dxf_name(layer_name + "_labels")
        color = color_cycle[idx % len(color_cycle)]

        if dxf_geom  not in doc.layers:
            doc.layers.add(name=dxf_geom,  color=color)
        if dxf_label not in doc.layers:
            doc.layers.add(name=dxf_label, color=color)

        _log(f"Exporting '{layer_name}' …")
        fc = _call("host.features", {"layer": layer["id"]}) or {}
        features = fc.get("features") or []

        for feat in features:
            geom   = feat.get("geometry") or {}
            gtype  = geom.get("type", "")
            coords = geom.get("coordinates", [])
            props  = feat.get("properties") or {}

            polygons = []
            if gtype == "Polygon":
                polygons = [coords]
            elif gtype == "MultiPolygon":
                polygons = coords
            else:
                continue

            for polygon in polygons:
                if not polygon:
                    continue
                outer_raw = polygon[0]

                # Reproject outer ring WGS84 → target CRS
                outer = _transform_ring(outer_raw, transformer)
                if outer:
                    msp.add_lwpolyline(outer, dxfattribs={"layer": dxf_geom, "closed": True})

                # Inner rings (holes)
                for inner_raw in polygon[1:]:
                    inner = _transform_ring(inner_raw, transformer)
                    if inner:
                        msp.add_lwpolyline(inner, dxfattribs={"layer": dxf_geom, "closed": True})

                # Label at centroid (already in target CRS)
                label_text = (
                    str(props.get(label_field, layer_name))
                    if label_field and label_field in props
                    else layer_name
                )
                cx, cy = _poly_centroid(outer)
                th = _text_height(outer)

                text = msp.add_text(
                    label_text,
                    dxfattribs={"layer": dxf_label, "height": th},
                )
                text.set_placement(
                    (cx, cy),
                    align=ezdxf.enums.TextEntityAlignment.MIDDLE_CENTER,
                )
                feature_count += 1

    doc.saveas(path)

    basename = os.path.basename(path)
    msg = f"DXF saved: {basename}  ({feature_count} polygons, {epsg_str})"
    _notify(msg)
    _log(f"Saved to {path}")

    return {"panel": {"items": {"action-status": {"text": msg}}}}


def handle_load_basemap(req):
    params = req.get("params") or {}
    panel  = req.get("panel")  or {}

    # Resolve basemap key: explicit param > panel tree selection
    bm_key = params.get("basemap")
    if not bm_key:
        tree_val = (panel.get("values") or {}).get("basemap-tree")
        if tree_val and not tree_val.startswith("_bm_"):
            bm_key = tree_val

    if not bm_key or bm_key not in BASEMAPS:
        _notify("Select a basemap from the panel tree first.", error=True)
        return {"panel": {"items": {"action-status": {"text": "No basemap selected."}}}}

    bm = BASEMAPS[bm_key]
    tile_params = {
        "url":     bm["url"],
        "name":    bm["name"],
        "maxZoom": bm.get("maxZoom", 19),
        "overlay": False,
    }
    if "attribution" in bm:
        tile_params["attribution"] = bm["attribution"]

    _call("map.addTiles", tile_params)

    msg = f"Basemap loaded: {bm['name']}"
    _notify(msg)
    _log(msg)

    return {"panel": {"items": {"action-status": {"text": msg}}}}


def handle_merge_layers(req):
    params = req.get("params") or {}
    output_name = params.get("name", "Merged")

    layers = _call("host.layers", {}) or []
    vector_layers = [l for l in layers if not l.get("raster")]

    if not vector_layers:
        raise RuntimeError("No vector layers found to merge.")

    all_features = []
    for layer in vector_layers:
        layer_name = layer["name"]
        layer_id = layer["id"]
        _log(f"Reading features from '{layer_name}' …")
        fc = _call("host.features", {"layer": layer_id})
        features = (fc or {}).get("features") or []
        for feat in features:
            props = feat.get("properties") or {}
            props["source_layer"] = layer_name
            feat["properties"] = props
            all_features.append(feat)

    if not all_features:
        raise RuntimeError("No features found across loaded layers.")

    merged_geojson = {
        "type": "FeatureCollection",
        "features": all_features,
    }

    _call("host.addLayer", {"name": output_name, "geojson": merged_geojson})

    msg = (
        f"Merged {len(all_features)} features from "
        f"{len(vector_layers)} layer(s) into '{output_name}'"
    )
    _notify(msg)
    _log(msg)

    return {
        "panel": {
            "items": {
                "action-status": {"text": msg}
            }
        }
    }


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
HANDLERS = {
    "set-projection": handle_set_projection,
    "merge-layers":   handle_merge_layers,
    "export-dxf":     handle_export_dxf,
    "load-basemap":   handle_load_basemap,
    "panel-state":    handle_panel_state,
}

req = json.loads(sys.stdin.readline()) or {}
try:
    cmd_id = req.get("id", "")
    handler = HANDLERS.get(cmd_id)
    if handler is None:
        raise RuntimeError(f"Unknown command '{cmd_id}'")
    result = handler(req)
    print(json.dumps({"ok": result}), flush=True)
except Exception as exc:
    print(json.dumps({"error": str(exc)}), flush=True)
