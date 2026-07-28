# -*- coding: utf-8 -*-
"""
Automates sprinkler layout based on NFPA/ASHRAE regulations.

Supports ANY orthogonal room shape (like L-shapes, T-shapes) with a 
perfectly aligned, constraint-driven grid:
  - Sprinkler-to-sprinkler: min 1.8m, max 4.6m
  - Sprinkler-to-wall:      min 0.1m, max 1.8m

Algorithm:
  1. Extract all orthogonal walls and project them onto X and Y axes.
  2. Generate a 1D grid for each axis that satisfies ALL wall constraints.
     (Automatically inserts rows/columns for inner corners).
  3. Intersect X and Y to form a perfectly aligned 2D grid.
  4. Filter out points outside the actual room boundary.
  5. Shift any sprinklers too close to diagonal/odd walls (< 0.1m).
  6. Place sprinkler instances.
"""

__title__   = "Sprinkler\nLayout"
__author__  = "MEP Automation"

import math
from pyrevit import revit, DB, UI, forms
from Autodesk.Revit.DB import *
from Autodesk.Revit.DB.Architecture import Room
from Autodesk.Revit.DB.Mechanical import Space as MechSpace
from Autodesk.Revit.DB.Plumbing import Pipe, PipeType, PipingSystemType

doc = revit.doc
uidoc = revit.uidoc

# ─────────────────────────────────────────────
# Constants (all stored in feet for Revit API)
# ─────────────────────────────────────────────
M_TO_FT  = 3.2808399
MM_TO_FT = 0.00328084

MAX_SPRINKLER_SPACING = 4.0 * M_TO_FT   # max between sprinklers (2x)
MIN_SPRINKLER_SPACING = 1.8 * M_TO_FT   # min between sprinklers
MAX_WALL_DIST         = 2.0 * M_TO_FT   # max sprinkler-to-wall (x)
MIN_WALL_DIST         = 100 * MM_TO_FT  # min sprinkler-to-wall (10cm)
TARGET_WALL_DIST      = (MIN_WALL_DIST + MAX_WALL_DIST) / 2.0
MAX_AREA              = 12.0 * (M_TO_FT ** 2)
VOID_THRESHOLD        = 800 * MM_TO_FT  # ceiling void triggers upright


# ─────────────────────────────────────────────
# Grid Calculation (Symmetric Layout)
# ─────────────────────────────────────────────
#
# Pattern per axis:
#   wall ── x ── S ── 2x ── S ── 2x ── ... ── S ── x ── wall
#
# For n sprinklers along a dimension D:
#   D = x + (n-1)*2x + x = 2*n*x
#   Therefore  x = D / (2*n)
#
# Constraints:
#   0.1m  <=  x  <=  2.0m        (wall distance)
#   (2*x_h) * (2*x_v)  <=  12m²  (coverage area)

def compute_symmetric_grid(width_ft, height_ft, origin_x, origin_y, max_area_m2=12.0):
    """Compute a perfectly symmetric sprinkler grid.
    
    Returns (x_positions, y_positions) as absolute coordinates,
    or (None, None) if no valid layout exists.
    """
    w_m = width_ft / M_TO_FT
    h_m = height_ft / M_TO_FT
    
    # Valid range of n for each axis:  n_min <= n <= n_max
    # x = D/(2n),  0.1 <= x <= 2.0
    # n >= D/4.0,  n <= D/0.2
    nx_min = max(1, int(math.ceil(w_m / 4.0)))
    nx_max = max(1, int(math.floor(w_m / 0.2)))
    ny_min = max(1, int(math.ceil(h_m / 4.0)))
    ny_max = max(1, int(math.floor(h_m / 0.2)))
    
    # Find the combination with fewest sprinklers (start from smallest n)
    best = None
    for nx in range(nx_min, min(nx_max + 1, nx_min + 100)):
        x_h = w_m / (2.0 * nx)
        if x_h < 0.1 - 0.001 or x_h > 2.0 + 0.001:
            continue
        for ny in range(ny_min, min(ny_max + 1, ny_min + 100)):
            x_v = h_m / (2.0 * ny)
            if x_v < 0.1 - 0.001 or x_v > 2.0 + 0.001:
                continue
            # Area of rectangle formed by 4 adjacent sprinklers
            area_m2 = (2.0 * x_h) * (2.0 * x_v)
            if area_m2 > max_area_m2 + 0.001:
                continue
            total = nx * ny
            if best is None or total < best[0]:
                best = (total, nx, ny, x_h, x_v)
    
    if not best:
        return None, None
    
    _, nx, ny, x_h_m, x_v_m = best
    x_h_ft = x_h_m * M_TO_FT
    x_v_ft = x_v_m * M_TO_FT
    
    # Generate absolute positions:  origin + x, origin + x + 2x, ...
    x_positions = [origin_x + x_h_ft + i * 2.0 * x_h_ft for i in range(nx)]
    y_positions = [origin_y + x_v_ft + i * 2.0 * x_v_ft for i in range(ny)]
    
    return x_positions, y_positions


# ─────────────────────────────────────────────
# Geometry Helpers
# ─────────────────────────────────────────────

def is_point_in_spatial_element(element, pt):
    if hasattr(element, 'IsPointInRoom'):
        return element.IsPointInRoom(pt)
    elif hasattr(element, 'IsPointInSpace'):
        return element.IsPointInSpace(pt)
    return False


def point_in_polygon_2d(px, py, polygon_pts):
    """Ray-casting algorithm to test if (px, py) is inside a 2D polygon.
    polygon_pts is a list of (x, y) tuples forming a closed loop."""
    n = len(polygon_pts)
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = polygon_pts[i]
        xj, yj = polygon_pts[j]
        if ((yi > py) != (yj > py)) and (px < (xj - xi) * (py - yi) / (yj - yi) + xi):
            inside = not inside
        j = i
    return inside


def get_floor_boundary_segments(floor_elem):
    """Extract boundary segments from a Floor element's geometry.
    Returns (segments, polygon_pts, bbox) where segments is list of
    (start, end, inward) and polygon_pts is list of (x,y) for point-in-polygon."""
    segments = []
    polygon_pts = []

    geo_opts = Options()
    geo_opts.ComputeReferences = True
    geo_elem = floor_elem.get_Geometry(geo_opts)
    if not geo_elem:
        return segments, polygon_pts

    # Collect all boundary edges from the bottom face
    all_edges = []
    for geo_obj in geo_elem:
        if hasattr(geo_obj, 'GetInstanceGeometry'):
            geo_obj = geo_obj.GetInstanceGeometry()
            if not geo_obj:
                continue
            for sub in geo_obj:
                if isinstance(sub, Solid) and sub.Volume > 0:
                    for face in sub.Faces:
                        normal = face.FaceNormal
                        if abs(normal.Z + 1.0) < 0.01:  # bottom face (normal pointing down)
                            for edge_loop in face.EdgeLoops:
                                for edge in edge_loop:
                                    curve = edge.AsCurve()
                                    all_edges.append(curve)
        elif isinstance(geo_obj, Solid) and geo_obj.Volume > 0:
            for face in geo_obj.Faces:
                normal = face.FaceNormal
                if abs(normal.Z + 1.0) < 0.01:  # bottom face
                    for edge_loop in face.EdgeLoops:
                        for edge in edge_loop:
                            curve = edge.AsCurve()
                            all_edges.append(curve)

    if not all_edges:
        # Fallback: try top face
        for geo_obj in geo_elem:
            if hasattr(geo_obj, 'GetInstanceGeometry'):
                geo_obj = geo_obj.GetInstanceGeometry()
                if not geo_obj:
                    continue
                for sub in geo_obj:
                    if isinstance(sub, Solid) and sub.Volume > 0:
                        for face in sub.Faces:
                            normal = face.FaceNormal
                            if abs(normal.Z - 1.0) < 0.01:  # top face
                                for edge_loop in face.EdgeLoops:
                                    for edge in edge_loop:
                                        curve = edge.AsCurve()
                                        all_edges.append(curve)
            elif isinstance(geo_obj, Solid) and geo_obj.Volume > 0:
                for face in geo_obj.Faces:
                    normal = face.FaceNormal
                    if abs(normal.Z - 1.0) < 0.01:  # top face
                        for edge_loop in face.EdgeLoops:
                            for edge in edge_loop:
                                curve = edge.AsCurve()
                                all_edges.append(curve)

    if not all_edges:
        return segments, polygon_pts

    # Build polygon from edges
    for curve in all_edges:
        start = curve.GetEndPoint(0)
        end = curve.GetEndPoint(1)
        polygon_pts.append((start.X, start.Y))

    # Compute centroid for inward direction
    if polygon_pts:
        cx = sum(p[0] for p in polygon_pts) / len(polygon_pts)
        cy = sum(p[1] for p in polygon_pts) / len(polygon_pts)
    else:
        return segments, polygon_pts

    for curve in all_edges:
        start = curve.GetEndPoint(0)
        end = curve.GetEndPoint(1)

        mid_x = (start.X + end.X) / 2.0
        mid_y = (start.Y + end.Y) / 2.0

        dx = end.X - start.X
        dy = end.Y - start.Y
        length = math.sqrt(dx * dx + dy * dy)
        if length < 0.001:
            continue

        # Two possible perpendicular normals
        n1x, n1y = -dy / length, dx / length
        n2x, n2y = dy / length, -dx / length

        # Pick the one pointing toward centroid
        dot1 = n1x * (cx - mid_x) + n1y * (cy - mid_y)
        dot2 = n2x * (cx - mid_x) + n2y * (cy - mid_y)

        if dot1 >= dot2:
            inward = XYZ(n1x, n1y, 0)
        else:
            inward = XYZ(n2x, n2y, 0)

        segments.append((start, end, inward))

    return segments, polygon_pts


def get_inward_direction(room, start, end, z_level):
    """Robustly find the inward normal vector using IsPointInRoom."""
    mid_x = (start.X + end.X) / 2.0
    mid_y = (start.Y + end.Y) / 2.0

    dx = end.X - start.X
    dy = end.Y - start.Y
    length = math.sqrt(dx*dx + dy*dy)
    if length < 0.001:
        return None

    # Two perpendiculars
    n1x, n1y = -dy / length,  dx / length
    n2x, n2y =  dy / length, -dx / length

    probe = 300 * MM_TO_FT

    pt1 = XYZ(mid_x + n1x * probe, mid_y + n1y * probe, z_level)
    if is_point_in_spatial_element(room, pt1):
        return XYZ(n1x, n1y, 0)

    pt2 = XYZ(mid_x + n2x * probe, mid_y + n2y * probe, z_level)
    if is_point_in_spatial_element(room, pt2):
        return XYZ(n2x, n2y, 0)

    return None


def get_room_boundary_segments(room, z_level):
    """Extract boundary line segments with their inward normal."""
    segments = []
    opts = SpatialElementBoundaryOptions()
    opts.SpatialElementBoundaryLocation = SpatialElementBoundaryLocation.Finish

    boundary_loops = room.GetBoundarySegments(opts)
    if not boundary_loops:
        return segments

    for loop in boundary_loops:
        for seg in loop:
            curve = seg.GetCurve()
            start = curve.GetEndPoint(0)
            end   = curve.GetEndPoint(1)
            
            inward = get_inward_direction(room, start, end, z_level)
            if inward:
                segments.append((start, end, inward))

    return segments


def add_aligned_edge_sprinklers(final_points, x_grid, y_grid, boundary_segs, room, bbox):
    # Sort D preferences (try ideal first, then closer to wall, then further)
    D_prefs = [
        TARGET_WALL_DIST,
        TARGET_WALL_DIST + 0.3 * M_TO_FT,
        TARGET_WALL_DIST - 0.3 * M_TO_FT,
        MAX_WALL_DIST - 0.05 * M_TO_FT,
        MIN_WALL_DIST + 0.05 * M_TO_FT
    ]
    
    added_points = []
    
    for start, end, inward in boundary_segs:
        # Check intersections with Y-grid lines
        if abs(start.Y - end.Y) > 0.001:
            for py in y_grid:
                min_y = min(start.Y, end.Y)
                max_y = max(start.Y, end.Y)
                if min_y - 0.001 <= py <= max_y + 0.001:
                    t = (py - start.Y) / (end.Y - start.Y)
                    x_int = start.X + t * (end.X - start.X)
                    
                    if abs(inward.X) > 0.1:
                        for D in D_prefs:
                            x_cand = x_int + (D / inward.X)
                            
                            pt = XYZ(x_cand, py, bbox.Min.Z)
                            if not is_point_in_spatial_element(room, pt):
                                continue
                            
                            wd, _, _ = distance_to_nearest_wall(x_cand, py, boundary_segs)
                            if wd < MIN_WALL_DIST - 0.001:
                                continue
                                
                            min_p_dist = float('inf')
                            for px, p_y in final_points + added_points:
                                d = math.sqrt((x_cand - px)**2 + (py - p_y)**2)
                                if d < min_p_dist:
                                    min_p_dist = d
                                    
                            if min_p_dist >= MIN_SPRINKLER_SPACING - 0.001:
                                added_points.append((x_cand, py))
                                break

        # Check intersections with X-grid lines
        if abs(start.X - end.X) > 0.001:
            for px in x_grid:
                min_x = min(start.X, end.X)
                max_x = max(start.X, end.X)
                if min_x - 0.001 <= px <= max_x + 0.001:
                    t = (px - start.X) / (end.X - start.X)
                    y_int = start.Y + t * (end.Y - start.Y)
                    
                    if abs(inward.Y) > 0.1:
                        for D in D_prefs:
                            y_cand = y_int + (D / inward.Y)
                            
                            pt = XYZ(px, y_cand, bbox.Min.Z)
                            if not is_point_in_spatial_element(room, pt):
                                continue
                                
                            wd, _, _ = distance_to_nearest_wall(px, y_cand, boundary_segs)
                            if wd < MIN_WALL_DIST - 0.001:
                                continue
                                
                            min_p_dist = float('inf')
                            for p_x, p_y in final_points + added_points:
                                d = math.sqrt((px - p_x)**2 + (y_cand - p_y)**2)
                                if d < min_p_dist:
                                    min_p_dist = d
                                    
                            if min_p_dist >= MIN_SPRINKLER_SPACING - 0.001:
                                added_points.append((px, y_cand))
                                break
                                
    final_points.extend(added_points)


def extract_1d_walls(boundary_segs, bbox):
    """Extract all orthogonal walls to feed the 1D solver."""
    x_walls = set()
    y_walls = set()
    
    for start, end, inward in boundary_segs:
        dx = abs(end.X - start.X)
        dy = abs(end.Y - start.Y)
        
        # Identify purely vertical walls (with 0.1 ft tolerance)
        if dx < 0.1 and dy > 0.1:
            d = 1 if inward.X > 0 else -1
            x_walls.add((start.X, d))
            
        # Identify purely horizontal walls
        elif dy < 0.1 and dx > 0.1:
            d = 1 if inward.Y > 0 else -1
            y_walls.add((start.Y, d))
            
    has_x_pos = any(d == 1 for w, d in x_walls)
    has_x_neg = any(d == -1 for w, d in x_walls)
    if not has_x_pos:
        x_walls.add((bbox.Min.X, 1))
    if not has_x_neg:
        x_walls.add((bbox.Max.X, -1))
        
    has_y_pos = any(d == 1 for w, d in y_walls)
    has_y_neg = any(d == -1 for w, d in y_walls)
    if not has_y_pos:
        y_walls.add((bbox.Min.Y, 1))
    if not has_y_neg:
        y_walls.add((bbox.Max.Y, -1))
        
    return list(x_walls), list(y_walls)


def point_to_segment_distance(px, py, ax, ay, bx, by):
    """Shortest 2D distance from point to segment."""
    dx = bx - ax
    dy = by - ay
    seg_len_sq = dx * dx + dy * dy

    if seg_len_sq < 0.000001:
        dist = math.sqrt((px - ax)**2 + (py - ay)**2)
        return dist, ax, ay

    t = ((px - ax) * dx + (py - ay) * dy) / seg_len_sq
    t = max(0.0, min(1.0, t))

    cx = ax + t * dx
    cy = ay + t * dy
    dist = math.sqrt((px - cx)**2 + (py - cy)**2)
    return dist, cx, cy


def distance_to_nearest_wall(px, py, boundary_segs):
    """Shortest distance from point to any wall segment."""
    min_dist = float('inf')
    pdx, pdy = 0.0, 0.0

    for seg_start, seg_end, inward in boundary_segs:
        dist, cx, cy = point_to_segment_distance(
            px, py, seg_start.X, seg_start.Y, seg_end.X, seg_end.Y
        )
        if dist < min_dist:
            min_dist = dist
            if dist > 0.0001:
                length = math.sqrt((px - cx)**2 + (py - cy)**2)
                if length > 0.0001:
                    pdx = (px - cx) / length
                    pdy = (py - cy) / length
                else:
                    pdx = inward.X
                    pdy = inward.Y
            else:
                pdx = inward.X
                pdy = inward.Y

    return min_dist, pdx, pdy


def get_symbol_name(symbol):
    """Safely get a FamilySymbol's type name."""
    param = symbol.get_Parameter(BuiltInParameter.SYMBOL_NAME_PARAM)
    if param:
        return param.AsString()
    return str(symbol.Id)


def get_3d_view(doc):
    """Find a usable non-template 3D view for ray-tracing."""
    collector = FilteredElementCollector(doc).OfClass(View3D)
    for v in collector:
        if not v.IsTemplate:
            try:
                if not v.IsAssemblyView:
                    return v
            except:
                return v
    return None


# ─────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────

def main():
    # ── 1. SPRINKLER FAMILY SELECTION ──
    sprinklers_collector = (
        FilteredElementCollector(doc)
        .OfCategory(BuiltInCategory.OST_Sprinklers)
        .OfClass(FamilySymbol)
        .ToElements()
    )
    if not sprinklers_collector:
        forms.alert("No Sprinkler families loaded in the project.\n"
                     "Please load at least one Pendent and one Upright family.")
        return

    sprinkler_dict = {
        "{} - {}".format(s.FamilyName, get_symbol_name(s)): s
        for s in sprinklers_collector
    }

    pendent_name = forms.SelectFromList.show(
        sorted(sprinkler_dict.keys()),
        title="Select PENDENT Sprinkler Family",
        button_name="Select"
    )
    if not pendent_name:
        return
    pendent_type = sprinkler_dict[pendent_name]

    upright_name = forms.SelectFromList.show(
        sorted(sprinkler_dict.keys()),
        title="Select UPRIGHT Sprinkler Family",
        button_name="Select"
    )
    if not upright_name:
        return
    upright_type = sprinkler_dict[upright_name]

    # ── 2. SCOPE SELECTION ──
    scopes = ["Selected Rooms/Spaces", "Selected Floors", "Entire Floor (Active View)", "Entire Building"]
    selected_scope = forms.SelectFromList.show(
        scopes,
        title="Select Mapping Scope",
        button_name="Select"
    )
    if not selected_scope:
        return

    rooms = []
    floor_elements = []
    use_floor_mode = False

    if selected_scope == "Selected Floors":
        selection = revit.get_selection()
        floor_elements = [e for e in selection.elements
                          if isinstance(e, Floor)]
        if not floor_elements:
            forms.alert("No Floor elements selected.\n"
                        "Please select Floor elements and run again.")
            return
        use_floor_mode = True
    elif selected_scope == "Selected Rooms/Spaces":
        selection = revit.get_selection()
        rooms = [e for e in selection.elements if isinstance(e, SpatialElement)]
        if not rooms:
            forms.alert("No rooms or spaces selected. Please select and run again.")
            return
    elif selected_scope == "Entire Floor (Active View)":
        r_list = FilteredElementCollector(doc, doc.ActiveView.Id).OfCategory(BuiltInCategory.OST_Rooms).ToElements()
        s_list = FilteredElementCollector(doc, doc.ActiveView.Id).OfCategory(BuiltInCategory.OST_MEPSpaces).ToElements()
        rooms = list(r_list) + list(s_list)
    elif selected_scope == "Entire Building":
        r_list = FilteredElementCollector(doc).OfCategory(BuiltInCategory.OST_Rooms).ToElements()
        s_list = FilteredElementCollector(doc).OfCategory(BuiltInCategory.OST_MEPSpaces).ToElements()
        rooms = list(r_list) + list(s_list)

    if not use_floor_mode:
        rooms = [r for r in rooms if r.Area > 0]
        if not rooms:
            forms.alert("No valid rooms found in the selected scope.")
            return

    # ── 3. HEIGHT MODE ──
    height_modes = ["Auto-Detect (ceiling/slab)", "Manual Height (mm from floor)"]
    height_mode = forms.SelectFromList.show(
        height_modes,
        title="Sprinkler Height Placement",
        button_name="Select"
    )
    if not height_mode:
        return

    manual_height_ft = None
    if height_mode == "Manual Height (mm from floor)":
        height_input = forms.ask_for_string(
            prompt="Enter sprinkler height from floor in mm (e.g. 5000):",
            title="Sprinkler Height",
            default="5000"
        )
        if not height_input:
            return
        try:
            manual_height_ft = float(height_input) * MM_TO_FT
        except:
            forms.alert("Invalid height value. Please enter a number.")
            return

    # ── 4. AREA RULE ──
    area_rules = ["12 m² Maximum", "9 m² Maximum"]
    area_rule_choice = forms.SelectFromList.show(
        area_rules,
        title="Sprinkler Coverage Area Rule",
        button_name="Select"
    )
    if not area_rule_choice:
        return
        
    selected_max_area = 12.0 if "12" in area_rule_choice else 9.0

    # ── 5. PIPING SETTINGS ──
    piping_options = ["Yes - Generate Piping", "No - Sprinklers Only"]
    enable_piping_choice = forms.SelectFromList.show(
        piping_options,
        title="Generate Auto-Piping?",
        button_name="Select"
    )
    if not enable_piping_choice:
        return
    enable_piping = "Yes" in enable_piping_choice

    selected_pipe_type = None
    selected_system_type = None
    if enable_piping:
        pipe_types = FilteredElementCollector(doc).OfClass(PipeType).ToElements()
        if not pipe_types:
            forms.alert("No Pipe Types found in project.")
            return
            
        def safe_name(elem):
            try: return elem.Name
            except: 
                try: return elem.get_Parameter(BuiltInParameter.SYMBOL_NAME_PARAM).AsString()
                except: return str(elem.Id)
                
        pipe_type_dict = { safe_name(p): p for p in pipe_types }
        pt_name = forms.SelectFromList.show(
            sorted(pipe_type_dict.keys()),
            title="Select Pipe Type",
            button_name="Select"
        )
        if not pt_name:
            return
        selected_pipe_type = pipe_type_dict[pt_name]

        system_types = FilteredElementCollector(doc).OfClass(PipingSystemType).ToElements()
        if not system_types:
            forms.alert("No Piping System Types found.")
            return
        system_type_dict = { safe_name(s): s for s in system_types }
        st_name = forms.SelectFromList.show(
            sorted(system_type_dict.keys()),
            title="Select Piping System Type",
            button_name="Select"
        )
        if not st_name:
            return
        selected_system_type = system_type_dict[st_name]

    # ── 6. PROCESS ROOMS ──
    view3d = get_3d_view(doc)

    total_placed    = 0
    total_shifted   = 0
    total_removed   = 0
    rooms_processed = 0

    with revit.Transaction("Automated Sprinkler Layout"):
        if not pendent_type.IsActive:
            pendent_type.Activate()
        if not upright_type.IsActive:
            upright_type.Activate()

        # ── Build unified work list ──
        work_items = []  # list of dicts with keys: boundary_segs, bbox, level, polygon_pts, is_floor, element

        if use_floor_mode:
            for fl in floor_elements:
                bbox = fl.get_BoundingBox(None)
                if not bbox:
                    continue
                segs, poly = get_floor_boundary_segments(fl)
                if not segs:
                    continue
                # Get the level of the floor
                fl_level_id = fl.LevelId
                fl_level = doc.GetElement(fl_level_id) if fl_level_id and fl_level_id != ElementId.InvalidElementId else None
                if not fl_level:
                    # Fallback: find closest level
                    levels = FilteredElementCollector(doc).OfClass(Level).ToElements()
                    if levels:
                        fl_level = sorted(levels, key=lambda l: abs(l.Elevation - bbox.Min.Z))[0]
                work_items.append({
                    'boundary_segs': segs,
                    'bbox': bbox,
                    'level': fl_level,
                    'polygon_pts': poly,
                    'is_floor': True,
                    'element': fl
                })
        else:
            for room in rooms:
                bbox = room.get_BoundingBox(None)
                if not bbox:
                    continue
                z_level = bbox.Min.Z + 1.0
                segs = get_room_boundary_segments(room, z_level)
                work_items.append({
                    'boundary_segs': segs,
                    'bbox': bbox,
                    'level': room.Level,
                    'polygon_pts': None,
                    'is_floor': False,
                    'element': room
                })

        for item in work_items:
            bbox = item['bbox']
            boundary_segs = item['boundary_segs']
            level = item['level']
            poly = item['polygon_pts']
            is_floor = item['is_floor']
            element = item['element']

            if not boundary_segs:
                continue

            # ── Symmetric Grid (wall→x→S→2x→S→...→S→x→wall) ──
            width_ft  = bbox.Max.X - bbox.Min.X
            height_ft = bbox.Max.Y - bbox.Min.Y
            x_grid_abs, y_grid_abs = compute_symmetric_grid(
                width_ft, height_ft, bbox.Min.X, bbox.Min.Y, selected_max_area
            )

            if not x_grid_abs or not y_grid_abs:
                continue

            # ── Detect ceiling and void height ──
            has_ceiling = False
            ceiling_z   = bbox.Max.Z
            floor_z     = bbox.Max.Z
            place_pendent = False
            place_upright = False

            if manual_height_ft is not None:
                # Manual mode: place at fixed height from the level/floor
                # Upright sprinklers have a built-in offset of - (1.0 / 12.0), so we add it here to compensate
                floor_z = bbox.Min.Z + manual_height_ft + (1.0 / 12.0)
                ceiling_z = floor_z
                place_upright = True
            else:
                # Auto-detect mode
                if view3d:
                    center = XYZ(
                        (bbox.Min.X + bbox.Max.X) / 2.0,
                        (bbox.Min.Y + bbox.Max.Y) / 2.0,
                        bbox.Min.Z + 1.0,
                    )
                    try:
                        intersector = ReferenceIntersector(view3d)
                        intersector.TargetType = FindReferenceTarget.Element

                        refs = intersector.Find(center, XYZ.BasisZ)
                        sorted_refs = sorted(
                            [r for r in refs], key=lambda r: r.Proximity
                        )

                        c_z, f_z = None, None
                        for ref_wrap in sorted_refs:
                            ref  = ref_wrap.GetReference()
                            elem = doc.GetElement(ref.ElementId)
                            if not elem or not elem.Category:
                                continue
                            cat_id = elem.Category.Id.IntegerValue
                            if (cat_id == int(BuiltInCategory.OST_Ceilings)
                                    and c_z is None):
                                c_z = ref.GlobalPoint.Z
                            elif (cat_id in [int(BuiltInCategory.OST_Floors),
                                             int(BuiltInCategory.OST_Roofs)]
                                  and f_z is None):
                                f_z = ref.GlobalPoint.Z

                        if c_z is not None:
                            has_ceiling = True
                            ceiling_z = c_z
                        if f_z is not None:
                            floor_z = f_z
                    except:
                        pass

                void_height = floor_z - ceiling_z if has_ceiling else 0.0

                # ── Determine sprinkler types ──
                if not has_ceiling:
                    place_upright = True
                else:
                    if void_height > VOID_THRESHOLD:
                        place_pendent = True
                        place_upright = True
                    else:
                        place_pendent = True

            # ── Construct 2D Grid & Filter ──
            final_points = []
            
            for px in x_grid_abs:
                for py in y_grid_abs:
                    # Check if point is inside the boundary
                    if is_floor:
                        if not point_in_polygon_2d(px, py, poly):
                            total_removed += 1
                            continue
                    else:
                        check_pt = XYZ(px, py, bbox.Min.Z)
                        if not is_point_in_spatial_element(element, check_pt):
                            total_removed += 1
                            continue
                        
                    # Check distance to ANY wall (including diagonals)
                    wd, pdx, pdy = distance_to_nearest_wall(px, py, boundary_segs)
                    
                    if wd < MIN_WALL_DIST:
                        # Shift inward safely
                        push = MIN_WALL_DIST - wd + (1 * MM_TO_FT)
                        new_x = px + pdx * push
                        new_y = py + pdy * push
                        if is_floor:
                            if point_in_polygon_2d(new_x, new_y, poly):
                                final_points.append((new_x, new_y))
                                total_shifted += 1
                            else:
                                total_removed += 1
                        else:
                            if is_point_in_spatial_element(element, XYZ(new_x, new_y, bbox.Min.Z)):
                                final_points.append((new_x, new_y))
                                total_shifted += 1
                            else:
                                total_removed += 1
                    else:
                        final_points.append((px, py))

            # ── Fill gaps near slanted/diagonal walls (skip for floor mode) ──
            if not is_floor:
                add_aligned_edge_sprinklers(final_points, x_grid_abs, y_grid_abs, boundary_segs, element, bbox)

            # ── Place sprinklers & Piping ──
            room_sprinklers = []
            for px, py in final_points:
                if place_pendent:
                    doc.Create.NewFamilyInstance(
                        XYZ(px, py, ceiling_z), pendent_type, level,
                        Structure.StructuralType.NonStructural
                    )
                    total_placed += 1
                    room_sprinklers.append({'x': px, 'y': py, 'z': ceiling_z})

                if place_upright:
                    upright_z = floor_z - (1.0 / 12.0)
                    doc.Create.NewFamilyInstance(
                        XYZ(px, py, upright_z), upright_type, level,
                        Structure.StructuralType.NonStructural
                    )
                    total_placed += 1
                    room_sprinklers.append({'x': px, 'y': py, 'z': upright_z})

            # ── Generate Auto-Piping ──
            if enable_piping and selected_pipe_type and selected_system_type and room_sprinklers:
                pipe_offset = 3.8 * M_TO_FT
                
                y_groups = {}
                for sp in room_sprinklers:
                    y_key = round(sp['y'], 1)
                    if y_key not in y_groups:
                        y_groups[y_key] = []
                    y_groups[y_key].append(sp)

                branch_ys = sorted(y_groups.keys())
                branch_xs = set()

                for y_key in branch_ys:
                    sps = sorted(y_groups[y_key], key=lambda s: s['x'])
                    if not sps: continue

                    branch_z = sps[0]['z'] + pipe_offset
                    start_sp = sps[0]
                    end_sp = sps[-1]
                    branch_xs.add(start_sp['x'])
                    branch_xs.add(end_sp['x'])

                    for sp in sps:
                        try:
                            drop = Pipe.Create(doc, selected_system_type.Id, selected_pipe_type.Id, level.Id, XYZ(sp['x'], sp['y'], sp['z']), XYZ(sp['x'], sp['y'], branch_z))
                            drop.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).Set(25.0 * MM_TO_FT)
                        except: pass

                    if start_sp['x'] != end_sp['x']:
                        try:
                            row_y = start_sp['y']
                            branch = Pipe.Create(doc, selected_system_type.Id, selected_pipe_type.Id, level.Id, XYZ(start_sp['x'], row_y, branch_z), XYZ(end_sp['x'], row_y, branch_z))
                            branch.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).Set(25.0 * MM_TO_FT)
                        except: pass

                if len(branch_ys) > 1 and branch_xs:
                    all_xs = sorted(list(branch_xs))
                    mid_x = all_xs[len(all_xs)//2]
                    first_y = y_groups[branch_ys[0]][0]['y']
                    last_y = y_groups[branch_ys[-1]][0]['y']
                    main_z = room_sprinklers[0]['z'] + pipe_offset
                    
                    try:
                        main_pipe = Pipe.Create(doc, selected_system_type.Id, selected_pipe_type.Id, level.Id, XYZ(mid_x, first_y, main_z), XYZ(mid_x, last_y, main_z))
                        main_pipe.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).Set(40.0 * MM_TO_FT)
                    except: pass

            rooms_processed += 1

    forms.alert(
        "Sprinkler layout completed!\n\n"
        "Rooms/Floors processed: {}\n"
        "Sprinklers placed: {}\n"
        "Sprinklers shifted (wall limit): {}\n"
        "Grid points removed (outside boundary): {}\n\n"
        "Symmetric layout applied:\n"
        "  Pattern: wall-x-S-2x-S-...-S-x-wall\n"
        "  Wall distance (x): 0.1m - 1.8m\n"
        "  Sprinkler spacing (2x)\n"
        "  Coverage area (2x*2x) <= {}m2".format(
            rooms_processed, total_placed, total_shifted, total_removed, selected_max_area
        ),
        title="Sprinkler Layout"
    )


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        import traceback
        print("An error occurred:")
        traceback.print_exc()
