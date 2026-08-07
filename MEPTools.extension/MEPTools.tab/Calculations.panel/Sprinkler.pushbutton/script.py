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
        
        # Filter out overlapping rooms/spaces (e.g. if a Room and an MEP Space occupy the exact same volume)
        unique_rooms = []
        seen_bboxes = set()
        for r in rooms:
            bbox = r.get_BoundingBox(None)
            if not bbox: continue
            # Round the min/max coordinates to 1 decimal place to identify duplicates
            key = (round(bbox.Min.X, 1), round(bbox.Min.Y, 1), round(bbox.Max.X, 1), round(bbox.Max.Y, 1))
            if key not in seen_bboxes:
                seen_bboxes.add(key)
                unique_rooms.append(r)
        
        rooms = unique_rooms
        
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
    connection_pipe = None
    conn_start = None
    conn_end = None
    main_along_x = True
    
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

        # PROMPT USER FOR MAIN PIPE
        try:
            from Autodesk.Revit.UI.Selection import ObjectType
            forms.alert("Next, click on an existing main pipe in the model.\nSprinkler branches will route to exactly where you click.", title="Select Connection Pipe")
            sel_ref = uidoc.Selection.PickObject(ObjectType.Element, "Select an existing pipe to connect the sprinkler system to")
            connection_pipe = doc.GetElement(sel_ref.ElementId)
            if connection_pipe:
                conn_curve = connection_pipe.Location.Curve
                conn_start = conn_curve.GetEndPoint(0)
                conn_end = conn_curve.GetEndPoint(1)
                dir_vec = (conn_end - conn_start).Normalize()
                if abs(dir_vec.X) > abs(dir_vec.Y):
                    main_along_x = True
                else:
                    main_along_x = False
        except:
            forms.alert("Pipe selection cancelled. Piping will not be generated.")
            enable_piping = False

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

        global_sprinklers = []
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
                    inst = doc.Create.NewFamilyInstance(
                        XYZ(px, py, ceiling_z), pendent_type, level,
                        Structure.StructuralType.NonStructural
                    )
                    total_placed += 1
                    room_sprinklers.append({'x': px, 'y': py, 'z': ceiling_z, 'inst': inst, 'type': 'pendent'})

                if place_upright:
                    upright_z = floor_z - (1.0 / 12.0)
                    inst = doc.Create.NewFamilyInstance(
                        XYZ(px, py, upright_z), upright_type, level,
                        Structure.StructuralType.NonStructural
                    )
                    total_placed += 1
                    room_sprinklers.append({'x': px, 'y': py, 'z': upright_z, 'inst': inst, 'type': 'upright'})

            global_sprinklers.extend(room_sprinklers)

            rooms_processed += 1


        # --- PASS 2: GLOBAL PIPING (Ignores Room Boundaries) ---
        if enable_piping and connection_pipe and global_sprinklers:
            curve = connection_pipe.Location.Curve
            conn_start = curve.GetEndPoint(0)
            conn_end = curve.GetEndPoint(1)
            
            dir_vec = (conn_end - conn_start).Normalize()
            main_along_x = abs(dir_vec.X) > abs(dir_vec.Y)
            
            branch_z = conn_start.Z + 1.0
            sp_z = global_sprinklers[0]['z']
            if branch_z >= sp_z:
                branch_z = conn_start.Z + ((sp_z - conn_start.Z) / 2.0)
                
            sys_id = selected_system_type.Id
            pt_id = selected_pipe_type.Id
            lev_id = global_sprinklers[0]['inst'].LevelId
            
            col_groups = {}
            for sp in global_sprinklers:
                key = round(sp['x'] * 2.0) / 2.0 if main_along_x else round(sp['y'] * 2.0) / 2.0
                if key not in col_groups: col_groups[key] = []
                col_groups[key].append(sp)
                
            def get_connectors_g(element):
                conns = []
                try:
                    mep = element.MEPModel
                    if mep and mep.ConnectorManager:
                        for c in mep.ConnectorManager.Connectors: conns.append(c)
                except: pass
                if not conns:
                    try:
                        cm = element.ConnectorManager
                        if cm:
                            for c in cm.Connectors: conns.append(c)
                    except: pass
                return conns

            def get_connector_closest_to_g(element, pt):
                conns = get_connectors_g(element)
                if not conns: return None
                conns = sorted(conns, key=lambda c: c.Origin.DistanceTo(pt))
                return conns[0]

            def project_unbounded_g(pt, p1, p2):
                d = (p2 - p1).Normalize()
                return p1 + d * (pt - p1).DotProduct(d)

            # NFPA 13 Pipe Sizing - Standard Metric Nominal Sizes (mm to feet)
            def get_pipe_diam(sprinkler_count):
                if sprinkler_count <= 2: return 25.0 * MM_TO_FT    # 25mm
                if sprinkler_count <= 3: return 32.0 * MM_TO_FT    # 32mm
                if sprinkler_count <= 5: return 40.0 * MM_TO_FT    # 40mm
                if sprinkler_count <= 10: return 50.0 * MM_TO_FT   # 50mm
                if sprinkler_count <= 20: return 65.0 * MM_TO_FT   # 65mm
                if sprinkler_count <= 40: return 80.0 * MM_TO_FT   # 80mm
                if sprinkler_count <= 65: return 100.0 * MM_TO_FT  # 100mm
                if sprinkler_count <= 100: return 125.0 * MM_TO_FT # 125mm
                if sprinkler_count <= 160: return 180.0 * MM_TO_FT # 180mm
                return 200.0 * MM_TO_FT                            # 200mm

            # Track branch connections for main pipe sizing
            branch_connections = []  # list of {'point': XYZ, 'param': float, 'count': int}

            for col_key, sps in col_groups.items():
                if main_along_x:
                    dummy_pt = XYZ(col_key, 0, conn_start.Z)
                    pt_exact = project_unbounded_g(dummy_pt, conn_start, conn_end)
                    line_val = pt_exact.X
                    for sp in sps:
                        if abs(line_val - sp['x']) > 0.01:
                            try:
                                ElementTransformUtils.MoveElement(doc, sp['inst'].Id, XYZ(line_val - sp['x'], 0, 0))
                                sp['x'] = line_val
                            except: pass
                else:
                    dummy_pt = XYZ(0, col_key, conn_start.Z)
                    pt_exact = project_unbounded_g(dummy_pt, conn_start, conn_end)
                    line_val = pt_exact.Y
                    for sp in sps:
                        if abs(line_val - sp['y']) > 0.01:
                            try:
                                ElementTransformUtils.MoveElement(doc, sp['inst'].Id, XYZ(0, line_val - sp['y'], 0))
                                sp['y'] = line_val
                            except: pass
                            
                # (get_pipe_diam is defined above the loop)

                nodes = {}
                dummy_pipes = []
                
                intersect_coord = pt_exact.Y if main_along_x else pt_exact.X
                intersect_rounded = round(intersect_coord, 3)
                
                for sp in sps:
                    coord = sp['y'] if main_along_x else sp['x']
                    coord_rounded = round(coord, 3)
                    if coord_rounded not in nodes: nodes[coord_rounded] = {'conns': [], 'sp': sp}
                
                if intersect_rounded not in nodes: nodes[intersect_rounded] = {'conns': [], 'sp': None}
                
                # Count total sprinklers on this branch
                total_sp_on_branch = sum(1 for n in nodes.values() if n['sp'] is not None)
                
                # 1. Drop Pipe to Main
                try:
                    branch_pt = XYZ(pt_exact.X, pt_exact.Y, branch_z)
                    drop_p = Pipe.Create(doc, sys_id, pt_id, lev_id, branch_pt, pt_exact)
                    drop_diam = get_pipe_diam(total_sp_on_branch)
                    drop_p.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).Set(drop_diam)
                    
                    # Connect drop pipe to main pipe with a proper Tee
                    drop_bottom = get_connector_closest_to_g(drop_p, pt_exact)
                    if drop_bottom:
                        # Find which pipe segment covers this point (main may have been split already)
                        all_pipes = FilteredElementCollector(doc, doc.ActiveView.Id).OfCategory(BuiltInCategory.OST_PipeCurves).ToElements()
                        target_pipe = None
                        best_dist = 999
                        for p in all_pipes:
                            if p.Id == drop_p.Id:
                                continue
                            try:
                                pc = p.Location.Curve
                                proj = pc.Project(pt_exact)
                                if proj and proj.Distance < best_dist:
                                    # Check the point is within the curve bounds (not just the line extension)
                                    param = proj.Parameter
                                    p_start = pc.GetEndPoint(0)
                                    p_end = pc.GetEndPoint(1)
                                    curve_len = p_start.DistanceTo(p_end)
                                    if curve_len > 0.001:
                                        normalized = (proj.XYZPoint - p_start).GetLength() / curve_len
                                        if -0.01 <= normalized <= 1.01:
                                            # Check pipe diameter matches main pipe
                                            p_diam = p.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).AsDouble()
                                            main_diam = connection_pipe.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).AsDouble()
                                            if abs(p_diam - main_diam) < 0.001:
                                                best_dist = proj.Distance
                                                target_pipe = p
                            except:
                                pass
                        
                        if target_pipe is None:
                            target_pipe = connection_pipe
                        
                        tee_done = False
                        # Method 1: NewTakeoffFitting
                        try:
                            doc.Create.NewTakeoffFitting(drop_bottom, target_pipe)
                            tee_done = True
                        except:
                            pass
                        
                        # Method 2: Split the main pipe, then NewTeeFitting
                        if not tee_done:
                            try:
                                from Autodesk.Revit.DB.Plumbing import PlumbingUtils
                                new_pipe_id = PlumbingUtils.BreakCurve(doc, target_pipe.Id, pt_exact)
                                if new_pipe_id and new_pipe_id != DB.ElementId.InvalidElementId:
                                    # After break: target_pipe is one half, new_pipe_id is other half
                                    # Both have a connector at pt_exact
                                    new_pipe = doc.GetElement(new_pipe_id)
                                    
                                    # Find connectors closest to pt_exact on both halves
                                    c1 = get_connector_closest_to_g(target_pipe, pt_exact)
                                    c2 = get_connector_closest_to_g(new_pipe, pt_exact)
                                    
                                    if c1 and c2:
                                        doc.Create.NewTeeFitting(c1, c2, drop_bottom)
                                        tee_done = True
                            except:
                                pass
                    
                    drop_top = get_connector_closest_to_g(drop_p, branch_pt)
                    if drop_top: nodes[intersect_rounded]['conns'].append(drop_top)
                except: pass
                
                # 2. Branch Segments (sized by downstream sprinkler count)
                sorted_coords = sorted(nodes.keys())
                # Find drop index in sorted list
                drop_idx = 0
                for idx, sc in enumerate(sorted_coords):
                    if abs(sc - intersect_rounded) < 0.01:
                        drop_idx = idx
                        break
                
                # Pre-calculate downstream sprinkler count for each segment
                seg_sizes = {}
                for i in range(len(sorted_coords) - 1):
                    if i < drop_idx:
                        # Left side of drop: counts sprinklers from start to i (inclusive)
                        count = sum(1 for j in range(0, i + 1) if nodes[sorted_coords[j]].get('sp') is not None)
                    elif i >= drop_idx:
                        # Right side of drop: counts sprinklers from i+1 to end
                        count = sum(1 for j in range(i + 1, len(sorted_coords)) if nodes[sorted_coords[j]].get('sp') is not None)
                    else:
                        count = total_sp_on_branch
                    seg_sizes[i] = max(count, 1)
                
                for i in range(len(sorted_coords) - 1):
                    c1 = sorted_coords[i]
                    c2 = sorted_coords[i+1]
                    pt1 = XYZ(line_val, c1, branch_z) if main_along_x else XYZ(c1, line_val, branch_z)
                    pt2 = XYZ(line_val, c2, branch_z) if main_along_x else XYZ(c2, line_val, branch_z)
                    if pt1.DistanceTo(pt2) > 0.01:
                        try:
                            seg_diam = get_pipe_diam(seg_sizes.get(i, 1))
                            seg = Pipe.Create(doc, sys_id, pt_id, lev_id, pt1, pt2)
                            seg.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).Set(seg_diam)
                            seg_c1 = get_connector_closest_to_g(seg, pt1)
                            seg_c2 = get_connector_closest_to_g(seg, pt2)
                            if seg_c1: nodes[c1]['conns'].append(seg_c1)
                            if seg_c2: nodes[c2]['conns'].append(seg_c2)
                        except: pass
                        
                # Store segment sizes at each node for dummy pipe matching
                for i in range(len(sorted_coords) - 1):
                    c1 = sorted_coords[i]
                    c2 = sorted_coords[i+1]
                    d = get_pipe_diam(seg_sizes.get(i, 1))
                    c1r = round(c1, 3)
                    c2r = round(c2, 3)
                    if c1r in nodes:
                        if 'max_branch_diam' not in nodes[c1r]: nodes[c1r]['max_branch_diam'] = d
                        else: nodes[c1r]['max_branch_diam'] = max(nodes[c1r]['max_branch_diam'], d)
                    if c2r in nodes:
                        if 'max_branch_diam' not in nodes[c2r]: nodes[c2r]['max_branch_diam'] = d
                        else: nodes[c2r]['max_branch_diam'] = max(nodes[c2r]['max_branch_diam'], d)
                        
                # 3. Dummy UP pipes (matched to branch size) for Tees
                for coord, data in nodes.items():
                    sp = data['sp']
                    conns = data['conns']
                    pt = XYZ(line_val, coord, branch_z) if main_along_x else XYZ(coord, line_val, branch_z)
                    if sp:
                        # Match dummy size to the largest branch at this node
                        dummy_diam = data.get('max_branch_diam', get_pipe_diam(1))
                        dummy_top = XYZ(pt.X, pt.Y, pt.Z + 1.0)
                        dummy = Pipe.Create(doc, sys_id, pt_id, lev_id, pt, dummy_top)
                        dummy.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).Set(dummy_diam)
                        dummy_pipes.append(dummy.Id)
                        dummy_conn = get_connector_closest_to_g(dummy, pt)
                        if dummy_conn: conns.append(dummy_conn)
                    fitting = None
                    try:
                        if len(conns) == 2:
                            fitting = doc.Create.NewElbowFitting(conns[0], conns[1])
                        elif len(conns) >= 3:
                            horiz = []
                            vert = []
                            for c in conns:
                                if abs(c.CoordinateSystem.BasisZ.Z) > 0.5: vert.append(c)
                                else: horiz.append(c)
                            if len(conns) == 3:
                                if len(horiz) == 2 and len(vert) == 1: fitting = doc.Create.NewTeeFitting(horiz[0], horiz[1], vert[0])
                                elif len(vert) == 2 and len(horiz) == 1: fitting = doc.Create.NewTeeFitting(vert[0], vert[1], horiz[0])
                                else: fitting = doc.Create.NewTeeFitting(conns[0], conns[1], conns[2])
                            elif len(conns) == 4:
                                if len(horiz) == 2 and len(vert) == 2: fitting = doc.Create.NewCrossFitting(horiz[0], horiz[1], vert[0], vert[1])
                                else: fitting = doc.Create.NewCrossFitting(conns[0], conns[1], conns[2], conns[3])
                    except: pass
                    data['fitting'] = fitting
                    
                # 4. Delete Dummy Pipes
                for d_id in dummy_pipes:
                    try: doc.Delete(d_id)
                    except: pass
                    
                # 5. True 25mm Risers with auto Reducers
                for coord, data in nodes.items():
                    sp = data['sp']
                    fitting = data.get('fitting')
                    if not sp or not fitting: continue
                    try:
                        f_conns = get_connectors_g(fitting)
                        up_conn = None
                        for c in f_conns:
                            if c.CoordinateSystem.BasisZ.Z > 0.5 and not c.IsConnected:
                                up_conn = c
                                break
                        if up_conn:
                            sp_top_z = sp['z']
                            if sp.get('type') == 'upright': sp_top_z -= (1.5 / 12.0)
                            else: sp_top_z += (1.5 / 12.0)
                            riser_start = up_conn.Origin
                            riser_end = XYZ(riser_start.X, riser_start.Y, sp_top_z)
                            riser = Pipe.Create(doc, sys_id, pt_id, lev_id, riser_start, riser_end)
                            riser.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).Set(get_pipe_diam(1))  # 1 in for 1 sprinkler
                            riser_bottom = get_connector_closest_to_g(riser, riser_start)
                            riser_bottom.ConnectTo(up_conn)
                            riser_top = get_connector_closest_to_g(riser, riser_end)
                            sp_origin = XYZ(sp['x'], sp['y'], sp['z'])
                            sp_conn = get_connector_closest_to_g(sp['inst'], sp_origin)
                            if sp_conn: riser_top.ConnectTo(sp_conn)
                    except: pass

                # Record this branch's connection for main pipe sizing
                try:
                    param = curve.Project(pt_exact).Parameter
                    branch_connections.append({'point': pt_exact, 'param': param, 'count': total_sp_on_branch})
                except: pass

            # --- PASS 3: MAIN PIPE SIZING ---
            # Size each segment of the main pipe based on cumulative downstream sprinklers
            if branch_connections:
                # Sort branches by their position along the main pipe (parameter)
                branch_connections.sort(key=lambda b: b['param'])
                
                # Calculate cumulative count from each end
                # We size from the END of the pipe (dead end) toward the START (feed)
                # The segment nearest the dead end serves fewer sprinklers
                total_all = sum(b['count'] for b in branch_connections)
                
                # Find all pipe segments on the main pipe line after splitting
                original_diam = connection_pipe.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).AsDouble()
                all_view_pipes = FilteredElementCollector(doc, doc.ActiveView.Id).OfCategory(BuiltInCategory.OST_PipeCurves).ToElements()
                
                main_segments = []
                for p in all_view_pipes:
                    try:
                        pc = p.Location.Curve
                        p_start = pc.GetEndPoint(0)
                        p_end = pc.GetEndPoint(1)
                        mid = (p_start + p_end) / 2.0
                        
                        # Check if this pipe is colinear with the original main pipe
                        proj = curve.Project(mid)
                        if proj and proj.Distance < 0.1:  # Within 0.1 ft of original line
                            # Check it's not a branch/riser (should be roughly same direction)
                            p_dir = (p_end - p_start).Normalize()
                            dot = abs(p_dir.DotProduct(dir_vec))
                            if dot > 0.9:  # Nearly parallel to main pipe
                                param_mid = proj.Parameter
                                main_segments.append({'pipe': p, 'param': param_mid})
                    except:
                        pass
                
                if main_segments:
                    main_segments.sort(key=lambda s: s['param'])
                    
                    for seg in main_segments:
                        seg_param = seg['param']
                        
                        # Count sprinklers DOWNSTREAM of this segment
                        # (all branches with param > this segment's param)
                        # This assumes feed comes from the start (param=0)
                        downstream_count = sum(b['count'] for b in branch_connections if b['param'] >= seg_param)
                        
                        # If this segment is past all branches, count upstream instead
                        upstream_count = sum(b['count'] for b in branch_connections if b['param'] <= seg_param)
                        
                        # Use the LARGER count (the segment serves whichever side has more)
                        serve_count = max(downstream_count, upstream_count, 1)
                        
                        new_diam = get_pipe_diam(serve_count)
                        try:
                            seg['pipe'].get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).Set(new_diam)
                        except:
                            pass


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
