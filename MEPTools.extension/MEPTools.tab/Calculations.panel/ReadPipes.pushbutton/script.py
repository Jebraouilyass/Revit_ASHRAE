# -*- coding: utf-8 -*-
from pyrevit import revit, DB, UI, forms
import json
import traceback

doc = revit.doc
uidoc = revit.uidoc

def get_connectors(element):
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

def main():
    try:
        selection = revit.get_selection()
        if not selection.elements:
            forms.alert("Please select the manually fixed pipes, fittings, and sprinklers first, then run this tool.")
            return

        out_data = []

        for e in selection.elements:
            data = {
                "id": e.Id.IntegerValue,
                "category": e.Category.Name if e.Category else "Unknown",
                "name": e.Name
            }
            
            # Location
            loc = e.Location
            if isinstance(loc, DB.LocationCurve):
                c = loc.Curve
                data["type"] = "Curve"
                data["start"] = {"x": c.GetEndPoint(0).X, "y": c.GetEndPoint(0).Y, "z": c.GetEndPoint(0).Z}
                data["end"] = {"x": c.GetEndPoint(1).X, "y": c.GetEndPoint(1).Y, "z": c.GetEndPoint(1).Z}
            elif isinstance(loc, DB.LocationPoint):
                p = loc.Point
                data["type"] = "Point"
                data["pt"] = {"x": p.X, "y": p.Y, "z": p.Z}
            else:
                data["type"] = "Unknown"

            # Connectors
            conns = get_connectors(e)
            data["num_connectors"] = len(conns)
            conn_data = []
            for c in conns:
                conn_data.append({
                    "origin": {"x": c.Origin.X, "y": c.Origin.Y, "z": c.Origin.Z},
                    "direction": {"x": c.CoordinateSystem.BasisZ.X, "y": c.CoordinateSystem.BasisZ.Y, "z": c.CoordinateSystem.BasisZ.Z},
                    "is_connected": c.IsConnected
                })
            data["connectors"] = conn_data
            out_data.append(data)

        # Write to file
        out_path = r"C:\Users\Felhasználó\Documents\Work\Automation\debug_layout.txt"
        with open(out_path, "w") as f:
            f.write(json.dumps(out_data, indent=2))
            
        forms.alert("Layout read successfully! Saved to debug_layout.txt.")
        
    except Exception as e:
        forms.alert(str(e) + "\n" + traceback.format_exc())

if __name__ == "__main__":
    main()
