# -*- coding: utf-8 -*-
import math
from pyrevit import revit, DB

def sweep_connectors():
    print("--- Running Revit Connector Sweeper ---")
    selection = revit.get_selection()
    
    if not selection:
        print("Please select a single Junction fitting.")
        return

    el = selection.elements[0]
    
    # 1. Verify the element actually has a mechanical routing system
    if not hasattr(el, "MEPModel") or not el.MEPModel or not el.MEPModel.ConnectorManager:
        print("ERROR: Selected element does not have MEP Connectors.")
        return

    # 2. Grab all the connection points
    connectors = el.MEPModel.ConnectorManager.Connectors
    print("Found {} connectors on Fitting ID: {}\n".format(connectors.Size, el.Id))

    # 3. Sweep each connector for Area and Airflow
    for conn in connectors:
        flow = conn.Flow
        
        # Calculate cross-sectional area based on geometry
        if conn.Shape == DB.ConnectorProfileType.Round:
            area = math.pi * (conn.Radius ** 2)
            shape = "Round"
        elif conn.Shape == DB.ConnectorProfileType.Rectangular:
            area = conn.Width * conn.Height
            shape = "Rectangular"
        else:
            area = 0
            shape = "Unknown/Oval"

        # Output the raw telemetry
        print("Connector ID: {}".format(conn.Id))
        print(" -> Direction: {}".format(conn.Direction))
        print(" -> Shape: {}".format(shape))
        print(" -> Area: {}".format(round(area, 4)))
        print(" -> Flow: {}".format(round(flow, 4)))
        print("-" * 30)

sweep_connectors()