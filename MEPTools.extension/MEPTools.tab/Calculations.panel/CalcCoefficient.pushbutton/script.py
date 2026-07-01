# -*- coding: utf-8 -*-
import System
from pyrevit import revit, DB, forms
from Autodesk.Revit.DB.ExtensibleStorage import Schema, Entity

# ASHRAE Database (Factor K for Elbows)
ashrae_elbow_data = {0.0: 0.0, 20.0: 0.31, 30.0: 0.45, 45.0: 0.6, 60.0: 0.78, 75.0: 0.9, 90.0: 1.0, 110.0: 1.13, 130.0: 1.2, 150.0: 1.28, 180.0: 1.4}

def interpolate(angle, data):
    if angle in data: return data[angle]
    angles = sorted(data.keys())
    if angle < angles[0] or angle > angles[-1]: return None
    
    for i in range(len(angles) - 1):
        if angles[i] < angle < angles[i+1]:
            c1, c2 = data[angles[i]], data[angles[i+1]]
            return c1 + ((angle - angles[i]) * (c2 - c1) / (angles[i+1] - angles[i]))
    return None

def automate_duct_chain():
    selection = revit.get_selection()
    if not selection: 
        forms.alert("Select a duct chain first!", exitscript=True)

    print("--- Running Master Batch Injector ---")
    doc = revit.doc
    
    staged_fittings = []

    with revit.Transaction("Batch ASHRAE Chain Injection"):
        
        # PASS 1: Filter, Calculate, and Force the Server Switch
        for el in selection.elements:
            if isinstance(el, DB.FamilyInstance) and el.Category and el.Category.Name == "Duct Fittings":
                
                angle_param = el.LookupParameter("Angle")
                server_param = el.get_Parameter(DB.BuiltInParameter.RBS_DUCT_FITTING_LOSS_METHOD_SERVER_PARAM)

                if not angle_param or not server_param:
                    continue 
                
                ang_deg = round(angle_param.AsDouble() * (180.0 / 3.14159), 2)
                coeff = interpolate(ang_deg, ashrae_elbow_data)
                
                if coeff is None:
                    continue

                try:
                    # Switch calculation method server to Specific Coefficient
                    server_param.Set("5a598293-1504-46cc-a9c0-de55c82848b9")
                    
                    staged_fittings.append({
                        "element": el,
                        "angle": ang_deg,
                        "coeff_str": str(round(coeff, 3))
                    })
                except Exception as e:
                    print("FAILED - Fitting {}: Dropdown locked. {}".format(el.Id, e))

        # PASS 2: Unified Regeneration (Forces Revit to load the Master Schema into RAM)
        if staged_fittings:
            print("Regenerating model for {} staged elbows...\n".format(len(staged_fittings)))
            doc.Regenerate()
        else:
            print("No valid elbow fittings found in current selection.")
            return

        # PASS 3: GLOBAL BLUEPRINT GRAB & INJECTION
        
        # 1. Grab the master blueprint directly from Revit's global API memory
        target_schema = Schema.Lookup(System.Guid("13ded697-d107-4b0d-8dc4-2a2e4c870096"))
        
        # Backup sweep: If the GUID fails, search all loaded schemas in the entire project by name
        if not target_schema:
            for s in Schema.ListSchemas():
                if s.SchemaName == "SpecificCoefficient":
                    target_schema = s
                    break
                    
        if not target_schema:
            print("CRITICAL ERROR: Revit still refuses to load the master blueprint into memory.")
            return

        # 2. Manufacture the vaults and inject the data
        success_count = 0
        for item in staged_fittings:
            el = item["element"]
            angle = item["angle"]
            clean_coeff = item["coeff_str"]
            
            try:
                # Check if the elbow already has a vault attached
                entity = el.GetEntity(target_schema)
                
                # If it's completely empty, MANUFACTURE a new one from the master blueprint!
                if not entity.IsValid():
                    entity = Entity(target_schema)
                
                # Write data into the vault
                entity.Set[System.String]("Coefficient", clean_coeff)
                
                # Solder the vault onto the duct fitting
                el.SetEntity(entity)
                
                print("SUCCESS - Fitting {}: Angle {} deg -> Injected Coeff: {}".format(el.Id, angle, clean_coeff))
                success_count += 1
            except Exception as e:
                print("FAILED - Fitting {}: Vault injection error. {}".format(el.Id, e))

        print("\n--- Execution Summary ---")
        print("Successfully processed {} out of {} isolated elbows.".format(success_count, len(staged_fittings)))

automate_duct_chain()