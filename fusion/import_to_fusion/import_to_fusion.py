"""Fusion 360 script: import step/assembly.step and save it as fusion/Quadruped-Leg-CAD.f3d.

NOTE: written against the documented Fusion API but not yet run; report errors if you hit any.
"""
import os
import traceback
import adsk.core
import adsk.fusion


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    try:
        fusion_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        step = os.path.join(os.path.dirname(fusion_dir), "step", "assembly.step")
        manager = app.importManager
        manager.importToNewDocument(manager.createSTEPImportOptions(step))
        design = adsk.fusion.Design.cast(app.activeProduct)
        out = os.path.join(fusion_dir, "Quadruped-Leg-CAD.f3d")
        export = design.exportManager
        export.execute(export.createFusionArchiveExportOptions(out))
        ui.messageBox("Saved " + out)
    except Exception:
        ui.messageBox("Failed:\n" + traceback.format_exc())
