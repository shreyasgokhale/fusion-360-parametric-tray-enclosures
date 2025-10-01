import adsk.core, adsk.fusion, traceback, math

def run(context):
    app = adsk.core.Application.get()
    ui  = app.userInterface
    
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox('Open a design in the Design workspace and try again.')
            return
        root = design.rootComponent

        # Get boss depth from user
        boss_depth_input = ui.inputBox('Enter boss depth (mm) - distance between PCB face and strip segments:', 
                                      'Boss Depth', '3.0')
        if boss_depth_input is None:
            return
            
        try:
            boss_depth_mm = float(boss_depth_input[0])
        except:
            ui.messageBox('Invalid boss depth. Please enter a numeric value.')
            return

        # 1) Pick a planar face
        ui.messageBox('Step 1: Pick a planar face that contains circular holes.')
        sel = ui.selectEntity('Pick planar face', 'PlanarFaces')
        face = adsk.fusion.BRepFace.cast(sel.entity)
        if not face or not face.geometry or not face.geometry.classType().endswith('Plane'):
            ui.messageBox('That was not a planar face.')
            return

        # 2) User selects circular edges (holes) on that face
        ui.messageBox('Step 2: Select the circular edges (hole rims) on the face one by one. Click Cancel when done.')
        circEdges = []
        centers   = []
        while True:
            try:
                selEdge = ui.selectEntity('Select circular edge (hole rim) on the face, or Cancel to finish.', 'Edges')
            except:
                # User cancelled selection
                break
            e = adsk.fusion.BRepEdge.cast(selEdge.entity)
            g = e.geometry
            # Only accept edges that are circles and belong to the selected face
            if g and g.classType().endswith('Circle3D') and (face in [f for f in e.faces]):
                circEdges.append(e)
                c = g.center
                centers.append(adsk.core.Point3D.create(c.x, c.y, c.z))
        if not circEdges:
            ui.messageBox('No valid circular edges (hole rims) selected on the face.')
            return

        # 3) Sketch on the face: project circles (keeps diameters), connect centers
        sketch = root.sketches.add(face)
        oc = adsk.core.ObjectCollection.create()
        for e in circEdges: oc.add(e)
        sketch.project(oc)  # associative projection

        spoints = []
        for c in centers:
            sp = sketch.sketchPoints.add(sketch.modelToSketchSpace(c))
            spoints.append(sp)

        lines = sketch.sketchCurves.sketchLines
        segs  = []
        for i in range(len(spoints) - 1):
            segs.append(lines.addByTwoPoints(spoints[i], spoints[i+1]))
        if len(spoints) > 2:
            segs.append(lines.addByTwoPoints(spoints[-1], spoints[0]))

        # 4) Create thin strips (3x3 mm) along each line as NEW BODIES
        feats      = root.features
        sweepFeats = feats.sweepFeatures
        planes     = root.constructionPlanes
        extrudes   = feats.extrudeFeatures

        strip_width_mm = 3.0
        strip_height_mm = 3.0

        made = 0
        new_bodies = []  # Track all new bodies

        for seg in segs:
            # Create a plane at the start of the segment
            pi = planes.createInput()
            pi.setByDistanceOnPath(seg, adsk.core.ValueInput.createByReal(0.0))
            pl = planes.add(pi)

            # Sketch rectangle (strip profile) on the plane
            sk2 = root.sketches.add(pl)
            origin = sk2.modelToSketchSpace(pl.geometry.origin)
            # Rectangle centered at origin
            w = strip_width_mm / 10.0  # convert mm to cm
            h = strip_height_mm / 10.0
            sk2.sketchCurves.sketchLines.addCenterPointRectangle(origin, adsk.core.Point3D.create(origin.x + w/2, origin.y + h/2, 0))
            prof = sk2.profiles.item(0)

            path = feats.createPath(seg)
            swIn = sweepFeats.createInput(prof, path, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
            swIn.orientation = adsk.fusion.SweepOrientationTypes.PerpendicularOrientationType
            sweep = sweepFeats.add(swIn)
            made += 1
            # Track the body created by sweep
            for body in sweep.bodies:
                new_bodies.append(body)

        # 5) At each hole center, create a risen boss and screw hole (extrude cut) on the BOTTOM side
        for i, c in enumerate(centers):
            # Use the diameter of the selected circle for dynamic parameters
            selected_circle_diameter_mm = circEdges[i].geometry.radius * 2 * 10.0  # cm to mm
            screw_diameter_mm = selected_circle_diameter_mm * 0.5  # Example: screw diameter is half the hole diameter
            screw_depth_mm = selected_circle_diameter_mm * 1.6  # Example: screw depth is 1.6x the hole diameter
            boss_diameter_mm = selected_circle_diameter_mm * 2.0  # Example: boss diameter is 2x the hole diameter
            boss_bottom_thickness_mm = selected_circle_diameter_mm * 0.2  # Example: bottom thickness is 0.2x the hole diameter

            # Create construction plane offset from face by -boss depth (below PCB)
            pi = planes.createInput()
            pi.setByOffset(face, adsk.core.ValueInput.createByReal(-boss_depth_mm / 10.0))  # negative offset
            offset_plane = planes.add(pi)

            # Sketch boss circle at hole center on offset plane
            sk_boss = root.sketches.add(offset_plane)
            pt = sk_boss.modelToSketchSpace(c)
            boss_radius = boss_diameter_mm / 2 / 10.0  # mm to cm
            sk_boss.sketchCurves.sketchCircles.addByCenterRadius(pt, boss_radius)
            boss_prof = sk_boss.profiles.item(0)
            # Extrude boss downward (height = boss_depth_mm)
            boss_ext_input = extrudes.createInput(boss_prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
            boss_ext_input.setDistanceExtent(
                True,
                adsk.core.ValueInput.createByReal(-boss_depth_mm / 10.0)  # negative direction
            )
            boss_ext = extrudes.add(boss_ext_input)
            # Track the body created by boss extrusion
            for body in boss_ext.bodies:
                new_bodies.append(body)

            # Sketch screw hole on bottom of boss
            bottom_plane_pi = planes.createInput()
            bottom_plane_pi.setByOffset(offset_plane, adsk.core.ValueInput.createByReal(-boss_depth_mm / 10.0))
            bottom_plane = planes.add(bottom_plane_pi)
            sk_hole = root.sketches.add(bottom_plane)
            pt_bottom = sk_hole.modelToSketchSpace(c)
            screw_radius = screw_diameter_mm / 2 / 10.0  # mm to cm
            sk_hole.sketchCurves.sketchCircles.addByCenterRadius(pt_bottom, screw_radius)
            hole_prof = sk_hole.profiles.item(0)
            
            # Calculate cut depth to ensure the hole cuts through the boss completely
            cut_depth = boss_depth_mm / 10.0  # mm to cm

            # Extrude cut upwards through boss
            hole_ext_input = extrudes.createInput(hole_prof, adsk.fusion.FeatureOperations.CutFeatureOperation)
            hole_ext_input.setDistanceExtent(
                True,
                adsk.core.ValueInput.createByReal(cut_depth)  # cut through the boss
            )
            hole_ext = extrudes.add(hole_ext_input)

        # Combine all new bodies into one
        if len(new_bodies) > 1:
            combineFeats = root.features.combineFeatures
            toolBodies = adsk.core.ObjectCollection.create()
            for body in new_bodies[1:]:
                toolBodies.add(body)
            combineInput = combineFeats.createInput(new_bodies[0], toolBodies)
            combineInput.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation
            combineFeats.add(combineInput)

        ui.messageBox(f'Done. Created {made} strip segment(s) as NEW BODIES and risen bosses with screw holes at each location.\n'
                      f'Boss depth: {boss_depth_mm}mm\n'
                      f'All new bodies have been combined into one. Look in the Browser (Bodies) and timeline for the results.')

    except:
        if ui:
            ui.messageBox('Failed:\n{}'.format(traceback.format_exc()))