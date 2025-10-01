import adsk.core, adsk.fusion, traceback

def get_boss_depth(ui):
    """Get boss depth from user input."""
    boss_depth_input = ui.inputBox('Enter boss depth (mm) - distance between PCB face and strip segments:',
                                  'Boss Depth', '3.0')
    if boss_depth_input is None:
        return None

    try:
        return float(boss_depth_input[0])
    except:
        ui.messageBox('Invalid boss depth. Please enter a numeric value.')
        return None

def select_planar_face(ui):
    """Prompt user to select a planar face."""
    ui.messageBox('Step 1: Pick a planar face that contains circular holes.')
    sel = ui.selectEntity('Pick planar face', 'PlanarFaces')
    face = adsk.fusion.BRepFace.cast(sel.entity)

    if not face or not face.geometry or not face.geometry.classType().endswith('Plane'):
        ui.messageBox('That was not a planar face.')
        return None

    return face

def select_circular_edges(ui, face):
    """Prompt user to select circular edges on the given face."""
    ui.messageBox('Step 2: Select the circular edges (hole rims) on the face one by one. Click Cancel when done.')
    circEdges = []
    centers = []

    while True:
        try:
            selEdge = ui.selectEntity('Select circular edge (hole rim) on the face, or Cancel to finish.', 'Edges')
        except:
            break

        e = adsk.fusion.BRepEdge.cast(selEdge.entity)
        g = e.geometry

        if g and g.classType().endswith('Circle3D') and (face in [f for f in e.faces]):
            circEdges.append(e)
            c = g.center
            centers.append(adsk.core.Point3D.create(c.x, c.y, c.z))

    if not circEdges:
        ui.messageBox('No valid circular edges (hole rims) selected on the face.')
        return None, None

    return circEdges, centers

def create_sketch_and_segments(root, face, circEdges, centers):
    """Create sketch on face, project circles, and connect centers with lines."""
    sketch = root.sketches.add(face)
    oc = adsk.core.ObjectCollection.create()

    for e in circEdges:
        oc.add(e)

    sketch.project(oc)

    spoints = []
    for c in centers:
        sp = sketch.sketchPoints.add(sketch.modelToSketchSpace(c))
        spoints.append(sp)

    lines = sketch.sketchCurves.sketchLines
    segs = []

    for i in range(len(spoints) - 1):
        segs.append(lines.addByTwoPoints(spoints[i], spoints[i+1]))

    if len(spoints) > 2:
        segs.append(lines.addByTwoPoints(spoints[-1], spoints[0]))

    return segs

def create_strips(root, segs, strip_width_mm=3.0, strip_height_mm=3.0):
    """Create thin strips along each line segment as new bodies."""
    feats = root.features
    sweepFeats = feats.sweepFeatures
    planes = root.constructionPlanes

    made = 0
    new_bodies = []

    for seg in segs:
        pi = planes.createInput()
        pi.setByDistanceOnPath(seg, adsk.core.ValueInput.createByReal(0.0))
        pl = planes.add(pi)

        sk2 = root.sketches.add(pl)
        origin = sk2.modelToSketchSpace(pl.geometry.origin)
        w = strip_width_mm / 10.0
        h = strip_height_mm / 10.0
        sk2.sketchCurves.sketchLines.addCenterPointRectangle(origin, adsk.core.Point3D.create(origin.x + w/2, origin.y + h/2, 0))
        prof = sk2.profiles.item(0)

        path = feats.createPath(seg)
        swIn = sweepFeats.createInput(prof, path, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        swIn.orientation = adsk.fusion.SweepOrientationTypes.PerpendicularOrientationType
        sweep = sweepFeats.add(swIn)
        made += 1

        for body in sweep.bodies:
            new_bodies.append(body)

    return made, new_bodies

def create_bosses_and_holes(root, face, centers, circEdges, boss_depth_mm):
    """Create bosses and screw holes at each hole center."""
    planes = root.constructionPlanes
    extrudes = root.features.extrudeFeatures
    new_bodies = []

    for i, c in enumerate(centers):
        selected_circle_diameter_mm = circEdges[i].geometry.radius * 2 * 10.0
        screw_diameter_mm = selected_circle_diameter_mm * 0.5
        boss_diameter_mm = selected_circle_diameter_mm * 2.0

        pi = planes.createInput()
        pi.setByOffset(face, adsk.core.ValueInput.createByReal(-boss_depth_mm / 10.0))
        offset_plane = planes.add(pi)

        sk_boss = root.sketches.add(offset_plane)
        pt = sk_boss.modelToSketchSpace(c)
        boss_radius = boss_diameter_mm / 2 / 10.0
        sk_boss.sketchCurves.sketchCircles.addByCenterRadius(pt, boss_radius)
        boss_prof = sk_boss.profiles.item(0)

        boss_ext_input = extrudes.createInput(boss_prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        boss_ext_input.setDistanceExtent(
            True,
            adsk.core.ValueInput.createByReal(-boss_depth_mm / 10.0)
        )
        boss_ext = extrudes.add(boss_ext_input)

        for body in boss_ext.bodies:
            new_bodies.append(body)

        bottom_plane_pi = planes.createInput()
        bottom_plane_pi.setByOffset(offset_plane, adsk.core.ValueInput.createByReal(-boss_depth_mm / 10.0))
        bottom_plane = planes.add(bottom_plane_pi)

        sk_hole = root.sketches.add(bottom_plane)
        pt_bottom = sk_hole.modelToSketchSpace(c)
        screw_radius = screw_diameter_mm / 2 / 10.0
        sk_hole.sketchCurves.sketchCircles.addByCenterRadius(pt_bottom, screw_radius)
        hole_prof = sk_hole.profiles.item(0)

        cut_depth = boss_depth_mm / 10.0
        hole_ext_input = extrudes.createInput(hole_prof, adsk.fusion.FeatureOperations.CutFeatureOperation)
        hole_ext_input.setDistanceExtent(
            True,
            adsk.core.ValueInput.createByReal(cut_depth)
        )
        extrudes.add(hole_ext_input)

    return new_bodies

def combine_bodies(root, bodies):
    """Combine multiple bodies into a single body."""
    if len(bodies) <= 1:
        return bodies[0] if bodies else None

    combineFeats = root.features.combineFeatures
    toolBodies = adsk.core.ObjectCollection.create()

    for body in bodies[1:]:
        toolBodies.add(body)

    combineInput = combineFeats.createInput(bodies[0], toolBodies)
    combineInput.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation
    combineFeats.add(combineInput)

    return bodies[0]

def create_bounding_box(root, body, offset_mm=1.0):
    """Create a bounding box around the body with specified offset."""
    bbox = body.boundingBox
    min_point = bbox.minPoint
    max_point = bbox.maxPoint
    offset_cm = offset_mm / 10.0

    planes = root.constructionPlanes
    pi = planes.createInput()
    pi.setByOffset(root.xYConstructionPlane, adsk.core.ValueInput.createByReal(min_point.z - offset_cm))
    bottom_plane = planes.add(pi)

    sk_bbox = root.sketches.add(bottom_plane)
    lines = sk_bbox.sketchCurves.sketchLines
    p1 = adsk.core.Point3D.create(min_point.x - offset_cm, min_point.y - offset_cm, 0)
    p3 = adsk.core.Point3D.create(max_point.x + offset_cm, max_point.y + offset_cm, 0)
    lines.addTwoPointRectangle(p1, p3)
    bbox_prof = sk_bbox.profiles.item(0)

    bbox_height = (max_point.z - min_point.z) + 2 * offset_cm
    bbox_ext_input = root.features.extrudeFeatures.createInput(bbox_prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    bbox_ext_input.setDistanceExtent(False, adsk.core.ValueInput.createByReal(bbox_height))
    root.features.extrudeFeatures.add(bbox_ext_input)

def run(context):
    """Main function to create PCB tray with strips and bosses."""
    app = adsk.core.Application.get()
    ui = app.userInterface

    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox('Open a design in the Design workspace and try again.')
            return

        root = design.rootComponent

        # Get boss depth from user
        boss_depth_mm = get_boss_depth(ui)
        if boss_depth_mm is None:
            return

        # Select planar face
        face = select_planar_face(ui)
        if not face:
            return

        # Select circular edges
        circEdges, centers = select_circular_edges(ui, face)
        if not circEdges:
            return

        # Create sketch and segments
        segs = create_sketch_and_segments(root, face, circEdges, centers)

        # Create strips
        made, strip_bodies = create_strips(root, segs)

        # Create bosses and holes
        boss_bodies = create_bosses_and_holes(root, face, centers, circEdges, boss_depth_mm)

        # Combine all bodies
        all_bodies = strip_bodies + boss_bodies
        final_body = combine_bodies(root, all_bodies)

        # Create bounding box
        if final_body:
            create_bounding_box(root, final_body)

        ui.messageBox(f'Done. Created {made} strip segment(s) and risen bosses with screw holes.\n'
                      f'Boss depth: {boss_depth_mm}mm\n'
                      f'All bodies combined and bounding box created.')

    except:
        if ui:
            ui.messageBox('Failed:\n{}'.format(traceback.format_exc()))
