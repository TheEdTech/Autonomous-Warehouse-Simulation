"""Run in Fusion > Utilities > Scripts and Add-Ins > Scripts.

Keep cad_geometry.json beside this script. Creates a NEW design; existing
documents are not changed. Geometry uses the same source as the Gazebo robot.
CAD components are separate but no assembly joints or motion study are added.
"""
import json, math, os, traceback
import adsk.core, adsk.fusion

def run(context):
    app=adsk.core.Application.get();ui=app.userInterface
    try:
        data=json.load(open(os.path.join(os.path.dirname(__file__),'cad_geometry.json')))
        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design=adsk.fusion.Design.cast(app.activeProduct)
        design.designType=adsk.fusion.DesignTypes.DirectDesignType
        root=design.rootComponent;root.name='Compact Warehouse Forklift'
        appearances={}
        def appearance(rgba):
            key=tuple(rgba)
            if key in appearances:return appearances[key]
            # Start from an appearance available in the installed material libraries.
            source=None
            for lib in app.materialLibraries:
                source=lib.appearances.itemByName('Paint - Enamel Glossy (Yellow)') or lib.appearances.itemByName('Steel - Satin')
                if source:break
            if not source:return None
            dest=design.appearances.addByCopy(source,'Forklift '+str(len(appearances)))
            color=adsk.core.Color.create(*[int(255*v) for v in rgba])
            for prop in dest.appearanceProperties:
                p=adsk.core.ColorProperty.cast(prop)
                if p:p.value=color
            appearances[key]=dest;return dest
        def build_component(name,origin,shapes):
            transform=adsk.core.Matrix3D.create();transform.translation=adsk.core.Vector3D.create(*[100*v for v in origin])
            occurrence=root.occurrences.addNewComponent(transform);comp=occurrence.component;comp.name=name
            for s in shapes:
                # Fusion internal length unit is centimetres.
                xyz=[100*v for v in s['xyz']]
                plane_input=comp.constructionPlanes.createInput()
                if s['kind']=='box':
                    sx,sy,sz=[100*v for v in s['size']]
                    plane_input.setByOffset(comp.xYConstructionPlane,adsk.core.ValueInput.createByReal(xyz[2]-sz/2))
                    plane=comp.constructionPlanes.add(plane_input);sketch=comp.sketches.add(plane)
                    sketch.sketchCurves.sketchLines.addTwoPointRectangle(adsk.core.Point3D.create(xyz[0]-sx/2,xyz[1]-sy/2,0),adsk.core.Point3D.create(xyz[0]+sx/2,xyz[1]+sy/2,0))
                    height=sz
                else:
                    height=100*s['length'];plane_input.setByOffset(comp.xYConstructionPlane,adsk.core.ValueInput.createByReal(-height/2))
                    plane=comp.constructionPlanes.add(plane_input);sketch=comp.sketches.add(plane)
                    sketch.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0,0,0),100*s['radius'])
                ext=comp.features.extrudeFeatures.addSimple(sketch.profiles.item(0),adsk.core.ValueInput.createByReal(height),adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
                body=ext.bodies.item(0);body.name=s['name']
                if s['kind']=='cylinder':
                    move=adsk.core.Matrix3D.create();move.setToRotation(math.pi/2,adsk.core.Vector3D.create(1,0,0),adsk.core.Point3D.create(0,0,0));move.translation=adsk.core.Vector3D.create(*xyz)
                    objects=adsk.core.ObjectCollection.create();objects.add(body)
                    move_input=comp.features.moveFeatures.createInput2(objects);move_input.defineAsFreeMove(move);comp.features.moveFeatures.add(move_input)
                material=appearance(s['color'])
                if material:body.appearance=material
                sketch.isVisible=False;plane.isLightBulbOn=False
        for l in data['links']:build_component(l['name'],l['origin'],l['shapes'])
        build_component('matching_pallet',(2.4,0,0),data['pallet'])
        app.activeViewport.fit()
        ui.messageBox('Forklift and matching pallet created in a new design. Save as .f3d when ready. Components have no CAD assembly joints; use the included SDF for Gazebo motion.')
    except:
        ui.messageBox(traceback.format_exc())
