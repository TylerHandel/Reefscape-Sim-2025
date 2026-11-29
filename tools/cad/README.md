# CAD to robot meshes

How the robots' meshes were made from their teams' public CAD (the CAD itself is not committed).

1. `onshape_step.sh <did> <wid> <eid> <out.step>`: export an Onshape assembly as STEP (keys from
   `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY`).
2. `cadtree.py <in.step> <depth>`: the assembly tree with bounding boxes, to find the moving parts.
3. `cadimport.py <in.step> <spec.json> <outdir>` (Python with OpenCascade, the `cadquery-ocp`
   wheel, plus numpy, scipy, fast-simplification): splits the robot into links by assembly name
   and/or region (specs/), tessellates each part with normals from its true surfaces, decimates
   heavy parts, writes a GLB per link, a physics.json (convex hulls, detected wheels) and a
   parts.json (every part's name, middle and size). `PARTSONLY=1` lists the parts without meshing.
   A spec's `drop` leaves out what isn't the robot (a game piece left in the CAD, a camera's field
   of view drawn as a solid, a reference cube, a duplicate), each with why; `skip` leaves out
   hardware. Its links' frames (`origin`, `rot`) are the sim's joints' frames, so the GLBs go
   straight into assets/robots/<team>/ (after glbslim.py).
   Every roller and wheel (named as one, or picked by the spec's `spin`) with the round parts on
   its axis beside it (hubs, hex shafts, pulleys, tubes) is a node of its own, its axis, middle and
   radius in its extras (`spinparts.py`); the app turns it at the sim's roller's surface speed
   (crates/app/src/spin.rs). Swerve wheels (`drive`) turn and steer with their modules, their forks
   (the spec's `steer` names) steering with them. `RECDUMP=1` saves what the GLBs are made from, so
   `spinparts.py <recs.pkl> <spec.json> <outdir>` can make them again without the STEP.
4. `glbslim.py <in> <out> <keep>`: thins a GLB further (quadric, falling back to vertex clustering),
   keeping each surface's normals (every node); `glbxform.py` moves a GLB into another frame;
   `glbview.py` renders GLBs offline (side/top/front or any angle, clipped) to check them.
