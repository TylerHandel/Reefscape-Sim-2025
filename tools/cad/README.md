# CAD to robot meshes

How the robots' meshes were made from their teams' public CAD (the CAD itself is not committed).

1. `onshape_step.sh <did> <wid> <eid> <out.step>`: export an Onshape assembly as STEP (keys from
   `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY`).
2. `cadtree.py <in.step> <depth>`: the assembly tree with bounding boxes, to find the moving parts.
3. `cadimport.py <in.step> <spec.json> <outdir>` (Python with OpenCascade, the `cadquery-ocp`
   wheel, plus numpy, scipy, fast-simplification): splits the robot into links by assembly name
   and/or region (specs/), tessellates each part with normals from its true surfaces, decimates
   heavy parts (quadric, in millimetres, to a budget by the part's size), writes a GLB per link, a
   physics.json (convex hulls, detected wheels) and a parts.json (every part's name, middle and
   size). `PARTSONLY=1` lists the parts without meshing. A part that may turn (round, or named as a
   wheel or roller: `spinparts.may_turn`, measured on its full mesh) keeps its rim seen along its
   own axis as tessellated (in each half degree about the axis, its outermost vertex where that's
   within 3% of its radius, with the triangles round it), and only the rest is thinned, to two
   thirds of a still part's budget, so it stays as round as the CAD's tessellation as it turns (a
   4 in wheel ~40 sides); where the simplifier can't thin a part (a finely meshed star's slivers),
   the rest's vertices are welded on a grid of up to 0.8 mm first; and no corner of it is left out
   past its rim or ends (a spike there would turn with it).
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
4. `glbslim.py <in> <out> <keep> [<keep_spin>]`: thins a GLB further, keeping each surface's normals:
   what doesn't turn (node 0) to `keep` of its triangles, each color thinned as one (quadric, falling
   back to vertex clustering); each turning node to `keep_spin` (default 1: as cadimport.py made it),
   on its own (never pooled with what doesn't turn, whose share would crush its rims to a few sides)
   and by quadric only; a swerve module's fork (it only steers) to `keep`, on its own too.
   `glbgraft.py <old> <fresh> <fresh_slim> <out>` puts a fresh import's turning nodes into a GLB made
   before (whose still node may have been adjusted since), after checking they line up, keeping its
   still node and every node's extras as they are: how the committed robots' rollers and wheels were
   remade round (2910's wrist imported at its old 132 deg and turned 7 deg after, as the asset was;
   1678's pivot at its old 0.412 rad and turned -36.4 deg). `glbxform.py` moves a GLB into another
   frame; `glbview.py` renders GLBs offline (side/top/front or any angle, clipped) to check them.
