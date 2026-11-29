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
4. `glbslim.py <in> <out> <keep>`: thins a GLB further (quadric, falling back to vertex clustering),
   keeping each surface's normals; `glbxform.py` moves a GLB into its joint's frame;
   `glbview.py` renders GLBs offline (side/top/front or any angle, clipped) to check them.
