# 5090 FE | Compact 70 mm prototype

Download [index.html](index.html) with the Download raw file button and open it in a WebGL browser. The interactive website works offline. Switch between assembled and exploded views or hide the GPU to inspect the rack. Select All 19 for screw locations. The scaled fan illustration is approximate. Use the fit pattern for the hole geometry.

## Clearance
The motherboard-facing boundary of the upper rack moves from Y +56.25 to +4 mm, a 52.25 mm setback. This is an edge clearance change. The fan centers move from -4 to -33 mm. The nose attachment tongue extends to +28 mm only below the GPU face (Z -19 to -3 mm), keeping both original mounting points. Check this tongue against the obstacle first. The GPU and its I/O bracket stay fixed.

Printed width 78.25 mm. Including the original GPU reference bracket the nominal width is 164.125 mm before tolerances, ties and wiring. Height above the GPU is 50 mm with 25 mm fans. Check cable bend and plug clearance, particularly around the clip. Keep all wires clear of blades.

## Hardware and build
Print 70mm_fan_pattern.stl first. Two square 70 x 70 mm fans with 60 x 60 mm mounting centers are assumed. Verify your fan accepts the M5 x 10 case fan screws with a 2.5 mm mounting land. Never force the thread. Check the M3 and oval head coupons separately.

Print one each of the five files from Print with supports as single objects with the supplied orientation, 100% mm, automatic supports off. Inspect the slice and remove all sacrificial ribs. The inherited support settings assume a 0.25 mm nozzle and 0.12 mm layers. Alternatively use Clean parts and generate your own supports. Do not mix tray or spine revisions.

1. Attach each tray to the spine with two M4 x 20 oval heads. Two more attach the front adapter. Fit six M4 hex nuts underneath and check the tips clear the GPU. Plain nuts can loosen.
2. Attach the fans from underneath with four compatible M5 x 10 fan screws each. Orient airflow away from the GPU and retain the stock fans.
3. With power disconnected check the two end screws are M3 x 0.50 compatible and the actual exposed length clears the hole bottoms. The nominal projection is 2.5 mm with M3 x 8 pan heads. Use protective tape at the foot and hook as in the original build. Two M3 x 8 pan screws go through the side slots into the spine, one enters the clip from above. Start loosely, seat the hook, take up slack and snug gently. Stop for any flex, slipping, rocking or interference.

This open rack loses the original duct seal and covers less of the GPU exhaust. Physical retention, fit, noise and cooling have not been tested. Compare temperatures and fan speeds under the same workload before relying on it.

Rebuild with CadQuery 2.8, numpy, trimesh and manifold3d. Run Source/generate_rack.py then Source/supports.py. The viewer and inherited screw coupons are separate.

