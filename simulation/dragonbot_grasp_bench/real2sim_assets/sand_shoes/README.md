# Sand Under Armour trainers for MuJoCo

A left and right rigid trainer reconstructed from IMG_8256–IMG_8260. Each foot has its own free joint, open collar, contact-bearing footbed, and segmented heel and tongue loops. The visuals reproduce the grid textile, suede panels, cream foam sidewall, flecked cord, green insole, and striped heel webbing. The lasts are mirrored and the two shoes have different slack lace ends.

![The sand trainers rendered in MuJoCo](preview.jpg)

[Watch the simulated midsole pinch and heel-loop pull](manipulation.mp4).

## Load the models

From the directory that contains `sand_shoes`, open the pair with the MuJoCo viewer.

```sh
python -m mujoco.viewer --mjcf=sand_shoes/scene.xml
```

To add the objects to a robot scene, keep `meshes/` and `textures/` next to the object XML files. Place either or both includes directly under the host's `<mujoco>` root. The host supplies the floor and solver settings.

```xml
<include file="sand_shoes/left_shoe.xml"/>
<include file="sand_shoes/right_shoe.xml"/>
```

Each asset uses a `sand_left_` or `sand_right_` name prefix. The object files also load together with the original olive trainers. Set distinct start locations when using all four shoes, since both demo pairs start at the same coordinates.

The frame origin is at the midpoint of the outsole length on the support plane. +X points to the toe and +Z points up. The pair starts at Y = ±77 mm and Z = 3 mm. To position the left shoe and retrieve a grasp target in world coordinates, use the following example.

```python
import mujoco

model = mujoco.MjModel.from_xml_path("sand_shoes/scene.xml")
data = mujoco.MjData(model)
joint = data.joint("sand_left_free")
joint.qpos[:] = [0.30, 0.10, 0.01, 1, 0, 0, 0]
joint.qvel[:] = 0
mujoco.mj_forward(model, data)
heel_strap_center = data.site("sand_left_heel_loop").xpos.copy()
```

## Manipulation geometry

| Site suffix | Position in the shoe |
| --- | --- |
| `pinch_lateral`, `pinch_medial` | Opposing midsole surfaces near the tested pinch |
| `heel_loop`, `tongue_loop` | Midpoint of the respective ribbon, on the material |
| `opening` | Approach point above the rear footbed |
| `heel`, `toe` | Center-back collar and toe landmarks |

Use either side's prefix before the suffix. Each shoe has 82 convex collision meshes. Nine are sole sections, 48 follow the upper and lining, four cover the tongue, and 21 follow the two webbing strips. The rear loop encloses a gap large enough for the tested 4 mm pin. Render group 2 contains appearance meshes, geom group 3 shows the contact geometry, and site group 4 shows the landmarks.

The webbing, collar, and tongue move rigidly with the shoe. The laces are visual geometry. Fabric stretch, lace tying, foot insertion requiring material deformation, and the fine tread relief are outside the contact model.

## Scale and calibration

No physical measurement of this beige pair was supplied at build time. The following values are working estimates. The underside tread layout is inferred from the visible sole edges.

| Quantity | Default per shoe |
| --- | ---: |
| Outsole length | 266 mm |
| Heel width at 15% of outsole length from rear | 86 mm |
| Maximum outsole width in the mesh | 111.6 mm |
| Height to center-back collar | 86 mm |
| Body mass | 310 g |
| Sliding friction, sole / upper and straps | 0.90 / 0.65 |

The heel loop projects slightly behind the outsole. The mass distribution assigns weight to the sole, upper, collar, lining, footbed, tongue, and webbing to compute the center of mass and inertia. Actual weight, inertia, and material friction require physical measurements.

To substitute measured values, rebuild with NumPy and SciPy. Use metres and kilograms. The builder writes both object XMLs, their visual meshes, and the pair scene.

```sh
python sand_shoes/tools/build.py --length 0.266 --heel-width 0.086 --heel-height 0.086 --mass 0.310
```

The builder scales visuals, contact meshes, inertia, and sites together. Baked appearance maps are included. To regenerate the maps from the five original HEIC files, run `python sand_shoes/tools/bake_photos.py /path/to/photos` with `heif-convert`, Pillow, OpenCV, NumPy, and SciPy installed.

## Physics checks

```sh
python sand_shoes/tools/check_physics.py
```

This loads both standalone objects and the pair. For each shoe, the automated checks cover a 20 cm upright drop, a 20 cm drop rolled 80°, a 16 mm sphere reaching the inner footbed, a force-limited two-jaw pinch and release, and a pin pulling solely on the heel strap. The fixture uses a 1 ms timestep, an elliptic friction cone, and a 0.5 s elevated hold.

The packaged assets passed on MuJoCo 3.2.4, 3.3.7, and 4.0.1. With 5 N per jaw and 120 mm commanded lift travel, the shoe origins rose 118–120 mm and both shoes settled after release. During the heel-loop test, the 4 mm pin passed through the empty gap and pulled the shoe 46–47 mm across the floor. These results describe the supplied simulated pad and floor materials.
