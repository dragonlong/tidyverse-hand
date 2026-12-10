# Olive running shoes for MuJoCo

These rigid models represent the left and right shoes in IMG_8247–IMG_8255. They support whole-shoe grasping, lifting, sliding, dropping, and placing. Each shoe has its own free joint, a hollow ankle opening, a tongue, and an insole that can support an inserted object. The sides, toe knit, padded collars, and tongue labels use textures sampled from the reference photos. The left and right share the photographed materials and have mirrored lasts and different lace poses.

![MuJoCo render of the pair](preview.jpg)

## Load the pair

From the directory containing `shoe_assets`, run the following with the MuJoCo Python package installed.

```python
import mujoco

model = mujoco.MjModel.from_xml_path("shoe_assets/scene.xml")
data = mujoco.MjData(model)
mujoco.mj_step(model, data, nstep=500)
```

For an interactive view, run `python -m mujoco.viewer --mjcf=shoe_assets/scene.xml`. The scene includes a floor, lights, both shoes, and a 1 ms simulation timestep.

## Add a shoe to a robot scene

Keep the XML, `meshes/`, and `textures/` together. Add the following element directly under your scene's `<mujoco>` root. You can include either or both sides.

```xml
<include file="shoe_assets/left_shoe.xml"/>
```

Use `right_shoe.xml` for the other shoe. Each object file provides only its assets and dynamic body. Your scene supplies the floor, gravity, and solver settings. The supplied starting body positions are 77 mm to either side of the centerline and 3 mm above the support plane.

The local frame uses metres, with +X toward the toe and +Z up. Its origin lies halfway along the outsole at the support plane. To place the left shoe after a reset, set its free-joint position and unit quaternion, then call forward dynamics.

```python
j = model.joint("left_free")
q = int(j.qposadr[0])
data.qpos[q:q+7] = [0.30, 0.10, 0.02, 1, 0, 0, 0]
v = int(j.dofadr[0])
data.qvel[v:v+6] = 0
mujoco.mj_forward(model, data)
left_position = data.body("left_shoe").xpos.copy()
```

The bodies are named `left_shoe` and `right_shoe`. Named sites include `left_pinch_lateral`, `left_pinch_medial`, `left_opening`, `left_heel`, and `left_toe`, with matching `right_` names. The pinch sites lie on the sidewalls near the grasp used in the test. Read `data.site("left_pinch_lateral").xpos` after `mj_forward` or a simulation step for the world position.

## Physical dimensions and assumptions

| Quantity per shoe | Packaged value | Basis |
| --- | ---: | --- |
| Outsole length | 300 mm | User measurement |
| Heel width | 90 mm | User measurement, applied across the outsole 45 mm forward of the heel |
| Maximum outsole width | 112.8 mm | Photo-based shape |
| Center-back collar height | 90 mm | Estimated from photos |
| Mass | 0.300 kg | Adjustable estimate |
| Sliding friction | 0.90 sole, 0.65 upper | Starting values for contact tuning |

The 90 mm width and the estimated 90 mm height are independent settings. Inertia and center of mass are calculated from an assumed distribution of material across the sole, upper, collar, lining, insole, and tongue. Actual mass, weight distribution, compliance, and surface friction require bench measurements. The tread pattern on the unseen underside is inferred.

Each shoe has 61 convex contact meshes. Nine sole sections preserve the arch and toe rocker. Forty-eight wall sections and four tongue sections leave room inside the heel. Render meshes are in geom group 2, contact meshes in group 3, and task sites in site group 4. Hide geom group 2 and show group 3 to inspect the contact surfaces. Ground contact uses the sole envelope. The tread grooves and laces are visual details. The upper and collar move rigidly with the shoe, so lace pulling, tying, and fabric compression are outside the model's capabilities.

## Verify the default pair

```sh
python shoe_assets/tools/check_physics.py
```

The script loads the pair and each shoe independently, drops each shoe from 20 cm both upright and rolled 80°, drops a 16 mm diameter spherical probe through the collar, then performs a pinch, lift, hold, and release. The test gripper has a driven vertical slide and two opposing jaws applying 5 N each. Contact forces support the shoe throughout the lift. The hold lasts 0.5 s before the jaws open.

The default pair passed on MuJoCo 3.2.4, 3.3.7, and 4.0.1. Across those runs the body origin rose 116.6–119.7 mm for a 120 mm lift command, and both shoes settled back on the floor after release. The probe contacted the insole in every run. These are simulated results using the packaged friction and test pads.

## Calibrate

The finished XML loads directly. Rebuilding uses NumPy and SciPy. This example regenerates both XML models, their visual meshes, and the pair scene using the packaged values. Replace the mass with the measured weight of one shoe in kilograms.

```sh
python shoe_assets/tools/build.py --length 0.300 --heel-width 0.090 --heel-height 0.090 --mass 0.300
```

The builder updates collision geometry, site locations, mass, and inertia together. Edit the sole and upper friction values in `tools/build.py` to tune contacts against your floor and gripper pads. The validation fixture is sized for the supplied shoes. The physics contact settings are documented in the [MuJoCo modeling guide](https://mujoco.readthedocs.io/en/stable/modeling.html#contact-parameters).

The packaged textures can be reused at any model size. To regenerate them from the originals, run `python shoe_assets/tools/bake_photos.py /path/to/photos` with Pillow, OpenCV, SciPy, NumPy, and `heif-convert` available.
