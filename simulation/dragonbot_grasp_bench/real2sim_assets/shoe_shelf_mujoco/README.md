# Shoe rack for MuJoCo

A metric reconstruction of the four-tier fabric shoe rack and its two rows of coat hooks. Open `scene.xml` for the fixed rack with one freely movable cream slide. The slide is a rigid approximation of the footwear visible in the scan. [Scene preview](preview.jpg) · [Simulated pick and place](transfer.mp4) · [Scan alignment](calibration/alignment.jpg)

## Run it

From this directory, use Python with MuJoCo and NumPy. The model and tests have been run with MuJoCo 3.2.4 and 3.3.7.

```sh
python -m mujoco.viewer --mjcf=scene.xml
python tools/pick_place.py
python tools/validate.py
```

For live playback on macOS, run `mjpython tools/pick_place.py --view`. On Linux or Windows, use `python tools/pick_place.py --view`. The demo closes two force-limited jaws on the slide, lifts it, withdraws through the front opening, moves up one tier and releases. The slide moves entirely through contact forces.

| Entry point | Use |
|---|---|
| `rack.xml` | Fixed rack for shoe and gripper contact. Includes the shelf body, assets and target sites. |
| `rack_free.xml` | Freestanding rack with a free joint. Add a floor to simulate sliding or tipping. |
| `slide.xml` | Independent movable example slide with an open strap and compound sole. |
| `pick_place.xml` | Complete rack, slide and actuated Cartesian gripper. Run the controller for the transfer. |
| `examples/with_running_shoes.xml` | Optional local scene using the left and right running shoes from the adjacent `shoe_assets` directory. The base scene and transfer include all their assets in this package. |

## Dimensions and coordinate frame

All MJCF positions are in metres. The origin is on the floor at the center of the four feet. With the short posts facing you, **+X** runs right along the long edge, **+Y** points toward the tall hook frame and **+Z** points up. Tier 1 is the lowest. The front opening faces **−Y**.

| Feature | Model value | Basis |
|---|---:|---|
| Usable fabric length × outside sleeve depth | 0.790 × 0.250 m | User's approximate length and measured depth. The ruler photograph supports the depth. The same footprint is assumed for all four tiers. |
| Post center spacing along X | 0.835 m | Estimated from the ratio of post spacing to visible fabric length in the near-frontal view. |
| Post center spacing along Y | 0.240 m | Measured depth less the estimated 10 mm diameter of the cloth-wrapped edge rods. |
| Center surface heights, bottom to top | 0.1705, 0.3595, 0.5395, 0.7225 m | Video-fitted rail heights plus the modeled cloth surface offset. Target sites sit on these surfaces. |
| Vertical gaps between front edge rods, bottom to top | 0.179, 0.170, 0.173 m | Clear distance between the upper and lower surfaces of successive rods. |
| Side handle center / bare rear crossbar | 0.895 / 0.963 m | Video fit. |
| Post top / highest modeled hook tip | 1.793 / 1.805 m | Video-fitted post height and estimated hook profile. |
| Double hooks | Four stations per row, two rows | Visible in the video. Both prongs at each station accept contact. |

The length and depth define the scale. The remaining dimensions are image-based estimates. A floor-to-top-tier tape measurement would independently check the vertical scale. For a gripper that runs close to a shelf edge, a direct measurement of that opening would give the most relevant correction.

### How the video was used

Six portrait frames from `IMG_8261.MOV` supplied 107 hand-picked rail intersections, fabric endpoints and foot or post ends. A robust perspective fit estimated the shared heights with a separate camera pose, focal length and radial-distortion coefficient for each frame. The fit held the footprint assumptions above fixed. The RMS reprojection residual was 4.3 pixels on 540 × 960 images. In a seventh frame, eight landmarks located the camera and ten additional landmarks gave a 5.2-pixel RMS residual. These pixel errors describe image alignment. Real-world height tolerances require an independent measurement. The cloth texture uses a cropped patch of the exposed weave in `IMG_8262.HEIC`.

[Fit observations and camera parameters](calibration/landmarks.json) · [Held-out frame](calibration/held_out_view.json) · [Visual comparison](calibration/alignment.jpg)

The first two characters of a landmark give left/right and front/back from the short-post side. The suffixes `s1…s4` denote shelf rail centers, `b1/b2` the side braces, `m0/m1` and `u0/u1` the two pairs of hook rails, and a trailing `c` the fabric endpoint. The saved poses transform rack coordinates into OpenCV camera coordinates. Divide camera X and Y by camera Z, apply radial scale `1 + k1*r²`, then apply the focal length and principal point.

## Integrate it with a robot

Place the whole directory beside your robot XML. A root-level include loads the fixed rack at the origin.

```xml
<mujoco model="robot_workcell">
  <include file="shoe_shelf_mujoco/rack.xml"/>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.05"/>
    <!-- Robot body or include goes here. -->
  </worldbody>
</mujoco>
```

To position the rack explicitly, use its material definitions and body contents as follows. Add a `freejoint` inside the body if the fixture should move.

```xml
<mujoco model="positioned_rack">
  <include file="shoe_shelf_mujoco/rack_assets.xml"/>
  <worldbody>
    <body name="shoe_rack" pos="0.6 0.2 0" quat="1 0 0 0">
      <include file="shoe_shelf_mujoco/rack_parts.xml"/>
    </body>
  </worldbody>
</mujoco>
```

After `mujoco.mj_forward(model, data)`, read `data.site("rack_tier_3_center").xpos` for a world-space placement target. Each tier also has a `rack_tier_N_front` site at the outer edge and rail-top height. The eight `rack_hook_ROW_STATION_cradle` sites locate the upper prongs. `slide_strap_top` and `slide_opening` move with the shoe. Target sites are in visualization group 4.

## Contact and inertia assumptions

Each deck uses three thin box colliders across the depth. They approximate a fabric surface with 3.5 mm of center sag and a flat central region. Cloth-wrapped rods define the actual front and rear edges. The tubular frame and open hooks collide directly. The slide sole uses six convex pieces and its arched strap uses eight. A finger can pass through its opening. Enable geom group 3 in the viewer to inspect the support and shoe colliders. Group 2 contains visual-only details.

The rack and slide are rigid. Fabric deflection under load, joint play, sole compression and strap flex are outside this model. The freestanding variant has a **calculated mass of 3.66 kg** from a 0.65 mm steel tube wall, solid hook wire and an assumed fabric areal density of 0.15 kg/m². Its center of mass is approximately 4.4 cm toward the tall posts and 82.2 cm above the floor. The slide mass is set to **0.18 kg**. These quantities, friction and contact softness are unmeasured. Use measured mass, balance and slip data for physical force or tipping predictions.

The starting sliding-friction coefficients are 0.65 for fabric, 0.45 for exposed steel, 0.80 for the feet and 0.75 for the slide. Pair behavior also depends on the contacting object's parameters and MuJoCo's contact mixing. [MuJoCo geom reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-geom)

Edit `geometry.json` to apply new measurements or contact coefficients, then run `python tools/build.py` and `python tools/validate.py`. The builder uses the Python standard library. The source-video fit remains available for comparison after a parameter change.

## Verified simulation behavior

- Twelve gravity drops covered three lateral positions and yaw angles on each of four tiers. In every case the slide settled on the intended tier. An off-rack drop reached the floor.
- A free 14 g test loop settled on each of the sixteen modeled prongs. The freestanding rack settled on all four feet.
- The gripper transferred the slide from tier 3 to tier 4. On MuJoCo 3.2.4 the slide cleared its source height by 4.8 cm after extraction, stayed within 4° of level in transport and reached tier 4 with zero gripper-to-rack contacts.
- The optional workspace running-shoe pair settled on tier 2 with both shoes independently movable.

[Recorded test results](validation.json) · [Transfer playback](transfer.mp4)
