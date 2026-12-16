# Configure mounted fingers

Select a standard assembly, or supply a customer-owned configuration file.
The offline resolver gives both paths the same checked contact map and identity.
Mounting orientation is independent of gripping direction. External gripping
is the default; internal gripping requires the explicit selection below.

## 2FG inward mounting

After building and sourcing the workspace:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=fake control:=conventional \
  mounting:=inward fingertip:=standard_silicone start_rviz:=true
```

The conventional panel receives an aperture range of **0-37 mm**. The physical
`finger_stroke` interval is **0.5-19 mm**; its lower endpoint is where the rubber
contact faces meet. The raw mechanism coordinate is unchanged. Outward remains
the default when no assembly is selected.

The same standard option is available for 2FG14:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg14 backend:=fake control:=conventional \
  mounting:=inward fingertip:=standard_silicone start_rviz:=true
```

The 2FG14 panel receives a geometry-derived aperture interval of **4.98-54.98
mm** across its **0-25 mm** physical finger stroke. These bounds describe the
selected CAD contact geometry; they do not claim physical metrology or rated
performance.

For MoveIt planning and execution on the fake backend:

```bash
ros2 launch onrobot_gripper_moveit_config moveit_gripper.launch.py \
  model:=2fg7 backend:=fake mounting:=inward
```

The same MoveIt fake-backend selection is available for 2FG14:

```bash
ros2 launch onrobot_gripper_moveit_config moveit_gripper.launch.py \
  model:=2fg14 backend:=fake mounting:=inward
```

Assembly selections support the fake and Isaac backends. MoveIt supports configured
assemblies on the fake backend. For standard silicone 2FG fingers in Isaac,
select the same mounting in the native bridge and ROS launch.
See [parallel-gripper conventional control](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#parallel-gripper-conventional-control).
Real control additionally requires explicit, consistent device settings,
as supplied by the 2FG7 silicone/aluminum presets.
Geometry-only presets, including 2FG14 and RG accessory selections, need a
configuration file with matching device settings for real control. Existing
model-only real-hardware launches remain unchanged.
Selecting an assembly in ROS does not modify an already open Isaac stage. The
configured launch uses the model's `realmesh_onrobot_<model>.urdf.xacro`; other
description wrappers are rejected. For direct robot composition, Xacro
mounting arguments affect geometry only: use
`include_ros2_control="false"` and a control description built from the same
resolved configuration rather than pairing inward geometry with stock limits.

## Match a physical assembly

Select the assembly installed on the gripper:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=real host:=192.168.1.1 control:=conventional \
  mounting:=outward fingertip:=standard_aluminum \
  configuration_mismatch_policy:=update start_rviz:=true
```

`update` is the default for an explicit assembly. On connection, the driver
compares mounted-finger settings, writes only differences while the gripper is
idle and unloaded, verifies readback, and refreshes aperture limits before control.
It logs a warning when settings change. Matching settings are not rewritten.
Use `configuration_mismatch_policy:=reject` to prevent setting changes and reject
a mismatch. A failed or partial update blocks control; it does not promise rollback.
The same checks run before reactivation and explicit recovery. This also applies
over RTU; see [connection setup](https://github.com/OnRobot/onrobot-ros2/blob/main/GETTING_STARTED.md).

A custom 2FG file needs its contact map plus `finger_length_m`,
`finger_height_m` and `fingertip_offset_m` in `device_settings`. The resolver checks
their consistency. The usable control interval is the intersection of the declared
assembly interval and the live device interval. Settings cannot prove that the
declared fingers are physically fitted: verify the mounting before launching.

For RG2 and RG6, a configuration file needs `fingertip_offset_m` in
`device_settings`. It must equal half the sum of the contact map's left and
right offsets, in increments of 0.1 mm. The RG mechanism dimensions remain
unchanged. The driver checks the requested offset on connection, activation and
recovery, using the same `update` or `reject` policy. Its visual joint follows
the configured contact map; measured aperture and mechanism angle remain
available separately. An offset that cannot be represented exactly is rejected,
so adjust the complete measured contact map rather than rounding just the setting.

## Conventional internal gripping

For a configured 2FG7 or 2FG14 assembly with an outer-contact map, select
`grip_direction:=internal`. Mounting can be inward or outward. For example,
try the panel without hardware:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=fake control:=conventional \
  mounting:=inward fingertip:=standard_silicone grip_direction:=internal \
  start_rviz:=true
```

The panel shows **internal span**, the distance between the outer contact
faces, in metres. **Grip / expand** increases this span; **Release / contract**
reduces it. Choose a target appropriate to the workpiece instead of an endpoint
when necessary. Force is a positive magnitude. Measured force retains the
device's sign convention. Stop/cancellation does not contract or release.

This selection starts `internal_gripper_controller/gripper_cmd`, using
`control_msgs/action/ParallelGripperCommand`. It replaces the external controller
for this launch, shares the same motion resources and cannot run alongside
realtime control. Direction is fixed for the launch. The normal
`gripper_controller/gripper_cmd` endpoint continues to mean external aperture
when `grip_direction:=external` (the default).

With the fake launch above running, send an internal-span target:

```bash
ros2 action send_goal /internal_gripper_controller/gripper_cmd \
  control_msgs/action/ParallelGripperCommand \
  "{command: {name: ['grip_stroke/internal_span'], position: [0.030], effort: [20.0], velocity: [0.050]}}"
```

Use the current `gripper_state_broadcaster/contact_spans` internal limits for
other configurations. The qualified command name identifies a contact span,
not another URDF joint. `grip_stroke` and
`GripperState.task_aperture` always retain external-aperture semantics.
Invalid feedback, changed limits or recovery abort the goal; send a new goal
after resolving the condition. A stall result is not proof of a secure grasp.

Configured fake and Isaac backends support this coordinate path. Real control
also requires the explicit, matched device settings described above. Custom
fingers need `internal_contact_offsets`; no stock outer-contact geometry is
inferred. RG internal and realtime internal control are not provided here.

## Aluminum and X-shaped tips

For 2FG7 aluminum tips, select `fingertip:=standard_aluminum` with either
`mounting:=inward` or `mounting:=outward` in the same fake/Isaac commands.
The aperture intervals are **1-39 mm** inward and **35-73 mm** outward.
These selections use the aluminum CAD and inertial data, not recolored silicone
fingers. They do not establish a payload rating.
The conventional Isaac controller supports these selections experimentally;
force accuracy remains unqualified. Use matching selections on the native bridge
and ROS launch, as described in the
[Isaac guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#parallel-gripper-conventional-control).

For RG2 or RG6 with inward X-shaped tips:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=rg2 backend:=fake control:=conventional \
  fingertip:=x_rubber start_rviz:=true
```

Use `model:=rg6` for RG6 or `control:=realtime` for realtime controls.
The external aperture ranges are **0-100.8 mm** for RG2 and **0-150.8 mm** for
RG6. They describe the gap between the outer contact patches against a broad,
flat workpiece. Objects seated inside the X grooves have different contact
geometry. The joint coordinate at zero aperture is nonzero; do not substitute
joint zero for fingertip contact. The same selector works with
`moveit_gripper.launch.py` on the fake backend.

These configurations preserve the linkage and use the existing accessory inertia
estimates. They do not establish an accessory payload rating or measured contact
force. Stock model-only launches remain unchanged.

## RG extensions

Select a 50 mm or 100 mm extension with standard or X-shaped rubber tips:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=rg2 backend:=fake control:=conventional \
  extension:=100mm fingertip:=x_rubber start_rviz:=true
```

Use `model:=rg6`, `extension:=50mm`, or `fingertip:=standard_rubber` as needed.
The same selectors work with fake-backend MoveIt. The catalog assemblies use
inward mounting. Extension length changes reach and inertia, not the actuator
linkage or its aperture-to-joint relationship.

| Gripper | Standard tips with either extension | X tips with either extension |
|---|---|---|
| RG2 | 0-97.1 mm | 0-96.8 mm |
| RG6 | 0-145 mm | 0-145.8 mm |

These are CAD contact spans, not accessory load ratings. Inertia comes from the
supplied estimates; validate loads and interference for your application.

## Three-finger stock configurations

For 3FG15 and 3FG25, select the fitted tip and mounting position together:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=3fg15 backend:=fake fingertip:=13_silicone fingertip_position:=2
```

| Model | `fingertip` choices | Showcase default |
|---|---|---|
| 3FG15 | `13_silicone`, `165_silicone`, `13_steel`, `10_steel`, `knurled` | `13_silicone`, position 2 |
| 3FG25 | `silicone`, `steel`, `knurled` | `silicone`, position 3 |

All choices support positions 1, 2 and 3. The nominal 13 mm silicone tip has
13.5 mm contact diameter in the supplied CAD. The knurled selection uses a
smooth steel mesh as an approximation. These selections do not establish
material friction or payload ratings.

With `backend:=real`, the driver checks finger length, height, mounting position
and tip diameter before enabling control. The default
`configuration_mismatch_policy:=update` changes differing device settings only
while idle and unloaded, verifies them and logs a warning. Use `reject` to
reject a mismatch without changing settings. A failed update blocks control;
settings may have changed partially. Verify the fitted hardware before retrying.
The same check runs on reactivation. Settings cannot detect which fingers are
physically installed. TCP and RTU use the same configuration check.

External diameter is the circle between the inner contact faces. Internal
diameter is the circle through the outer contact faces. Centre diameter is
measured through the fingertip centres. Mounting changes these ranges and the
closing limit; selecting internal grip does not change the mounting. Commands
use metres and force percentage. Real feedback remains measured, even if it
lies outside the CAD command range.

The real/fake descriptions and offline resolver share
`config/three_finger_configurations.yaml`. Inspect a stock selection with:

```bash
python3 -m onrobot_gripper_description.three_finger_configuration \
  --model 3fg25 --position 3 --fingertip silicone
```

Direct Xacro users select `fingertip_material` and `fingertip_position`.
The 3FG25 Xacro default remains position 2; the showcase uses position 3.
The companion [Isaac assets](https://github.com/OnRobot/onrobot-isaacsim#3fg-evaluation-assets)
use the same tip names in their `Fingertips` variant and mounting numbers in
`FingerPosition`. Both USD defaults use position 2.
The [MoveIt example](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_moveit_config/README.md#three-finger-unloaded-positioning)
uses the same stock selections for unloaded positioning, with
`fingertip_material` as its tip argument. Its real launch defaults to rejecting
settings mismatches. Custom 3FG fingers are not provided by this stock selection.
For unloaded Move control through Isaac, use the
[3FG bridge guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#3fg15-and-3fg25-unloaded-motion)
and select matching fingers in Isaac and ROS. This backend does not provide
Grip or realtime control. See the model guides for evaluation status.

## Inspect and export offline

```bash
RESOLVER="$(ros2 pkg prefix onrobot_gripper_description)/bin/resolve_tool_configuration"
"$RESOLVER" --operation list
"$RESOLVER" --model 2fg7 --mounting inward --operation explain
"$RESOLVER" --model 2fg14 --mounting inward --operation explain
"$RESOLVER" --model 2fg7 --mounting inward --operation export-custom > my_fingers.yaml
"$RESOLVER" --file my_fingers.yaml --operation validate
"$RESOLVER" --file my_fingers.yaml > resolved_fingers.yaml
"$RESOLVER" --resolved-file resolved_fingers.yaml
```

`--file` owns the mechanical configuration. Do not combine it with `--mounting`
or `--fingertip` or `--extension`. An optional `--model` asserts equality; it never overrides the
file. The resolver accepts `inward`/`inwards` and `outward`/`outwards` and rejects
unknown selections. Standard entries cover the existing stock configuration of
all four parallel models, plus inward silicone-fingertip assemblies for 2FG7 and
2FG14, aluminum-fingertip assemblies for 2FG7, and inward X-shaped tips for
RG2/RG6 and their 50/100 mm extensions. RG's stock selector is
`standard_rubber`, rather than a claim about rubber
composition.

The result contains an `assembly_hash`, the unchanged schema-2 planning hash,
derived consumer parameters, and capability availability. Namespaces, backend
and transport are not part of assembly identity. Referenced local resource
contents are hashed; relocating identical resources does not change identity.
Hashing/validation is not a physical verification or payload rating.

## Customer-owned files

The assembly envelope uses schema 1, independently of planning-profile schema 2.
All dimensions are metres, angles radians and masses kilograms. Required fields
are `schema_version`, `kind: custom`, `name`, positive `revision`, `model` and
`mounting`. Optional sections are:

| Section | Meaning |
|---|---|
| `device_settings` | Requested numerical finger settings; no device writes or readback implied. 2FG accepts `finger_length_m`, `finger_height_m`, `fingertip_offset_m`; RG accepts `fingertip_offset_m`. |
| `planning_profile` | Inline schema-2 data or a local profile filename; external aperture map and safe domain. The mechanism cannot be redefined by custom fingers. |
| `internal_contact_offsets` | Optional 2FG `left` and `right` outer-face offsets, using the same coordinate convention as the external planning profile. Required for explicit internal-span control. |
| `attachments` | Separate `left` and `right` rigid fingers, relative to the stable mounting frames. Boxes specify `size_m`; binary STL specifies `mesh`. Both specify `xyz_m`, `rpy_rad`. |
| `contact_material` | `static_friction`, `dynamic_friction`, `restitution`; application assumptions, not material certification. |
| `resources` | Local self-contained STL/DAE resources included in identity. DAE image/external dependencies are rejected. |
| `base_preset` | Optional provenance only; it grants no inherited performance claim. |

Mapped box contacts currently require axis-aligned faces. Their positions
must agree with the separate left/right offsets. Positive `mass_kg` on each box
enables analytical inertia; STL currently supports geometry, not dynamics.
Mesh coordinates are metres, without an implicit unit conversion.

For an internal-span map, declare both outer-face offsets explicitly. Each must
lie outside its corresponding external contact face and agree with any supplied
box geometry and device settings. The resolver preserves asymmetric contact
centres and the existing collision-safe physical-joint interval. Missing offsets
leave this mapping unavailable; custom fingers never inherit stock offsets.
Check availability with `--require internal_span_mapping`.

Configured 2FG fake/Isaac backends publish these spans on
`gripper_state_broadcaster/contact_spans` with their source marked as declared configuration. They follow
backend position feedback, not the command target, and become invalid when
feedback is unavailable. Publishing spans alone does not change grip direction
or the external aperture used by existing commands; select internal control
explicitly as described above.

Installed examples in `share/onrobot_gripper_description/examples/custom_fingers`:

- `settings_only.yaml`: noncatalog numerical settings without CAD. Valid offline,
  but intentionally cannot enable aperture control or collision planning.
- `asymmetric_boxes.yaml`: two unequal synthetic box fingers with mass/contact
  assumptions and a 1 mm grasp-center shift. This is an illustrative fixture,
  not a recommended physical finger design.
- `rg2_asymmetric_extensions.yaml` and `rg6_asymmetric_extensions.yaml`:
  unequal 75/82 mm rigid box attachments at the RG mounting frames. The boxes'
  local X axis extends along the finger; local Y defines the contact-face
  offset. These examples use custom dimensions and have no payload rating.

```bash
DESCRIPTION_SHARE="$(ros2 pkg prefix onrobot_gripper_description)/share/onrobot_gripper_description"
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=fake control:=conventional \
  tool_configuration:="$DESCRIPTION_SHARE/examples/custom_fingers/asymmetric_boxes.yaml"
```

Custom attachments replace stock fingertips; missing geometry never substitutes
stock tips. A mapped configuration without geometry can display the mechanism
alone, but MoveIt rejects it because collision geometry is missing. Use
`--require task_control`, `--require collision_planning` or
`--require custom_dynamics` to check the intended capability explicitly.
Standard geometry is identified by its `fingertip` selector; the `custom_*`
capabilities describe customer-supplied data only.

`--operation compare --readback settings.yaml` compares a supplied numerical
settings map offline. It does not verify mounting, identity, device readiness,
or all prerequisites for physical operation. Configuration is resolved once per
launch, and is not reloaded while running. Restart the simulation/control stack after edits.
Configured ROS state identifies the selected assembly as `assembly_<hash>` in
`finger_profile_name` rather than labeling it as the stock profile.

## Use the resolver without ROS

The C++17 library and CLIs have a standalone CMake build. From the ROS repository
checkout (keep its model directories together), with yaml-cpp and OpenSSL
development packages available:

```bash
cmake -S onrobot_gripper_description -B build-profiles \
  -DONROBOT_PROFILES_STANDALONE=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$PWD/install-profiles"
cmake --build build-profiles --parallel 2
cmake --install build-profiles
./install-profiles/bin/resolve_tool_configuration --model 2fg7 --mounting inward
./install-profiles/bin/resolve_tool_configuration --model 2fg14 --mounting inward
```

No ROS setup, node, SDK connection or simulator is required. CMake clients can
`find_package(onrobot_gripper_profiles REQUIRED)` and link
`onrobot::onrobot_gripper_description_profiles`. `ToolConfiguration` exposes
immutable typed requested settings, mounting, planning profile and identities.
Absent settings are optional values, not instructions to write zero.
For declared 2FG internal maps, `internalSpanLimits()`,
`planningJointToInternalSpan()` and `internalSpanToPlanningJoint()` provide bounds
and conversions without ROS. Values are metres; out-of-range inputs or a missing
map raise an error. These mappings describe geometry, not measured contact force.

Standalone Isaac users can pass the resolved YAML to
`tools/compose_tool_configuration.py` in the companion asset repository. It
requires `--resolver /path/to/resolve_tool_configuration` to recheck the snapshot.
It supports standard 2FG7/2FG14 selections, inward RG2/RG6 X-shaped tips and
50/100 mm extensions, and dynamic custom box fingers for all four models.
Keep its referenced canonical asset tree available alongside the generated
assembly.
