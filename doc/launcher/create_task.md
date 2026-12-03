# Create task

English | [中文](create_task_zh.md) · [Back to README](../../README.md#sim-launcher)

The "Create task" page combines a scene USD with one or more "robot + end effector" combinations and generates simulation tasks that are ready to launch: robot, cameras and DDS as in the reference tasks. It is the graphical front end of `tools/create_usd_task.py`.

Generated tasks go to `tasks/usd_tasks/<name>_<robot>/`; that package imports every task in it automatically, so generating tasks only **adds** files and never modifies existing ones. Once generated, the tasks appear on the "Launch sim" page right away.

![Create task page](../../img/launcher/create_task_en.png)

## Steps

### 1. Scene USD

Enter the USD path or click "Browse" to pick it with the built-in file browser (`.usd` / `.usda` / `.usdc` / `.usdz`). Scenes imported before are listed below; click one to use it.

> The sources of imported scenes are in `assets/scenes/<scene>/src/`; select the original USD there, not the copy rewritten during task generation.

### 2. Robot + end effector (required)

Select one or more in the drop-down; each combination produces one task. Available combinations include G1 29-DoF · Dex1 / Dex3 / Inspire, G1-D · Dex1 / Dex3, R1-A7-D · Dex1 / Dex2-5, H2-D · Dex1.

### 3. Task name and robot pose

- **Task name** (required): letters, digits and `-` only, starting with a letter, 2–41 characters long, e.g. `Kitchen`, `Warehouse-Shelf`. The task IDs that will be generated are shown below as you type, e.g. `Isaac-Kitchen-G1D-Dex1-Joint`.
- **Robot pose**:
  - **Auto**: stands at the prim named `RobotBase` if the USD has one; otherwise at the best work surface; otherwise on the most open floor area of the scene.
  - **Pick in scene…**: opens a top view to pick a suggested placement or place the robot by hand, see [Picking the robot pose in the scene](pose_picker.md).

### 4. Lighting

| Option | Description |
|---|---|
| Dome light | Auto (no dome light if the scene has lights) / Add dome light / No dome light; when added, intensity and color can be set. Dome light comes from the sky; indoors it is blocked by walls and ceilings, suited to outdoor or open scenes |
| Scene light multiplier | The lights inside the USD (ceiling lights, downlights, …), with shadows. 1 = as is, 0 = off |
| Renderer ambient intensity | On by default in Isaac Lab (intensity 1), no shadows, lights every surface evenly (even in closed rooms) — bright but flat; lower it or set 0 to let the scene lights decide |
| Keep the robot's metallic look | Off by default: without an open dome light to reflect, metal parts turn black |

With all three lights off the scene would be black, and the page refuses to generate. After generation you can also change `dome_light` / `dome_color` / `scene_lights` / `ambient_light` / `robot_metallic` in the SPEC of `tasks/common_scene/usd_scene_<name>.py`; restart the sim to apply.

### 5. Options

| Option | Default | Description | Command line |
|---|---|---|---|
| Check scene physics after generation | on | The first task runs 1000 steps headless on the GPU (about 2–4 min per scene, shared by all robots of a scene); checks see below | `--no-scene-check` to turn off |
| Repair automatically if the check fails | on | Reruns the check with other physics parameter sets (up to 4, each taking as long as one check) and writes the best one to the scene config | `--no-scene-repair` to turn off, `--repair-tries` number of sets |
| Headless check and preview render after generation | off | About 1–2 min per task; renders a preview looking diagonally at the work area from behind the robot's left, replacing the top view | `--check` |
| Overwrite generated files that were edited by hand | off | By default regenerating does not overwrite files edited by hand | `--force` |

### 6. Analyze or generate

- **Analyze scene (writes nothing)**: only analyzes the scene (floor, obstacles, work surfaces, placement) and shows the result under "Output" on the right; generate once it looks right.
- **Generate tasks**: runs "Checking the files the scene depends on → Downloading network sub-assets (if any) → Analyzing the scene → Computing robot placement → Copying scene assets → Writing task files → Rendering previews → Checking scene physics"; the right side shows a progress bar, the current stage, the elapsed time and the log. Click "Stop" at any time (files already written are not rolled back; regenerate with overwrite checked).

When it finishes, the output area lists the generated tasks; "Go to launch →" jumps to the Launch sim page. It also reports whether the scene assets are complete and how to adjust the robot placement (edit `pos` / `yaw_deg` / `joint_pos` in the scene SPEC, save and restart the sim). During generation a top-view placement image `img/tasks/<task>.jpg` is written right away as the preview in the task list.

## Scene physics check and repair

Checks:

- objects falling off their support while settling at start-up, upright objects knocked over (bottles, cans);
- objects sliding (> 2 cm), tipping over (> 30°) or becoming NaN while the robot stands still, and the number of objects creeping slowly (2–20 mm);
- whether furniture joints get pushed;
- whether objects return to their places after a reset.

The automatic repair tries the physics parameter sets in `SCENE_REPAIRS` of `create_usd_task.py`, writes the best one to `SPEC["physics_fixes"]` of the scene config and lists the numbers before and after. Objects that are still unstable are listed as usual; in the SPEC you can replace their colliders with `box_colliders` / `tray_colliders` or move them away with `prop_offsets`.

Generic fixes are also applied every time a task is launched (`stabilize_scene_physics` in `tasks/common_scene/usd_scene.py`, no need to recreate the task): item convex hulls with more than 60 vertices are replaced by 60-point hulls that keep a flat bottom (otherwise PhysX on the GPU reduces them to 64 points and cuts off the bottom of cans / bottles, which then fall over at start-up); box-shaped static meshes (floors, walls, shelves, table tops) collide as boxes.

## Scene assets

**Everything lives in `assets/scenes/<scene>/`**: `src/` holds the files used from the USD's folder, `external/<absolute path>` the local files outside the USD's folder (e.g. a shared asset library), `remote/` the downloaded network sub-assets. References in the copy are rewritten to relative paths pointing to these copies; after creation it is checked automatically that the copy no longer loads any file from outside the folder (except the MDL library that ships with Isaac Sim). So whoever gets `assets/scenes/<scene>/` (and the task code) has the complete scene. Assets that do not exist on this machine cannot be copied; they are only reported.

**Stored once**: however many task names and robots a USD is used for, they all share this one copy (`source.json` in the folder records the original path and a content fingerprint of the main file; creating again only adds new / updated files). Each task name has its own scene config `tasks/common_scene/usd_scene_<name>.py` (placement of each robot, lighting), all pointing to the shared scene.

**Complete copies**: besides the USD's own dependencies, relative imports inside MDL materials (e.g. `OmniPBR.mdl` → `OmniPBR_ClearCoat.mdl` → `OmniPBRBase.mdl` of SimReady assets) and textures referenced by relative paths are resolved too; the copy is checked afterwards and anything missing is added. Without an MDL module the material fails to compile and the object renders red. With "Headless check" ticked, the run log is also scanned for MDL compile errors, missing material nodes and resources that cannot be opened.

## Network sub-assets

Assets referenced by `http(s)://` in the USD (e.g. the NVIDIA Isaac asset library):

1. "Analyze scene" lists the number of sub-assets to download and where they come from;
2. "Generate tasks" asks for confirmation before downloading (`create_usd_task.py --allow-download`; without confirmation the tool stops before writing any file and the page offers a "Download and generate tasks" button);
3. downloads include, recursively, the sublayers, materials (MDL) and textures they depend on, stored in the shared cache `data/launcher/remote_cache/<host>/<path>` and linked into `assets/scenes/<scene>/remote/`; network references in the copy are rewritten to local paths (the original USD is unchanged), so the task works offline afterwards.

`omniverse://` (Nucleus) addresses cannot be downloaded; they are only reported, and those objects will not be in the task.

## Command line

What the page does is equivalent to:

```bash
python tools/create_usd_task.py --usd /path/to/scene.usd --name Kitchen --robots g1d-dex1,r1a7d-dex1
python tools/create_usd_task.py --usd /path/to/scene.usd --dry-run    # analyze only, write nothing (= "Analyze scene")
python tools/create_usd_task.py --help                                 # all arguments
```

An Agent can do the same with `suggest_robot_poses` + `create_task_from_usd` + `job_status`, see [Agent](agent.md).
