# Rendering many vehicles without lag: games, traffic simulators, OpenUSD and Isaac Sim

Research notes, December 3, 2026, for the live loop test (documentation/live-loop-test-v01.md). Each claim carries a
source link or is marked **[inference]**. Section 5 records what this branch then built and measured on this
workstation.

## 1. How games and traffic simulators do it

**GPU instancing / draw-call batching.** The basic method is to draw many copies of one mesh and material in a single draw call, with a per-instance buffer for transform and small values such as color. Unity batches only objects that share the same mesh and material, and per-instance values such as color go through MaterialPropertyBlocks ([Unity manual, GPU instancing](https://docs.unity3d.com/2019.3/Documentation/Manual/GPUInstancing.html)). `DrawMeshInstancedIndirect` reads its draw arguments from a GPU buffer, which suits GPU-side culling (same page).

**Unity DOTS / Entities Graphics.** Entities Graphics bakes objects into entities and builds BatchRendererGroup batches. Each draw command covers instances that share a mesh and material ([Entities Graphics performance](https://docs.unity3d.com/Packages/com.unity.entities.graphics@1.2/manual/entities-graphics-performance.html)). The batching has overhead, so with few objects it can be slower than plain GameObjects ([1.0 docs](https://docs.unity3d.com/Packages/com.unity.entities.graphics@1.0/manual/entities-graphics-performance.html)).

**Unreal Mass (City Sample / Matrix Awakens).** City Sample places traffic and parked cars with Mass spawners along ZoneGraph. Distant crowd members are vertex-animated static meshes rather than rigged characters ([City Sample docs](https://dev.epicgames.com/documentation/en-us/unreal-engine/city-sample-project-unreal-engine-demonstration)). MassLOD gives each entity one of four levels: High, Medium, Low or Off. Each level has a distance and a maximum entity count. Representation per level is a high-res actor, a low-res actor, an instanced static mesh (ISM), or nothing. Simulation can also update at a different frequency per LOD ([Mass overview](https://dev.epicgames.com/documentation/en-us/unreal-engine/overview-of-mass-gameplay-in-unreal-engine)). This is both render LOD and **simulation LOD**: near cars are full actors, far cars are ISM entries updated less often.

**HISM.** Hierarchical ISM adds a cluster tree over the instances for culling and LOD ([UE API](https://dev.epicgames.com/documentation/unreal-engine/API/Runtime/Engine/UHierarchicalInstancedStaticMesh-)). Community reports say per-instance distance culling needs dithered-LOD materials ([answer hub](https://answers.unrealengine.com/questions/566089/index.html)). That is not official.

**Cities: Skylines LOD and impostors.** When zoomed out, the game swaps in simplified LOD meshes and textures ([TM:PE wiki](https://github.com/CitiesSkylinesMods/TMPE/wiki/Vehicle-LODs-are-flashing)). Community guidance puts a typical LOD mesh at roughly 10 to 100 triangles. A loading mod warns at 600 or more triangles (Steam Workshop posts surfaced by search, e.g. [this discussion](https://steamcommunity.com/workshop/filedetails/discussion/667342976/1639789306562193628); the exact post was not opened). These are unverified community numbers.

**Culling.** Unreal combines distance culling (per actor or Cull Distance Volumes), view-frustum culling, and per-actor hardware occlusion queries ([UE culling docs](https://dev.epicgames.com/documentation/en-us/unreal-engine/visibility-and-occlusion-culling-in-unreal-engine)). The old UE3 docs say occlusion culling costs far more than distance culling ([UE3 docs](https://docs.unrealengine.com/udk/Three/VisibilityCulling.html)).

**Separate sim tick from render tick.** Run the simulation at a fixed step and draw by interpolating between the previous and current state. Godot calls this "physics interpolation" ([Godot docs](https://docs.godotengine.org/en/latest/tutorials/physics/interpolation/physics_interpolation_introduction.html)), and Defold computes the blend factor as leftover time divided by the step ([Defold example](https://defold.com/examples/physics/interpolation)). Interpolating toward the next tick adds about one tick of visual delay ([Lightyear book](https://cbournhonesque.github.io/lightyear/book/concepts/advanced_replication/visual_interpolation.html)).

**CARLA–SUMO co-simulation.** SUMO vtypes map to CARLA blueprints through `vtypes.json`. The bridge steps both simulators in sync at a default 0.05 s step ([CARLA docs](https://carla.readthedocs.io/en/latest/adv_sumo/)). The docs don't say whether SUMO cars are teleported or driven by physics in CARLA. Research platforms use the same pattern: SUMO drives background traffic, the 3D engine renders it, and a few ego cars get high-fidelity treatment ([arXiv 2504.17968](https://arxiv.org/pdf/2504.17968)).

## 2. OpenUSD mechanisms

**References vs payloads.** Payloads work like references but can be loaded and unloaded on demand. They are weaker in LIVRPS order ([Learn OpenUSD](https://docs.nvidia.com/learn-openusd/latest/creating-composition-arcs/references-payloads/what-are-payloads.html)). Opening a stage with `InitialLoadSet.LoadNone` leaves payloads unloaded, and stage masking is the only other stage-level restriction ([AOUSD forum](https://forum.aousd.org/t/usdstage-open-with-usdstage-loadnone/1144)). A suggested pattern is heavy data behind unloaded payloads with an authored extent, opened with LoadNone and loaded asynchronously ([AOUSD forum](https://forum.aousd.org/t/suggestions-on-creating-usd-scenes-fast-while-rendering-them/1878)). Payloads speed up loading but do nothing for per-frame motion. **[inference]**

**Scenegraph instancing (`instanceable = true`).** Prims that bring in the same composed content share one implicit prototype ([Pixar docs](https://graphics.pixar.com/usd/docs/api/_usd__page__scenegraph_instancing.html)). In one NVIDIA exercise this cut 44,408 prims to 1,711 ([exercise](https://docs.nvidia.com/learn-openusd/latest/asset-modularity-instancing/authoring-scenegraph-instancing/exercise-authoring-scenegraph-instancing.html)). Descendants of an instance are read-only proxies. Transform and visibility on the instance root don't create new prototypes, but different variant selections or arcs do ([NVIDIA instancing guide](https://docs.nvidia.com/learn-openusd/latest/asset-modularity-instancing/authoring-scenegraph-instancing/scenegraph-instancing-intro.html)). Each instance is still its own prim with its own xform to write every frame. **[inference]**

**`UsdGeom.PointInstancer`.** One prim holds the arrays `protoIndices` (int), `positions` (point3f), `orientations` (quath), `scales`, optional `ids`, `velocities`/`angularVelocities` and `invisibleIds`. A `prototypes` relationship lists the prototype roots ([Pixar API](https://graphics.pixar.com/usd/release/api/class_usd_geom_point_instancer.html)). The instance count is the length of `protoIndices` (same page). `invisibleIds` hides instances that switch on and off over time, while `inactiveIds` prunes them ([Refining point instances](https://docs.nvidia.com/learn-openusd/latest/asset-modularity-instancing/refining-point-instances.html)). Primvars authored on the instancer with `vertex` interpolation apply per instance. A prototype's own primvar value overrides the instancer's, so it must be blocked (same page). NVIDIA staff call the PointInstancer the "least worst" way to add and remove objects every frame: you change arrays instead of creating and deleting prims ([NVIDIA forum](https://forums.developer.nvidia.com/t/supported-threading-model-for-updating-usd-fabric-off-the-main-thread/386491)).

**Variant sets for LOD; session layer.** A common use of the session layer is variant selection, for example picking an LOD. Session-layer edits are not saved on export ([UsdStage docs via SideFX HDK](https://www.sidefx.com/docs/hdk/class_usd_stage.html)). Runtime-only edits such as colors, LOD picks and live transforms belong there. **[inference]**

**`Sdf.ChangeBlock`.** A ChangeBlock holds change notices until the outermost block closes. OpenUSD recommends batching edits through the Sdf API inside one block. Usd-level APIs are unsafe while a block is open ([OpenUSD API](https://openusd.org/dev/api/class_sdf_change_block.html)). In practice it turns about 8,000 notices into one ([NVIDIA forum](https://forums.developer.nvidia.com/t/improving-performance-when-creating-many-references/342627)).

**Tradeoffs for moving cars every frame**

| Approach | Per-frame work | Evidence |
|---|---|---|
| (a) One Xform reference per car, set via USD | N attribute writes, N notices, Hydra re-sync per prim | One Kit user saw 110–120 FPS drop to 45–50 when moving just 20 objects via USD xform ops. A ChangeBlock got them to ~300 objects on a laptop 3080, and NVIDIA staff said usdrt would do much better ([forum](https://forums.developer.nvidia.com/t/game-like-update-loop-with-transform-operations/312471)) |
| (b) Instanceable references | Same writes as (a); memory and load are smaller | Read-only descendants; color by variant/prototype ([NVIDIA guide](https://docs.nvidia.com/learn-openusd/latest/asset-modularity-instancing/authoring-scenegraph-instancing/scenegraph-instancing-intro.html)) |
| (c) PointInstancer | 2 array writes (positions, orientations) on 1 prim | Single array plus hardware instancing ([NVIDIA forum](https://forums.developer.nvidia.com/t/improving-performance-when-creating-many-references/342627)); no per-instance physics bodies (same) |

## 3. Omniverse / Isaac Sim specifics

**Fabric and USDRT.** Fabric is an in-memory, high-throughput store that renderers read. USDRT is a USD-like API over Fabric in C++ and Python. Write speed is rated "Slow" for USD, "Fast" for USDRT and "Fastest" for Fabric. Fabric data is transient and need not go back to USD ([USD, Fabric and USDRT](https://docs.omniverse.nvidia.com/kit/docs/usdrt.scenegraph/latest/usd_fabric_usdrt.html)). With the Fabric Scene Delegate (FSD), the per-frame loop goes like this ([FSD integration](https://docs.omniverse.nvidia.com/kit/docs/usdrt.scenegraph/latest/fabricsd/integration.html)):

1. Call `SynchronizeToFabric()`.
2. Write each prim's `omni:fabric:localMatrix` via `GetFabricHierarchyLocalMatrixAttr().Set()`.
3. Call `update_world_xforms()` once before rendering.

The docs list no vectorized USDRT write (same page). FSD handles far more per-frame changes than OmniHydra but uses more memory. OmniHydra is the default up to Kit 108 and FSD from Kit 109. Both fully support PointInstancers and scenegraph instancing ([FSD vs OmniHydra](https://docs.omniverse.nvidia.com/kit/docs/usdrt.scenegraph/latest/fabricsd/fsd_vs_omnihydra.html)). Isaac Sim 5.0 is on Kit 107.3.1 ([search result citing release notes](https://docs.isaacsim.omniverse.nvidia.com/5.0.0/overview/release_notes.html)) and 5.1 is on Kit 107.3.3 ([5.1 notes](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/overview/release_notes.html)). So 4.x and 5.x run OmniHydra by default unless FSD is turned on. **[inference from the Kit version table]**

**PointInstancer in RTX: known issues.**
- On Isaac Sim 5.1 with Fabric enabled, `invisibleIds` changes did not reach the viewport. NVIDIA says this is fixed in 6.0.1 ([forum](https://forums.developer.nvidia.com/t/fabric-and-pointinstancers-in-omniverse/377676)).
- Per-instance material color through primvars on a PointInstancer did not work for one user in Feb 2025. **Separate prototypes, each with its own material, did work** ([forum](https://forums.developer.nvidia.com/t/point-instancer-material-color-and-primvars/322479)).
- Instancer `displayColor` reportedly worked from Kit 106 on (same thread). An older RTX issue, OM-54856, covered displayColor on points ([forum](https://forums.developer.nvidia.com/t/applying-per-vertex-color-to-point-cloud/236737)).
- Writing an 80,002-entry `protoIndices` in Isaac Sim took about 66 s. The cause turned out to be PhysX on the assets, not the instancer ([AOUSD forum](https://forum.aousd.org/t/performance-issue-when-updating-pointinstancer/1797)). Keep the prototypes free of physics APIs.

**Isaac Sim tips.** The handbook recommends the following ([handbook 5.1](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/reference_material/sim_performance_optimization_handbook.html)):
- Disable unneeded colliders.
- Hide lights and use RTX real-time mode.
- Use DLSS Performance mode (`--/rtx/post/dlss/execMode=0`).
- Set `disable_viewport_updates=True` when headless.
- Use instanceable prims for repeated meshes.

PointInstancer instances share one prototype's physics and are not separate rigid bodies ([forum](https://forums.developer.nvidia.com/t/improving-performance-when-creating-many-references/342627)). For kinematic replay, a car with no `RigidBodyAPI`/collider costs PhysX nothing. Only the transform writes and rendering cost anything. **[inference]**

## 4. Recommendation: 200–600 SUMO cars, kinematic, RTX 5070, Isaac Sim 4.x/5.x

**Architecture: one `UsdGeom.PointInstancer` for all background and policy cars, with one prototype per (body model × role).**

1. **Prototypes.** Define them under the instancer, for example `Protos/sedan_human` and `Protos/sedan_policy`. Each references the same car mesh, but its material binding is overridden on a non-instanced wrapper, such as grey/white vs a bright policy color. Two prototypes with their own materials is the method reported to work in RTX. Per-instance primvar color is unconfirmed there ([forum](https://forums.developer.nvidia.com/t/point-instancer-material-color-and-primvars/322479)). Add more prototype pairs for trucks if needed. Strip all physics schemas from prototypes ([AOUSD forum](https://forum.aousd.org/t/performance-issue-when-updating-pointinstancer/1797)).
2. **Fixed slots.** Allocate a fixed capacity, for example 640 slots, and map SUMO vehicle IDs to slots in Python. That keeps array lengths constant and avoids creating or deleting prims, which NVIDIA advises against ([forum](https://forums.developer.nvidia.com/t/supported-threading-model-for-updating-usd-fabric-off-the-main-thread/386491)). Hide free slots by moving them far below the road or setting scale 0 rather than via `invisibleIds`, because of the Fabric bug in 5.1 ([forum](https://forums.developer.nvidia.com/t/fabric-and-pointinstancers-in-omniverse/377676)). **[inference: parking/scale-0 workaround is untested]**
3. **Per-frame update.** Convert SUMO x, y, z and heading to `Vt.Vec3fArray` positions and `Vt.QuathArray` orientations with numpy (`Vt.Vec3fArray.FromNumpy`). Write each array once per render frame. Write `protoIndices` only when a car's role changes, so the policy share can change mid-run. That is 2 to 3 attribute writes per frame instead of 600. Put these runtime edits on the session layer. **[inference]**
4. **Tick split.** Keep the SUMO step (for example 0.1 s) and interpolate positions and headings linearly between the last two SUMO states at the render rate (Godot/Defold pattern above). For kinematic replays of saved runs, the states are already on disk. Label any film from this path a kinematic replay, never physics.
5. **LOD and culling.** On one highway corridor, 600 cars of a mid-poly model (roughly 10–50k triangles) should fit within VRAM, and RTX traces instances against one shared BLAS. **[inference]** A far LOD variant set is optional. Turn on DLSS Performance and few lights first ([handbook](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/reference_material/sim_performance_optimization_handbook.html)).

**Expected costs [inference, to be measured].** Per frame, the data is 600 × (12 B position + 8 B quath) ≈ 12 KB, so Python packing should take well under 1 ms. The Hydra/RTX cost of one changed instancer should be one instancer re-sync, not 600 prim re-syncs. Frame time should then depend on RTX resolution and lighting more than car count. Option (a) through plain USD may fall well short of real time at 600 cars, going by the 20-object FPS drop above.

**Fallback if per-car prims are needed** (labels, per-car camera targets, spinning wheels): use per-car Xforms, optionally instanceable, and write `omni:fabric:localMatrix` through USDRT with FSD enabled, then call `update_world_xforms()` once per frame ([FSD integration](https://docs.omniverse.nvidia.com/kit/docs/usdrt.scenegraph/latest/fabricsd/integration.html)). Color by referencing one of two asset variants. Benchmark FSD on Kit 107 before committing, because the 107.3 line had several FSD fixes ([Kit 107.3.1 notes](https://docs.omniverse.nvidia.com/dev-guide/latest/release-notes/107_3_1.html)).

**Hybrid for films.** Use the PointInstancer for the crowd, and "promote" the few hero or policy cars near the camera to full per-car prims. Promotion means deactivating the instance and referencing the full asset at the same transform ([Refining point instances](https://docs.nvidia.com/learn-openusd/latest/asset-modularity-instancing/refining-point-instances.html)). This is the USD analogue of Mass's actor/ISM switch.

**First check to run:** a timed test of 600 slots in Isaac Sim 5.x with OmniHydra and then FSD, logging frame time per approach. No numbers above have been measured here.

## 5. What this branch built and measured (December 3, 2026)

Section 4's architecture is the default in `scripts/live_isaac_viewer.py`:

- one PointInstancer with two prototypes (SUMO and policy, each with its own material);
- 640 fixed slots, with SUMO ids mapped to slots in Python;
- unused slots parked below the road and also listed in `invisibleIds`;
- positions, orientations and prototype indices written once per frame inside an `Sdf.ChangeBlock`;
- SUMO's 0.1 s frames blended at the render rate.

The road is a payload. The prototypes reference one vehicle layer, and a `detail` variant set holds the full car
model (itself a payload) and a block proxy.

The first check of section 4 was run in Isaac Sim 6.0.1-rc.7 on an RTX 5070, headless at 1280×720, with the full car
model, for 600 slots:

| Fleet mode | 100 cars | 300 cars | 600 cars |
|---|---|---|---|
| PointInstancer | 148 FPS | 118 FPS | 99 FPS |
| Instanceable references (one prim per car) | 96 FPS | 45 FPS | 26 FPS |
| Plain references (one prim per car) | 38 FPS | 16 FPS | 9 FPS |

FSD and USDRT were not tried. Details and caveats are in documentation/live-loop-test-v01.md.
