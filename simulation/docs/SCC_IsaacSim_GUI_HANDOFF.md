# Isaac Sim GUI on BU SCC: hand-off for teammates and their AI agents

From Cheongjae Lee (CJ, SCC user `clee0625`), 2026-11-18.
Audience: a teammate's LLM agent helping them open the full Isaac Sim GUI on the SCC. The human runs the commands in the OnDemand Desktop; the agent guides, reads the output and reports.
Sources: CJ's working session on 2026-11-07 (logs in `users/clee0625/vgl/`), BU support emails from Brian Gregor (RCS), 2026-11-05/06, and checks made on 2026-11-18.

## 0. Rules for the agent (read first)

1. **Write only in your user's own folder**, `/projectnb/ece601/EC601_Manimo/users/<their SCC user>/`, and in their own `cache/<user>` and `logs/<user>` folders. Everything else is read-only: `users/clee0625/`, `users/sun1104/`, `scripts/`, `containers/`. Never edit, move or delete files there.
2. **Never submit, hold or cancel another person's jobs.** Don't reuse someone else's `.qsub` files without copying and renaming them.
3. **Never ask for, paste or store passwords, tokens or keys.** The BU login is done by the human in the browser.
4. **Don't invent facts.** Each step below is tagged VERIFIED (seen working by CJ) or UNVERIFIED. If a step fails, stop, collect the output, and report it (section 8). Don't try random fixes on shared resources.
5. **Ask the human before** anything that uses a GPU allocation or builds a 12 GB container.
6. **Don't change `CUDA_VISIBLE_DEVICES`** (BU's advice).

## 1. Background (why the extra steps exist)

| Fact | Status |
|---|---|
| SCC GPUs default to `Exclusive_Process` compute mode. Vulkan then can't create a device (`vkCreateDevice failed`), so the GUI and video fail while headless CUDA training works | VERIFIED |
| Fix part 1 (BU): ask for Default compute mode with `-v COMPUTE_MODE=Default` | VERIFIED |
| Fix part 2 (BU): `vk_follow_cuda.sh` sets `DRI_PRIME` and `SINGULARITYENV_DRI_PRIME` from `CUDA_VISIBLE_DEVICES`, so Vulkan uses the assigned GPU | VERIFIED (used in the working session) |
| Fix part 3: a container with VirtualGL, launched with `vglrun` | VERIFIED (GUI opened 2026-11-07) |
| Rendering in plain `qsub` batch jobs still fails (`vkCreateDevice failed`, last tried 2026-11-17) | VERIFIED. Use the OnDemand Desktop |
| DLSS/NGX and the OptiX denoiser fail, so the default Real-Time 2.0 renderer looks grainy | VERIFIED. Use "Minimal" |

## 2. Names (set in every new terminal)

```bash
P=/projectnb/ece601/EC601_Manimo
U=$P/users/$USER
CJ=$P/users/clee0625/vgl          # read-only for you
mkdir -p $U/vgl
```

## 3. Step 1: start a GPU desktop in Default mode (human does this)

1. Open https://scc-ondemand2.bu.edu → **Interactive Apps → Desktop**.
2. Project `ece601`, **1 GPU**.
3. In **Extra qsub arguments**, enter exactly:

```
-v COMPUTE_MODE=Default
```

4. Launch. Then open a terminal **inside the desktop**. The OnDemand web shell is outside the desktop job, so GPU commands don't work there.

Tips:

- Open the desktop (noVNC) in a normal browser tab. A small embedded browser resized the desktop session.
- Idle interactive GPU sessions are killed after about 2 h (BU's SCC tutorial).

## 4. Step 2: check the GPU and point Vulkan at it

```bash
cp $CJ/vk_follow_cuda.sh $U/vgl/ && cat $U/vgl/vk_follow_cuda.sh      # read it before sourcing
nvidia-smi --query-gpu=index,name,compute_mode --format=csv
source $U/vgl/vk_follow_cuda.sh
echo "CUDA_VISIBLE_DEVICES=$CUDA_VISIBLE_DEVICES DRI_PRIME=$DRI_PRIME SINGULARITYENV_DRI_PRIME=$SINGULARITYENV_DRI_PRIME"
```

- Expected: your GPU's row says `Default`, and `DRI_PRIME` has a value.
- Stop if it says `Exclusive_Process`: the qsub argument didn't apply.
- BU's copy of the script is also at `/net/geo/scratch/bgregor/to_cheongjae/`.
- Source it again in every new terminal; the variables don't carry over.

## 5. Step 3: get the VirtualGL container (choose A or B)

The shared `containers/isaaclab.sif` (Isaac Lab 3.0.0 + Isaac Sim 6.2.0) has no VirtualGL, so you need the extended one.

### Option A: use CJ's built container read-only (faster, recommended)

- `$CJ/isaaclab_vgl.sif` (12 GB, built 2026-11-07) is readable by group `ece601`. This is the container the GUI worked with.
- Use it in place. Don't copy it (it wastes 12 GB of the team's quota). Never write into CJ's folder.

```bash
ls -l $CJ/isaaclab_vgl.sif                       # must be readable (-rwxr-xr-x)
cp $CJ/isaaclab_vgl_run.sh $U/vgl/               # CJ's launcher already points at his sif: no edit needed
SIF=$CJ/isaaclab_vgl.sif
```

Risk: if CJ rebuilds or moves his sif, your runs change with it. If he says he's rebuilding, use Option B.

### Option B: build your own container (independent, about 10 min plus 12 GB)

Ask the human first (step 0, rule 5). Build on a **login node** (`scc-i01` or `scc-i02`), not in the desktop. Keep the temp dir on `/scratch`: fakeroot failed when it was on /projectnb.

```bash
cp $CJ/isaaclab_vgl.def $U/vgl/ && cat $U/vgl/isaaclab_vgl.def
mkdir -p /scratch/$USER/sbuild
cd $U/vgl
SINGULARITY_TMPDIR=/scratch/$USER/sbuild singularity build --fakeroot isaaclab_vgl.sif isaaclab_vgl.def 2>&1 | tee build.log | tail -20
cp $CJ/isaaclab_vgl_run.sh $U/vgl/
sed -i "s#/projectnb/ece601/EC601_Manimo/users/clee0625/vgl/isaaclab_vgl.sif#$U/vgl/isaaclab_vgl.sif#" $U/vgl/isaaclab_vgl_run.sh
grep -n isaaclab_vgl.sif $U/vgl/isaaclab_vgl_run.sh            # must show YOUR path now
SIF=$U/vgl/isaaclab_vgl.sif
```

What the def file does (BU's template):

- `Bootstrap: localimage`, `From: $P/containers/isaaclab.sif`.
- `%post` runs `apt-get update` and installs VirtualGL 3.1.1 from the VirtualGL GitHub `.deb`.
- It writes `/usr/share/glvnd/egl_vendor.d/10_nvidia.json` pointing at `libEGL_nvidia.so.0`.

Mistakes CJ hit in his first def file: a `Boostrap` typo and a missing `apt-get update`.

## 6. Step 4: the run script, and the folders it needs

The script `isaaclab_vgl_run.sh` (VERIFIED, read 2026-11-18) does this:

- Calls BU's wrapper `scc-singularity exec --nv`, which adds the SCC mounts.
- Binds `-B $P` and `-B /scratch`.
- Binds per-user caches from `$P/cache/$USER/{kit,kitdata,ov,pip,glcache,computecache,warp}`.
- Binds `$P/logs/$USER` → `/workspace/isaaclab/logs`.
- Sets `ACCEPT_EULA=Y PRIVACY_CONSENT=Y` and starts in `/workspace/isaaclab`.

`ACCEPT_EULA=Y` accepts NVIDIA's EULA. Tell the human that, and let them decide.

Create the bind folders first. UNVERIFIED that they're missing for a new user, but Singularity stops if a bind source doesn't exist:

```bash
mkdir -p $P/cache/$USER/{kit,kitdata,ov,pip,glcache,computecache,warp} $P/logs/$USER
```

## 7. Step 5: check, then open the GUI (inside the desktop terminal)

Run the compatibility check first (VERIFIED script name):

```bash
$U/vgl/isaaclab_vgl_run.sh vglrun /isaac-sim/isaac-sim.compatibility_check.sh 2>&1 | tee $U/vgl/compat_$(date +%m%d_%H%M).txt | tail -40
```

Then open the GUI:

```bash
$U/vgl/isaaclab_vgl_run.sh vglrun /isaac-sim/isaac-sim.sh 2>&1 | tee $U/vgl/gui_$(date +%m%d_%H%M).txt
```

- VERIFIED: `/isaac-sim/isaac-sim.sh` starts `apps/isaacsim.exp.full.kit`, the same app CJ's working log loaded ("Isaac Sim Full Version: 6.2.0", `app ready` after 33 s). `isaacsim` is not on the PATH in this container.
- UNVERIFIED: placing `vglrun` inside the container, in front of the command. This follows BU's comment in the def file. CJ's history doesn't record the exact line from the working session.
- The first start can take several minutes (shader compile). Wait for `app ready` in the log before calling it a hang.

**Harmless messages** (they also appear in CJ's working log; ignore them):

- `WARNING: While bind mounting '/scratch:/scratch': destination is already in the mount point list`
- `ERROR: ld.so: object '/usr/local/lib/libcarb.env.shim.so' from /etc/ld.so.preload cannot be preloaded ... ignored.`
- `[Warning] [usd.schema.isaac.robot_schema.utils] Robot at /World/landerpi_mecanum has joints missing from schema relationship` (when the LanderPi loads)

**Real failures** (stop and report):

- `vkCreateDevice failed`, `No device could be created`, `ERROR_INITIALIZATION_FAILED`
- No window, or a black window, with GLX/X11 errors
- `no kernel image` (wrong GPU type)

In the GUI:

- Render settings: choose **Minimal** and raise the resolution.
- LanderPi: it flipped over, or PhysX crashed, when its joints were driven. Settings that reduced this, for inspection only: `base_link` mass 50 kg, max joint force 0.6, self-collision off, a fixed joint on the base. Don't save these into the training asset.
- ROS 2 control of the robot is **not** set up in this GUI path.

## 8. Report back to the human (and to CJ)

```
Option used:    A (CJ's sif) / B (own sif)
Node + GPU:     hostname, CUDA_VISIBLE_DEVICES, nvidia-smi line (step 2)
DRI_PRIME:      value (step 2)
Compat check:   pass / fail + first real error (section 7 list)
GUI:            app ready? window shown / black / none + first error lines
Log files:      paths in users/<user>/vgl/
```

If it still fails, the human can email help@scc.bu.edu and mention CJ's ticket from 2026-11-05 (Brian Gregor).

## 9. Optional: headless video or frames (no window)

- Same desktop and steps 1–2, but run with `env -u DISPLAY` (this setup has no `--headless` flag).
- Script example: `SPRINT3/code/tools/arm_verify.py` uses `KitVisualizerCfg(headless=True, eye, lookat, 1280x720)` and sets `/rtx/post/aa/op` = 1 for TAA.
- Batch `qsub` jobs that only train (no rendering) need `-l gpu_t=L40S`: an older GPU on scc-201 failed with "no kernel image".

---
Sources: BU support emails to CJ, 2026-11-05/06 (`COMPUTE_MODE=Default`, `vk_follow_cuda.sh`, the def template, `scc-singularity`); BU RCS "Using the SCC" tutorial (B. Gregor); CJ's logs `users/clee0625/vgl/{build.log,compat_vgl.txt,gui_vgl.txt,play_vgl.txt}`; Isaac Sim requirements, https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html
