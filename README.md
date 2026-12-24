# Sloshing balance via robotic arm: closed box vessel

Source code for the paper *Surrogate-Based Reinforcement Learning for Sloshing Suppression by a Rover-Mounted Manipulator with Closed-Loop CFD Verification* (in preparation).

**Looking for the open vessel with spills?** The code of our earlier paper, *Intelligent Control of Fluid Transport on Mobile Rovers to Minimize Spillage* ([CEUR Workshop Proceedings, Vol. 4224](https://ceur-ws.org/Vol-4224/Paper7.pdf)), is kept in the branch [`open-vessel`](https://github.com/zhus-dika/sloshing_balance_via_roboarm/tree/open-vessel).

## 🦎 Motivation
A planetary rover carries a closed, partly filled water tank on a Kinova Gen3 arm. While the rover drives over rough terrain in Mars gravity, a reinforcement learning controller (SAC) moves four joints of the arm. It aligns the tank with the effective gravity and damps the sloshing.

The rover and the arm are simulated in Simscape Multibody. The water comes from one of two interchangeable models:
- **Fluent** – volume-of-fluid CFD that exchanges files with Simulink every 10 ms; hours per episode;
- **surrogate** – one damped slosh mode per horizontal axis, with the same inputs, outputs and delay as the Fluent interface; minutes per episode.

## 🧊 Vessel

| | |
|---|---|
| Inner size (x sideways, y along the heading of the rover, z up) | 100 × 70 × 100 mm, closed lid |
| Water | depth 68 mm, 0.475 kg |
| Gravity | 3.71 m/s² |
| First slosh modes (linear theory) | 1.69 Hz along x, 2.05 Hz along y |
| Working mesh | coarse, 40 × 28 × 54 = 60 480 hexahedra |
| Fluent time step | 0.5 ms, 10 iterations per step, 20 steps per exchange |

Joint J6 mostly acts on the x axis of the tank, J7 on the y axis.

## 🐠 Software

- MATLAB R2024a or newer, not older than the release the model was last saved in, with Simulink, Simscape Multibody and Reinforcement Learning Toolbox
- Ansys Fluent 2025 R1, only for the co-simulation
- Python 3 with NumPy, only for the helper scripts

## 🐌 Repository structure

```
rlKinova_marsRover_fluent_via_files/      Simulink side; work from this folder
├── rlKinovaBallBalance.prj, .slx         MATLAB project and the model
├── startup.m, *_params*.m                rover, terrain, arm and vessel parameters
├── sloshEMMStep.m, sloshParams.m         surrogate: equation and parameters
├── decodeFeedBox.m                       unpacks the 30-number packet of the liquid model
├── TrainSAC…_MLP_M28-F.mlx               training in Fluent
├── TrainSAC…_MLP_M29-S.mlx               training on the surrogate, new or resumed
├── CompareControllers_M29S.mlx           agent against the baselines, surrogate or Fluent
├── SloshBaselineAgent.m                  baselines S, H, T, TS and TS2
├── tools/                                see below
├── data/rover_paths_smooth_v3.mat        5000 rover routes
├── CAD/Geometry/kinova_meshes/           arm meshes by Kinova, BSD license
└── CAD, images, Libraries, …            MathWorks rover example
glass_liquid_sloshing_simulink/           Fluent side
├── BOX_V2_2_fix1_coarse/                 working case: UDF, mesh, golden case, reset script
├── BOX_medium/                           the same on a medium mesh, with tests of the UDF package
└── mesh/vessel_box_mesh.py               generates the box meshes
BOX_decay/                                free-decay tests of the tank in Fluent
```

Tools:
- `tools/validateSurrogateM28F.m` compares the surrogate with Fluent logs and refits its parameters.
- `tools/pd_slosh_emulator.py` replays T and TS on a recorded run in a fraction of a second, for tuning the gains.
- `tools/mergeWarmupM28.m` and `advanceEnvStreamM28.m` split the warm-up of a Fluent training run between two computers.
- `tools/cleanProjectPath.m` takes caches off the MATLAB project path.

**Not in git:** trained agents, logs, evaluation runs, exchange files, the built `libudf` and Simulink caches. They stay on the computer where they were made, see [.gitignore](.gitignore).

## 🪲 Guide
### 🐱 Surrogate, no Fluent needed
1. Open `rlKinovaBallBalance.prj` once per MATLAB session. It loads the parameters and opens the model.
2. To train, run `TrainSACAgentForVesselWithFluidControlExample_MLP_M29-S.mlx`.
3. To evaluate, run `CompareControllers_M29S.mlx` with `liquid = 'surrogate'`. Finished runs are saved and skipped next time.

### 🐌 Fluent co-simulation
1. Create the folders that git does not keep:
    ```
    mkdir -p glass_liquid_sloshing_simulink/BOX_V2_2_fix1_coarse/reset
    mkdir -p rlKinova_marsRover_fluent_via_files/data/work_dir
    ```
2. Start the license server and press START at http://localhost:1084/:
    ```
    ~/Documents/ansys_inc/shared_files/licensing/start_lmcenter
    ```
3. Start Fluent, 3D and double precision, with `BOX_V2_2_fix1_coarse` as the working directory:
    ```
    __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia fluent
    ```
4. Build the UDF, once per computer. Read the mesh `vessel_box_coarse.msh.gz` to make the menu available, then *User-Defined → Functions → Compiled*: source `io_fluent-simulink_udf_vessel-box_BOX_V3.c`, header `box_case_config.h`, library `libudf` → Build → Load.
5. *File → Read → Case & Data*: `vessel_box_coarse_golden.cas.h5`. This is the start state of every episode, with the water at rest.
6. *File → Read → Scheme*: `reset_flag_box_coarse.scm`. Repeat in every Fluent session.
7. Check the time step (0.0005 s, 10 iterations) and the Execute Command `(reset-if-flag)`: Time Step, Every 1.
8. Start the calculation, then run `CompareControllers_M29S.mlx` with `liquid = 'fluent'`, or `TrainSAC…_MLP_M28-F.mlx`. The training script is saved with the settings of our run: it starts from a warm-up recorded on two computers, which is not in git. To start from scratch, set `importWarmup = false`.

After changing the time step, run `python3 configure_case.py --rho-operating 1.138 --cfd-dt <step in s>` in the case folder and rebuild the UDF.

### 📁 Paths to change on another computer
The paths are absolute and start with `/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm`.

| Where | What |
|---|---|
| Block `Fluent-Simulink` of the model | `wd`, the exchange folder |
| UDF, the `DEFAULT_…` lines | exchange files and reset flags |
| `reset_flag_box_coarse.scm` | `reset-case-flag`, `golden-dir` |
| `slosh_camera_stable_v3.scm` | `slosh-frame-dir`, the folder for the frames |
| Live scripts | `projectDir` |

## 🦤 Observation, action and reward
### 🦋 Observation, 35 numbers

| Inputs | Signal | Scale |
|---|---|---|
| 1–12 | sin q, cos q, joint speed of J2, J3, J6, J7 | speed / 10 rad/s |
| 13–15 | center of mass (COM) of the water, vessel axes | half of the inner size (x, y), full height (z) |
| 16–18 | COM velocity | 0.2 m/s |
| 19–21 | angular velocity of the vessel | 2 rad/s |
| 22–24 | velocity of the vessel | 0.6 m/s |
| 25–27 | effective gravity a_eff = g − a, vessel axes, smoothed over 30 ms | 10 m/s² |
| 28 | alignment k_align (below) | – |
| 29–31 | direction of gravity, vessel axes | – |
| 32–35 | previous command | – |

The critics see all 35 inputs. In the actor the previous command (32–35) is masked, because it made the policy excite itself. Inside the networks the water inputs 13, 14, 16 and 17 are multiplied by 5.

### 🐾 Action
Four numbers from −1 to 1 for J2, J3, J6 and J7. Joint torque = `U0 + max_torque * action`, where `U0` compensates gravity. Passive joint springs and dampers act all the time.

### 🐡 Reward per step

| Term | Formula |
|---|---|
| Alignment | `k_align = exp(-(1 - cos(theta))/0.011)`, theta is the angle between the vessel axis and a_eff |
| Water position | `exp(-4e4*norm(COM - COM_rest)^2)`, m |
| Water velocity | `-100*norm(dCOM)^2`, m/s |
| Sloshing | `-0.3*min(A, 2)^2`, A is the amplitude of the first modes about the quasi-static level, mm |
| Wall loads | small penalty, only in Fluent |
| Change of the command | `-0.02*sum((a - a_prev).^2)` |
| Command | `-0.05*sum(a.^2)` |

![Main physical scheme](rlKinova_marsRover_fluent_via_files/images/main_scheme.png)

*Subsystem `Kinova Ball Balance` of the model. The input `state` brings the liquid from Fluent or the surrogate.*

## 🐛 Episodes
**Training.** Each episode takes a random route and a random target speed, U(0.10, 0.25) m/s, and acceleration, U(0.05, 0.11) m/s². The six evaluation routes are never used. The rover first settles on the ground while a PD controller holds the arm. The water starts at 10 s, the agent 0.20–0.40 s later, and the rover drives off within 1 s of the water start. The agent then acts for 10 s at 100 Hz. On the surrogate, the slosh parameters are also random in every episode.

**Evaluation.** Fixed start times, no exploration noise. Routes 3560, 3443, 3161 and 984 at 0.20 m/s and 3406 at 0.25 m/s.

**Baselines** (names in the paper in brackets)
- **S** (passive) – passive springs only
- **H** (hold PD) – holds the initial joint angles
- **T** (tilt PD) – tilts the wrist to align the tank with a_eff
- **TS** – T plus a correction from the measured motion of the water
- **TS2** (slosh PD) – TS with stronger gains, the version compared in the paper

## 🦏 Make animation
1. 🦩 Rover, from Mechanics Explorer:
     ```
     smwritevideo('rlKinovaBallBalance','rover_100fps.avi', ...
      'VideoFormat','motion jpeg avi', ...
      'FrameRate',100, ...
      'FrameSize',[1920 1080], ...
      'PlaybackSpeedRatio',1.0);
     ```
     ```
     ffmpeg -i rover_100fps.avi -c:v libx264 -pix_fmt yuv420p -crf 16 -preset medium -r 100 -movflags +faststart rover_100fps.mp4
     ```
2. 🦡 Vessel, from Fluent. `slosh_camera_stable_v3.scm` in the case folder follows the tank and saves numbered frames; its header explains the setup. At a time step of 0.5 ms, call it every 20 steps to get one frame per 10 ms:
     ```
     ffmpeg -framerate 100 -i frames/slosh_e001_%05d.png -c:v libx264 -pix_fmt yuv420p -crf 18 -preset medium -movflags +faststart sloshing_100fps.mp4
     ```
3. 🦆 Both in one picture, with a timer:
     ```
     ffmpeg -i rover_100fps.avi -framerate 100 -start_number 1 -i frames/slosh_e001_%05d.png \
  	-filter_complex "\
	[0:v]scale=-2:1080:flags=lanczos,setsar=1[base]; \
	[1:v]crop=ih*8/9:ih*8/9,scale=640:640:flags=lanczos,setsar=1,format=rgba,\
	drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:\
	text='Sloshing (Fluent)':x=10:y=10:fontsize=28:fontcolor=white:box=1:boxcolor=black@0.5,\
	pad=iw+8:ih+8:4:4:gray,\
	tpad=start_duration=10.26:start_mode=clone[small]; \
	[base][small]overlay=W-w-20:20:shortest=1, \
	drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:\
	text='t=%{pts\\:hms}':x=w-tw-20:y=h-th-20:fontsize=32:fontcolor=white:box=1:boxcolor=black@0.4" \
	  -r 100 -c:v libx264 -pix_fmt yuv420p -crf 14 -preset slow -movflags +faststart \
	  rover_slosh_pip_right_hq_100fps.mp4
     ```
     
![Rover with the arm and the water in the tank](rlKinova_marsRover_fluent_via_files/images/rover_slosh.gif)

*Rover, arm and tank in Simscape Multibody, water in Ansys Fluent. Images used courtesy of ANSYS, Inc.*

or on youtube https://youtu.be/1nCQtGy7CZw

## 🦋 Based on MathWorks examples
- [Train SAC agent for ball balance control](https://www.mathworks.com/help/reinforcement-learning/ug/train-sac-agent-for-ball-balance-control.html)
- [Mars Rover](https://www.mathworks.com/help/sm/ug/mars_rover.html)
