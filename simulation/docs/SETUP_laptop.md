# ManiMo — Setup Guide (Windows laptop → Isaac Sim + ROS 2)

Step-by-step setup for a **Windows laptop with nothing installed yet**. By the end you will have:

- **Isaac Sim 6.1** on Windows
- **WSL 2** with **Ubuntu 24.04**
- **ROS 2 Jazzy** with **Zenoh** (the ROS 2 middleware this project uses) in Ubuntu
- Isaac Sim and ROS 2 talking to each other
- The **LanderPi** robot model imported into Isaac Sim

> **About `<...>` in this guide:** anything inside angle brackets is a placeholder. Replace the **whole thing, including the `<` and `>`**, with your own value.
> Example: `cd C:\isaacsim\<YOUR PROJECT FOLDER>` → `cd C:\isaacsim\ManiMo`

---

## Contents

0. [Before you start](#0-before-you-start)
1. [Install Isaac Sim (Windows)](#1-install-isaac-sim-windows)
2. [Install WSL 2 and Ubuntu 24.04](#2-install-wsl-2-and-ubuntu-2404)
3. [Set up WSL networking](#3-set-up-wsl-networking)
4. [Install ROS 2 Jazzy (Ubuntu)](#4-install-ros-2-jazzy-ubuntu)
5. [Install Zenoh and configure ROS 2](#5-install-zenoh-and-configure-ros-2)
6. [Connect Isaac Sim to ROS 2](#6-connect-isaac-sim-to-ros-2)
7. [Import the LanderPi robot](#7-import-the-landerpi-robot)
8. [Daily startup](#8-daily-startup)
9. [Troubleshooting](#9-troubleshooting)
10. [References](#10-references)

---

## 0. Before you start

**Check your laptop**

| Item | Needed | Where to check |
|---|---|---|
| Windows | **Windows 11, version 22H2 or newer** (needed for WSL mirrored networking) | Settings → System → About |
| GPU | **NVIDIA RTX**, at least RTX 4080-class with 16 GB VRAM (NVIDIA's minimum) | Task Manager → Performance → GPU |
| NVIDIA driver | Windows **595.97** or newer (listed for Isaac Sim 6.1) | NVIDIA app, or `nvidia-smi` in Command Prompt |
| Free disk space | **50 GB or more** for Isaac Sim, plus space for Ubuntu | File Explorer → This PC |

> If your GPU is below the minimum, Isaac Sim may still start but run slowly or fail. Step 1.4 runs NVIDIA's compatibility checker, which tells you for sure.

**Pick a project folder name.** This guide uses `C:\isaacsim\<YOUR PROJECT FOLDER>` for scenes and scripts (e.g. `C:\isaacsim\ManiMo`).

---

## 1. Install Isaac Sim (Windows)

**Where:** Windows, Command Prompt

**Steps:**

1. Download the **Isaac Sim 6.1.0 standalone package for Windows** from NVIDIA's download page (*Latest Release*). The file is called `isaac-sim-standalone-6.1.0-windows-x86_64.zip` and goes to your `Downloads` folder.
2. Open **Command Prompt** and extract it to `C:\isaacsim`:

```bat
mkdir C:\isaacsim
cd %USERPROFILE%\Downloads
tar -xvzf "isaac-sim-standalone-6.1.0-windows-x86_64.zip" -C C:\isaacsim
```

3. Run the post-install script:

```bat
cd C:\isaacsim
post_install.bat
```

4. Run the **compatibility checker**. Everything should be green or light green; red means not supported.

```bat
isaac-sim.compatibility_check.bat
```

5. Create your project folder and start Isaac Sim **from that folder**:

```bat
mkdir C:\isaacsim\<YOUR PROJECT FOLDER>
cd C:\isaacsim\<YOUR PROJECT FOLDER>
C:\isaacsim\isaac-sim.bat
```

> **First launch takes 5–10 minutes** while shaders are compiled. Later launches are faster.
> **Always start from your project folder**, never from `C:\Windows\System32`. Starting from System32 caused a write-permission error for us.

6. When the window opens, choose **RTX – Real-Time** rendering. Close Isaac Sim for now.

---

## 2. Install WSL 2 and Ubuntu 24.04

**Where:** Windows, PowerShell **as Administrator** (right-click PowerShell → *Run as administrator*)

**Steps:**

1. Set WSL 2 as the default version and install Ubuntu 24.04:

```powershell
wsl --set-default-version 2
wsl --install -d Ubuntu-24.04
```

> If `Ubuntu-24.04` isn't found, run `wsl --list --online` and use the exact 24.04 name it shows.

2. **Restart the laptop.**
3. Open **Ubuntu 24.04** from the Start menu. The first start takes a few minutes.
4. When asked, create a **Linux username and password**. They don't have to match your Windows login. **Remember the password**: `sudo` commands ask for it.
5. Update Ubuntu:

```bash
sudo apt update && sudo apt upgrade -y
```

> If you get a virtualization error, virtualization is turned off in the BIOS. See Microsoft's WSL install page in [References](#10-references).

---

## 3. Set up WSL networking

Isaac Sim (Windows) and ROS 2 (Ubuntu) talk over `127.0.0.1`. **Mirrored networking** makes Windows and WSL share the same network, so that works.

**Where:** Windows, Notepad + PowerShell

**Steps:**

1. In File Explorer, go to `C:\Users\<YOUR WINDOWS USERNAME>\`.
2. Create a file named **`.wslconfig`** (with the dot and **no** `.txt` at the end). Put this in it:

```ini
[wsl2]
networkingMode=mirrored
```

> In Notepad, use *Save as type: All files* so it isn't saved as `.wslconfig.txt`.

3. In PowerShell, restart WSL so the setting takes effect:

```powershell
wsl --shutdown
```

4. Open Ubuntu again.

---

## 4. Install ROS 2 Jazzy (Ubuntu)

**Where:** Ubuntu terminal

These are the official ROS 2 Jazzy steps for Ubuntu 24.04. If a command fails, compare it with the official page in [References](#10-references), since the ROS team sometimes updates the repository setup.

**Steps:**

1. Enable the Ubuntu *universe* repository and install `curl`:

```bash
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install -y curl
```

2. Add the ROS 2 package source:

```bash
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

3. Install ROS 2 Jazzy and the tools this project uses (takes a while):

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools ros-jazzy-xacro git python3-numpy
```

4. Test it:

```bash
source /opt/ros/jazzy/setup.bash
ros2 --help
```

---

## 5. Install Zenoh and configure ROS 2

This project uses **Zenoh** (`rmw_zenoh`) instead of the default DDS middleware. A small **router** program runs in Ubuntu, and Isaac Sim and all ROS 2 scripts connect to it.

**Where:** Ubuntu terminal

**Steps:**

1. Install Zenoh for ROS 2:

```bash
sudo apt install -y ros-jazzy-rmw-zenoh-cpp
```

2. Add the ROS 2 settings to `~/.bashrc`, so every new terminal has them:

```bash
cat >> ~/.bashrc << 'EOF'

# --- ManiMo ROS 2 settings ---
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/127.0.0.1:7447"];listen/endpoints=["tcp/127.0.0.1:0"]'
EOF
source ~/.bashrc
```

> `127.0.0.1` (IPv4) is intentional. The IPv6 form (`::1`) did not work for us.

3. Test the router. It should start and keep running; press `Ctrl+C` to stop it:

```bash
env -u ZENOH_CONFIG_OVERRIDE ros2 run rmw_zenoh_cpp rmw_zenohd
```

> The router is started **without** `ZENOH_CONFIG_OVERRIDE` (`env -u` removes it for that one command). The router listens on port 7447, and everything else connects to it.

---

## 6. Connect Isaac Sim to ROS 2

Isaac Sim needs the same Zenoh connection setting as Ubuntu. On our working laptop, the only Windows setting is **`ZENOH_CONFIG_OVERRIDE`**, saved as a Windows user environment variable, and nothing else (no `RMW_IMPLEMENTATION` or `ROS_DISTRO` on the Windows side).

**Where:** Windows, PowerShell (normal, not Administrator)

**Steps:**

1. Save the setting once, for your Windows user:

```powershell
[Environment]::SetEnvironmentVariable('ZENOH_CONFIG_OVERRIDE', 'connect/endpoints=["tcp/127.0.0.1:7447"];listen/endpoints=["tcp/127.0.0.1:0"]', 'User')
```

Close PowerShell, open a new one, and check it:

```powershell
Get-ChildItem Env: | Where-Object Name -match 'ROS|RMW|ZENOH'
```

It should show exactly one line, `ZENOH_CONFIG_OVERRIDE`, with the value above.

> Programs only see a new environment variable after they are restarted. If Isaac Sim was open, close and reopen it.

2. Optional: create a launcher so Isaac Sim always starts from your project folder. Make `C:\isaacsim\<YOUR PROJECT FOLDER>\start_isaacsim.bat` with:

```bat
@echo off
cd /d C:\isaacsim\<YOUR PROJECT FOLDER>
call C:\isaacsim\isaac-sim.bat
```

Double-clicking it avoids the System32 permission problem.

3. **Test the connection:**
   1. Ubuntu terminal 1: start the router (Step 5.3) and leave it running.
   2. Windows: start Isaac Sim (double-click `start_isaacsim.bat`, or Step 1.5).
   3. In Isaac Sim, check that the ROS 2 bridge is on: **Window → Extensions**, search **ros2**, and make sure the ROS 2 bridge extension is enabled.
   4. Open a scene with a ROS 2 graph (e.g. the team's ManiMo scene) and press **Play**.
   5. Ubuntu terminal 2:

```bash
RUST_LOG=off ros2 topic list --no-daemon
```

   You should see the scene's topics (e.g. `/joint_states`, `/tf`, `/clock`). If you only see `/parameter_events` and `/rosout`, see [Troubleshooting](#9-troubleshooting).

---

## 7. Import the LanderPi robot

Hiwonder publishes the LanderPi's robot description as `.xacro` files. Isaac Sim needs a single `.urdf`, so we convert it first.

**Where:** Ubuntu terminal (steps 1–4), then Isaac Sim (steps 5–7)

**Steps:**

1. Download Hiwonder's LanderPi code into your Ubuntu home folder:

```bash
cd ~
git clone --depth 1 https://github.com/Hiwonder/LanderPi.git
```

2. Copy the robot description into your project folder on the C: drive, where Isaac Sim can read it.

```bash
mkdir -p /mnt/c/isaacsim/<YOUR PROJECT FOLDER>/robots
cp -r ~/LanderPi/src/simulations/landerpi_description /mnt/c/isaacsim/<YOUR PROJECT FOLDER>/robots/
cd /mnt/c/isaacsim/<YOUR PROJECT FOLDER>/robots/landerpi_description
```

> `C:\isaacsim\...` on Windows is `/mnt/c/isaacsim/...` in Ubuntu: same folder, two names.

3. Make Isaac Sim-friendly copies of the `.xacro` files in `urdf_isaac/`. This replaces two things Isaac Sim can't resolve, ROS package lookups (`$(find ...)`) and `package://` mesh paths. The original files are not changed.

```bash
mkdir -p urdf_isaac
for f in urdf/*.xacro; do sed -e "s#\$(find landerpi_description)/urdf#$(pwd)/urdf_isaac#g" -e 's#package://landerpi_description/##g' "$f" > urdf_isaac/$(basename "$f"); done
grep -c "find landerpi_description" urdf_isaac/*.xacro | grep -v ":0"
```

The last command should print **nothing**.

4. Convert to a single URDF. `MACHINE_TYPE` picks the chassis: `LanderPi_Mecanum`, `LanderPi_Acker` or `LanderPi_Tank`.

```bash
MACHINE_TYPE=LanderPi_Mecanum xacro urdf_isaac/landerpi.xacro > landerpi_mecanum.urdf
grep -c "<link" landerpi_mecanum.urdf
grep -m3 'filename=' landerpi_mecanum.urdf
```

You should see **25** links and mesh paths like `meshes/mecanum/base_link.STL`.

5. **Isaac Sim:** start it (`start_isaacsim.bat`), then **File → New**.
6. **File → Import** → `C:\isaacsim\<YOUR PROJECT FOLDER>\robots\landerpi_description\landerpi_mecanum.urdf`, with these options:
   - Base: **Moveable** (it's a mobile robot)
   - Joint drive: **Position**
   - Colliders: **Convex Decomposition** for the gripper; Convex Hull is fine elsewhere
7. **Check the import:**
   - The robot appears with meshes, about 44 × 21 × 17 cm. The root prim is named `rosmentor`, which is Hiwonder's internal name.
   - **Physics** lists 24 joints: 4 wheels, `joint1`–`joint5` (arm), the gripper joints.
   - Press **Play**: the robot should settle on the ground without collapsing or flying apart.
   - **File → Save As** → `C:\isaacsim\<YOUR PROJECT FOLDER>\robots\landerpi.usd`

**What to know about the model**

| Part | In the model | Note |
|---|---|---|
| Wheels | 4 solid wheels (`continuous` joints) | No mecanum rollers. Sideways driving needs a holonomic controller |
| Arm | 5 revolute joints (`joint1`–`joint5`) | Hiwonder's "6DOF" likely counts the gripper |
| Gripper | One driver, `gripper_base_joint`; 4 joints follow it (mimic) | Test that both jaws move when you change `gripper_base_joint`'s target |

---

## 8. Daily startup

**Where:** Ubuntu (2 terminals) + Windows

**Steps:**

1. **Ubuntu terminal 1: router.** Leave it running.

```bash
env -u ZENOH_CONFIG_OVERRIDE ros2 run rmw_zenoh_cpp rmw_zenohd
```

2. **Windows:** start Isaac Sim from your project folder (`start_isaacsim.bat`, or Step 1.5), open your scene, and press **Play**.
3. **Ubuntu terminal 2:** check the topics, then run scripts.

```bash
cd /mnt/c/isaacsim/<YOUR PROJECT FOLDER>
RUST_LOG=off ros2 topic list --no-daemon
```

**Rules**

- Put `RUST_LOG=off` in front of ROS 2 commands. It hides harmless Zenoh clock-skew messages caused by the Windows/WSL clock difference.
- Press **Stop → Play** in Isaac Sim before each robot test.
- Press **`Ctrl+C` only in Ubuntu terminals.** In Isaac Sim's console window it closes Isaac Sim.

---

## 9. Troubleshooting

| Problem | Try this |
|---|---|
| `ros2 topic list` hangs | `pkill -f ros2_daemon`, then always use `--no-daemon` |
| Only `/parameter_events` and `/rosout` appear | The router isn't running, `ZENOH_CONFIG_OVERRIDE` isn't set on Windows (check with the PowerShell command in Step 6.1), Isaac Sim was opened before the variable was set, or the scene isn't playing (press Play) |
| Lots of Zenoh clock / timestamp errors | Prefix the command with `RUST_LOG=off`. Data still flows |
| Isaac Sim permission error on start | You started it from `System32`. Use `start_isaacsim.bat` or `cd` to your project folder first |
| `set \| findstr ...` asks for `Name[0]:` | That's a Command Prompt command typed into PowerShell. Press `Ctrl+C` and use the PowerShell command from Step 6.1 |
| `xacro: command not found` | `sudo apt install -y ros-jazzy-xacro` |
| `cp: cannot stat 'LanderPi/...'` | You're in the wrong folder. The clone is in your Ubuntu home folder: `ls ~/LanderPi` |
| A new Ubuntu terminal starts in `/mnt/c/WINDOWS/system32` | Normal when opened from Windows. `cd ~` or `cd /mnt/c/isaacsim/<YOUR PROJECT FOLDER>` |
| WSL can't receive connections from Windows | Microsoft's networking page suggests this command (PowerShell, as Administrator): `Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow` |
| `.wslconfig` has no effect | Check the file isn't `.wslconfig.txt`, then `wsl --shutdown` and reopen Ubuntu |
| Isaac Sim config / cache problems | Run `C:\isaacsim\clear_caches.bat`, or start with `isaac-sim.bat --reset-user` |

---

## 10. References

- [Isaac Sim 6.1 — Quick Install](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/installation/quick-install.html)
- [Isaac Sim 6.1 — Workstation Installation (compatibility checker, first launch)](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/installation/install_workstation.html)
- [Isaac Sim 6.1 — Requirements (GPU, driver)](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/installation/requirements.html)
- [Isaac Sim 6.1 — ROS 2 Installation (WSL 2 with Jazzy)](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/installation/install_ros.html)
- [Microsoft — Install WSL](https://learn.microsoft.com/windows/wsl/install)
- [Microsoft — WSL networking (mirrored mode, firewall)](https://learn.microsoft.com/en-us/windows/wsl/networking)
- [ROS 2 Jazzy — Ubuntu (deb packages) install](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- [rmw_zenoh binaries for Rolling, Jazzy and Humble (Open Robotics Discourse)](https://discourse.openrobotics.org/t/rmw-zenoh-binaries-for-rolling-jazzy-and-humble/41395)
- [Hiwonder LanderPi — GitHub](https://github.com/Hiwonder/LanderPi)
