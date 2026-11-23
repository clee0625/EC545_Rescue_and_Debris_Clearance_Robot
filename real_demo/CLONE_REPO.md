# Get the EC545 repo onto your laptop (for SY / teammates)

The repo is private: https://github.com/clee0625/EC545_Rescue_and_Debris_Clearance_Robot
These steps are for Windows + WSL (Ubuntu), the same setup as the test laptop. Clone it to **`C:\isaacsim\EC545`**
(WSL: `/mnt/c/isaacsim/EC545`): every path in the hand-offs and READMEs assumes that folder.

Run every command in a **WSL terminal on your laptop** (prompt `you@your-laptop`, not `pi@raspberrypi`), on normal
Wi-Fi with internet, **not** the robot's `HW-` hotspot (it has no internet).

## 1. Get access (once)

**Where:** GitHub in a browser

**Steps:**
1. Ask the repo owner to add your GitHub username: repo **Settings → Collaborators → Add people**.
2. Accept the invite (email from GitHub, or https://github.com/notifications).

## 2. Sign in to GitHub from WSL (once)

**Where:** WSL terminal

**Steps:**
1. Install git and the GitHub CLI:
```bash
sudo apt update
sudo apt install -y git gh
```
2. Sign in (opens a browser login; choose **GitHub.com**, **HTTPS**, **Login with a web browser**):
```bash
gh auth login
gh auth setup-git
```
   `gh auth setup-git` lets plain `git clone` / `git pull` use that login.
3. Your name and email for commits:
```bash
git config --global user.name "Your Name"
git config --global user.email "you@bu.edu"
```

If `gh` is not available: create a **classic** personal access token with the `repo` scope (GitHub → Settings →
Developer settings → Personal access tokens → Tokens (classic)) and paste it when `git clone` asks for a password.
A fine-grained token may not reach a repo owned by another person's account.
**Never paste the token into a chat, a file in the repo, or a message.**

## 3. Clone (once)

**Where:** WSL terminal

**Steps:**
```bash
mkdir -p /mnt/c/isaacsim
cd /mnt/c/isaacsim
git clone https://github.com/clee0625/EC545_Rescue_and_Debris_Clearance_Robot.git EC545
cd EC545
git branch -a
```
Pass: the list shows `main` and the remote branches (`remotes/origin/...`).

## 4. Get the branch with the current robot code

**Where:** WSL terminal, in `/mnt/c/isaacsim/EC545`

**Steps:**
```bash
git fetch
git switch cj/v4-real
ls simulation/mission/clear_lane_v4.py real_demo/HANDOFF_SY_2026-11-20.md
```
Pass: both files are listed. (If `cj/v4-real` is not found, it hasn't been pushed yet, or it is already merged:
then `git switch main && git pull`.)

## 5. Every time before testing

**Where:** WSL terminal, in `/mnt/c/isaacsim/EC545`, on normal Wi-Fi

**Steps:**
```bash
git status
git pull
```
Then switch the laptop to the robot's `HW-` hotspot and follow `real_demo/HANDOFF_SY_2026-11-20.md`.

## Rules

- Don't push to `main`. Make your own branch (`sy/<topic>`, e.g. `git switch -c sy/v4-tests`) and open a pull request.
- Don't commit `simulation/isaacsim/LanderPi.usd` or `arena_truth.json` changes unless agreed (they're scene state).
- Robot logs and saved frames go in a folder **outside** the repo, e.g. `/mnt/c/isaacsim/EC545_robot_logs`. Exception: exports added on purpose under `real_demo/robot_logs/` (2026-11-22_export, 216 MB; 2026-11-22_evening_export, 174 MB).
- Never commit passwords, tokens or keys.
