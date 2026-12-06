# Docker Runbook

One image (`docker/Dockerfile`) for both the laptop and the Pi: Ubuntu 22.04 + ROS 2
Humble + dependencies. **No project code is inside the image.** `docker/compose.yaml`
mounts `ros2_ws/` into the container at `/ws`. They are the same folder, so edits and
`git pull` show up instantly, and `build/ install/ log/` stay on the host's disk.

Nothing runs automatically. You start the container, open shells in it, and run nodes yourself.

All commands are run from the repo root (`water-turret/`).

## 1. Build the image (only when needed)

```bash
docker compose -f docker/compose.yaml build
```

Only needed the first time, or after `docker/Dockerfile` changes. Code changes do NOT
need an image rebuild. First build takes 5-20 min (longer on the Pi).

## 2. Start the container

```bash
docker compose -f docker/compose.yaml up -d
```

Starts the container in the background. It sits idle until you open a shell.

## 3. Open a shell inside

```bash
docker compose -f docker/compose.yaml exec turret bash
```

Run this in every terminal where you want a ROS shell (one per node, one for
`ros2 topic echo`, etc.). Each shell already sources ROS and the workspace.

## 4. Build the workspace (inside the container)

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
```

Rebuild after adding files, changing `setup.py`, or changing messages. Editing
existing Python files needs no rebuild; just restart the node.

Other open shells need `source install/setup.bash` after a rebuild (new shells do it
automatically).

## 5. Run nodes (inside the container)

```bash
ros2 run <package> <executable>          # one node
ros2 launch turret_bringup <file>.launch.py   # several nodes at once
colcon test && colcon test-result --verbose   # tests
```

## 6. Stop the container

```bash
docker compose -f docker/compose.yaml down
```

Your code and build output are untouched (they live on the host).

If packages were deleted or renamed, clear the old build first: `rm -rf build install log`
(inside, in `/ws`), then rebuild.

## Updating

| What changed | Do this |
|---|---|
| Code (Python, launch, config) | Pi: `git pull` on the host. Laptop: nothing. Then restart the node. |
| New files, `setup.py`, `.msg`/`.srv` | `colcon build --symlink-install` inside, then `source install/setup.bash` |
| `docker/Dockerfile` | `down`, `build`, `up -d` (steps 6, 1, 2) |
| `docker/compose.yaml` | `down`, `up -d` |

## Pi workflow

```bash
ssh pi@turret.local
cd ~/water-turret
git pull
docker compose -f docker/compose.yaml up -d
docker compose -f docker/compose.yaml exec turret bash
# inside:
colcon build --symlink-install && source install/setup.bash
ros2 run ...
```

### One-time Pi setup

1. Install Docker and allow your user to use it and the Arduino's serial port:

   ```bash
   curl -fsSL https://get.docker.com | sudo sh
   sudo usermod -aG docker,dialout $USER
   ```

2. Power: use the official 5.1 V 5 A supply. On anything weaker the Pi limits USB to
   600 mA, which isn't enough for the RealSense. Don't work around that with
   `usb_max_current_enable=1` on a weak supply: the Pi browns out and shuts down. Use the
   official supply, or a powered USB hub for the RealSense. Check with
   `vcgencmd get_throttled` (`0x0` = OK).

3. `sudo reboot`, then SSH back in.

4. Clone the repo. It's private, so GitHub asks for a username and password. Use a
   personal access token as the password (GitHub → Settings → Developer settings →
   Personal access tokens → Tokens (classic) → scope `repo`; fine-grained tokens can't
   reach a repo owned by another user). Save it so `git pull` doesn't ask again:

   ```bash
   git config --global credential.helper store
   git clone https://github.com/rath-hy/water-turret.git ~/water-turret
   ```

   If `~/water-turret` already exists from the old copy script, it isn't a git repo.
   Move it out first: `mv ~/water-turret ~/water-turret-old`.

5. Build the image (step 1).

## Laptop notes (Windows)

- Start Docker Desktop first.
- RViz isn't in the image.
- Docker Desktop can't see USB devices, so no RealSense or Arduino on the laptop.
- Port 8080 / sharing topics with other machines requires Docker Desktop → Settings →
  Resources → Network → enable host networking.

## Debugging

```bash
docker ps                                          # is the container running?
docker compose -f docker/compose.yaml logs         # container output
lsusb                                              # (inside) RealSense / Arduino visible?
ls /dev/ttyACM*                                    # (inside) Arduino serial port
```
