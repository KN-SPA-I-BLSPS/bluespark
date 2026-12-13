# Running BlueSpark on the Raspberry Pis

This guide is for whoever sets up, updates or starts a Pi on the robot.

> **Today** the robot runs only the bench stack, on one Pi. For that, see [Bench testing](#bench-testing). The rest of this guide describes the full setup with all Pis.

The Pis do **not** build the Docker image themselves. GitHub builds it and the Pis download the finished image. See [How it works](#how-it-works) for the details.

## In short

**Every day**, run one command in the repo folder on the Pi:

```bash
./start_docker.sh
```

That's all. It starts the robot with the image the Pi already has, and never downloads anything. If the [boot service](#5-start-automatically-at-boot) is installed, you do not even need this: the Pi does it by itself when it is switched on.

**To get a newer image** (only when the `Dockerfile` or `docker/` (Python packages) changed, and when the Pi has a good internet connection: it can be several GB):

```bash
./update_docker.sh
```

**Only once per Pi**, before the first run, get the code and tell the Pi its role:

```bash
git clone https://github.com/kn-spa-i-blsps/bluespark.git
cd bluespark
echo "WHICH_RPI=front" > .env     # front | down | side | governer, see step 2 below
```

Everything below is for the first setup and for when something goes wrong.

## Before you start

Check these once on each Pi:

| What | Command | You should see |
|---|---|---|
| 64-bit system | `uname -m` | `aarch64` |
| Docker is installed | `docker --version` | a version number |
| Docker works without `sudo` | `docker ps` | a table header, no `permission denied` |
| Enough disk space | `df -h ~` | at least 15 GB under `Avail` |
| Internet (needed for the first download) | `ping -c 3 github.com` | replies |

If a check fails:

- `armv7l` instead of `aarch64`: the Pi has a 32-bit system, and the image only runs on 64-bit. Install **Raspberry Pi OS (64-bit)** with Raspberry Pi Imager.
  - ***VERY IMPORTANT*: DO NOT INSTALL TRIXIE, INSTALL BOOKWORM!!**
- No Docker: install it following [docs.docker.com/engine/install/debian](https://docs.docker.com/engine/install/debian/).
- `permission denied`: run `sudo usermod -aG docker $USER`, then log out and back in.

## First-time setup

### 1. Get the code

```bash
cd ~
git clone https://github.com/kn-spa-i-blsps/bluespark.git
cd bluespark
```

If the repo is already on the Pi, update it instead:

```bash
cd ~/bluespark
git status          # if it lists changed files, ask whoever changed them before going on
git switch main
git pull
```


> NOTE: DEPRECATED FOR NOW
### 2. Tell the Pi its role 

All Pis run the same image. A file called `.env` in the repo folder says which part of the robot this Pi is. Create it with one of these lines:

```bash
echo "WHICH_RPI=front" > .env
```

| Role | What the Pi does |
|---|---|
| `front` | front camera and object detection |
| `down` | bottom camera (pipeline, path marker, bin) |
| `side` | side camera and object detection |
| `governer` | control and autonomy: talks to the Pixhawk, **arms the thrusters and runs the mission** |

Set `governer` only on the Pi connected to the Pixhawk, and start it only when the thrusters are safe to spin.

`.env` stays on this Pi. Git ignores it, so `git pull` never changes it.

### 3. Download the image and start

```bash
./update_docker.sh
./start_docker.sh
```

`./update_docker.sh` downloads the image. The first download is a few GB (less with `IMAGE_TAG=latest-base`, see [Using a specific image](#using-a-specific-image)), so it can take 10 minutes or more. Later updates download only what changed, often nothing.

`./start_docker.sh` then shows:

1. `Role of this Pi: front`
2. `Started. Showing logs`, then the robot's logs.

Press **Ctrl+C** to close the logs. This only closes the view, the robot keeps running.

### 4. Check that it runs

```bash
docker ps
```

You should see a container called `bluespark_<role>` (e.g. `bluespark_front`) with the status `Up`. If the status is `Restarting`, the program keeps crashing. Look at the logs (see [Everyday use](#everyday-use)). A camera role crashes, for example, when its camera is not connected.

> NOTE: possibly
### 5. Start automatically at boot

This makes the Pi run `./start_docker.sh` every time it is switched on. It starts with the image the Pi already has and never downloads anything, so a Pi never changes its image without someone running `./update_docker.sh`.

In the repo folder:

```bash
systemctl cat bluespark.service   # shows an older version, if one is installed
sed "s|@REPO@|$(pwd)|g" deploy/bluespark.service | sudo tee /etc/systemd/system/bluespark.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable bluespark.service
```

The `sed` command writes this folder's path into the file. If you move the repo folder later, run it again.

- Check it after a reboot: `systemctl status bluespark.service` (it should say `active (exited)`, which is normal: the script started the container and finished).
- Logs of the boot run: `journalctl -u bluespark.service`
- Turn it off: `sudo systemctl disable bluespark.service`

## Everyday use

Run these in the repo folder on the Pi (`cd ~/bluespark`):

| I want to… | Command |
|---|---|
| start | `./start_docker.sh`, or reboot if the boot service is installed |
| download the newest image | `./update_docker.sh`, then restart: `docker compose --profile prod down && ./start_docker.sh` |
| run new code after `git pull` | `docker compose --profile prod restart` |
| see what is running | `docker ps` |
| see the logs | `docker compose --profile prod logs -f` (Ctrl+C to exit) |
| stop | `docker compose --profile prod down` |

Your code is not inside the image. The container reads it straight from the repo folder, so a code change needs only `git pull` and a restart. A new image is needed only when the `Dockerfile` or the Python packages (`docker/`) change. GitHub then builds it by itself after the merge, and `./update_docker.sh` downloads it.

The bench stack (`compose.yaml`, profile `bench`) uses the same image. It drives the same Pixhawk and thrusters, so never run it together with the normal one: stop one before starting the other.

## Bench testing

This is how the robot is used today: one Pi, connected to the Pixhawk, running the bench stack (flight control without the mission). `./start_docker.sh` does not start bench; use `./bs`, in the repo folder:

```bash
git pull
./update_docker.sh      # only when you want a newer image; skip without internet
./bs start              # starts the bench stack (profile bench), waits until it is ready
./bs test               # check the whole chain (thrusters spin)
./bs stop               # disarm and stop
```

Guide: [BENCH.md](BENCH.md); what every command does: [docs/bs.md](docs/bs.md). By hand, without `./bs`: `docker compose --profile bench up -d`, then `docker exec -it bluespark_bench bash`.

Do **not** install the [boot service](#5-start-automatically-at-boot) on a bench Pi: it starts the normal (prod) stack, and on the governer Pi that arms the thrusters and runs the mission.

## No internet

This applies, for example, at the pool or at a competition. `./start_docker.sh` never needs internet: it starts with the image the Pi already has. Nothing to do. (`./update_docker.sh` prints `Could not download the image: no internet.` and changes nothing.)

To give a Pi a new image (or its first one) without internet, download it on a laptop while the laptop has internet, then send it to the Pi over the network cable:

```bash
# on the laptop, with internet:
docker pull --platform linux/arm64 ghcr.io/kn-spa-i-blsps/bluespark:latest
# on the laptop, connected to the Pi (a few GB, takes a few minutes):
docker save ghcr.io/kn-spa-i-blsps/bluespark:latest | ssh <user>@<pi-address> docker load
```

Then run `./start_docker.sh` on the Pi. (`latest-base` instead of `latest` works the same.)

If the laptop also runs the image itself (`./bs sim`), the `--platform linux/arm64` download replaces its own copy with the Pi version, which does not run on the laptop. Afterwards run `./update_docker.sh` on the laptop to get its version back.

## Using a specific image

By default a Pi uses the newest full image (`latest`): every role, with vision (YOLO). There is also a smaller image without vision, enough for the governer, the bench and the simulation but **not** for the camera roles: `latest-base`. To use another one, add a line to `.env` on the Pi, run `./update_docker.sh`, then restart (`docker compose --profile prod down && ./start_docker.sh`):

```bash
IMAGE_TAG=latest-base          # newest image without vision (smaller, faster to download)
IMAGE_TAG=<full commit hash>   # going back to an older image (<hash>-base: without vision)
IMAGE_TAG=pr-<number>          # testing the image of a pull request before it is merged (pr-<number>-base)
```

The available images are listed under **Packages** on the organisation's GitHub page. Use a hash from there: an image is built only when the `Dockerfile`, `docker/` (Python packages) or the workflow changes, so most commits do not have one. To go back to the newest image, delete the line, run `./update_docker.sh` and restart again.

When testing a pull request, also check out its branch (`git switch <branch>`), so the scripts match the image.

## Freeing disk space

After an update, `./update_docker.sh` deletes the previous BlueSpark image by itself (once no container uses it any more; otherwise at the next update).

Images that a Pi built itself before it switched to downloading (names starting with `bluespark-`) are not deleted automatically. Each takes over 10 GB. To see them and delete one:

```bash
docker image ls
docker rmi <image name>
```

Docker refuses to delete an image that a container still uses, so this cannot break a running robot.

## Troubleshooting

| Message or symptom | What to do |
|---|---|
| `This Pi does not know its role` | Create `.env`, see [step 2](#2-tell-the-pi-its-role). *Deprecated* |
| `The bench stack (bluespark_bench) is running` | Stop it: `docker compose --profile bench down`. |
| `bluespark_governer is already running (maybe mid-mission): leaving it alone.` | On purpose: restarting would kill a running mission (the governer also runs already after a power cut, because Docker restarts it by itself). When the thrusters are safe: `docker compose --profile prod down && ./start_docker.sh`. |
| `Could not download the image: no internet.` | From `./update_docker.sh`. Nothing changed, the Pi keeps its image. If the Pi does have internet, check `ping github.com`. |
| `Could not download the image: gave up after 15 min` | Slow or no internet. Nothing changed. Try again with better Wi-Fi, or copy the image from a laptop, see [No internet](#no-internet). |
| `Could not download the image: there is no image …` | `IMAGE_TAG` in `.env` names a tag that does not exist. See [Using a specific image](#using-a-specific-image). |
| `Could not download the image: access denied` | The package on GitHub is no longer public. Make it public again (Packages → bluespark → Package settings). |
| `Could not start the container` | Usually the Pi has no image yet. Run `./update_docker.sh`, or without internet bring the image from a laptop, see [No internet](#no-internet). |
| `permission denied` with `docker.sock` | `sudo usermod -aG docker $USER`, then log out and back in. |
| `exec format error` | The Pi has a 32-bit system, see [Before you start](#before-you-start). |
| `docker ps` shows `Restarting` | The program crashes. Read the logs: `docker compose --profile prod logs`. |
| New code does not run after `git pull` | Restart: `docker compose --profile prod restart`. |

## How it works

Building the image on a Pi is slow, and it writes gigabytes to the SD card, which wears the card out. So GitHub builds it instead:

1. A change to `Dockerfile` or `docker/` (Python packages, see below) is merged into `main`.
2. GitHub Actions ([`.github/workflows/docker-image.yml`](.github/workflows/docker-image.yml)) builds the image twice, each on a computer with that processor (no emulation): for ARM (arm64, the Pis) and for x86 (amd64, laptops). Both are published under the same tags, and `docker pull` picks the right one by itself.
3. It builds two variants of the image (stages of the same `Dockerfile`): **full** (everything, all roles) and **base** (without vision: no YOLO / torch). full is built on top of base, so they share most of their data. It publishes them to the organisation's Packages as `ghcr.io/kn-spa-i-blsps/bluespark`: full as `latest` and the hash of the commit, base as `latest-base` and `<hash>-base`. "Run workflow" in the Actions tab can build base only, which is faster.
4. The Pis download it when someone runs `./update_docker.sh`: `compose.yaml` (profiles `prod` and `bench`) uses this image instead of building one.

Pull requests that change the `Dockerfile` or `docker/` also build the images and publish them as test images, `pr-<number>` and `pr-<number>-base`. A recipe that does not build (on ARM or x86) shows up as a failed check before the merge. The test image can be tried on a Pi before the merge (see [Using a specific image](#using-a-specific-image)). A test image never replaces `latest`.

On a laptop (x86) the scripts work the same as on a Pi: `./update_docker.sh` downloads the x86 version of the image, then `./bs sim` (see [BENCH.md](BENCH.md#simulation-bs-sim)). For the simulation `IMAGE_TAG=latest-base` in `.env` is enough and smaller. Editing the `Dockerfile` itself? Build it locally with the `dev` profile (`docker compose --profile dev run --rm bluespark_dev`, also used by the Dev Container); `DEV_TARGET=base` builds it without vision, faster.

### Versions and Python packages

A rebuild of the same commit gives the same image, as far as possible:

- The ROS base image is pinned by digest (`FROM ros:jazzy-ros-base@sha256:...` in the `Dockerfile`; how to update it is written there).
- Python packages are listed in [`docker/pyproject.toml`](docker/pyproject.toml) and locked, with exact versions and hashes, in `docker/uv.lock` (made by [uv](https://docs.astral.sh/uv/)). The image installs exactly the lock. To add or update a package: edit `pyproject.toml`, run `uv lock` in `docker/` (or `uv lock --upgrade-package <name>`), commit both files. torch comes from the CPU-only index: the default one adds about 4.5 GB of NVIDIA libraries that the Pis cannot use.
- apt packages (ROS, mavros, ...) are not pinned: the ROS repository keeps only the newest versions. If a rebuild breaks something, go back to the previous image with `IMAGE_TAG` (above).

Why GitHub Container Registry (GHCR):

- It lives next to the code, in the same organisation. There is no extra account or service to set up.
- The workflow logs in with the temporary token GitHub gives every run, so no password has to be stored anywhere.
- The image is public, so the Pis download it without logging in.
- Docker Hub would need a separate account, and it limits downloads by anonymous users.
