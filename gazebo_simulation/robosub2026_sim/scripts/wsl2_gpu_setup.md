# WSL2 + NVIDIA GPU Setup Guide
## For RoboSub 2026 Simulation on Windows

> **Goal:** Run Gazebo Garden with full NVIDIA GPU acceleration inside a
> Docker container, on Windows using WSL2.

---

## Step 1 — Windows Prerequisites

### Minimum Windows version
- **Windows 11** (any build) — recommended; includes WSLg for display forwarding
- **Windows 10** build **21H2** (KB5005565) or later — works, but requires
  external X server for Gazebo GUI (see Step 4)

Check your build: `winver` in the Windows Run dialog.

### Install NVIDIA driver for Windows (NOT inside WSL2)

> **Critical:** You must install the NVIDIA GPU driver **on Windows**, not
> inside WSL2.  WSL2 exposes the Windows GPU to Linux via a special kernel
> interface (`/dev/dxg`).  Installing a separate Linux NVIDIA driver inside
> WSL2 will **break** this interface.

1. Go to https://www.nvidia.com/Download/index.aspx
2. Select your GPU model and operating system (Windows 11/10)
3. Download and install driver version **≥ 530.x**
   - Driver 530+ is required for CUDA 12.x support in WSL2
   - As of 2026, driver 550+ is recommended
4. Reboot Windows

### Verify the driver
Open Command Prompt or PowerShell:
```cmd
nvidia-smi
```
You should see your GPU listed with the driver version.

---

## Step 2 — WSL2 Setup

### Install WSL2

Open PowerShell **as Administrator**:
```powershell
# Install WSL2 with Ubuntu 22.04
wsl --install -d Ubuntu-22.04

# Ensure WSL version is 2 (should be default on Win11)
wsl --set-default-version 2

# Verify
wsl --list --verbose
```

You should see:
```
  NAME            STATE           VERSION
* Ubuntu-22.04    Running         2
```

### Do NOT install NVIDIA drivers inside WSL2

WSL2 maps the Windows NVIDIA driver into the Linux environment automatically.
The Windows driver installation creates `/usr/lib/wsl/lib/` inside WSL2
containing the CUDA and NVML libraries.

**Never run** `apt install nvidia-driver-*` inside WSL2.  This overwrites
the WSL2 driver shim and breaks GPU access.

### Verify GPU is visible in WSL2

Open your WSL2 Ubuntu terminal:
```bash
nvidia-smi
```

Expected output:
```
+-----------------------------------------------------------------------------------------+
| NVIDIA-SMI 550.xx.xx    Driver Version: 550.xx.xx    CUDA Version: 12.4  |
|-----------------------------------------+------------------------+----------------------+
| GPU  Name                 Persistence-M | Bus-Id          Disp.A | Volatile Uncorr. ECC |
|   0  NVIDIA GeForce RTX XXXX        Off |   00000000:01:00.0  On |                  N/A |
+-----------------------------------------------------------------------------------------+
```

If `nvidia-smi` is not found:
```bash
# Add WSL2 NVIDIA library path
export PATH=/usr/lib/wsl/lib:$PATH
# Or install the CUDA keyring for WSL2 (does NOT install the kernel driver):
wget https://developer.download.nvidia.com/compute/cuda/repos/wsl-ubuntu/x86_64/cuda-keyring_1.1-1_all.deb
sudo dpkg -i cuda-keyring_1.1-1_all.deb
sudo apt-get update
sudo apt-get install -y cuda-toolkit-12-3
```

---

## Step 3 — Docker Setup in WSL2

### Docker Desktop vs Docker Engine

| Feature | Docker Desktop | Docker Engine in WSL2 |
|---------|---------------|----------------------|
| Installation | Windows app | apt in WSL2 |
| GPU support | Via WSL2 backend | Direct (recommended) |
| Overhead | Higher (separate VM) | Lower |
| Recommendation | OK for beginners | Preferred for performance |

**Recommended: Docker Engine directly in WSL2.**

### Install Docker Engine in WSL2

```bash
# Remove any old Docker installs
sudo apt-get remove docker docker-engine docker.io containerd runc 2>/dev/null || true

# Install prerequisites
sudo apt-get update
sudo apt-get install -y ca-certificates curl gnupg lsb-release

# Add Docker's official GPG key
sudo install -m 0755 -d /etc/apt/keyrings
curl -fsSL https://download.docker.com/linux/ubuntu/gpg | \
    sudo gpg --dearmor -o /etc/apt/keyrings/docker.gpg
sudo chmod a+r /etc/apt/keyrings/docker.gpg

# Add the Docker apt repository
echo \
  "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.gpg] \
  https://download.docker.com/linux/ubuntu \
  $(lsb_release -cs) stable" | \
  sudo tee /etc/apt/sources.list.d/docker.list > /dev/null

# Install Docker Engine
sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin

# Add your user to the docker group (so you don't need sudo)
sudo usermod -aG docker $USER
newgrp docker

# Start Docker on boot (WSL2 doesn't use systemd by default)
# Option A: manual start
sudo service docker start

# Option B: add to ~/.bashrc for auto-start
echo 'if ! service docker status > /dev/null 2>&1; then sudo service docker start; fi' >> ~/.bashrc
```

### Install NVIDIA Container Toolkit in WSL2

```bash
# Add NVIDIA Container Toolkit repository
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | \
    sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg

curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
    sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list

sudo apt-get update
sudo apt-get install -y nvidia-container-toolkit

# Configure Docker to use the NVIDIA runtime as default
sudo nvidia-ctk runtime configure --runtime=docker

# Set NVIDIA as the default Docker runtime
sudo tee /etc/docker/daemon.json > /dev/null <<'EOF'
{
    "default-runtime": "nvidia",
    "runtimes": {
        "nvidia": {
            "path": "nvidia-container-runtime",
            "runtimeArgs": []
        }
    }
}
EOF

# Restart Docker to apply the new runtime configuration
sudo service docker restart

# Verify GPU is accessible in containers
docker run --rm --gpus all nvidia/cuda:12.3.0-base-ubuntu22.04 nvidia-smi
```

Expected output: same `nvidia-smi` table as Step 2, but now from inside a container.

---

## Step 4 — X11 / Display Forwarding for Gazebo GUI

Gazebo Garden needs hardware OpenGL rendering.  Choose one option:

### Option A — WSLg (recommended on Windows 11)

WSLg is built into Windows 11 and provides automatic X11/Wayland forwarding.
No additional setup needed.

**How to check if WSLg is active:**
```bash
# WSLg mounts a special filesystem at /mnt/wslg
ls /mnt/wslg
# Should show: runtime-dir  PulseAudioRTDirectory  etc.

# The X socket should exist
ls /tmp/.X11-unix/X0
# Should NOT give "No such file or directory"

# Check the DISPLAY variable
echo $DISPLAY
# Should print ":0"
```

If `/mnt/wslg` does not exist:
- Update WSL2: `wsl --update` (in PowerShell as Admin)
- Ensure you are using Windows 11 build 22000+

### Option B — VcXsrv or X410 (Windows 10 / WSLg not working)

1. Download and install **VcXsrv** from https://sourceforge.net/projects/vcxsrv/
   (or **X410** from the Microsoft Store — paid but more reliable)

2. Launch VcXsrv with these settings:
   - Display number: 0
   - Access control: Disabled (click "Disable access control")
   - Extra flags: `-wgl` (enables OpenGL extension passthrough)

3. In your WSL2 terminal, set the DISPLAY variable:
   ```bash
   # Get the Windows host IP from WSL2
   export DISPLAY=$(grep nameserver /etc/resolv.conf | awk '{print $2}'):0

   # Add to ~/.bashrc so it persists:
   echo 'export DISPLAY=$(grep nameserver /etc/resolv.conf | awk '"'"'{print $2}'"'"'):0' >> ~/.bashrc
   ```

4. Allow Docker containers to connect to your X server:
   ```bash
   xhost +local:docker
   ```

### OpenGL Direct Rendering — Critical Setting

```bash
# Force direct (hardware) rendering — required for NVIDIA GPU in containers
export LIBGL_ALWAYS_INDIRECT=0
```

> **Why:** The default `LIBGL_ALWAYS_INDIRECT=1` routes OpenGL through the
> X11 protocol (indirect rendering), which forces Mesa software fallback.
> Setting it to 0 tells libGL to connect to the GPU driver directly —
> achieving hardware acceleration.

---

## Step 5 — Environment Variables for run.sh

All of these are set automatically by `scripts/run.sh`.
They are documented here for reference:

```bash
# run.sh sets these before calling docker-compose up:

--gpus all                          # Give container access to all GPUs
-e NVIDIA_DRIVER_CAPABILITIES=all  # Enable: compute, graphics, video, display, utility
-e NVIDIA_VISIBLE_DEVICES=all      # Expose all GPUs (use "0" for first GPU only)
-e DISPLAY=${DISPLAY}              # Forward the X11 display socket
-v /tmp/.X11-unix:/tmp/.X11-unix   # Mount X11 socket into container
--device /dev/dri                  # DRM/KMS device for direct rendering (Linux only)

# Optional (multi-GPU systems with PRIME render offload):
-e __NV_PRIME_RENDER_OFFLOAD=1     # Force render to dGPU, present via iGPU
-e __GLX_VENDOR_LIBRARY_NAME=nvidia # Tell GLX to use the NVIDIA vendor library
```

**Multi-GPU note:** If you have both an NVIDIA dGPU and an Intel/AMD iGPU:
```bash
# In WSL2, check which GPU index to use:
nvidia-smi --list-gpus

# To use only the NVIDIA GPU:
export NVIDIA_VISIBLE_DEVICES=0  # index of the NVIDIA GPU
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
```

---

## Step 6 — Verifying GPU is Being Used Inside the Container

After `./scripts/run.sh --shell`, you are inside the container.
Run these checks:

### 1. Check OpenGL renderer
```bash
glxinfo | grep "OpenGL renderer"
```
**Expected:** `OpenGL renderer string: NVIDIA GeForce RTX XXXX/PCIe/SSE2`

**If you see:** `OpenGL renderer string: llvmpipe (LLVM 12.0.0, 256 bits)`
→ Mesa software renderer is being used. See Troubleshooting below.

### 2. Check NVIDIA process
```bash
nvidia-smi
```
Should show the GPU with `Used GPU Memory > 0` once Gazebo starts rendering.

### 3. Check Gazebo renderer
Once Gazebo is running, in another terminal:
```bash
docker exec -it robosub_sim bash -c "gz topic -e -t /stats"
```
Should show simulation statistics updating in real time.

---

## Troubleshooting

### "nvidia-smi not found in container"
```bash
# Verify Container Toolkit is configured correctly:
docker info | grep -i runtime
# Should show: Runtimes: nvidia runc

# Try explicitly:
docker run --rm --runtime=nvidia nvidia/cuda:12.3.0-base-ubuntu22.04 nvidia-smi

# If still failing, reconfigure:
sudo nvidia-ctk runtime configure --runtime=docker
sudo service docker restart
```

### "glxinfo shows llvmpipe"
```bash
# Inside the container, check OpenGL library:
ldconfig -p | grep libGL

# Ensure LIBGL_ALWAYS_INDIRECT is 0:
echo $LIBGL_ALWAYS_INDIRECT   # should be "0"

# Check /dev/dri is accessible:
ls -la /dev/dri/   # should show card0, renderD128

# Ensure the container was started with --device /dev/dri (see run.sh)
```

### "Gazebo shows black screen"
1. Check DISPLAY is set correctly: `echo $DISPLAY`
2. Check X server is running: `xdpyinfo -display $DISPLAY`
3. Try `export LIBGL_ALWAYS_SOFTWARE=0` and `export MESA_GL_VERSION_OVERRIDE=4.5`
4. Restart VcXsrv / WSLg: `wsl --shutdown` then reopen WSL terminal

### "WSLg is not working after Windows update"
```bash
# Update WSL2 kernel:
wsl --update
wsl --shutdown
# Reopen WSL2 terminal
```

### Firewall blocking X11 (VcXsrv)
1. Open Windows Defender Firewall
2. Find "VcXsrv windows xserver" in the app list
3. Allow both **Private** and **Public** network access
4. Restart VcXsrv

---

## Quick Reference: Full Setup Sequence

```bash
# On Windows (PowerShell as Admin):
wsl --install -d Ubuntu-22.04
# Install NVIDIA Windows driver >= 530.x from nvidia.com

# In WSL2 Ubuntu:
# 1. Install Docker Engine
sudo apt-get update && sudo apt-get install -y docker-ce docker-ce-cli containerd.io

# 2. Install NVIDIA Container Toolkit
sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo service docker restart

# 3. Verify GPU in container
docker run --rm --gpus all nvidia/cuda:12.3.0-base-ubuntu22.04 nvidia-smi

# 4. Build simulation
cd robosub2026_sim
./scripts/build.sh

# 5. Launch simulation
./scripts/run.sh
```
