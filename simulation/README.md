# Gazebo SITL + PX4 + QGroundControl Simulation Guide

Author: VU MINH TUAN  
Project: `AI-VISION-FPV-UAV`

Setup and verification notes for running **PX4 Software-In-The-Loop (SITL)** with **Gazebo Harmonic (`gz_x500`)** inside **WSL2 (Ubuntu 22.04)** and controlling takeoff/flight via **QGroundControl (Windows)**.

---

## 1. Environment & Storage Layout (Windows 11 + WSL2)

- **WSL Version:** `3.0.5` (WSLg `1.0.79`)
- **Linux Distro:** `Ubuntu-22.04` installed directly onto drive `E:` (`E:\WSL\Ubuntu`) to avoid filling drive `C:`:
  ```powershell
  mkdir E:\WSL\Ubuntu -Force
  wsl --install Ubuntu-22.04 --location E:\WSL\Ubuntu
  ```

---

## 2. PX4-Autopilot & Gazebo Harmonic Installation (Inside WSL2 Ubuntu)

Clone `PX4-Autopilot` into the native Linux home directory (`~`, never `/mnt/c/`):

```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
```

### WSL2 GPU & Display Environment (`~/.bashrc`)

Force Mesa D3D12 to use the discrete **NVIDIA RTX 4050** instead of integrated Intel graphics, use **OGRE 1** for Gazebo GUI stability on WSLg, and reduce XWayland/WSLg UI click latency:

```bash
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export PX4_GZ_SIM_RENDER_ENGINE=ogre
export LIBGL_DRI3_DISABLE=1
export vblank_mode=0
```

Verify GPU selection:
```bash
glxinfo -B | grep -E "Device|renderer"
# Expected: D3D12 (NVIDIA GeForce RTX 4050 Laptop GPU)
```

---

## 3. Running Simulation (`gz_x500`)

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500
```

In Gazebo Sim:
- Right-click `x500_0` in **Entity Tree** -> **Follow Options** -> `Free Look` (or `Follow`), and **Move To** to center the camera on the quadcopter.

---

## 4. Connecting QGroundControl (Windows) to PX4 SITL (WSL2)

1. In the PX4 shell (`pxh>`), enable MAVLink broadcast (takes effect on restart):
   ```text
   param set MAV_0_BROADCAST 1
   ```
2. Find the WSL2 virtual IP from Windows PowerShell:
   ```powershell
   wsl hostname -I
   ```
3. In **QGroundControl** (`Application Settings -> Comm Links -> Add`):
   - **Name:** `PX4_WSL2`
   - **Type:** `UDP`
   - **Port:** `14555` (avoids conflict with QGC AutoConnect on `14550`)
   - **Server Addresses:** `<WSL2_IP>:18570` (e.g., `172.29.5.61:18570`)
   - Enable **Automatically Connect on Start** -> **Save** -> **Connect**.
4. Once status switches to **`Ready` (`Ready for takeoff!`)**, select **Takeoff** and slide **`>> Takeoff`** to launch `x500_0` in Gazebo.

---

## 5. Verification Status

- [x] `Ubuntu-22.04` WSL2 running on `E:\WSL\Ubuntu`
- [x] `PX4-Autopilot` SITL built cleanly (`px4_sitl_default`)
- [x] `gz_x500` spawned and verified in Gazebo Harmonic with `RTX 4050` (`D3D12`)
- [x] Bidirectional MAVLink link established with QGroundControl (`Windows -> WSL2:18570`)
- [x] Autonomous Takeoff verified (`x500_0` lifted off in Gazebo via QGC Takeoff slider)
- [ ] Next: Integrate **ROS 2 Humble** (`uxrce_dds_client`) for AI-vision offboard control
