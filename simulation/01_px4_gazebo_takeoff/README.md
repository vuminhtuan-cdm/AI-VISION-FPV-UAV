# 01 — PX4 SITL + Gazebo Harmonic (gz_x500) + QGroundControl Takeoff

Author: VU MINH TUAN
Project: AI-VISION-FPV-UAV

Stage 1 simulation setup: running PX4 Software-In-The-Loop (SITL) with Gazebo Harmonic (gz_x500) inside WSL2 (Ubuntu 22.04) and commanding takeoff via QGroundControl on Windows.

---

## 1. Environment & Storage Layout (Windows 11 + WSL2)

- WSL Version: 3.0.5 (WSLg 1.0.79)
- Linux Distro: Ubuntu-22.04 installed directly onto drive E: (E:\WSL\Ubuntu) to avoid filling drive C:

```powershell
mkdir E:\WSL\Ubuntu -Force
wsl --install Ubuntu-22.04 --location E:\WSL\Ubuntu
```

---

## 2. PX4-Autopilot & Gazebo Harmonic Setup (WSL2 Ubuntu)

Clone PX4-Autopilot into the native Linux home directory (~, never inside /mnt/c/):

```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
```

### GPU (RTX 4050) & WSLg Display Configuration (~/.bashrc)

Route Mesa D3D12 to the discrete NVIDIA RTX 4050 instead of integrated Intel graphics, select the OGRE 1 render engine for Gazebo GUI stability on WSLg, and reduce UI click latency:

```bash
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export PX4_GZ_SIM_RENDER_ENGINE=ogre
export LIBGL_DRI3_DISABLE=1
export vblank_mode=0
```

Verify active OpenGL renderer:

```bash
glxinfo -B | grep -E "Device|renderer"
# Expected: D3D12 (NVIDIA GeForce RTX 4050 Laptop GPU)
```

---

## 3. Launching Simulation (gz_x500)

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500
```

Camera controls in Gazebo Sim:
- Right-click x500_0 in Entity Tree -> Follow Options -> Free Look (or Follow), then Move To to focus on the quadcopter.

---

## 4. Connecting QGroundControl (Windows) to PX4 SITL (WSL2)

1. In the PX4 console (pxh>), enable MAVLink network broadcast (persisted for subsequent boots):
   ```text
   param set MAV_0_BROADCAST 1
   ```
2. Check the WSL2 virtual IP from Windows PowerShell:
   ```powershell
   wsl hostname -I
   ```
3. In QGroundControl (Application Settings -> Comm Links -> Add):
   - Name: PX4_WSL2
   - Type: UDP
   - Port: 14555 (avoids port 14550 conflict with QGC AutoConnect)
   - Server Addresses: <WSL2_IP>:18570 (for example, 172.29.5.61:18570)
   - Enable Automatically Connect on Start -> Save -> Connect.
4. Once status switches to Ready (Ready for takeoff!), click Takeoff and slide >> Takeoff to launch x500_0 in Gazebo.

---

## 5. Verification Checklist

- [x] Ubuntu-22.04 WSL2 installed and running on E:\WSL\Ubuntu
- [x] PX4-Autopilot SITL compiled cleanly (px4_sitl_default)
- [x] gz_x500 spawned in Gazebo Harmonic using RTX 4050 (D3D12)
- [x] Bidirectional MAVLink connection established between Windows QGroundControl and WSL2 (:18570)
- [x] Autonomous takeoff verified (QGC Takeoff slider -> x500_0 lifted off in Gazebo)

## 6. Demo Video

- [Watch Takeoff Demo Video (Google Drive)](https://drive.google.com/file/d/1BL-MKG4mxHYkpMkWpVEMN__EexQrDgOi/view?usp=drive_link)
