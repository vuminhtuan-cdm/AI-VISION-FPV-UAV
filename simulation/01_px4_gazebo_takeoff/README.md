# 01 — PX4 SITL + Gazebo Harmonic (`gz_x500`) + QGroundControl Takeoff

Author: VU MINH TUAN  
Project: `AI-VISION-FPV-UAV`

Giai đoạn 1 của phần mô phỏng: dựng môi trường **PX4 Software-In-The-Loop (SITL)** kết hợp **Gazebo Harmonic (`gz_x500`)** trên **WSL2 (Ubuntu 22.04)** và kết nối điều khiển cất cánh qua **QGroundControl (Windows)**.

---

## 1. Environment & Storage Layout (Windows 11 + WSL2)

- **WSL Version:** `3.0.5` (WSLg `1.0.79`)
- **Linux Distro:** `Ubuntu-22.04` cài trực tiếp vào ổ `E:` (`E:\WSL\Ubuntu`) để không chiếm dung lượng ổ `C:`:
  ```powershell
  mkdir E:\WSL\Ubuntu -Force
  wsl --install Ubuntu-22.04 --location E:\WSL\Ubuntu
  ```

---

## 2. Cài đặt PX4-Autopilot & Gazebo Harmonic (Trong WSL2 Ubuntu)

Clone `PX4-Autopilot` vào thư mục home gốc của Linux (`~`, không đặt trong `/mnt/c/`):

```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
```

### Cấu hình GPU RTX 4050 & Gazebo trên WSLg (`~/.bashrc`)

Ép Mesa D3D12 chạy trên card rời **NVIDIA RTX 4050** (thay cho Intel onboard), chuyển engine sang **OGRE 1** và giảm độ trễ click UI trên WSLg:

```bash
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export PX4_GZ_SIM_RENDER_ENGINE=ogre
export LIBGL_DRI3_DISABLE=1
export vblank_mode=0
```

Kiểm tra nhận card đồ họa:
```bash
glxinfo -B | grep -E "Device|renderer"
# Kết quả: D3D12 (NVIDIA GeForce RTX 4050 Laptop GPU)
```

---

## 3. Chạy mô phỏng `gz_x500`

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500
```

Thao tác camera trong Gazebo Sim:
- Chuột phải `x500_0` ở **Entity Tree** → **Follow Options** → `Free Look` (hoặc `Follow`), và **Move To** để đưa góc nhìn sát drone.

---

## 4. Kết nối QGroundControl (Windows) với PX4 SITL (WSL2)

1. Trong cửa sổ PX4 (`pxh>`), bật broadcast MAVLink (áp dụng từ lần khởi động lại PX4 tiếp theo):
   ```text
   param set MAV_0_BROADCAST 1
   ```
2. Lấy IP của Ubuntu WSL2 từ Windows PowerShell:
   ```powershell
   wsl hostname -I
   ```
3. Trong **QGroundControl** (`Application Settings -> Comm Links -> Add`):
   - **Name:** `PX4_WSL2`
   - **Type:** `UDP`
   - **Port:** `14555` (tránh đụng cổng `14550` của AutoConnect)
   - **Server Addresses:** `<WSL2_IP>:18570` (ví dụ `172.29.5.61:18570`)
   - Bật **Automatically Connect on Start** → **Save** → **Connect**.
4. Khi góc trên trái QGC báo **`Ready`** (`Ready for takeoff!`), bấm **Takeoff** và kéo thanh trượt **`>> Takeoff`** để cất cánh trong Gazebo.

---

## 5. Kết quả nghiệm thu

- [x] `Ubuntu-22.04` WSL2 chạy ổn định trên `E:\WSL\Ubuntu`
- [x] Biên dịch thành công `PX4-Autopilot` (`px4_sitl_default`)
- [x] Khởi chạy `gz_x500` trong Gazebo Harmonic bằng GPU `RTX 4050` (`D3D12`)
- [x] Kết nối MAVLink hai chiều giữa Windows QGroundControl và WSL2 (`:18570`)
- [x] Xác nhận cất cánh tự động thành công (`Takeoff` từ QGC → `x500_0` bay lên trong Gazebo)

## 6. Demo Video

*(Chèn link video hoặc kéo thả `.mp4` trực tiếp vào đây trên giao diện web GitHub sau khi push)*
