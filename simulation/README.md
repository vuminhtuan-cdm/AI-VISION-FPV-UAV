# Simulation Workspace (PX4 SITL, Gazebo & ROS 2)

Author: VU MINH TUAN  
Project: `AI-VISION-FPV-UAV`

Khu vực lưu trữ cấu hình, kịch bản mô phỏng, thế giới ảo (Gazebo Worlds) và code tự lái cấp cao (ROS 2 / AI Vision) trước khi triển khai lên drone thật.

---

## Cấu trúc thư mục mô phỏng

| Thư mục | Mục tiêu | Trạng thái |
| :--- | :--- | :--- |
| [`01_px4_gazebo_takeoff/`](01_px4_gazebo_takeoff/README.md) | Dựng WSL2 (`Ubuntu-22.04`), PX4 SITL (`gz_x500`), Gazebo Harmonic (RTX 4050) & kết nối QGroundControl | ✅ Hoàn thành |
| `02_ros2_offboard/` *(Planned)* | Cài ROS 2 Humble + `uxrce_dds_client` điều khiển quỹ đạo bay tự động bằng Python | ⏳ Sắp tới |
| `03_ai_vision_tracking/` *(Planned)* | Gắn Camera ảo trên Gazebo + OpenCV/YOLO nhận diện mục tiêu & né vật cản | ⏳ Sắp tới |
| `04_custom_worlds_f450/` *(Planned)* | Dựng lồng bay `3m × 3m × 3m` và thông số mô hình khung F450 sát thực tế | ⏳ Sắp tới |
