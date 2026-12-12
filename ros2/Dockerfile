# Build context = repo root:  docker build -f ros2/Dockerfile -t mine-sim-ros .
ARG ROS_DISTRO=jazzy
FROM osrf/ros:${ROS_DISTRO}-desktop

RUN apt-get update && apt-get install -y --no-install-recommends python3-pip python3-venv \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY pyproject.toml ReadMe.md ./
COPY src ./src
# --break-system-packages: PEP 668 on Ubuntu 24.04+; this is a throwaway container
RUN pip install --no-cache-dir --break-system-packages .
COPY ros2/mine_sim_ros ./src_ros/mine_sim_ros
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && colcon build --base-paths src_ros
CMD ["bash", "-c", "source /opt/ros/${ROS_DISTRO}/setup.bash && source install/setup.bash && ros2 launch mine_sim_ros demo.launch.py"]
