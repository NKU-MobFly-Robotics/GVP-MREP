# GVP-MREP (IROS 2024) - replication image: ROS Noetic, Gazebo 11, RotorS, headless.
# "Fast and Communication-Efficient Multi-UAV Exploration Via Voronoi Partition on Dynamic
#  Topological Graph"
#
# Build (from the repo root; 3 parallel compile jobs, change with --build-arg JOBS=n):
#   docker build --progress=plain -t gvp-mrep:demo .
# Run the default headless demo (Small Maze = maze4.world, 3 UAVs, first rows of Table I) with
# the depth cameras rendered on the GPU (Xvfb + VirtualGL/EGL):
#   docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all gvp-mrep:demo
# Options: -e WORLD=maze4|maze3  -e DRONES=3  -e TRIALS=1  -e LIMIT=140 (seconds, as in the paper)
#          -e OUT_DIR=/out (with -v <host dir>:/out to keep the logs)
#          -e RENDER=cpu (Mesa software rendering; add -e NVIDIA_VISIBLE_DEVICES=void)
#          -e VIS_MODE=true (upstream block_map/vis_mode: submaps are sent earlier)
# The planner follows its trajectories in wall time, so Gazebo must keep a real-time factor of about 1:
# 3 cores are enough for 3 to 5 UAVs, not for 10.
# The upstream launch files also start RViz; docker/make_headless.py writes a copy without it.
FROM osrf/ros:noetic-desktop-full

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive
# The image's ROS apt source (snapshots.ros.org/noetic/final) answers 403 Forbidden: switch to
# packages.ros.org with the current ROS signing key.
RUN grep -rl snapshots.ros.org /etc/apt/sources.list.d | xargs -r rm -f \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates git \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-joy ros-noetic-octomap-ros ros-noetic-control-toolbox ros-noetic-cmake-modules \
        protobuf-compiler libprotobuf-dev libgoogle-glog-dev libgflags-dev libzmqpp-dev \
        xvfb x11-utils python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# VirtualGL: Gazebo's camera sensors need an OpenGL context; vglrun redirects it from Xvfb to the GPU.
ARG VIRTUALGL_VERSION=3.1.1
RUN curl -fsSL -o /tmp/virtualgl.deb \
        https://github.com/VirtualGL/virtualgl/releases/download/${VIRTUALGL_VERSION}/virtualgl_${VIRTUALGL_VERSION}_amd64.deb \
    && apt-get update && apt-get install -y --no-install-recommends /tmp/virtualgl.deb \
    && rm -rf /tmp/virtualgl.deb /var/lib/apt/lists/*

# README step 1: the authors' modified RotorS (without the hardware-in-the-loop, rqt and joystick
# packages, which need mavros or a desktop).
RUN mkdir -p /rotors_ws/src && cd /rotors_ws/src \
    && git clone https://github.com/NKU-UAVTeam/rotors-modified.git \
    && git -C rotors-modified checkout -q 0b4ee04a90acf3a8885298da006c0638140eac9f \
    && git clone https://github.com/ethz-asl/mav_comm.git \
    && git -C mav_comm checkout -q 56122218eb1ec34deaa641598ebacf24e26c349b \
    && git clone https://github.com/catkin/catkin_simple.git \
    && git -C catkin_simple checkout -q 0e62848b12da76c8cc58a1add42b4f894d1ac21e \
    && rm -rf rotors-modified/mav_comm rotors-modified/rotors_hil_interface \
        rotors-modified/rqt_rotors rotors-modified/rotors_simulator \
    && . /opt/ros/noetic/setup.sh && cd /rotors_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j"${JOBS}" -l"${JOBS}"

# README step 2: this repository.
RUN mkdir -p /gvp_ws/src && cd /gvp_ws/src \
    && git clone https://github.com/ethz-asl/gflags_catkin.git \
    && git -C gflags_catkin checkout -q fc38fc525f7d48881aebb27a7b9978453556bbd4 \
    && git clone https://github.com/ethz-asl/glog_catkin.git \
    && git -C glog_catkin checkout -q 40a9edadd15c59f8b57dc947d0135b0a007ea10b
COPY Communication /gvp_ws/src/GVP-MREP/Communication
COPY Exploration /gvp_ws/src/GVP-MREP/Exploration
COPY Mapping /gvp_ws/src/GVP-MREP/Mapping
COPY MSGS /gvp_ws/src/GVP-MREP/MSGS
COPY Test /gvp_ws/src/GVP-MREP/Test
COPY Trajectory /gvp_ws/src/GVP-MREP/Trajectory
COPY data_statistics /gvp_ws/src/GVP-MREP/data_statistics
RUN . /rotors_ws/devel/setup.sh && cd /gvp_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j"${JOBS}" -l"${JOBS}"

COPY docker /opt/demo
RUN chmod +x /opt/demo/*.sh /opt/demo/*.py && useradd -m -u 1000 demo
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
USER demo
CMD ["/opt/demo/run_demo.sh"]
