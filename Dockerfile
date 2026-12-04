FROM tiryoh/ros2-desktop-vnc:jazzy


ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy
ENV GZ_VERSION=harmonic
ENV LIBGL_ALWAYS_SOFTWARE=1


# 1. Install Gazebo Harmonic + ROS 2 packages inside the container
RUN apt-get update && apt-get install -y \
    curl \
    gnupg \
    lsb-release \
    dos2unix \
    x11-apps \
    && curl https://packages.osrfoundation.org/gazebo.gpg \
       --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
       > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y \
    gz-harmonic \
    ros-jazzy-ros-gz-* \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-urdfdom-py \
    ros-jazzy-rqt-reconfigure \
    ros-jazzy-teleop-twist-keyboard \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-scipy \
    python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*


# 1b. The base image ships NumPy 2.x in /usr/local, which breaks Ubuntu's
#     python3-matplotlib (built for NumPy 1.x). Install a NumPy-2-compatible
#     matplotlib from pip, keeping the base image's NumPy version unchanged.
#     Needed by the validation script (drone_swarm/validate_formation.py).
RUN NUMPY_VERSION=$(python3 -c "import numpy; print(numpy.__version__)") && \
    pip3 install --break-system-packages --no-cache-dir --ignore-installed \
        "matplotlib>=3.9" "numpy==${NUMPY_VERSION}"


# 2. Auto-source ROS 2 Jazzy and our workspace in every terminal
RUN for rc in /etc/bash.bashrc /home/ubuntu/.bashrc /root/.bashrc; do \
        echo "umask 000" >> $rc && \
        echo "export GZ_VERSION=harmonic" >> $rc && \
        echo "export LIBGL_ALWAYS_SOFTWARE=1" >> $rc && \
        echo "source /opt/ros/jazzy/setup.bash" >> $rc && \
        echo "if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi" >> $rc; \
    done


WORKDIR /ros2_ws