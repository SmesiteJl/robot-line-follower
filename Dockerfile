FROM ros:jazzy-ros-base-noble

ARG ROS_MIRROR=http://packages.ros.org/ros2/ubuntu
ARG UBUNTU_MIRROR
RUN sed -i "s|http://packages.ros.org/ros2/ubuntu|${ROS_MIRROR}|g; s/ deb-src//" /etc/apt/sources.list.d/ros2.sources && \
    if [ -n "$UBUNTU_MIRROR" ]; then sed -i "s|http://ports.ubuntu.com/ubuntu-ports|${UBUNTU_MIRROR}|g" /etc/apt/sources.list.d/ubuntu.sources; fi
RUN apt-get -o Acquire::Retries=3 update
RUN DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=3 install -y --no-install-recommends \
    ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
    ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control \
    ros-jazzy-xacro ros-jazzy-robot-state-publisher \
    libgl1-mesa-dri libegl-mesa0 python3-numpy && \
    rm -rf /var/lib/apt/lists/*

ENV LIBGL_ALWAYS_SOFTWARE=1 PYTHONDONTWRITEBYTECODE=1

COPY ros2_ws/src /opt/line_follower_ws/src
WORKDIR /opt/line_follower_ws
RUN bash -lc 'source /opt/ros/jazzy/setup.bash && colcon build --event-handlers console_direct+'

WORKDIR /work
