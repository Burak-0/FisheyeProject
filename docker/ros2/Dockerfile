FROM ros:humble-ros-base-jammy

ARG user_id=1000
ARG ros_ws=/home/dockeruser/dev_ws
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-${ROS_DISTRO}-ros-gz \
    ros-${ROS_DISTRO}-rviz2 \
    ros-${ROS_DISTRO}-depth-image-proc \
    ros-${ROS_DISTRO}-rtabmap-odom ros-${ROS_DISTRO}-rtabmap-slam \
    ros-${ROS_DISTRO}-cv-bridge \
    ros-${ROS_DISTRO}-tf2-ros-py ros-${ROS_DISTRO}-rosidl-default-generators \
    python3-pil \
    python3-colcon-common-extensions python3-rosdep python3-pip \
    python3-opencv python3-zmq \
    build-essential git mesa-utils python-is-python3 nano less \
    && rm -rf /var/lib/apt/lists/*

RUN useradd -m --uid ${user_id} dockeruser
USER dockeruser
WORKDIR /home/dockeruser

ENV HOME=/home/dockeruser
ENV PATH="/home/dockeruser/.local/bin:${PATH}"
ENV PYTHONUNBUFFERED=1

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc \
    && echo "[ -f ${ros_ws}/install/setup.bash ] && source ${ros_ws}/install/setup.bash" >> ~/.bashrc \
    && echo "source /usr/share/colcon_cd/function/colcon_cd.sh" >> ~/.bashrc \
    && echo "export _colcon_cd_root=${ros_ws}" >> ~/.bashrc

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["sleep", "infinity"]
