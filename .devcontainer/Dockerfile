FROM ros:humble-ros-base

ARG USERNAME=rosdev
ARG UID=1000
ARG GID=$UID

RUN apt-get update -q \
    && apt-get upgrade -q -y \
    && apt-get install -y --no-install-recommends \
    software-properties-common \
    python3-pip \
    xauth \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/* /tmp/* /var/tmp/*

# Create and switch to user
RUN groupadd -g $GID $USERNAME \
    && useradd -lm -u $UID -g $USERNAME -s /bin/bash $USERNAME \
    && echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers

# Create folder before mounting
RUN mkdir -p /run/user/$UID && chown $UID:$GID /run/user/$UID && chmod 700 /run/user/$UID

USER $USERNAME

# Create workspace so that user own this directory
RUN mkdir -p /home/$USERNAME/ros2_ws/src/ROS2---8-as-csoport
WORKDIR /home/$USERNAME/ros2_ws

# Copy configuration files
RUN echo 'source /opt/ros/'$ROS_DISTRO'/setup.bash' >> /home/$USERNAME/.bashrc \
    && echo 'source /home/'$USERNAME'/ros2_ws/install/setup.bash' >> /home/$USERNAME/.bashrc

# Clone repositories
RUN git clone https://github.com/kroshu/kuka-external-control-sdk.git \
        /home/${USERNAME}/ros2_ws/src/kuka-external-control-sdk \
    && git clone -b humble https://github.com/kroshu/kuka_drivers.git \
        /home/${USERNAME}/ros2_ws/src/kuka_drivers \
    && git clone -b humble https://github.com/kroshu/kuka_robot_descriptions.git \
        /home/${USERNAME}/ros2_ws/src/kuka_robot_descriptions
