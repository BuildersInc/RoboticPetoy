FROM ros:jazzy

ARG USERNAME=ubuntu

RUN apt-get update && apt-get install -y --no-install-recommends \
        sudo git bash-completion \
        python3-pip python3-colcon-common-extensions python3-websocket \
        ros-jazzy-teleop-twist-keyboard \
        ros-jazzy-foxglove-bridge python3-serial \
        ros-jazzy-rviz2 ros-jazzy-rqt ros-jazzy-rqt-common-plugins \
        x11-apps mesa-utils libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/* \
    && echo "$USERNAME ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME \
    && usermod -aG dialout,video $USERNAME

USER $USERNAME
RUN echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc \
    && echo '[ -f /workspaces/RoboticAssingment2/install/setup.bash ] && source /workspaces/RoboticAssingment2/install/setup.bash' >> ~/.bashrc \
    && echo 'source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash' >> ~/.bashrc
