FROM ros:humble

RUN apt-get update && apt-get install -y \
    python3-pip \
    i2c-tools \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install smbus2

WORKDIR /ros2_ws

COPY src /ros2_ws/src

RUN /bin/bash -c "source /opt/ros/humble/setup.bash && colcon build"

CMD ["/bin/bash"]