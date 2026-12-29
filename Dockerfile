# Simulation image: released packages and the props only. The test code in e2e/ is mounted at run time.
FROM ros:lyrical-ros-base AS base

ENV DEBIAN_FRONTEND=noninteractive \
    GZ_FUEL_CACHE_PATH=/opt/fuel

# Three package layers, not one: Docker needs a second copy of a layer while it commits or pulls
# it, and one layer with everything is 4.9 GB. No layer here is over about 2 GB.

# Gazebo Jetty with the ROS bridges, and Mesa for software rendering.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-lyrical-ros-gz-sim ros-lyrical-ros-gz-bridge ros-lyrical-ros-gz-image \
      libgl1-mesa-dri libegl1 \
 && rm -rf /var/lib/apt/lists/*

# The heavy part of what PCL depends on (EasyNav uses PCL, and PCL's package pulls VTK with these).
RUN apt-get update && apt-get install -y --no-install-recommends \
      libboost-all-dev libopenmpi-dev libgdal-dev default-jdk \
 && rm -rf /var/lib/apt/lists/*

# EasyNav with the plugins its warehouse configuration names, and the Summit XL playground
# (gz_ros2_control and the controllers come with it). Not easynav-playground-summit itself: it
# pulls RViz.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-lyrical-easynav-playground-summit-worlds \
      ros-lyrical-easynav-system \
      ros-lyrical-easynav-navmap-localizer \
      ros-lyrical-easynav-navmap-maps-manager \
      ros-lyrical-easynav-navmap-planner \
      ros-lyrical-easynav-bonxai-maps-manager \
      ros-lyrical-easynav-regulated-pp-controller \
      ros-lyrical-easynav-diagnostic-recovery \
      ros-lyrical-compressed-image-transport \
      ros-lyrical-xacro \
 && rm -rf /var/lib/apt/lists/*

# The props, downloaded now so that a run never depends on Fuel being up. A stage of its own: when
# Fuel is down, `docker build --target base` still gives an image that runs scenarios without props.
FROM base
# The last model is one the Fire Extinguisher includes. gz fuel download ends with 0 even when it
# downloads nothing, so the models are counted.
RUN . /opt/ros/lyrical/setup.sh \
 && mkdir -p /opt/fuel \
 && for m in "jrivero/models/Construction Cone" "jrivero/models/Construction Barrel" "jrivero/models/Toolbox" \
             "jrivero/models/Backpack" "jrivero/models/Fire Extinguisher" \
             "jrivero/models/aws_robomaker_warehouse_TrashCanC_01" \
             "OpenRobotics/models/Cardboard box" "OpenRobotics/models/Euro pallet" \
             "OpenRobotics/models/OfficeChairGrey" "OpenRobotics/models/AdjTable" \
             "OpenRobotics/models/MaleVisitorOnPhone" "OpenRobotics/models/Artifact Proximity Detector"; do \
      gz fuel download -u "https://fuel.gazebosim.org/1.0/$m"; \
    done \
 && [ "$(ls /opt/fuel/fuel.gazebosim.org/*/models/*/*/model.sdf | wc -l)" = 12 ] \
 && chmod -R a+rX /opt/fuel
