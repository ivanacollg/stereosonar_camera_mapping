# Stereo sonar + camera fusion and GPC-OctoMap (ICRA 2026), ROS 1 Noetic, CPU only.
#
#   docker build -t stereosonar-demo .
#   docker run --rm --init stereosonar-demo          # offline check with synthetic clouds, not the paper
#   bash docker/fetch_data.sh "$PWD/data"            # the authors' bags and weights, 206 MB
#   mkdir -p out && chmod 777 out
#   docker run --rm --init -v "$PWD/data":/data:ro -v "$PWD/out":/out stereosonar-demo run_tank.sh
FROM ros:noetic-ros-base-focal

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential python3-pip python3-catkin-tools curl \
      ros-noetic-pcl-ros ros-noetic-cv-bridge ros-noetic-tf ros-noetic-tf2-ros \
      ros-noetic-pybind11-catkin ros-noetic-message-filters ros-noetic-visualization-msgs \
      libeigen3-dev libgl1 libgomp1 libx11-6 \
    && rm -rf /var/lib/apt/lists/*

# Last versions with Python 3.8 wheels. ultralytics >= 8.3 is needed for YOLO11.
RUN python3 -m pip install --no-cache-dir --upgrade "pip==24.0" \
    && python3 -m pip install --no-cache-dir --ignore-installed "PyYAML==6.0.1" \
    && python3 -m pip install --no-cache-dir --extra-index-url https://download.pytorch.org/whl/cpu \
      "torch==2.4.1+cpu" "torchvision==0.19.1+cpu" "numpy==1.24.4" "scipy==1.10.1" \
      "scikit-learn==1.3.2" "opencv-python==4.10.0.84" "open3d==0.18.0" "ultralytics==8.3.100"

COPY . /ws/src/stereosonar_camera_mapping
RUN . /opt/ros/noetic/setup.sh && cd /ws && catkin config --extend /opt/ros/noetic \
      --cmake-args -DCMAKE_BUILD_TYPE=Release && catkin build -j2 --no-status \
    && ln -s /data/models /ws/src/stereosonar_camera_mapping/stereosonar_camera_merge/models \
    && install -m 755 src/stereosonar_camera_mapping/docker/demo/*.sh /usr/local/bin/ \
    && useradd -m demo && mkdir -p /out && chmod 1777 /out \
    && mkdir -p /home/ivana-rfal && chmod 1777 /home/ivana-rfal
# /home/ivana-rfal is the hard-coded output folder of gpcoctomap_server.cpp.

ENV DEMO=/ws/src/stereosonar_camera_mapping/docker/demo \
    OUT=/out ROS_HOME=/tmp/ros YOLO_CONFIG_DIR=/tmp MPLCONFIGDIR=/tmp YOLO_OFFLINE=true \
    ROS_HOSTNAME=localhost ROS_MASTER_URI=http://localhost:11311
USER demo
ENTRYPOINT ["/usr/local/bin/entry.sh"]
CMD ["run_synthetic.sh"]
