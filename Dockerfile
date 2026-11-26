# rover-sim: ArduPilot Rover SITL + Gazebo Harmonic + ROS 2 Humble + MAVROS
#
# Tüm üçüncü taraf kaynaklar ArduPilot / Gazebo / micro-ROS / ROS resmi depolarından,
# sabit commit'lerden indirilir. Bu depo onların kodunu içermez; yalnızca derler.
# Bir adım başarısız olursa derleme durur (hata yutulmaz).
FROM osrf/ros:humble-desktop

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# ---------------------------------------------------------------------------
# Sabit sürümler (değiştirmeden önce tüm testleri yeniden koşun)
# ---------------------------------------------------------------------------
ARG ARDUPILOT_SHA=ccdfd945aefb19503f1d5687800c691e096b9d26
ARG ARDUPILOT_GAZEBO_SHA=cc0290d964dfa373531963a8fc39093a0836af0a
ARG ARDUPILOT_GZ_SHA=8df4dc1726e37504e6fc8b952d02e554cfa3176f
ARG SITL_MODELS_SHA=28de13e4011096a403f3cf3e0119e5062a1305d5
ARG MICRO_ROS_AGENT_SHA=c93ee764e0d2ef4907aeb29233c68cb5f4b56976
ARG ROS_GZ_SHA=28e586a3d41f80f4a91e81902b8618c9d506022c
ARG SDFORMAT_URDF_SHA=7b73ddb8af07b8dd5cee5fa8231e982f4ad8c217
ARG XRCE_GEN_SHA=4bc7ec2c7f77ae89cd216432f05470ad99f7faa1

# ---------------------------------------------------------------------------
# Sistem paketleri: araçlar, Gazebo Harmonic, MAVROS
# ---------------------------------------------------------------------------
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        git curl wget nano sudo lsb-release gnupg ca-certificates default-jre \
        python3-pip python3-numpy python3-opencv python3-matplotlib python3-yaml \
    && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/osrf-gazebo.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/osrf-gazebo.gpg] \
http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/gazebo.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends gz-harmonic ros-humble-mavros ros-humble-mavros-extras \
    && /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh \
    && rm -rf /var/lib/apt/lists/*

# Python paketleri. numpy/opencv BİLEREK apt'den: cv_bridge apt'deki numpy 1.x ile derlenmiştir,
# pip'in numpy 2.x'i cv_bridge'i bozar. MAVProxy bu yüzden --no-deps kurulur.
RUN pip3 install --no-cache-dir \
        pymavlink==2.4.50 pyserial defusedxml pynmeagps \
        pexpect ptyprocess future lxml dronecan empy==3.3.4 \
    && pip3 install --no-cache-dir --no-deps MAVProxy==1.8.75 \
    && python3 -c "import numpy; assert numpy.__file__.startswith('/usr/lib/python3/'), numpy.__file__"

# ---------------------------------------------------------------------------
# Root olmayan kullanıcı
# ---------------------------------------------------------------------------
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000
RUN groupadd --gid "$USER_GID" "$USERNAME" \
    && useradd --uid "$USER_UID" --gid "$USER_GID" -m -s /bin/bash "$USERNAME" \
    && echo "$USERNAME ALL=(root) NOPASSWD:ALL" > "/etc/sudoers.d/$USERNAME" \
    && chmod 0440 "/etc/sudoers.d/$USERNAME"
USER $USERNAME
WORKDIR /home/$USERNAME
ENV GZ_VERSION=harmonic

# getsha <url> <sha> <hedef>: yalnız istenen commit'i sığ olarak indirir
COPY --chown=ros:ros docker/getsha.sh /home/ros/.getsha.sh

# ---------------------------------------------------------------------------
# Micro-XRCE-DDS-Gen (ArduPilot DDS derlemesi için)
# ---------------------------------------------------------------------------
RUN source ~/.getsha.sh \
    && getsha https://github.com/ArduPilot/Micro-XRCE-DDS-Gen.git "$XRCE_GEN_SHA" ~/Micro-XRCE-DDS-Gen \
    && cd ~/Micro-XRCE-DDS-Gen && git submodule update --init --recursive --depth 1 \
    && ./gradlew assemble \
    && test -f share/microxrceddsgen/java/microxrceddsgen.jar \
    && rm -rf .git .gradle build ~/.gradle ~/.cache
ENV PATH="/home/ros/Micro-XRCE-DDS-Gen/scripts:${PATH}"

# ---------------------------------------------------------------------------
# ROS 2 çalışma alanı (resmi ArduPilot ardupilot_gz düzeni). İndir + derle + temizle tek katmanda.
# ---------------------------------------------------------------------------
ENV MAKEFLAGS="-j4"
RUN source ~/.getsha.sh && source /opt/ros/humble/setup.bash \
    && mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src \
    && getsha https://github.com/ArduPilot/ardupilot.git          "$ARDUPILOT_SHA"        ardupilot \
    && (cd ardupilot && git submodule update --init --recursive --depth 1) \
    && getsha https://github.com/ArduPilot/ardupilot_gazebo.git   "$ARDUPILOT_GAZEBO_SHA" ardupilot_gazebo \
    && getsha https://github.com/ArduPilot/ardupilot_gz.git       "$ARDUPILOT_GZ_SHA"     ardupilot_gz \
    && getsha https://github.com/ArduPilot/SITL_Models.git        "$SITL_MODELS_SHA"      ardupilot_sitl_models \
    && getsha https://github.com/micro-ROS/micro-ROS-Agent.git    "$MICRO_ROS_AGENT_SHA"  micro_ros_agent \
    && getsha https://github.com/gazebosim/ros_gz.git             "$ROS_GZ_SHA"           ros_gz \
    && getsha https://github.com/ros/sdformat_urdf.git            "$SDFORMAT_URDF_SHA"    sdformat_urdf \
    && cd ~/ros2_ws \
    && sudo apt-get update && rosdep update \
    && rosdep install --from-paths src --ignore-src -r -y --skip-keys gazebo-ros-pkgs \
    && colcon build --packages-up-to ardupilot_gz_bringup ardupilot_sitl \
         --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && test -x install/ardupilot_sitl/bin/ardurover \
    && rm -rf build log src ~/.ros/rosdep ~/.cache \
    && sudo rm -rf /var/lib/apt/lists/* \
    && mkdir -p ~/ros2_ws/src

RUN printf '%s\n' \
      'source /opt/ros/humble/setup.bash' \
      'source ~/ros2_ws/install/setup.bash' \
      'export GZ_VERSION=harmonic' \
      >> ~/.bashrc

# Son kontrol: numpy hâlâ apt'den mi, cv_bridge renk çevirisi doğru mu, araçlar yerinde mi
RUN source /opt/ros/humble/setup.bash \
    && python3 -c "import numpy; assert numpy.__file__.startswith('/usr/lib/python3/'), numpy.__file__; \
from cv_bridge import CvBridge; from sensor_msgs.msg import Image; \
m = Image(height=1, width=1, encoding='rgb8', step=3, data=bytes([1, 2, 3])); \
assert CvBridge().imgmsg_to_cv2(m, 'bgr8')[0, 0].tolist() == [3, 2, 1]; print('cv_bridge tamam')" \
    && mavproxy.py --version \
    && test -x /opt/ros/humble/lib/mavros/mavros_node

CMD ["bash"]
