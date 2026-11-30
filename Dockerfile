FROM ros:humble-ros-base

SHELL ["/bin/bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    python3-colcon-common-extensions \
    python3-rosdep \
    libeigen3-dev \
    libsuitesparse-dev \
    libudev-dev \
    libssl-dev \
    libusb-dev \
    pkg-config \
    wget \
    curl \
    nano \
    vim \
    gdb \
    gdbserver \
    openssh-server \
    ros-humble-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

# g2o wird auf einen bekannten, C++17-kompatiblen Stand gepinnt, damit
# Header (Compile-Zeit) und installierte Libs immer zueinander passen.
# (Ein ungepinnter main-Checkout kann API/ABI brechen -> SIGSEGV direkt
# nach dem Prozessstart ohne eigene Log-Ausgabe.)
ENV G2O_GIT_TAG=20230806_git

RUN git clone https://github.com/RainerKuemmerle/g2o.git /opt/g2o && \
    cd /opt/g2o && \
    git checkout ${G2O_GIT_TAG} && \
    mkdir -p build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_SHARED_LIBS=ON -DG2O_BUILD_EXAMPLES=OFF -DG2O_BUILD_APPS=OFF -DG2O_USE_OPENGL=OFF && \
    make -j$(nproc) && \
    make install && \
    echo "/usr/local/lib" > /etc/ld.so.conf.d/g2o.conf && ldconfig &&\
    (ldd /usr/local/lib/libg2o_solver_cholmod.so || true) > /usr/local/share/g2o_build_info.txt && \
    (cat CMakeCache.txt | grep -iE "cholmod|csparse|suitesparse" || true) >> /usr/local/share/g2o_build_info.txt

RUN rosdep init || true && rosdep update

WORKDIR /workspace

# Umgebung in /root/.bashrc: greift bei JEDER Shell,
# inklusive aller "docker exec ... bash"-Sessions
RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc && \
    echo 'if [ -f /workspace/install/setup.bash ]; then source /workspace/install/setup.bash; fi' >> /root/.bashrc

RUN mkdir -p /run/sshd && \
echo 'root:debug' | chpasswd && \
sed -i 's/#\?PermitRootLogin.*/PermitRootLogin yes/' /etc/ssh/sshd_config

ENTRYPOINT []
CMD ["bash"]