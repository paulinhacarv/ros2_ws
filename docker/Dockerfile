# BASE_IMAGE permite trocar facilmente entre local (x86_64) e Jetson (ARM64/L4T).
# Veja docker/.env para os valores padrão de cada ambiente.
ARG BASE_IMAGE=ros:humble
FROM ${BASE_IMAGE}

ARG ROS_DISTRO=humble
ENV ROS_DISTRO=${ROS_DISTRO}

# colcon e pip podem já estar presentes nas imagens Jetson; a instalação é idempotente
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# Dependências Python dos nós
RUN pip3 install --no-cache-dir \
    pyserial \
    pynmea2

# Copia os pacotes ROS2 e compila o workspace
WORKDIR /ros2_ws
COPY src/ src/

RUN bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && colcon build" \
    && rm -rf build/ log/

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
