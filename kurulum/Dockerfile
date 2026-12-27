# Simulasyonun butun ortami. Depo kokunden:
#   docker build -f kurulum/Dockerfile -t ituas-sim .
#   bash kurulum/docker_calistir.sh            panel; baska komut da verilebilir
FROM ros:jazzy-ros-base
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8
WORKDIR /ituas
# Once yalnizca paket tanimlari: kod degisince bagimliliklar yeniden kurulmaz
COPY src/sim_control/package.xml src/sim_control/
COPY src/sim_files/package.xml src/sim_files/
COPY src/water_physics/package.xml src/water_physics/
RUN apt-get update && rosdep update --rosdistro jazzy \
 && rosdep install --from-paths src --ignore-src -y --rosdistro jazzy \
 && apt-get install -y --no-install-recommends python3-pytest libgl1-mesa-dri libegl1 procps \
 && rm -rf /var/lib/apt/lists/*
COPY src src
RUN source /opt/ros/jazzy/setup.bash && colcon build
RUN printf '#!/bin/bash\nsource /opt/ros/jazzy/setup.bash\nsource /ituas/install/setup.bash\nexec "$@"\n' > /giris.sh && chmod +x /giris.sh
ENTRYPOINT ["/giris.sh"]
CMD ["ros2", "run", "sim_control", "panel"]
